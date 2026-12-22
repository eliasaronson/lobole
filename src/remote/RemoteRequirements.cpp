// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteRequirements.h"
#include "cad/CADKernel.h"
#include "cad/CADMaterials.h"
#include "cad/KernelThreads.h"
#include "common/Logger.h"
#include "core/PrintAllowance.h"
#include "core/Route.h"
#include "core/features/SnapHookFeature.h"
#include "core/fem/SimDocument.h"
#include "core/fem/SimMigration.h"
#include "remote/InputKeys.h"
#include "remote/RemoteRouting.h"
#include "remote/RemoteSources.h"
#include "remote/RequirementDetail.h"
#include "ui/JointTool.h"   // PrepareActiveAttachment (an attached requirement)
#include "ui/PartSources.h" // SourcesStamp (a sourced requirement's key)
#include "ui/SimRunActions.h"

#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/DesignSweep.h"
#include "core/ElementHistory.h"
#include "core/ElementOrigin.h"
#include "core/Expression.h"
#include "core/InputHash.h"
#include "core/Measure.h"
#include "core/MeasureContainment.h"
#include "core/MeasureSeal.h"
#include "core/MeasureSight.h"
#include "core/MeshCollide.h"
#include "core/MeshMeasure.h"
#include "core/MotionClearance.h"
#include "core/MotionStudy.h"
#include "core/MotionValue.h"
#include "core/Occurrence.h"
#include "core/Optimize.h"
#include "core/Parallel.h"
#include "core/PartMeasures.h"
#include "core/Receipt.h"
#include "core/Requirements.h"
#include "core/RouteMotion.h"
#include "core/features/DerivedFeature.h"
#include "core/fem/FemBeamStudy.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "core/io/ReadContext.h"
#include "core/io/Serialization.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteCam.h"
#include "remote/RemoteContact.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteMeasure.h"
#include "remote/RemoteModeling.h"
#include "remote/RemoteMotion.h"
#include "remote/RemotePrintFit.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteReactions.h"
#include "remote/RemoteSimulation.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/CamJobs.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/MotionActions.h"
#include "ui/ReactionActions.h"
#include "ui/RequirementsPanel.h"
#include "ui/VariableActions.h"

#include <glm/glm.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <format>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <thread>
#include <unordered_map>

#include <Standard_Failure.hxx>
#include <unistd.h> // getpid: a sweep's copies' directory

using json = nlohmann::json;

// Design requirements (docs/requirements/README.md). The model and its saved
// form are core/Requirements; this is where a requirement is MEASURED, and
// it measures through the same handlers the RPCs answer with -- run_study and
// probe_study, check_seat, cam_verify -- so a requirement and the call a
// person would make agree by construction rather than by a second copy.

namespace remote {

namespace {

constexpr const char* kJobKind = "requirements";

const MethodDoc RequirementMethods[] = {
    {"add_requirement",
     "State a requirement the design must meet and hold it IN the project "
     "(docs/requirements/README.md): {name, measure: {kind, document, ...}, "
     "bound: {kind: at_most|at_least {value} | within {min, max} | pass}, "
     "source?: why it exists, in a sentence}. Measure kinds: study_probe "
     "{document: part, study, face?, at?, quantity?: translation|rotation|"
     "displacement_at|von_mises_max|von_mises_mean|principal_max|"
     "across_layers_max|principal_strain_max, layer_normal?, case?, "
     "readings?, expression?, unit?} (a face's motion, or the von Mises "
     "stress ON it in MPa -- a tooth root rather than the global peak -- or "
     "its largest tensile principal stress, the tension across its printed "
     "layers (MPa; with `layer_normal`, the build direction [x, y, z], "
     "unitless) or its largest tensile principal STRAIN in percent, which a "
     "snap hook or a flexure is judged on, in a static "
     "study, or a formula over several faces' readings and the project's "
     "variables), "
     "flexure {document: part, study, face (where the member is bent, as "
     "add_load takes one), deflection_mm | fold_deg (how far that face "
     "moves, or turns: exactly one), direction? ([x, y, z], unitless, the "
     "way the deflection is measured; default its size), root (the faces "
     "the bend strains), permissible_strain_pct?, flex_plane?: in_layer|"
     "across_layers (which of the print profile's snap strains is the "
     "limit), design_factor?, case?} (a member MEANT to bend: its static "
     "study scaled to the deflection it is designed for, its root strain "
     "there in percent against the given limit, else the print profile's "
     "snap strain, else the material's yield strain at half; it also fails "
     "past the material's yield, saying plastic, and where the bend pulls "
     "the root's layers apart for the part's print direction; bound: pass), "
     "study_result {document, study, quantity: max_displacement|"
     "max_von_mises|factor_of_safety|buckling_factor|max_plastic_strain|"
     "max_temperature|temperature_margin|member_stress|member_fos|"
     "torsional_stiffness|displacement_at|member_axial_max|"
     "member_axial_min|member_stress_ratio|member_buckling_ratio|"
     "member_strain_energy|stress_ratio|buckling_ratio, member?, rotation?, "
     "at?, case?} (on a BEAM study, docs/simulation/README.md#beam-studies: "
     "the "
     "worst over its cases unless `case` names one; max_von_mises is the "
     "largest combined stress, factor_of_safety the least member's, "
     "member_stress MPa and member_fos with `member` (a body's name), so "
     "too member_axial_max and member_axial_min (N, signed, tension "
     "positive: the most tensile, the most compressive), "
     "member_strain_energy mJ, member_stress_ratio (the combined stress over "
     "what its case allows) and member_buckling_ratio (its compression times "
     "the case's factor over its Euler load, refused on a bent member); "
     "stress_ratio and buckling_ratio are the worst member's, the members "
     "nothing judged listed as not_judged, "
     "torsional_stiffness N*m/deg with `rotation` {points_mm, "
     "axis_origin_mm, axis_dir}, the least over the cases with one couple "
     "about that axis, displacement_at mm at the node nearest `at`; on a "
     "buckling study buckling_factor and factor_of_safety "
     "both read its governing factor; max_plastic_strain, unitless, is a "
     "plastic study's -- nonlinear plasticity: true -- and refused on any "
     "other; max_temperature, degrees C, and temperature_margin, K -- the "
     "material's service temperature less the peak, at_least it -- are a "
     "thermal study's, the margin refused where no body's material has a "
     "service temperature: docs/simulation/README.md#thermal), clearance "
     "{document: "
     "assembly, a, b: occurrence ids, each a top-level id or an id chain "
     "into a sub-assembly (\"2/17\"), here and in contact, seal, insertion "
     "and contained_in; mode?: mesh|exact, motion_study?: the "
     "smallest gap over that study's samples, a side inside a flexible "
     "placement moving as its parts do; studies?: [ids], the worst over "
     "several, here and in seal and contained_in}, contact {document, a, b, "
     "a_body?, b_body?, expect: clear|touching|not_clashing}, seal {document: "
     "assembly, a, "
     "b: occurrence ids, motion_study?: the worst of its samples} (mm: the "
     "widest ring a and b's contact closes round its axis, by its narrowest "
     "-- 0 when none closes; check_seal), insertion {document: assembly, a "
     "(what is slid on), b (what it goes on): occurrence ids, entry: "
     "positive|negative|either, mate?: the mate id whose frame's Z is the "
     "axis, or axis?: {origin_mm: [x, y, z], direction: [x, y, z]} in the "
     "assembly's frame -- two fixed occurrences no mate joins, a module in "
     "its bay -- (else the one mate joining them; mate and axis together "
     "are refused), allowance_mm?, samples?, "
     "rotations?, lead_in_mm?} (pass: a reaches its seat with no more "
     "travel under interference than its own press; check_insertion), "
     "assembly_sequence {document: assembly} (pass: every step of its "
     "sequence goes home against everything placed before it, and no "
     "occurrence is missed; check_assembly_sequence), "
     "mass / volume {document: part "
     "or assembly}, centre_of_mass {document, axis: x|y|z} (mm), "
     "moment_of_inertia {document, axis: xx|yy|zz} (kg m2, about the "
     "share's own centre); on an assembly mass, centre_of_mass and "
     "moment_of_inertia take group? (a mass group id) or occurrences? / "
     "excluding? (occurrence ids or id chains), not both: one share of the "
     "total (docs/requirements/README.md#mass-budgets), body_count {document: "
     "part} (its bodies, reference "
     "ones not counted), bbox {document: part, axis: x|y|z} (mm: the size "
     "of its measured box along that axis, the digest's bbox_min..bbox_max "
     "over every body that is not a reference), fit_class {document, mate, "
     "class: clearance|transition|"
     "interference}, check_fits {document, allow_unverified?}, check_seat "
     "{document, occurrences: [bearing ids], allow_unverified?}, "
     "bearing_bore {document: assembly, occurrences: [bearing ids]} (mm, "
     "the smallest bore of those bearings: bound it at_least the shaft's "
     "own minimum, an expression), "
     "section_area {document: part, of: material|enclosed, base_plane: "
     "xy|xz|yz + offset (mm), or origin + normal, bodies?: [body names or "
     "feature ids]} (mm2: the material a plane cuts, or the area it "
     "ENCLOSES -- the floor inside the walls), "
     "check_fasteners {document, allow?: [{part?, why?, max?}], "
     "allow_skipped?}, "
     "fasteners {document, loads (check_fasteners'), slip_friction?, "
     "allow_unchecked?}, "
     "sourced {document: assembly} (pass: every BOM row bought or made "
     "with what makes it; check_sources), "
     "attached {document: assembly, ground?: [occurrence ids or paths of "
     "names], occurrences?: [the same]} (every part, or the listed ones, "
     "held to the ground by a joint, a fastener or a seat -- "
     "check_attachment; without `ground` the parts fixed at every level, "
     "unresolved when those are not one held piece), "
     "check_literals {document?: one part, or documents?: several, else "
     "every part}, expression {expression: a formula over the variables "
     "(\"od - bore\"), unit?: what it reads in (default mm; the formula is "
     "in base units, mm and degrees), document?: a part, read as its "
     "features see it (local variables over the project's, its active "
     "configuration applied), configuration?: that part's configuration to "
     "read instead (0 = base)} (measured in place wherever the values move: "
     "the call that changes one answers `requirements` for each expression "
     "requirement whose state it changed; an unknown name or a formula that "
     "does not compile is refused naming the scope's variables), "
     "motion_clean "
     "{document, study, whole_range?: true also requires the study to drive "
     "its driver over the driver mate's whole limit, so the range a design "
     "states is proved reachable without a clash "
     "(docs/requirements/README.md#a-mates-whole-range)}, follower {document, "
     "relation: a contact relation "
     "id, study: a motion study id, quantity: liftoff_rpm | drop_rpm | "
     "pressure_angle_deg | deviation_mm | deviation_deg | gap_mm | gap_deg, "
     "speed_rpm?, max_pressure_angle_deg?} (check_followers' number: the "
     "study driver's rpm above which gravity loses the follower, the "
     "slowest drop's landing speed, the worst pressure angle, the realised "
     "motion against the CamProfile's, the worst stand-off or entry), "
     "motion_value {document: assembly, study: a motion study id, "
     "reading | (readings, expression, unit?), against?, take: "
     "at|slope|min|max|span, at?} (a reading, constructed points/directions, "
     "or a formula over named readings and project variables at every sample "
     "of the study and one number of its curve: camber, toe, a damper's "
     "length, a roll centre or instant centre, as a function of the driver "
     "or of a wheel centre's height, its slope there for a camber gain or a "
     "motion ratio, its span for bump steer; the reading, readings, "
     "expression, unit, against and at are motion_value's, "
     "docs/requirements/README.md#motion-values; the study is run or its "
     "result reused first, and an unsolved sample is unresolved), "
     "mate_reaction {document: assembly, case | cases: reaction case ids, "
     "mate, quantity: force | shear | axial | moment | bending | torque | "
     "hold} (what the mate carries, the largest over the cases, N or N*mm; "
     "docs/requirements/README.md#mate-reactions), "
     "min_radius {document: part, bodies?, facing?: [x, y, z] | "
     "away_from?: {origin_mm, direction?}, within_deg?} (mm: the sharpest "
     "convex turn of the surface, 0 at a sharp edge, holes not counted, "
     "only where the surface faces within within_deg of facing, or of the "
     "way from away_from's point or axis, when given; nothing facing that "
     "way reads the "
     "largest number there is: min_radius), contained_in {document: "
     "assembly, a, b: occurrence ids or id chains} (mm: how far a reaches "
     "outside the volume b, 0 inside, bounded at_most; check_containment; "
     "motion_study?: the worst sample), motion_clearance {document: "
     "assembly, study | studies, within_mm, of?, against?, except?, mode?, "
     "limit?} (mm: the nearest any part comes to another over the motion, "
     "as the motion_clearance RPC; a clash fails; "
     "docs/requirements/README.md#nearest-approach-over-a-motion), "
     "line_of_sight {document: assembly, from, to, expect: clear|blocked, "
     "by?, ignore?, spacing_mm?, motion_study?} (count of failing lines, or "
     "failing groups when `from` has `groups`; default bound at_most 0; over "
     "a motion study, the worst sample; line_of_sight), "
     "cam_verify {document: job, setup, resolution?, "
     "allow_uncut?: [what prefixes]}, "
     "reported {by: who computes it, inputs?: {documents?: [ids], studies?: "
     "[{document, study}], motion_studies?: [{document, study}], variables?: "
     "[names]}, unit?: required on numbers, omitted on verdicts} (computed "
     "outside the app and recorded by `report_evidence`, stale when any "
     "declared input moves). "
     "Optional `rule`: the clause the requirement checks (\"T 2.9.3\"). "
     "A number is bounded at_most, at_least "
     "or within; a verdict is bounded pass, which is the bound when none "
     "is given (a number's must be). A bound value may be an "
     "expression over the project's variables. An unknown kind or key is "
     "refused naming the accepted ones; a document, study or occurrence "
     "that does not exist is refused. Units: mm, deg, MPa, g, mm2, mm3 as the "
     "measure reports them; an expression's or reported measure's as its "
     "`unit` says."
     " A row's `detail` is its measure kind's struct "
     "(docs/scripting/rpc.md#a-requirements-detail): a follower's is "
     "check_followers' relation row (`pressure_angle` in degrees, `gravity`'s "
     "speeds in rpm, `holds_at_speed` a yes or no at its rpm), a contact's "
     "`distance` in mm, an insertion's `expected_gap` a yes or no, a section's "
     "`material_area` in mm2.",
     "bound?:object, measure:object, name:string, rule?:string, "
     "source?:string",
     NotInBatch, Returns<RequirementAdded>()},
    {"set_requirement",
     "Edit a requirement {id, name?, source?, rule?, measure?, bound?}. Any "
     "edit bumps its revision and DROPS its evidence: a check of the old "
     "requirement says nothing about the new one, so it reads unchecked "
     "until checked again."
     " A row's `detail` is its measure kind's struct "
     "(docs/scripting/rpc.md#a-requirements-detail): a follower's is "
     "check_followers' relation row (`pressure_angle` in degrees, `gravity`'s "
     "speeds in rpm, `holds_at_speed` a yes or no at its rpm), a contact's "
     "`distance` in mm, an insertion's `expected_gap` a yes or no, a section's "
     "`material_area` in mm2.",
     "bound?:object, id:int, measure?:object, name?:string, "
     "rule?:string, source?:string",
     NotInBatch, Returns<RequirementSet>()},
    {"remove_requirement", "Remove a requirement {id}.", "id:int", NotInBatch,
     Returns<RequirementRemoved>()},
    {"check_expect",
     "Judge the part (or the assembly) as it stands against numbers you "
     "state, without storing anything (docs/scripting/rpc.md#expect): "
     "{volume_mm3?, mass_g?, body_count?, bbox_mm?: [x, y, z] the size of "
     "its measured box, tolerance_pct (required beside volume_mm3, mass_g "
     "or bbox_mm; body_count is exact), part?: another part than the "
     "active one}. An assembly tab takes volume_mm3 and mass_g. Each "
     "number is a transient requirement measured and judged as a stored "
     "one is (volume, mass, body_count, bbox). A miss answers `ok: false` "
     "and the message carries `expect_failed`, one sentence per miss, "
     "which the python client raises as ExpectationFailed. batch takes the "
     "same object as `expect`, judged after its last regeneration.",
     "volume_mm3?:number>=0, mass_g?:number>=0, body_count?:int>=0, "
     "bbox_mm?:number[3], tolerance_pct?:number>=0, part?:string|int",
     ReadOnly, Returns<ExpectAnswer>()},
    {"list_requirements",
     "Every requirement and where it stands, WITHOUT measuring: state pass | "
     "fail (evidence for the current model and revision) | stale (the model "
     "changed since: the input hash differs) | unresolved (a reference is "
     "gone, or the measure could not be taken; never a pass) | unchecked "
     "(never checked, or edited since). Reported requirements carry "
     "`current_input_hash` when resolved and `reported` {by, version?} once "
     "reported. Also answers `rules` [{rule, state, requirements}] rolled up "
     "to each clause's worst state. Cheap: hashes, no solves. A row's "
     "`detail` as check_requirements': `pressure_angle` in degrees, "
     "`gravity` speeds in rpm, `holds_at_speed` and `expected_gap` yes or "
     "no, `distance` in mm, `material_area` in mm2; a line_of_sight's "
     "`points` (one per sampled point) only with detail: true.",
     "detail?:bool", ReadOnly, Returns<RequirementList>()},
    {"check_requirements",
     "Check the requirements {ids?: some of them, async?, recompute?, "
     "outlive_client?}: measure each through the RPC that computes it and "
     "record evidence (value, pass, the input hash measured, the revision). "
     "A requirement whose evidence is current is answered from it, and a "
     "study whose inputs are unchanged is answered from its stored result "
     "(docs/simulation/README.md#studies-as-jobs), so re-checking an "
     "unchanged design computes nothing; `recompute: true` measures and "
     "re-runs anyway (each study once). Non-current `reported` rows cannot "
     "be run by the app: they are skipped, listed under `needs_script`, and "
     "answered Unverifiable in the receipt (whose reported claims have basis "
     "`reported` and oracle `script/<by>`). What it measures it measures as a "
     "job, off the frame: `async: true` answers at once with the `job` "
     "(polled with study_status {job}, stopped with cancel_study {job}); "
     "without it the call waits for the job and answers with the rows. "
     "Either is cancelled with its client unless outlive_client; nothing "
     "to measure answers at once. A check visits each requirement's tab "
     "and comes back to the one it started on. A requirement read from a "
     "study peak that has not converged (docs/simulation/README.md"
     "#a-peak-that-has-settled) is judged on the value it has, carries "
     "`not_converged` (the reason) in its detail, and is listed again "
     "under `not_converged`. A buckling study's buckling_factor and "
     "factor_of_safety are its governing factor (buckling knocked down and "
     "met with yield; docs/simulation/README.md#buckling), its warnings "
     "(a mode local at a load's edge, one element through a wall) in the "
     "detail. A study requirement whose study was never run is `unchecked`: "
     "not met."
     " A row's `detail` is its measure kind's struct "
     "(docs/scripting/rpc.md#a-requirements-detail): a follower's is "
     "check_followers' relation row (`pressure_angle` in degrees, `gravity`'s "
     "speeds in rpm, `holds_at_speed` a yes or no at its rpm), a contact's "
     "`distance` in mm, an insertion's `expected_gap` a yes or no, a section's "
     "`material_area` in mm2; a line_of_sight's `points` only with detail: "
     "true.",
     "async?:bool, detail?:bool, ids?:int[], outlive_client?:bool, "
     "recompute?:bool",
     NotInBatch, Returns<RequirementsCheck>()},
    {"report_evidence",
     "Record evidence computed outside the app for `reported` requirements "
     "{rows: [{id, input_hash, value? | pass?, values?, detail?, version?, "
     "error?}]}. All or nothing: every row is checked before any is written. "
     "`input_hash` must match the requirement's current input hash (else "
     "`stale_revision`); numeric requirements take `value` (judged by the "
     "app's bound), verdict requirements take `pass`. A row whose "
     "requirement declares no `inputs` is refused unless `error` is set. "
     "Answers the requirements list (`detail` as list_requirements), "
     "`rules` roll-up, summary and a receipt."
     " A row's `detail` is its measure kind's struct "
     "(docs/scripting/rpc.md#a-requirements-detail): a follower's is "
     "check_followers' relation row (`pressure_angle` in degrees, `gravity`'s "
     "speeds in rpm, `holds_at_speed` a yes or no at its rpm), a contact's "
     "`distance` in mm, an insertion's `expected_gap` a yes or no, a section's "
     "`material_area` in mm2.",
     "rows:object[], detail?:bool", NotInBatch,
     Returns<ReportedEvidenceAnswer>()},
    {"design_sweep",
     "Regenerate the model over ranges of its variables, on copies, and say "
     "where it stops building or meeting its requirements "
     "(docs/requirements/README.md#design-sweep). {variables?: [{name, "
     "min, max, scope?: project|part|<part id>}] (each end a number or an "
     "expression, in the variable's base units: mm, or degrees for an "
     "angle), from_requirements?: true (each range an expression "
     "requirement states on one bare variable -- a within bound; a "
     "one-sided one needs its other end in variables), samples?: per "
     "variable, ends included, evenly spaced (default 5, 2..33; each "
     "varied alone, the others at their values), corners?: true adds the "
     "box's corners (up to 8 variables) and its centre, refine?: bisect "
     "each failure's bracket (default 0, at most 8 times), documents?: [part "
     "ids] (default: every part whose variables or features read a swept "
     "one, directly or through others), max_points?: (default 64, at most "
     "256), study_budget_s?, async?, outlive_client?}. A point records, per "
     "rebuilt part, "
     "regen ok|broken with the broken features {feature_id, name, error}, "
     "each sketch that does not solve or whose dof moved {feature_id, ok, "
     "dof, conflicting}, volume_mm3 and mass_g; and every expression, mass, "
     "volume, section_area, body_count and bbox requirement of a rebuilt "
     "part, measured as "
     "the check measures it. A study_result (max_displacement, "
     "max_von_mises, factor_of_safety) or study_probe (one face's "
     "translation, rotation, von_mises_max, von_mises_mean) requirement on "
     "a static, in-house study of a rebuilt part's simulation is SOLVED at "
     "every point: the study planned on the rebuilt part, re-meshed and "
     "solved as part of the sweep's job, one solve at a time, its row "
     "carrying input_hash, reused and solve_s; a point whose inputs hash as "
     "a stored result or an earlier sweep's solve did reuses it. Such a "
     "sweep needs study_budget_s (seconds on the wall clock from the "
     "sweep's start within which it may solve, above 0, at most 86400; "
     "refused without, the refusal saying what the last solves suggest, and "
     "refused on a sweep that solves none): once spent, a point's study "
     "reads unresolved saying so, a solve under way is cancelled, and "
     "studies.budget_spent is true. A study that converges always is "
     "refused (each point would refine without a bound). The answer's "
     "`studies` {solved, reused, solve_seconds, budget_s, budget_spent, "
     "requirements, estimate_s?}; async's first answer lists them as "
     "`study_requirements` [{id, name, study, study_name, "
     "last_solve_s?}] with "
     "study_budget_s and estimate_s? "
     "(docs/requirements/README.md#studies-at-every-point). "
     "The others are listed once in not_swept, with why. first_failure {name: "
     "{below?, above?: {last_ok, failed, why}}} "
     "is the failing value nearest the variable's own on each side. "
     "Refused before anything starts: an unknown key, a variable not in "
     "scope (naming those that are) or that nothing reads, one a rebuilt "
     "part's active configuration overrides, min above max, a plan over "
     "max_points (naming the count), a second sweep while one runs, a "
     "measured assembly placing a part that reads a swept variable but is "
     "not among documents. Also measures every beam study_result quantity, "
     "and an assembly's motion_value, clearance and motion_clean on copies "
     "of the assembly re-solved at each point, its motion studies "
     "kinematics-only unless motion_clean reads clashes, each run keyed by "
     "its inputs (docs/requirements/README.md#assemblies-at-every-point); "
     "such a sweep needs motion_budget_s as a solving one needs "
     "study_budget_s, and answers `motions` {solved, reused, solve_seconds, "
     "budget_s, budget_spent, requirements, estimate_s?}. A requirement "
     "reading a part that follows a Derived link to a rebuilt part is not "
     "swept (the copies carry no links). "
     "Nothing in the document changes and the format does not move. A job "
     "(design_sweep): async answers with `job` (study_status {job} follows "
     "it, cancel_study {job} stops it between points keeping what was "
     "measured); otherwise the call waits. It is cancelled with its client "
     "unless outlive_client. The last sweeps are kept in memory: "
     "design_sweep_result.",
     "async?:bool, corners?:bool, documents?:int[], "
     "from_requirements?:bool, max_points?:int, "
     "motion_budget_s?:number, outlive_client?:bool, refine?:int, "
     "samples?:int, study_budget_s?:number, variables?:object[]",
     NotInBatch, Returns<DesignSweepAnswer>()},
    {"design_sweep_result",
     "A design sweep's answer {job?: the sweep's job, else the last one}: "
     "what design_sweep answers once it has run (cancelled: true with the "
     "points done when it was stopped), or {running: true, fraction, "
     "label} while it runs. Refused naming the sweeps there are.",
     "job?:int", Deferrable | ReadOnly | BuildAware,
     Returns<DesignSweepResult>()},
    {"optimize",
     "Search variables for a design that meets the requirements, on the "
     "design sweep's copies (docs/requirements/README.md#optimize): "
     "{variables: [{name, min, max, scope?} | {name, values: [...], scope?} "
     "| {name, table, column, scope?} (a lookup table column: each row's "
     "value)], satisfy?: [requirement ids that must pass; default every one "
     "the copies can measure], minimise?: [requirement id | {expression} "
     "over the variables, made small once satisfy holds], method?: lm "
     "(continuous: Levenberg-Marquardt, bounds by projection, forward "
     "differences in parallel) | grid (discrete: exhaustive, refused above "
     "max_evaluations naming the count) | pattern (mixed: coordinate and "
     "neighbour steps) -- derived from the variables' kinds when unset; "
     "starts?: 1..64 (lm/pattern: the model's own values, then seeded points "
     "in the box), seed?, max_evaluations: 1..100000 (required), budget_s: "
     "seconds on the wall clock (required, above 0, at most 86400; it also "
     "bounds any motion or study solve), documents?, apply?: false, async?, "
     "outlive_client?}. A requirement's residual comes from its bound: "
     "within (value - middle) / half-width, at_least/at_most the shortfall "
     "over the bound's magnitude (0 when met), unresolved or a broken model "
     "a fixed large one. A feasible point always ranks above an infeasible "
     "one. Measures what design_sweep measures (expression, part measures, "
     "static and beam study results, assembly motion_value, clearance and "
     "motion_clean); the rest is listed in not_measured, and a satisfy or "
     "minimise id among it is refused. Answers {best {values, requirements "
     "[{id, name, state, value, unit, residual, note}], cost}, feasible, "
     "starts [{values, cost, evaluations}], evaluations, stopped_by "
     "(converged|completed|max_evaluations|budget|cancelled), method, "
     "variables, not_measured}. Nothing is written unless apply: true, which "
     "sets the best FEASIBLE point's variables as one undo step and answers "
     "regen and the requirements that changed, as set_variable does -- not "
     "when the project changed while a search off the frame ran; "
     "otherwise applied: false with not_applied saying why. A job "
     "(optimize): async answers {job}; study_status {job} follows it, "
     "cancel_study {job} stops it keeping the best so far; otherwise the "
     "call waits. optimize_result {job?} reads the last few answers.",
     "apply?:bool, async?:bool, budget_s?:number, documents?:int[], "
     "max_evaluations?:int, method?:string, minimise?:any[], "
     "outlive_client?:bool, satisfy?:int[], seed?:int>=0, starts?:int, "
     "variables?:object[]",
     NotInBatch, Returns<OptimizeAnswer>()},
    {"optimize_result",
     "An optimize search's answer {job?: the job id, else the last one}: what "
     "optimize answered once finished, or {running: true, fraction, label} "
     "while running. Refused naming kept jobs.",
     "job?:int", Deferrable | ReadOnly | BuildAware, Returns<OptimizeResult>()},
    // The declared clearances (v97) are clearance requirements now
    // (docs/requirements/README.md#clearance-assertions). These four keep
    // their words for the scripts that use them.
    {"add_assertion",
     "Declare a clearance this assembly must keep: {name, a, b: top-level "
     "occurrence ids, min_mm, mode?: mesh|exact, why?}. It is a REQUIREMENT "
     "(measure clearance, bound at_least min_mm, source why) on the active "
     "assembly; list_requirements shows it with every other one.",
     "a:int, b:int, min_mm:number, mode?:string, name:string, "
     "why?:string",
     NotInBatch, Returns<AssertionAdded>()},
    {"list_assertions",
     "The active assembly's clearance requirements and where each stands, "
     "WITHOUT re-checking: holds | violated | unverifiable | stale | never.",
     "", ReadOnly, Returns<AssertionList>()},
    {"remove_assertion", "Remove a declared clearance (a requirement) {id}.",
     "id:int", NotInBatch, Returns<RequirementRemoved>()},
    {"verify_assertions",
     "Check the active assembly's clearance requirements now {id?: just "
     "that one} and record the evidence. Returns a receipt: one whose "
     "occurrence no longer resolves is UNVERIFIABLE, never a pass. In mesh "
     "mode the tessellation tolerance is SUBTRACTED from the measured gap.",
     "id?:int", NotInBatch, Returns<AssertionsVerified>()},
};

// ---- Documents --------------------------------------------------------------

const char* KindName(ui::DocKind k) {
  switch (k) {
  case ui::DocKind::Part:
    return "part";
  case ui::DocKind::Assembly:
    return "assembly";
  case ui::DocKind::Drawing:
    return "drawing";
  case ui::DocKind::Job:
    return "job";
  case ui::DocKind::Simulation:
    return "simulation";
  }
  return "part";
}

// The slot a requirement's document is, or why it is not one it can be.
std::optional<size_t> DocSlot(ui::AppState& state, uint64_t docId,
                              const std::string& want, std::string* why) {
  const auto slot = ui::SlotIndexById(state, docId);
  if (!slot) {
    if (why)
      *why = "document " + std::to_string(docId) +
             " is gone (list_parts names the documents there are)";
    return std::nullopt;
  }
  const std::string kind = KindName(state.parts[*slot].kind);
  if (want.find(kind) == std::string::npos) {
    if (why)
      *why = "document " + std::to_string(docId) + " ('" +
             state.parts[*slot].name + "') is a " + kind + "; this measure " +
             "reads a " + want;
    return std::nullopt;
  }
  return slot;
}

std::string DocumentCandidates(const ui::AppState& state) {
  std::vector<std::string> v;
  for (const ui::PartSlot& s : state.parts)
    v.push_back(std::to_string(s.id) + " (" + s.name + ", " + KindName(s.kind) +
                ")");
  return KnownList(v);
}

ElementRef FaceOf(const json& r) {
  if (r.is_string())
    return ElementRef{0, r.get<std::string>()};
  if (!r.is_object() || !r.contains("element"))
    throw std::runtime_error("a face is {feature_id, element}, or just the "
                             "element name (list_elements names them)");
  return ElementRef{r.value("feature_id", uint64_t{0}),
                    r.at("element").get<std::string>()};
}

// ---- Expressions
// -------------------------------------------------------------

// The identifiers the requirement's expressions read: its bound's, a
// study_probe's formula and `at`, and a motion_value formula's expression
// (excluding local reading names). Their values are inputs to the evidence,
// so a variable that moves makes it stale.
std::set<std::string> ExpressionNames(const req::Requirement& r) {
  std::set<std::string> names;
  const auto add = [&](const std::string& text) {
    if (text.empty())
      return;
    auto c = ExpressionEngine::Default().Compile(text);
    if (c)
      for (const std::string& d : (*c)->Dependencies())
        names.insert(d);
  };
  add(r.bound.value.expr);
  add(r.bound.min.expr);
  add(r.bound.max.expr);
  const json& m = r.measure;
  if (m.contains("expression") && m.at("expression").is_string()) {
    auto c = ExpressionEngine::Default().Compile(
        m.at("expression").get<std::string>());
    const bool mv = r.Kind() == "motion_value" && m.contains("readings") &&
                    m.at("readings").is_object();
    if (c)
      for (const std::string& d : (*c)->Dependencies())
        if (!mv || !m.at("readings").contains(d))
          names.insert(d);
  }
  const auto addAt = [&](const json& at) {
    if (at.is_array())
      for (const json& v : at)
        if (v.is_string())
          add(v.get<std::string>());
  };
  if (m.contains("at"))
    addAt(m.at("at"));
  if (m.contains("readings") && m.at("readings").is_object())
    for (const auto& [name, rd] : m.at("readings").items())
      if (rd.contains("at"))
        addAt(rd.at("at"));
  return names;
}

double Evaluate(const ui::AppState& state, const std::string& text,
                const SymbolTable& extra, const char* what) {
  SymbolTable sym = state.projectSymbols;
  for (const auto& [k, v] : extra)
    sym[k] = v;
  const auto v = ExpressionEngine::Default().EvaluateText(text, sym);
  if (!v)
    throw std::runtime_error(std::string(what) + " '" + text +
                             "': " + v.error().message);
  return *v;
}

std::optional<glm::dvec3> PointOf(const ui::AppState& state, const json& at) {
  if (!at.is_array() || at.size() != 3)
    throw std::runtime_error(
        "`at` is a point [x, y, z] mm (each a number or an expression)");
  glm::dvec3 p(0.0);
  for (int k = 0; k < 3; k++)
    p[k] = at[k].is_number()
               ? at[k].get<double>()
               : Evaluate(state, at[k].get<std::string>(), {}, "at");
  return p;
}

// The scope an `expression` requirement reads
// (docs/requirements/README.md#expression): the project's variables and
// tables; a part's as its features see them (local over project, its active
// configuration applied); or that part in the configuration the measure
// names, whichever is active. `why` non-empty: it cannot be read now.
struct ExprScope {
  const SymbolTable* table = nullptr;
  SymbolTable storage; // a configuration's, when `own`
  bool own = false;
  std::string name; // "the project", "part 'Housing'"
  std::string why;
  json detail = json::object(); // {scope, part?, configuration?}
  const SymbolTable& Table() const { return own ? storage : *table; }
};

std::string ConfigurationList(const Document& doc) {
  std::vector<std::string> v{"0 (base)"};
  for (const Configuration& c : doc.GetConfigurations())
    v.push_back(std::to_string(c.id) + " (" + c.name + ")");
  return KnownList(v);
}

void ScopeOf(ui::AppState& state, const req::Requirement& r, ExprScope& s) {
  const json& m = r.measure;
  if (!m.contains("document")) {
    s.table = &state.projectSymbols;
    s.name = "the project";
    s.detail = {{"scope", "project"}};
    return;
  }
  const auto slot = DocSlot(state, r.Document(), "part", &s.why);
  if (!slot)
    return;
  const Document* doc = ui::SlotDoc(state, *slot);
  if (doc == nullptr) {
    s.why = "document " + std::to_string(r.Document()) + " is not loaded";
    return;
  }
  const std::string part = state.parts[*slot].name;
  s.name = "part '" + part + "'";
  s.detail = {{"scope", "part"}, {"part", part}};
  if (!m.contains("configuration")) {
    s.table = &doc->Symbols();
    if (const Configuration* c = doc->ActiveConfig())
      s.detail["configuration"] = c->name; // active: what its features see
    return;
  }
  const uint64_t cfg = m.at("configuration").get<uint64_t>();
  const Configuration* c = cfg == 0 ? nullptr : doc->FindConfiguration(cfg);
  if (cfg != 0 && c == nullptr) {
    s.why = "configuration " + std::to_string(cfg) + " is gone from '" + part +
            "' (its configurations: " + ConfigurationList(*doc) + ")";
    return;
  }
  s.storage = doc->SymbolsIn(cfg);
  s.own = true;
  const std::string cname = c ? c->name : std::string("base");
  s.name += " in configuration '" + cname + "'";
  s.detail["configuration"] = cname;
}

// Why an expression requirement's names cannot be read in its scope now: a
// name that went anyway (a part deleted, a merge) is a reference gone,
// never a 0.
std::string MissingName(const req::Requirement& r, const ExprScope& s) {
  for (const std::string& text : req::ExpressionTexts(r))
    for (const std::string& name : req::IdentifiersOf(text))
      if (!s.Table().contains(name))
        return "variable '" + name + "' is not in " + s.name;
  return {};
}

// ---- Input hashes
// ------------------------------------------------------------
// The documents' keys (PartKey, AssemblyKey, ...) are remote/InputKeys.h's,
// which input_hashes answers too.

// What check_literals reads: the features as saved, the part's variables
// and the project's, beside the geometry.
void HashLiteralsInputs(inputhash::Hasher& h, const ui::AppState& state,
                        const Document& doc) {
  h.Bodies(doc.GetBodies());
  for (size_t i = 0; i < doc.FeatureCount(); i++)
    h.Json(DocumentIO::FeatureToJson(*doc.GetFeature(i)));
  for (const Parameter& p : doc.GetParameters()) {
    h.Str(p.name);
    h.Str(p.expression);
  }
  for (const Parameter& p : state.projectParameters) {
    h.Str(p.name);
    h.Str(p.expression);
    h.F64(p.value);
  }
}

} // namespace

uint64_t SequenceInputKey(ui::AppState& state, const AssemblyDocument& asmDoc) {
  inputhash::Hasher h;
  // The check's own version: a change to what it answers bumps it.
  h.Str("assembly-sequence/1");
  // Every placed part and sub-assembly, as the fit checks read them, and
  // the sequence as saved: its steps and its allowance.
  h.U64(AssemblyKey(state, asmDoc));
  h.Json(DocumentIO::AssemblySequenceToJson(asmDoc.GetSequence()));
  return h.Digest();
}

namespace {

// The reaction cases a mate_reaction requirement reads: `case`, or
// `cases` (docs/requirements/README.md#mate-reactions).
std::vector<uint64_t> MateReactionCaseIds(const json& m) {
  if (m.contains("case"))
    return {m.at("case").get<uint64_t>()};
  return m.at("cases").get<std::vector<uint64_t>>();
}

// Whether the requirement's references resolve now, and the input hash of
// what it would measure. `why` non-empty: unresolved.
// The simulation of document `docId` that holds study `studyId`, or null.
const fem::SimDocument* SimulationHolding(ui::AppState& state, uint64_t docId,
                                          uint64_t studyId) {
  std::vector<const fem::SimDocument*> sims;
  for (size_t k : ui::SimulationSlotsFor(state, docId))
    sims.push_back(ui::SlotSim(state, k));
  return fem::SimulationHoldingStudy(sims, docId, studyId);
}

std::atomic<uint64_t> g_reportedHashesTaken{0};

// The motion studies a requirement reads over: `motion_study` (`study` for
// motion_clearance) or `studies`, one or the other (Requirements.cpp says
// so when it is written); empty = none.
std::vector<uint64_t> StudiesOf(const json& m,
                                const char* one = "motion_study") {
  if (m.contains("studies"))
    return m.at("studies").get<std::vector<uint64_t>>();
  if (m.contains(one))
    return {m.at(one).get<uint64_t>()};
  return {};
}

uint64_t CurrentHash(ui::AppState& state, const req::Requirement& r,
                     std::string& why) {
  why.clear();
  const std::string kind = r.Kind();
  const json& m = r.measure;
  inputhash::Hasher h;
  h.Str(kind);
  if (kind == "expression") {
    // The names and values the formula and its bound read, in the scope
    // they read, the configuration it reads them in, and every cell of a
    // table a lookup names: a cell edited makes it stale.
    ExprScope scope;
    ScopeOf(state, r, scope);
    if (!scope.why.empty()) {
      why = scope.why;
      return 0;
    }
    if (const std::string missing = MissingName(r, scope); !missing.empty()) {
      why = missing;
      return 0;
    }
    h.Str(scope.name);
    std::set<std::string> tables;
    for (const std::string& text : req::ExpressionTexts(r)) {
      h.Str(text);
      for (const std::string& name : req::IdentifiersOf(text)) {
        h.Str(name);
        h.F64(scope.Table().at(name));
      }
      for (const std::string& t : req::LookupTablesOf(text))
        tables.insert(t);
    }
    h.U64(m.value("configuration", uint64_t{0}));
    for (const std::string& t : tables) {
      std::map<std::string, double> cells;
      for (const auto& [name, v] : scope.Table()) {
        std::string tn, k, c;
        if (lookuptable::SplitCellSymbol(name, tn, k, c) && tn == t)
          cells[name] = v;
      }
      h.Str(t);
      for (const auto& [name, v] : cells) {
        h.Str(name);
        h.F64(v);
      }
    }
    return h.Digest();
  }
  for (const std::string& name : ExpressionNames(r))
    HashVariable(h, state, name);
  if (kind == "reported") {
    // Every reported row is hashed before and after each mutating call
    // (SnapshotReportedStates), and a generator's rows mostly name the same
    // documents: one hash per input set while the project's content stands
    // (ContentStamp), not one per row per call.
    struct Memo {
      const ui::AppState* owner = nullptr;
      uint64_t stamp = ~0ull;
      std::unordered_map<std::string, std::pair<uint64_t, std::string>> hashes;
    };
    static Memo memo;
    const uint64_t now = ContentStamp(state);
    if (memo.stamp != now || memo.owner != &state) {
      memo.owner = &state;
      memo.stamp = now;
      memo.hashes.clear();
    }
    std::string key = m.value("by", std::string());
    key += '\n';
    if (m.contains("inputs"))
      key += m.at("inputs").dump();
    if (const auto it = memo.hashes.find(key); it != memo.hashes.end()) {
      why = it->second.second;
      return it->second.first;
    }
    g_reportedHashesTaken++;
    h.Str(m.value("by", std::string()));
    uint64_t digest = 0;
    if (m.contains("inputs")) {
      ResolvedInputRefs refs;
      if (ResolveInputRefs(state, m.at("inputs"), "measure reported.inputs",
                           false, refs, why) &&
          HashInputRefs(h, state, refs, why))
        digest = h.Digest();
    } else {
      digest = h.Digest();
    }
    memo.hashes.emplace(std::move(key), std::make_pair(digest, why));
    return digest;
  }
  if (kind == "check_literals" && m.contains("documents")) {
    for (const json& id : m.at("documents")) {
      const auto slot = DocSlot(state, id.get<uint64_t>(), "part", &why);
      if (!slot)
        return 0;
      if (const Document* d = ui::SlotDoc(state, *slot)) {
        h.U64(state.parts[*slot].id);
        HashLiteralsInputs(h, state, *d);
      }
    }
    return h.Digest();
  }
  if (kind == "check_literals" && !m.contains("document")) {
    h.Str("every part");
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].kind == ui::DocKind::Part)
        if (const Document* d = ui::SlotDoc(state, i)) {
          h.U64(state.parts[i].id);
          HashLiteralsInputs(h, state, *d);
        }
    return h.Digest();
  }
  const auto slot =
      DocSlot(state, r.Document(), req::DocumentKindFor(kind), &why);
  if (!slot)
    return 0;
  const ui::DocKind dk = state.parts[*slot].kind;
  if (dk == ui::DocKind::Part) {
    const Document* doc = ui::SlotDoc(state, *slot);
    if (!doc) {
      why = "document " + std::to_string(r.Document()) + " is not loaded";
      return 0;
    }
    if (kind == "study_probe" || kind == "study_result") {
      const uint64_t sid = m.at("study").get<uint64_t>();
      // The study lives in a simulation of the document
      // (fem::SimulationHoldingStudy), with the id it had on the part.
      const fem::SimDocument* sim = SimulationHolding(state, r.Document(), sid);
      const fem::Study* s = sim ? sim->FindStudy(sid) : nullptr;
      if (!s) {
        why = "study " + std::to_string(sid) + " is gone from '" +
              state.parts[*slot].name + "'";
        return 0;
      }
      std::vector<ElementRef> faces;
      if (m.contains("face"))
        faces.push_back(FaceOf(m.at("face")));
      if (m.contains("readings"))
        for (const auto& [name, rd] : m.at("readings").items())
          faces.push_back(FaceOf(rd.at("face")));
      for (const ElementRef& f : faces) {
        fem::ResolvedFace rf;
        std::string err;
        if (!fem::ResolveFace(*doc, f, "probe", rf, &err)) {
          why = err;
          return 0;
        }
      }
      h.U64(fem::SimStudyInputKey(ui::SimContextFor(state, *sim), sid));
    } else if (kind == "check_literals") {
      HashLiteralsInputs(h, state, *doc);
    } else if (kind == "stack_up") {
      // PartKey hashes every tolerance, so a band edited makes it stale;
      // the measure holds the terms, method, trials and seed.
      h.U64(PartKey(*doc));
      h.Json(m);
    } else if ((kind == "section_area" || kind == "min_radius") &&
               m.contains("bodies")) {
      // A wall renamed or deleted is a reference gone, not a smaller area.
      try {
        (void)ResolvePartBodies(*doc, m.at("bodies"), "bodies");
      } catch (const std::exception& e) {
        why = e.what();
        return 0;
      }
      h.U64(PartKey(*doc));
    } else {
      h.U64(PartKey(*doc));
    }
    return h.Digest();
  }
  if (dk == ui::DocKind::Assembly) {
    const AssemblyDocument* a = ui::SlotAssembly(state, *slot);
    if (!a) {
      why = "document " + std::to_string(r.Document()) + " is not loaded";
      return 0;
    }
    // An occurrence id, or an id chain into a sub-assembly
    // (docs/requirements/README.md#pairs-of-occurrences).
    const auto needOcc = [&](const char* key, const json* value = nullptr) {
      std::string gone;
      if (ui::OccurrenceAtChain(
              state, *a, req::OccurrenceChain(value ? *value : m.at(key), key),
              &gone) == nullptr) {
        why = gone + " from '" + state.parts[*slot].name + "' (" + key + ")";
        return false;
      }
      return true;
    };
    const auto needStudy = [&](const char* key) -> const MotionStudy* {
      const uint64_t id = m.at(key).get<uint64_t>();
      const MotionStudy* s = a->FindMotionStudyById(id);
      if (!s)
        why = "motion study " + std::to_string(id) + " is gone from '" +
              state.parts[*slot].name + "'";
      return s;
    };
    if (kind == "clearance" || kind == "contact" || kind == "seal" ||
        kind == "insertion" || kind == "contained_in") {
      if (!needOcc("a") || !needOcc("b"))
        return 0;
    }
    // Over a motion, read body by body (docs/requirements/README.md
    // #over-several-studies): every study's inputs, which cover every
    // placement, inner pose and part, and the parts a motion_clearance
    // names.
    if (kind == "motion_clearance" ||
        ((kind == "clearance" || kind == "seal" || kind == "contained_in") &&
         (m.contains("studies") || m.contains("motion_study")))) {
      for (const char* key : {"of", "against"})
        if (m.contains(key))
          for (const json& v : m.at(key))
            if (!needOcc(key, &v))
              return 0;
      if (m.contains("except"))
        for (const json& pr : m.at("except"))
          for (const json& v : pr)
            if (!needOcc("except", &v))
              return 0;
      const std::vector<uint64_t> sids =
          StudiesOf(m, kind == "motion_clearance" ? "study" : "motion_study");
      for (uint64_t sid : sids) {
        const MotionStudy* s = a->FindMotionStudyById(sid);
        if (s == nullptr) {
          why = "motion study " + std::to_string(sid) + " is gone from '" +
                state.parts[*slot].name + "'";
          return 0;
        }
        h.U64(MotionStudyKey(state, *a, *s));
      }
      return h.Digest();
    }
    if (kind == "line_of_sight") {
      const auto parts = ui::PartResolverFor(state);
      const auto collectLeaves = [&](const std::vector<uint64_t>& chain,
                                     std::vector<const Document*>& outDocs) {
        const AssemblyDocument* curAsm = a;
        const Occurrence* target = nullptr;
        for (size_t k = 0; k < chain.size(); k++) {
          target = curAsm ? curAsm->FindById(chain[k]) : nullptr;
          if (!target)
            return;
          if (k + 1 < chain.size()) {
            if (target->refKind != OccurrenceRef::Assembly)
              return;
            curAsm = ui::AssemblyDocById(state, target->partId);
          }
        }
        if (!target)
          return;
        auto walk = [&](auto& self, const Occurrence& occ) -> void {
          if (!occ.visible)
            return;
          if (occ.refKind == OccurrenceRef::Part) {
            if (const Document* d = parts(occ.partId, occ.configurationId))
              outDocs.push_back(d);
            return;
          }
          if (const AssemblyDocument* sub =
                  ui::AssemblyDocById(state, occ.partId))
            for (const Occurrence& child : sub->GetOccurrences())
              self(self, child);
        };
        walk(walk, *target);
      };
      const auto checkTarget = [&](const json& entry, const std::string& label,
                                   bool allowMissingBodiesWhenNoLeaves) {
        const json& occVal = entry.is_object() ? entry.at("occurrence") : entry;
        const std::vector<uint64_t> chain = req::OccurrenceChain(occVal, label);
        std::string gone;
        if (ui::OccurrenceAtChain(state, *a, chain, &gone) == nullptr) {
          why =
              gone + " from '" + state.parts[*slot].name + "' (" + label + ")";
          return false;
        }
        std::vector<const Document*> leafDocs;
        collectLeaves(chain, leafDocs);
        if (entry.is_object() && entry.contains("bodies")) {
          if (leafDocs.empty() && allowMissingBodiesWhenNoLeaves)
            return true;
          for (const json& b : entry.at("bodies")) {
            bool matched = false;
            for (const Document* d : leafDocs) {
              const auto& bodies = d->GetBodies();
              if (b.is_string()) {
                const std::string want = b.get<std::string>();
                for (const Body& bd : bodies)
                  if (bd.name == want)
                    matched = true;
              } else if (b.is_number_integer()) {
                const size_t idx = static_cast<size_t>(b.get<int64_t>());
                if (idx < bodies.size())
                  matched = true;
              }
            }
            if (!matched) {
              why = "body " + b.dump() + " not found on '" + label + "' in '" +
                    state.parts[*slot].name + "'";
              return false;
            }
          }
        }
        if (entry.is_object() && entry.contains("faces")) {
          if (leafDocs.empty()) {
            why = "'" + label + "' resolves to no visible geometry in '" +
                  state.parts[*slot].name + "'";
            return false;
          }
          for (const json& fj : entry.at("faces")) {
            const ElementRef ref{fj.at("feature_id").get<uint64_t>(),
                                 fj.at("element").get<std::string>()};
            bool resolved = false;
            for (const Document* d : leafDocs) {
              std::vector<Body> nonRef;
              for (const Body& bd : d->GetBodies())
                if (!bd.reference)
                  nonRef.push_back(bd);
              if (topo::FindOwningBody(nonRef, ref, topo::ElementKind::Face,
                                       "face", nullptr) != nullptr) {
                resolved = true;
                break;
              }
            }
            if (!resolved) {
              why = "face {" + std::to_string(ref.featureId) + ", '" +
                    ref.name + "'} on '" + label + "' did not resolve in '" +
                    state.parts[*slot].name + "'";
              return false;
            }
          }
        }
        return true;
      };
      const auto checkTargetList = [&](const json& arr,
                                       const std::string& label,
                                       bool allowMissingBodies) {
        for (size_t i = 0; i < arr.size(); i++)
          if (!checkTarget(arr[i], label + "[" + std::to_string(i) + "]",
                           allowMissingBodies))
            return false;
        return true;
      };
      const auto checkRegions = [&](const json& val, const std::string& label) {
        if (val.is_object()) {
          if (val.contains("occurrence") && !checkTarget(val, label, false))
            return false;
        } else if (val.is_array()) {
          for (size_t i = 0; i < val.size(); i++)
            if (val[i].is_object() && val[i].contains("occurrence") &&
                !checkTarget(val[i], label + "[" + std::to_string(i) + "]",
                             false))
              return false;
        }
        return true;
      };
      if (m.contains("ignore") &&
          !checkTargetList(m.at("ignore"), "ignore", true))
        return 0;
      if (m.contains("by") && !checkTargetList(m.at("by"), "by", false))
        return 0;
      if (!checkRegions(m.at("to"), "to"))
        return 0;
      const json& fr = m.at("from");
      if (fr.is_object() && fr.contains("groups")) {
        const json& gs = fr.at("groups");
        for (size_t gi = 0; gi < gs.size(); gi++) {
          if (gs[gi].contains("ignore") &&
              !checkTargetList(gs[gi].at("ignore"),
                               "from.groups[" + std::to_string(gi) + "].ignore",
                               true))
            return 0;
        }
      } else {
        if (!checkRegions(fr, "from"))
          return 0;
      }
    }
    if (kind == "motion_value") {
      // The points, directions and mates it reads (the spec itself was
      // checked when it was written).
      why = motionvalue::WhyNot(*a, motionvalue::ParseSpec(m, true));
      if (!why.empty()) {
        why += " in '" + state.parts[*slot].name + "'";
        return 0;
      }
    }
    if (kind == "check_seat" || kind == "bearing_bore")
      for (const json& o : m.at("occurrences"))
        if (a->FindById(o.get<uint64_t>()) == nullptr) {
          why = "bearing occurrence " + o.dump() + " is gone from '" +
                state.parts[*slot].name + "'";
          return 0;
        }
    if ((kind == "fit_class" || (kind == "insertion" && m.contains("mate"))) &&
        a->FindMateById(m.at("mate").get<uint64_t>()) == nullptr) {
      why = "mate " + m.at("mate").dump() + " is gone from '" +
            state.parts[*slot].name + "'";
      return 0;
    }
    if (kind == "route" &&
        a->FindRouteById(m.at("route").get<uint64_t>()) == nullptr) {
      why = "route " + m.at("route").dump() + " is gone from '" +
            state.parts[*slot].name + "'";
      return 0;
    }
    const MotionStudy* study = nullptr;
    if (kind == "follower" &&
        a->FindRelationById(m.at("relation").get<uint64_t>()) == nullptr) {
      why = "relation " + m.at("relation").dump() + " is gone from '" +
            state.parts[*slot].name + "'";
      return 0;
    }
    if (kind == "motion_clean" || kind == "follower" ||
        kind == "motion_value" ||
        ((kind == "clearance" || kind == "seal" || kind == "line_of_sight") &&
         m.contains("motion_study"))) {
      study = needStudy(kind == "clearance" || kind == "seal" ||
                                kind == "line_of_sight"
                            ? "motion_study"
                            : "study");
      if (!study)
        return 0;
    }
    if (kind == "mate_reaction") {
      // What the mate carries in each case, as solved now: stale when, and
      // only when, that moves (docs/requirements/README.md#mate-reactions).
      const uint64_t mateId = m.at("mate").get<uint64_t>();
      if (a->FindMateById(mateId) == nullptr) {
        why = "mate " + m.at("mate").dump() + " is gone from '" +
              state.parts[*slot].name + "'";
        return 0;
      }
      for (const uint64_t cid : MateReactionCaseIds(m)) {
        const ReactionCase* c = a->FindReactionCaseById(cid);
        if (c == nullptr) {
          why = "reaction case " + std::to_string(cid) + " is gone from '" +
                state.parts[*slot].name + "'";
          return 0;
        }
        h.U64(cid);
        std::string err;
        const auto solved = ui::SolvedReactionCase(state, *a, *c, &err);
        if (!solved) {
          // Unsolved (a motion run not current, a refusal): what it would
          // be read from.
          h.Str(err);
          h.Json(DocumentIO::ReactionCaseToJson(*c));
          if (c->motionStudy != 0)
            if (const MotionStudy* ms = a->FindMotionStudyById(c->motionStudy))
              h.U64(MotionStudyKey(state, *a, *ms));
          continue;
        }
        const int k = reactions::JointOf(*solved, mateId);
        h.U64(static_cast<uint64_t>(k));
        if (k < 0)
          continue;
        const reactions::Joint& j = solved->problem.joints[size_t(k)];
        const reactions::JointReaction& jr = solved->solution.joints[size_t(k)];
        for (const glm::dvec3& v : {jr.forceN, jr.momentNmm, jr.heldForceN,
                                    jr.heldMomentNmm, j.axes[2]})
          for (int i = 0; i < 3; ++i)
            h.F64(v[i]);
        h.U64(jr.indeterminate ? 1 : 0);
        h.U64(j.held ? 1 : 0);
      }
      return h.Digest();
    }
    if (kind == "route") {
      // the route as saved and everything it runs past (any part may be a
      // neighbour), the library its section reads, and the study it is
      // checked over
      h.U64(AssemblyKey(state, *a));
      h.Json(DocumentIO::RouteToJson(
          *a->FindRouteById(m.at("route").get<uint64_t>())));
      h.Json(route::TypesToJson(state.projectRouteTypes));
      if (m.contains("study")) {
        study = needStudy("study");
        if (!study)
          return 0;
        h.U64(MotionStudyKey(state, *a, *study));
      }
      for (uint64_t sid : m.contains("studies") ? StudiesOf(m, "study")
                                                : std::vector<uint64_t>{}) {
        const MotionStudy* s = a->FindMotionStudyById(sid);
        if (s == nullptr) {
          why = "motion study " + std::to_string(sid) + " is gone from '" +
                state.parts[*slot].name + "'";
          return 0;
        }
        h.U64(MotionStudyKey(state, *a, *s));
      }
    } else if (study) {
      if (kind == "line_of_sight")
        h.U64(AssemblyKey(state, *a));
      h.U64(MotionStudyKey(state, *a, *study));
    } else if (kind == "clearance" || kind == "contact" || kind == "seal" ||
               kind == "insertion" || kind == "contained_in") {
      // Only what the gap is between: each side's placement and what it
      // places. A part moved elsewhere in the assembly is not this answer's
      // business, and a key that said it was would cry wolf.
      // A side inside a sub-assembly: the chain, and its top-level
      // placement with everything that placement holds.
      for (const char* key : {"a", "b"}) {
        const std::vector<uint64_t> chain =
            req::OccurrenceChain(m.at(key), key);
        if (chain.size() > 1)
          h.Json(chain);
        const Occurrence* o = a->FindById(chain.front());
        h.Json(DocumentIO::OccurrenceToJson(*o));
        if (o->refKind == OccurrenceRef::Assembly) {
          if (const AssemblyDocument* sub =
                  ui::AssemblyDocById(state, o->partId))
            h.U64(AssemblyKey(state, *sub));
        } else if (const Document* d = ui::PartResolverFor(state)(
                       o->partId, o->configurationId)) {
          h.U64(PartKey(*d));
        }
        // The assembly's cuts that may reach this side, and the part each is
        // drawn on, which carries it: the sides are measured as cut.
        for (const AssemblyCut& c : a->GetCuts()) {
          if (!c.targets.empty() &&
              std::find(c.targets.begin(), c.targets.end(), o->id) ==
                  c.targets.end())
            continue;
          h.Json(DocumentIO::AssemblyCutToJson(c));
          if (const Occurrence* on = a->FindById(c.on))
            h.Json(DocumentIO::OccurrenceToJson(*on));
        }
      }
    } else if (kind == "assembly_sequence") {
      // The key the check's own answer is kept under.
      h.U64(SequenceInputKey(state, *a));
    } else if (kind == "fasteners") {
      // The placed parts and screws, their tightening, and, from a study,
      // its inputs: a study edited or re-solved makes it stale.
      h.U64(AssemblyKey(state, *a));
      h.Json(m.at("loads"));
      if (m.at("loads").is_object()) {
        const uint64_t sid = m.at("loads").at("study").get<uint64_t>();
        const fem::SimDocument* sim =
            SimulationHolding(state, r.Document(), sid);
        if (sim == nullptr || sim->FindStudy(sid) == nullptr) {
          why = "study " + std::to_string(sid) + " is gone";
          return 0;
        }
        h.U64(fem::SimStudyInputKey(ui::SimContextFor(state, *sim), sid));
      }
    } else if (kind == "sourced") {
      // The placed parts, and every part's source with the jobs and
      // drawings an output could be (docs/assemblies/README.md#part-sources).
      h.U64(AssemblyKey(state, *a));
      h.U64(ui::SourcesStamp(state));
    } else {
      h.U64(AssemblyKey(state, *a));
      if (kind == "mass" || kind == "centre_of_mass" ||
          kind == "moment_of_inertia") {
        // What a mass reads beyond the bodies: the mass items and groups of
        // the assembly and of every sub-assembly it places, the selection,
        // and a named group that is gone
        // (docs/requirements/README.md#mass-budgets).
        for (const assembly::AssemblyPlacement& pl :
             assembly::AssemblyPlacements(*a, ui::PartResolverFor(state),
                                          ui::AssemblyResolverFor(state))) {
          h.Json(pl.chain);
          for (const MassItem& item : pl.doc->GetMassItems())
            h.Json(DocumentIO::MassItemToJson(item));
          h.Json(DocumentIO::MassGroupsToJson(pl.doc->GetMassGroups()));
        }
        if (m.contains("group") &&
            a->FindMassGroupById(m.at("group").get<uint64_t>()) == nullptr) {
          why = "mass group " + m.at("group").dump() + " is gone from '" +
                state.parts[*slot].name + "' (get_mass_groups)";
          return 0;
        }
        for (const char* key : {"occurrences", "excluding"})
          if (m.contains(key))
            for (const json& v : m.at(key))
              if (!needOcc(key, &v))
                return 0;
      }
    }
    return h.Digest();
  }
  if (dk == ui::DocKind::Job) {
    const cam::JobDocument* job = ui::SlotJob(state, *slot);
    if (!job) {
      why = "document " + std::to_string(r.Document()) + " is not loaded";
      return 0;
    }
    const uint64_t setup = m.at("setup").get<uint64_t>();
    if (job->FindSetup(setup) == nullptr) {
      why = "setup " + std::to_string(setup) + " is gone from '" +
            state.parts[*slot].name + "'";
      return 0;
    }
    h.U64(JobKey(state, *job));
    return h.Digest();
  }
  why = dk == ui::DocKind::Simulation
            ? "a requirement cannot measure a simulation"
            : "a requirement cannot measure a drawing";
  return 0;
}

// ---- Rows
// --------------------------------------------------------------------

std::string NoteFor(const req::Requirement& r, const std::string& st,
                    const std::string& why) {
  if (st == "unresolved")
    return why.empty() ? r.evidence.error : why;
  if (r.Kind() == "reported" && (st == "stale" || st == "unchecked"))
    return "computed by " + r.measure.value("by", std::string("its script")) +
           ": run it and report again";
  if (st == "stale")
    return "the model changed since it was checked: check again";
  if (st == "unchecked")
    return r.evidence.taken ? "edited since it was checked" : "never checked";
  return "";
}

// A bound as stated, as req::BoundToJson writes it: a side is its number or
// its expression's text.
RequirementBound BoundOf(const req::Bound& b) {
  RequirementBound out;
  out.kind = b.kind;
  const auto side =
      [](const ExprValue& v) -> std::variant<double, std::string> {
    if (v.expr.empty())
      return static_cast<double>(v);
    return v.expr;
  };
  if (b.kind == "at_most" || b.kind == "at_least") {
    out.value = side(b.value);
  } else if (b.kind == "within") {
    out.min = side(b.min);
    out.max = side(b.max);
  }
  return out;
}

// `checking`: the row's state while its input hash is not taken yet (the
// panel's digests off the frame); null, the state it has.
RequirementRow RowOf(ui::AppState& state, const req::Requirement& r,
                     const char* checking = nullptr) {
  std::string why;
  const uint64_t hash = checking ? 0 : CurrentHash(state, r, why);
  const std::string st = checking ? checking : req::StateOf(r, why, hash);
  RequirementRow row;
  row.id = r.id;
  row.name = r.name;
  row.revision = r.revision;
  row.state = st;
  row.measure.value = r.measure;
  row.bound = BoundOf(r.bound);
  if (!r.rule.empty())
    row.rule = r.rule;
  if (!r.source.empty())
    row.source = r.source;
  if (r.Kind() == "reported" && !checking && why.empty())
    row.current_input_hash = inputhash::Hex(hash);
  const std::string note = NoteFor(r, st, why);
  if (!note.empty())
    row.note = note;
  const req::Evidence& e = r.evidence;
  if (e.taken) {
    row.value = e.value;
    if (!e.unit.empty())
      row.unit = e.unit;
    row.limit = e.limit;
    row.limit_min = e.limitMin;
    row.limit_max = e.limitMax;
    row.detail = RequirementDetailOf(r.Kind(), e.detail);
    if (!e.checkedAt.empty())
      row.checked_at = e.checkedAt;
    row.input_hash = inputhash::Hex(e.inputHash);
    row.evidence_revision = e.revision;
    if (e.reported) {
      RequirementReported rep;
      rep.by = e.reported->by;
      if (!e.reported->version.empty())
        rep.version = e.reported->version;
      row.reported = std::move(rep);
    }
  }
  return row;
}

json Row(ui::AppState& state, const req::Requirement& r,
         const char* checking = nullptr) {
  return Answer(RowOf(state, r, checking));
}

// The panel's: a row may read "checking" while its digests are taken.
// A pass on a script's word is counted apart from a measured one, wherever
// passes are summed (docs/requirements/README.md#reported).
bool IsReportedKind(const json& measure) {
  return measure.is_object() &&
         measure.value("kind", std::string()) == "reported";
}

json Summary(const json& rows) {
  json s{{"pass", 0},  {"pass_reported", 0}, {"fail", 0},
         {"stale", 0}, {"unresolved", 0},    {"unchecked", 0}};
  for (const json& r : rows) {
    std::string st = r.at("state").get<std::string>();
    if (st == "pass" && IsReportedKind(r.at("measure")))
      st = "pass_reported";
    s[st] = s.value(st, 0) + 1; // "checking" only while the panel waits
  }
  return s;
}

RequirementsSummary SummaryOf(const std::vector<RequirementRow>& rows) {
  RequirementsSummary s{0, 0, 0, 0, 0, 0};
  for (const RequirementRow& r : rows) {
    if (r.state == "pass" && IsReportedKind(r.measure.value))
      s.pass_reported++;
    else if (r.state == "pass")
      s.pass++;
    else if (r.state == "fail")
      s.fail++;
    else if (r.state == "stale")
      s.stale++;
    else if (r.state == "unresolved")
      s.unresolved++;
    else if (r.state == "unchecked")
      s.unchecked++;
  }
  return s;
}

json RefreshExpressions(ui::AppState& state); // below, beside CheckOne

int RuleStateRank(const std::string& st) {
  if (st == "fail")
    return 5;
  if (st == "unresolved")
    return 4;
  if (st == "stale")
    return 3;
  if (st == "unchecked")
    return 2;
  if (st == "checking")
    return 1;
  return 0;
}

std::vector<RuleSummary> RulesOf(const std::vector<RequirementRow>& rows) {
  std::vector<RuleSummary> out;
  std::map<std::string, size_t> index;
  for (const RequirementRow& r : rows) {
    if (!r.rule || r.rule->empty())
      continue;
    auto [it, inserted] = index.emplace(*r.rule, out.size());
    if (inserted) {
      RuleSummary g;
      g.rule = *r.rule;
      g.state = r.state;
      out.push_back(std::move(g));
    }
    RuleSummary& g = out[it->second];
    g.requirements.push_back(r.id);
    if (RuleStateRank(r.state) > RuleStateRank(g.state))
      g.state = r.state;
    if (r.state == "pass" && IsReportedKind(r.measure.value))
      g.pass_reported = g.pass_reported.value_or(0) + 1;
  }
  return out;
}

std::vector<RequirementNeedsScript>
NeedsScriptOf(const std::vector<RequirementRow>& rows) {
  std::vector<RequirementNeedsScript> out;
  for (const RequirementRow& row : rows) {
    if (row.measure.value.value("kind", std::string()) != "reported")
      continue;
    if (row.state == "pass" || row.state == "fail")
      continue;
    RequirementNeedsScript ns;
    ns.by = row.measure.value.value("by", std::string());
    ns.id = row.id;
    ns.name = row.name;
    ns.state = row.state;
    out.push_back(std::move(ns));
  }
  return out;
}

// A detail as an answer gives it unless the caller asks for all of it
// (`detail: true`): a line of sight's row per sampled point, `points`, is
// left out. Thousands of points made a row megabytes; its counts, blockers
// and worst lines stay.
void LeaveOutSamples(RequirementRow& row) {
  if (!row.detail)
    return;
  std::visit(
      [](auto& d) {
        using T = std::decay_t<decltype(d)>;
        if constexpr (std::is_base_of_v<LineOfSightCore, T>)
          d.points.reset();
      },
      *row.detail);
}

// `whole`: every row's detail as the measure kept it; otherwise as
// LeaveOutSamples leaves it.
RequirementList RowsOf(ui::AppState& state, const std::vector<uint64_t>* only,
                       bool whole) {
  // An expression requirement is measured wherever its values moved: a row
  // read here is never stale for want of a Check.
  RefreshExpressions(state);
  RequirementList out;
  for (const req::Requirement& r : state.requirements)
    if (!only || std::find(only->begin(), only->end(), r.id) != only->end()) {
      out.requirements.push_back(RowOf(state, r));
      if (!whole)
        LeaveOutSamples(out.requirements.back());
    }
  out.rules = RulesOf(out.requirements);
  out.summary = SummaryOf(out.requirements);
  // Requirements judged on a study peak that has not settled, under their
  // own heading (docs/simulation/README.md#a-peak-that-has-settled): a
  // green row that rests on one is not hidden among the settled.
  std::vector<RequirementUnsettled> unsettled;
  for (const RequirementRow& r : out.requirements) {
    const json row = Answer(r);
    if (req::NotConvergedText(row).empty())
      continue;
    unsettled.push_back(
        {r.id, r.name, row.at("detail").at("not_converged").get<std::string>(),
         r.state});
  }
  if (!unsettled.empty())
    out.not_converged = std::move(unsettled);
  bool all = !out.requirements.empty();
  for (const RequirementRow& r : out.requirements)
    all = all && r.state == "pass";
  out.all_pass = all;
  return out;
}

json RowsJson(ui::AppState& state, const std::vector<uint64_t>* only) {
  return Answer(RowsOf(state, only, true));
}

// check_requirements' answer from the rows.
RequirementsCheck CheckOf(RequirementList list) {
  RequirementsCheck out;
  out.all_pass = list.all_pass;
  out.requirements = std::move(list.requirements);
  out.rules = std::move(list.rules);
  out.summary = list.summary;
  out.not_converged = std::move(list.not_converged);
  std::vector<RequirementNeedsScript> ns = NeedsScriptOf(out.requirements);
  if (!ns.empty())
    out.needs_script = std::move(ns);
  return out;
}

req::Requirement* FindRequirement(ui::AppState& state, uint64_t id) {
  for (req::Requirement& r : state.requirements)
    if (r.id == id)
      return &r;
  return nullptr;
}

req::Requirement& NeedRequirement(ui::AppState& state, uint64_t id) {
  if (req::Requirement* r = FindRequirement(state, id))
    return *r;
  std::vector<std::string> have;
  for (const req::Requirement& r : state.requirements)
    have.push_back(std::to_string(r.id) + " (" + r.name + ")");
  throw std::runtime_error("no requirement " + std::to_string(id) +
                           "; requirements: " + KnownList(have));
}

void MarkRequirementsEdited(ui::AppState& state) {
  state.requirementsEdits++;
  state.projectMetaDirty = true;
}

// The references a new or edited requirement names, checked when it is
// stated: a requirement on a document, study or occurrence that does not
// exist is refused rather than saved unresolved.
void RefuseUnresolvable(ui::AppState& state, const req::Requirement& r) {
  const std::string kind = r.Kind();
  std::string why;
  if (kind == "expression") {
    ExprScope scope;
    ScopeOf(state, r, scope);
    if (!scope.why.empty())
      throw std::runtime_error(
          scope.why + (r.measure.contains("configuration")
                           ? std::string()
                           : ". Documents: " + DocumentCandidates(state)));
    // Compiled and resolved now, so a typo is refused by name rather than
    // saved as a requirement that is unresolved from its first breath.
    const auto check = [&](const std::string& text, const char* what) {
      if (text.empty())
        return;
      if (const std::string no =
              req::ScopeRefusal(text, scope.Table(), what, scope.name);
          !no.empty())
        throw std::runtime_error(no);
    };
    check(r.measure.at("expression").get<std::string>(), "measure.expression");
    check(r.bound.value.expr, "bound.value");
    check(r.bound.min.expr, "bound.min");
    check(r.bound.max.expr, "bound.max");
    return;
  }
  if (kind == "reported" ||
      (kind == "check_literals" && !r.measure.contains("document"))) {
    CurrentHash(state, r, why);
    if (!why.empty())
      throw std::runtime_error(
          why + (kind == "check_literals"
                     ? ". Documents: " + DocumentCandidates(state)
                     : std::string()));
    return;
  }
  if (!DocSlot(state, r.Document(), req::DocumentKindFor(kind), &why))
    throw std::runtime_error(why + ". Documents: " + DocumentCandidates(state));
  if (r.measure.contains("readings"))
    for (const auto& [name, rd] : r.measure.at("readings").items())
      if (!ExpressionEngine::Default().IsValidParameterName(name))
        throw std::runtime_error(kind + " reading '" + name +
                                 "' is not a name an expression can use");
  CurrentHash(state, r, why);
  if (!why.empty())
    throw std::runtime_error(why);
}

// ---- Measuring
// -----------------------------------------------------------------

// Runs `method` through the domain handlers, as a client's call would run.
json Call(ui::AppState& state, const std::string& method,
          const json& callParams) {
  json params = callParams;
  // A study a requirement names is found in the simulation of the document
  // in front that holds it, whichever of its simulations that is.
  if (!params.contains("simulation") && state.activePart >= 0 &&
      static_cast<size_t>(state.activePart) < state.parts.size()) {
    const uint64_t sid = params.contains("id") ? params.value("id", 0ull)
                         : params.contains("study")
                             ? params.value("study", 0ull)
                             : 0;
    const uint64_t docId = state.parts[state.activePart].id;
    if (sid != 0)
      for (size_t k : ui::SimulationSlotsFor(state, docId))
        if (const fem::SimDocument* sim = ui::SlotSim(state, k))
          if (sim->FindStudy(sid) != nullptr) {
            params["simulation"] = state.parts[k].id;
            break;
          }
  }
  RpcParams p{params};
  Document* doc = state.document.get();
  if (doc)
    if (auto r = HandleModelingRpc(state, *doc, method, p))
      return *r;
  if (auto r = HandleSimulationRpc(state, doc, method, p))
    return *r;
  if (auto r = HandleCamRpc(state, doc, method, p))
    return *r;
  if (auto r = HandleMeasureRpc(state, doc, method, p))
    return *r;
  if (auto r = HandleContactRpc(state, doc, method, p))
    return *r;
  if (auto r = HandlePrintFitRpc(state, doc, method, p))
    return *r;
  if (auto r = HandleMotionRpc(state, method, p))
    return *r;
  if (auto r = HandleRoutingRpc(state, method, p))
    return *r;
  if (auto r = HandleAssemblyRpc(state, method, p))
    return *r;
  if (auto r = HandleReactionsRpc(state, method, p))
    return *r;
  if (json out; HandleSourcesRpc(state, doc, method, p, out))
    return out;
  throw std::runtime_error("internal: no handler answers " + method);
}

// Makes the requirement's document the active tab, keeping the camera where
// it is (a first visit would otherwise frame the new tab).
void Activate(ui::AppState& state, uint64_t docId) {
  const auto slot = ui::SlotIndexById(state, docId);
  if (!slot || static_cast<int>(*slot) == state.activePart)
    return;
  const bool framed = state.parts[*slot].everFramed;
  state.parts[*slot].everFramed = true;
  ui::SetActivePart(state, *slot);
  state.parts[*slot].everFramed = framed;
}

void ActivateFirstPart(ui::AppState& state) {
  if (state.document)
    return;
  for (const ui::PartSlot& s : state.parts)
    if (s.kind == ui::DocKind::Part) {
      Activate(state, s.id);
      return;
    }
}

struct Taken;

// A measure's expensive half, for a worker
// (docs/requirements/README.md#checking-is-a-job): it owns everything it reads
// -- deep copies taken on the main thread -- and fills the reading, or throws.
// `cancel` is read between its pieces; `fraction` is how far through it is,
// 0..1.
using Work = std::function<void(Taken&, const std::atomic<bool>& cancel,
                                std::atomic<double>& fraction)>;

struct Taken {
  uint64_t waitJob = 0; // a study job to wait for before measuring again
  bool waitCam = false; // CAM passes being cut
  std::optional<double> value;
  std::string unit;
  bool pass = false;
  std::string error;
  json detail;
  // Set instead of a reading when the measure was asked off the frame
  // (Ctx::async) and the reading is worth a worker.
  Work work;
  // `detail` is a line_of_sight answer for the viewport's overlay, put
  // there when the reading lands on the main thread.
  bool sightOverlay = false;
};

struct Ctx {
  bool async = false;
  bool recompute = false;
};

// run_study, or run_motion_study: a job to wait for, or nothing (the result
// is current now, computed or reused).
uint64_t RunStudy(ui::AppState& state, const char* method, const char* idKey,
                  uint64_t id, const Ctx& ctx) {
  json params{{idKey, id}};
  if (ctx.async)
    params["async"] = true;
  if (ctx.recompute)
    params["recompute"] = true;
  const json r = Call(state, method, params);
  if (r.contains("job") && !r.value("reused", false))
    return r.at("job").get<uint64_t>();
  return 0;
}

double Magnitude(const json& v) {
  double s = 0.0;
  for (const json& c : v)
    s += c.get<double>() * c.get<double>();
  return std::sqrt(s);
}

// A reading of a study's peak stress whose peak has not settled
// (docs/simulation/README.md#a-peak-that-has-settled) is judged on the value
// it has, and carries the reason as `not_converged` in its detail.
void NoteConvergence(const json& results, Taken& t) {
  if (!results.contains("convergence"))
    return;
  const json& c = results.at("convergence");
  if (c.value("status", std::string()) == "converged")
    return;
  if (!t.detail.is_object())
    t.detail = json::object();
  t.detail["not_converged"] = c.value("reason", std::string("not converged"));
}

Taken MeasureStudyProbe(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t sid = m.at("study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_study", "id", sid, ctx)))
    return t;
  const auto probe = [&](const json& face, const json* at) {
    json params{{"id", sid}, {"face", face}};
    if (m.contains("case"))
      params["case"] = m.at("case");
    if (at) {
      const glm::dvec3 p = *PointOf(state, *at);
      params["at"] = json::array({p.x, p.y, p.z});
    }
    if (m.contains("layer_normal"))
      params["layer_normal"] = m.at("layer_normal");
    return Call(state, "probe_study", params);
  };
  if (m.contains("face")) {
    const json* at = m.contains("at") ? &m.at("at") : nullptr;
    const std::string q = m.value(
        "quantity", std::string(at ? "displacement_at" : "translation"));
    const json r = probe(m.at("face"), at);
    if (q == "translation") {
      t.value = r.at("translation_magnitude_mm").get<double>();
      t.unit = "mm";
    } else if (q == "von_mises_max" || q == "von_mises_mean") {
      // The stress ON the face (a tooth root, a fillet), not the global
      // peak: docs/simulation/README.md#probing-a-face.
      const char* key =
          q == "von_mises_max" ? "von_mises_max_mpa" : "von_mises_mean_mpa";
      if (!r.contains(key))
        throw std::runtime_error("the face carries no stress in the study's "
                                 "result");
      t.value = r.at(key).get<double>();
      t.unit = "MPa";
    } else if (q == "principal_max" || q == "across_layers_max") {
      // What a printed plastic breaks on: the largest tension on the face,
      // or the tension pulling its layers apart
      // (docs/simulation/README.md#printed-layers).
      const char* key =
          q == "principal_max" ? "principal_max_mpa" : "across_layers_max_mpa";
      if (!r.contains(key))
        throw std::runtime_error(
            "the study's result keeps no stress tensor for the face (saved "
            "before format v172) -- run_study with recompute: true");
      t.value = r.at(key).get<double>();
      t.unit = "MPa";
    } else if (q == "principal_strain_max") {
      // What a member meant to bend is judged on
      // (docs/simulation/README.md#strain).
      if (!r.contains("principal_strain_max_pct"))
        throw std::runtime_error(
            "the face has no strain to read: " +
            r.value("strain_unavailable",
                    std::string("the face carries no stress in the study's "
                                "result")));
      t.value = r.at("principal_strain_max_pct").get<double>();
      t.unit = "%";
    } else if (q == "rotation") {
      if (!r.contains("rotation_magnitude_deg"))
        throw std::runtime_error("the face's nodes lie on a line: its "
                                 "rotation is not determined");
      t.value = r.at("rotation_magnitude_deg").get<double>();
      t.unit = "deg";
    } else {
      t.value = Magnitude(r.at("displacement_at_mm"));
      t.unit = "mm";
    }
    t.detail = {{"translation_mm", r.at("translation_mm")}};
    if (r.contains("von_mises_max_mpa")) {
      t.detail["von_mises_max_mpa"] = r.at("von_mises_max_mpa");
      t.detail["von_mises_max_at_mm"] = r.at("von_mises_max_at_mm");
      t.detail["von_mises_mean_mpa"] = r.at("von_mises_mean_mpa");
    }
    if (r.contains("displacement_at_mm"))
      t.detail["displacement_at_mm"] = r.at("displacement_at_mm");
    for (const char* stem :
         {"principal_max", "across_layers_max", "principal_strain_max"})
      if (q == stem)
        for (const char* suffix : {"_mpa", "_pct", "_at_mm"})
          if (r.contains(std::string(stem) + suffix))
            t.detail[std::string(stem) + suffix] =
                r.at(std::string(stem) + suffix);
    if (q == "von_mises_max" || q == "von_mises_mean")
      NoteConvergence(Call(state, "study_results", {{"id", sid}}), t);
  } else {
    // A formula over several faces' readings: what a mechanism carried by
    // more than one face did (the pan/tilt head's lens, held by two bearing
    // bores, a shoulder and the worm on a ledge).
    SymbolTable sym;
    json readings = json::object();
    for (const auto& [name, rd] : m.at("readings").items()) {
      const json* at = rd.contains("at") ? &rd.at("at") : nullptr;
      const json r = probe(rd.at("face"), at);
      const auto put = [&](const char* suffix, const json& v) {
        for (int k = 0; k < 3; k++)
          sym[name + "_" + suffix + "xyz"[k]] = v.at(k).get<double>();
      };
      put("t", r.at("translation_mm"));
      put("c", r.at("centroid_mm"));
      put("r", r.contains("rotation_rad") ? r.at("rotation_rad")
                                          : json::array({0.0, 0.0, 0.0}));
      if (r.contains("displacement_at_mm"))
        put("d", r.at("displacement_at_mm"));
      if (r.contains("von_mises_max_mpa")) {
        sym[name + "_vmmax"] = r.at("von_mises_max_mpa").get<double>();
        sym[name + "_vmmean"] = r.at("von_mises_mean_mpa").get<double>();
      }
      readings[name] = {{"translation_mm", r.at("translation_mm")}};
      if (r.contains("displacement_at_mm"))
        readings[name]["displacement_at_mm"] = r.at("displacement_at_mm");
    }
    t.value = Evaluate(state, m.at("expression").get<std::string>(), sym,
                       "expression");
    t.unit = m.value("unit", std::string("mm"));
    t.detail = {{"readings", readings}};
  }
  if (m.contains("case"))
    t.detail["case"] = m.at("case");
  return t;
}

// A beam study's reading (docs/simulation/README.md#beam-studies), over
// the case `src` when the requirement names one (else every case, the
// worst): the peaks, a member's stress or factor of safety, the frame's
// torsional stiffness through the rotation probe, a point's motion.
Taken MeasureBeamResult(ui::AppState& state, const json& m, const json& r,
                        const json* src, uint64_t sid) {
  Taken t;
  const std::string q = m.at("quantity").get<std::string>();
  std::vector<const json*> cases;
  if (src != &r)
    cases.push_back(src);
  else
    for (const json& c : r.at("cases"))
      cases.push_back(&c);
  t.detail = json::object();
  const auto worst = [&](auto read, bool least) {
    double best = least ? std::numeric_limits<double>::infinity() : 0.0;
    std::string at;
    for (const json* c : cases) {
      const std::optional<double> v = read(*c);
      if (!v)
        continue;
      if (least ? *v < best : *v > best) {
        best = *v;
        at = c->at("name").get<std::string>();
      }
    }
    if (!at.empty() || cases.size() == 1)
      t.detail["case"] = at;
    return best;
  };
  if (const fem::beam::MemberQuantity* mq = fem::beam::MemberQuantityOf(q)) {
    std::vector<fem::beam::MemberReadings> read;
    for (const json* c : cases) {
      fem::beam::MemberReadings& one = read.emplace_back();
      one.caseName = c->at("name").get<std::string>();
      for (const json& row : c->at("members")) {
        const json& v = row.at(mq->rowKey);
        one.rows.push_back(
            {row.at("name").get<std::string>(),
             v.is_null() ? std::nullopt : std::optional(v.get<double>()),
             row.at("axial_min_n").get<double>() < 0.0});
      }
    }
    fem::beam::BeamQuantityReading best = fem::beam::WorstOverMembers(
        *mq, m.value("member", std::string()), read);
    t.value = best.value;
    t.unit = best.unit;
    t.detail = std::move(best.detail);
    return t;
  }
  if (q == "max_displacement") {
    t.value = worst(
        [](const json& c) -> std::optional<double> {
          return c.at("max_displacement_mm").get<double>();
        },
        false);
    t.unit = "mm";
  } else if (q == "max_von_mises") {
    t.value = worst(
        [](const json& c) -> std::optional<double> {
          return c.at("max_combined_stress_mpa").get<double>();
        },
        false);
    t.unit = "MPa";
  } else if (q == "factor_of_safety" || q == "member_fos" ||
             q == "member_stress") {
    const std::string want = m.value("member", std::string());
    bool found = want.empty();
    const bool fos = q != "member_stress";
    t.value = worst(
        [&](const json& c) -> std::optional<double> {
          std::optional<double> v;
          for (const json& row : c.at("members")) {
            if (!want.empty() && row.at("name") != want)
              continue;
            found = true;
            if (fos) {
              if (row.at("factor_of_safety").is_null())
                continue;
              const double f = row.at("factor_of_safety").get<double>();
              v = v ? std::min(*v, f) : f;
            } else {
              const double sv = row.at("combined_stress_mpa").get<double>();
              v = v ? std::max(*v, sv) : sv;
            }
          }
          return v;
        },
        fos);
    if (!found)
      throw std::runtime_error("the beam study has no member '" + want +
                               "' (its members are named by their bodies)");
    if (fos && (!t.value || !std::isfinite(*t.value)))
      throw std::runtime_error("no factor of safety: no member's material "
                               "has a yield strength");
    t.unit = fos ? "" : "MPa";
    if (!want.empty())
      t.detail["member"] = want;
  } else if (q == "torsional_stiffness") {
    const json pr = Call(state, "study_results",
                         {{"id", sid}, {"rotation", m.at("rotation")}});
    std::vector<const json*> probed;
    for (const json& c : pr.at("cases"))
      for (const json* want : cases)
        if (c.at("name") == want->at("name"))
          probed.push_back(&c);
    double least = std::numeric_limits<double>::infinity();
    std::string why;
    for (const json* c : probed) {
      const json& rot = c->at("rotation");
      if (rot.at("torsional_stiffness_nm_per_deg").is_null()) {
        why = rot.value("why_no_stiffness", std::string());
        continue;
      }
      const double k =
          std::abs(rot.at("torsional_stiffness_nm_per_deg").get<double>());
      if (k < least) {
        least = k;
        t.detail["case"] = c->at("name");
        t.detail["rotation_deg"] = rot.at("rotation_deg");
      }
    }
    if (!std::isfinite(least))
      throw std::runtime_error("no torsional stiffness: " +
                               (why.empty() ? std::string("no case") : why));
    t.value = least;
    t.unit = "N*m/deg";
  } else if (q == "displacement_at") {
    const glm::dvec3 p = *PointOf(state, m.at("at"));
    const json nr =
        Call(state, "study_results", {{"id", sid}, {"nodes", true}});
    double best = 0.0, off = std::numeric_limits<double>::infinity();
    for (const json& c : nr.at("cases")) {
      bool mine = false;
      for (const json* want : cases)
        mine = mine || c.at("name") == want->at("name");
      if (!mine)
        continue;
      // The node nearest the point.
      const json* closest = nullptr;
      double nd = std::numeric_limits<double>::infinity();
      for (const json& n : c.at("nodes")) {
        const json& a = n.at("at_mm");
        const double d =
            glm::length(glm::dvec3(a[0].get<double>(), a[1].get<double>(),
                                   a[2].get<double>()) -
                        p);
        if (d < nd) {
          nd = d;
          closest = &n;
        }
      }
      if (closest == nullptr)
        continue;
      off = nd;
      best = std::max(best, Magnitude(closest->at("displacement_mm")));
    }
    t.value = best;
    t.unit = "mm";
    t.detail["node_offset_mm"] = std::isfinite(off) ? json(off) : json(nullptr);
  } else {
    throw std::runtime_error("a beam study answers " +
                             fem::beam::BeamQuantityList() + "; " + q +
                             " is not one of them");
  }
  return t;
}

// A member meant to bend (docs/requirements/README.md#flexure): its static
// study scaled, by linearity, to the deflection it is designed for, and its
// root's strain there against what the print allows.
Taken MeasureFlexure(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t sid = m.at("study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_study", "id", sid, ctx)))
    return t;
  const Document* doc = state.document.get();
  if (doc == nullptr)
    throw std::runtime_error("flexure measures a part's study");
  glm::dvec3 up =
      doc->PrintSettings().part.direction.value_or(glm::dvec3(0.0, 0.0, 1.0));
  up = glm::length(up) > 1e-12 ? glm::normalize(up) : glm::dvec3(0, 0, 1);
  const auto probe = [&](const json& face, bool layers) {
    json params{{"id", sid}, {"face", face}};
    if (m.contains("case"))
      params["case"] = m.at("case");
    if (layers)
      params["layer_normal"] = json::array({up.x, up.y, up.z});
    return Call(state, "probe_study", params);
  };

  // How far the study's load moves the face, and so what it is times.
  const json moved = probe(m.at("face"), false);
  double studied = 0.0;
  const bool fold = m.contains("fold_deg");
  if (fold) {
    if (!moved.contains("rotation_magnitude_deg"))
      throw std::runtime_error("the face's nodes lie on a line: how far it "
                               "turns is not determined");
    studied = moved.at("rotation_magnitude_deg").get<double>();
  } else if (m.contains("direction")) {
    const json& d = m.at("direction");
    const glm::dvec3 dir = glm::normalize(
        glm::dvec3(d[0].get<double>(), d[1].get<double>(), d[2].get<double>()));
    const json& tr = moved.at("translation_mm");
    studied = std::abs(
        glm::dot(dir, glm::dvec3(tr[0].get<double>(), tr[1].get<double>(),
                                 tr[2].get<double>())));
  } else {
    studied = moved.at("translation_magnitude_mm").get<double>();
  }
  if (!(studied > 1e-12))
    throw std::runtime_error(
        std::string("the study's load does not ") + (fold ? "turn" : "move") +
        " the face, so nothing scales it to the deflection: load the member "
        "where it is bent");
  const double wanted = m.at(fold ? "fold_deg" : "deflection_mm").get<double>();
  const double scale = wanted / studied;

  // The root: the largest strain on any of its faces, and the tension the
  // bend puts across the layers there.
  double strain = 0.0, across = 0.0;
  bool anyAcross = false;
  for (const json& face : m.at("root")) {
    const json r = probe(face, true);
    if (!r.contains("principal_strain_max_pct"))
      throw std::runtime_error(
          "the root has no strain to read: " +
          r.value("strain_unavailable",
                  std::string("the face carries no stress in the study's "
                              "result")));
    strain = std::max(strain,
                      scale * r.at("principal_strain_max_pct").get<double>());
    if (r.contains("across_layers_max_mpa")) {
      across =
          std::max(across, scale * r.at("across_layers_max_mpa").get<double>());
      anyAcross = true;
    }
  }

  // What the root may take: given, else the print's, as a snap hook reads
  // it (docs/modeling/README.md#the-permissible-strain).
  const auto& print = doc->PrintProcess();
  const CADMaterials::MaterialProperties* row = nullptr;
  if (print) {
    CADMaterials::MaterialType type;
    if (CADMaterials::MaterialLibrary::TryMaterialTypeFromString(
            print->material, type))
      row = &CADMaterials::MaterialLibrary::GetMaterial(type);
  }
  double limit = 0.0, factor = 1.0;
  std::string from, source;
  const std::string plane = m.value("flex_plane", std::string());
  if (m.contains("permissible_strain_pct")) {
    limit = m.at("permissible_strain_pct").get<double>();
    from = "given";
  } else {
    const printfit::Profile* prof =
        print && print->profile ? &*print->profile : nullptr;
    const double measured = prof == nullptr       ? 0.0
                            : plane == "in_layer" ? prof->snapStrainInLayerPct
                            : plane == "across_layers"
                                ? prof->snapStrainAcrossLayersPct
                                : 0.0;
    if (measured > 0.0) {
      limit = measured;
      from = "profile";
      source = prof->snapStrainSource;
      factor = snaphook::kMeasuredFactor;
    } else if (row != nullptr && row->yieldStrainPct > 0.0) {
      limit = row->yieldStrainPct;
      from = "material";
      source = row->yieldStrainBasis + "; not measured on a print";
      factor = snaphook::kUnmeasuredFactor;
    } else {
      throw std::runtime_error(
          "nothing says what the root may take: the part has no print "
          "process whose material states a yield strain (set_print_process; "
          "pla and petg state one) -- or give permissible_strain_pct");
    }
  }
  if (m.contains("design_factor"))
    factor = m.at("design_factor").get<double>();
  const double permissible = limit / factor;

  t.value = strain;
  t.unit = "%";
  json why = json::array();
  bool pass = strain <= permissible * (1.0 + 1e-9);
  if (!pass)
    why.push_back("the root strain is over the permissible one");
  t.detail = {{"root_strain_pct", strain},
              {"permissible_strain_pct", permissible},
              {"limit_pct", limit},
              {"limit_from", from},
              {"design_factor", factor},
              {"load_scale", scale},
              {"print_direction", json::array({up.x, up.y, up.z})}};
  if (!source.empty())
    t.detail["limit_source"] = source;
  t.detail[fold ? "fold_deg" : "deflection_mm"] = wanted;
  t.detail[fold ? "studied_deg" : "studied_mm"] = studied;
  if (moved.contains("rotation_magnitude_deg"))
    t.detail["turn_deg"] =
        scale * moved.at("rotation_magnitude_deg").get<double>();
  // Past the material's yield the bend is not elastic, whatever was given
  // as the limit: each cycle yields the root, and a linear study says
  // nothing of how many it lasts.
  if (row != nullptr && row->yieldStrainPct > 0.0 &&
      strain > row->yieldStrainPct) {
    pass = false;
    t.detail["plastic"] =
        "the root is past the material's yield strain (" +
        std::to_string(row->yieldStrainPct).substr(0, 4) +
        " %): every bend yields it, so its life is a count of bends, which "
        "the snap coupon measures and a linear study does not predict";
    why.push_back("the root is past yield: plastic, not elastic");
  }
  // And the layers: the tension the bend puts across them at the root.
  if (anyAcross && row != nullptr && row->interlayerMPa > 0.0) {
    const double allowed = row->interlayerMPa / factor;
    t.detail["across_layers_mpa"] = across;
    t.detail["interlayer_limit_mpa"] = allowed;
    if (across > allowed * (1.0 + 1e-9)) {
      pass = false;
      why.push_back("the bend pulls the root's layers apart");
    }
  }
  if (!why.empty())
    t.detail["why"] = why;
  t.pass = pass;
  if (m.contains("case"))
    t.detail["case"] = m.at("case");
  return t;
}

Taken MeasureStudyResult(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t sid = m.at("study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_study", "id", sid, ctx)))
    return t;
  const json r = Call(state, "study_results", {{"id", sid}});
  const json* src = &r;
  if (m.contains("case")) {
    src = nullptr;
    const json& want = m.at("case");
    if (r.contains("cases"))
      for (size_t k = 0; k < r.at("cases").size(); k++) {
        const json& c = r.at("cases")[k];
        if ((want.is_string() && c.at("name") == want) ||
            (want.is_number() && want.get<size_t>() == k))
          src = &c;
      }
    if (!src)
      throw std::runtime_error("the study has no load case " + want.dump());
  }
  const std::string q = m.at("quantity").get<std::string>();
  const bool beamOnly = q == "member_stress" || q == "member_fos" ||
                        q == "torsional_stiffness" || q == "displacement_at" ||
                        fem::beam::MemberQuantityOf(q) != nullptr;
  if (r.value("model", std::string()) == "beam")
    return MeasureBeamResult(state, m, r, src, sid);
  if (beamOnly)
    throw std::runtime_error(q + " is read from a beam study (model: beam), "
                                 "and this one is a solid study");
  const bool buckling = r.value("type", std::string()) == "buckling";
  const bool thermal = r.value("type", std::string()) == "thermal";
  // A thermal study's (docs/simulation/README.md#thermal): the peak
  // temperature, and its margin to the material's service temperature.
  if ((q == "max_temperature" || q == "temperature_margin") != thermal)
    throw std::runtime_error(
        thermal ? "a thermal study answers max_temperature and "
                  "temperature_margin; " +
                      q + " is a structural study's"
                : q + " is read from a thermal study, and this one is " +
                      r.value("type", std::string("static")));
  if (thermal) {
    NoteConvergence(r, t);
    if (!t.detail.is_object())
      t.detail = json::object();
    if (q == "max_temperature") {
      t.value = r.at("max_temperature_c").at("value").get<double>();
      t.unit = "C";
      t.detail["at"] = r.at("max_temperature_c").at("at");
      t.detail["body"] = r.at("max_temperature_c").at("body");
    } else {
      if (!r.contains("temperature_margin_k"))
        throw std::runtime_error(
            "temperature_margin reads a material's service temperature, and "
            "no body of this study has one (the printed plastics carry their "
            "heat deflection temperature)");
      const json& mj = r.at("temperature_margin_k");
      t.value = mj.at("value").get<double>();
      t.unit = "K";
      t.detail["body"] = mj.at("body");
      t.detail["service_max_c"] = mj.at("service_max_c");
      t.detail["basis"] = mj.at("basis");
    }
    if (r.contains("warnings"))
      t.detail["warnings"] = r.at("warnings");
    return t;
  }
  if (q == "buckling_factor" && !buckling)
    throw std::runtime_error("buckling_factor is read from a buckling "
                             "study, and this one is " +
                             r.value("type", std::string("static")));
  if (buckling && q != "buckling_factor" && q != "factor_of_safety")
    throw std::runtime_error(
        "a buckling study answers buckling_factor and factor_of_safety (both "
        "its governing factor); " +
        q + " is a static study's");
  if (q == "max_plastic_strain") {
    // A plastic study's (docs/simulation/README.md#plasticity): the peak
    // equivalent plastic strain, 0 where nothing yielded.
    if (!r.contains("max_plastic_strain"))
      throw std::runtime_error(
          "max_plastic_strain is read from a plastic study (set_study "
          "nonlinear {plasticity: true}), and this one is elastic");
    t.value = r.at("max_plastic_strain").at("value").get<double>();
    t.unit = "";
    t.detail = {{"at", r.at("max_plastic_strain").at("at")},
                {"body", r.at("max_plastic_strain").at("body")}};
    if (r.contains("warnings"))
      t.detail["warnings"] = r.at("warnings");
    return t;
  }
  if (q != "max_displacement")
    NoteConvergence(r, t);
  if (q == "buckling_factor") {
    // The governing factor (docs/simulation/README.md#buckling): buckling
    // knocked down for imperfection, with yield, Rankine-Gordon.
    if (!r.contains("governing_factor") || r.at("governing_factor").is_null())
      throw std::runtime_error(
          r.value("why_none", std::string("no buckling factor")) +
          ", and no material has a yield strength to bound it");
    t.value = r.at("governing_factor").get<double>();
    if (!t.detail.is_object())
      t.detail = json::object();
    t.detail["buckling_factor"] = r.at("buckling_factor");
    if (r.contains("warnings"))
      t.detail["warnings"] = r.at("warnings");
    return t;
  }
  if (q == "max_displacement") {
    t.value = src->at("max_displacement_mm").at("value").get<double>();
    t.unit = "mm";
  } else if (q == "max_von_mises") {
    t.value = src->at("max_von_mises_mpa").at("value").get<double>();
    t.unit = "MPa";
  } else {
    if (!src->contains("factor_of_safety"))
      throw std::runtime_error("no factor of safety: a material without a "
                               "yield strength, or no stress");
    t.value = src->at("factor_of_safety").get<double>();
  }
  return t;
}

// The gap between two placed body sets, the tessellations' combined
// deflection subtracted in mesh mode. nullopt when it cannot be measured.
// Exact mode on a pair that OVERLAPS answers -infinity and the overlap's
// How long a clearance measure holds before it measures (tests only:
// SetTestRequirementHold, or LOBOLE_TEST_REQUIREMENT_MS), so a test can
// watch a slow check run beside the frame and cancel it. In the measure
// itself, wherever it runs: a measure put back on the frame stalls it.
std::atomic<int> g_testHoldMs{-1}; // -1: not read from the environment yet

int TestHoldMs() {
  int ms = g_testHoldMs.load();
  if (ms < 0) {
    const char* env = std::getenv("LOBOLE_TEST_REQUIREMENT_MS");
    ms = env ? std::max(0, std::atoi(env)) : 0;
    g_testHoldMs.store(ms);
  }
  return ms;
}

// How many requirement measures are running on workers now (Pending), so
// a measure that splits its poses over threads takes its share of the
// machine rather than all of it: alone (the last of a check), every
// thread; beside twenty others, one.
std::atomic<int> g_measuring{0};

size_t PosesCap() {
  const size_t running = static_cast<size_t>(std::max(1, g_measuring.load()));
  return std::max<size_t>(1, parallel::MachineWorkers() / running);
}

using ClearanceInputs = sweep::ClearanceInputs;

void SmallestGap(const ClearanceInputs& in, Taken& t,
                 const std::atomic<bool>& cancel,
                 std::atomic<double>& fraction) {
  sweep::ClearanceReading cr;
  sweep::SmallestGap(in, cr, cancel, fraction);
  t.value = cr.value;
  t.unit = std::move(cr.unit);
  t.pass = cr.pass;
  t.detail = std::move(cr.detail);
}

// Each study run (run first when its result is not current: the job to
// wait for), as motion::StudyRun reads it. Throws for a study that is gone
// or has no result.
uint64_t StudyRuns(ui::AppState& state, const std::vector<uint64_t>& sids,
                   const Ctx& ctx, std::vector<motion::StudyRun>& runs) {
  for (uint64_t sid : sids)
    if (const uint64_t job =
            RunStudy(state, "run_motion_study", "study", sid, ctx))
      return job;
  for (uint64_t sid : sids) {
    const motion::Result* res = ui::MotionResultFor(state, sid);
    const MotionStudy* study = state.assembly->FindMotionStudyById(sid);
    if (!res || !study)
      throw std::runtime_error("motion study " + std::to_string(sid) +
                               " has no result");
    runs.push_back({sid, study->driverDof == MateDof::Rotation, res});
  }
  return 0;
}

// A side's bodies where it stands now, each with the leaf it rides on: what
// a reading over a motion moves body by body, since inside a flexible
// placement each part moves on its own.
motion::ChainBodies SideBodies(ui::AppState& state,
                               const std::vector<uint64_t>& chain,
                               bool volume = false) {
  motion::ChainBodies out =
      motion::BodiesUnder(*state.assembly, ui::PartResolverFor(state),
                          ui::AssemblyResolverFor(state), chain);
  if (out.bodies.empty() && volume) {
    // An envelope: a reference part's hull or swept volume, as contained_in
    // takes it; it rides on the one leaf under the chain.
    for (Body& b : ui::OccurrenceChainVolume(state, chain)) {
      out.bodies.push_back(std::move(b));
      out.leaves.push_back(chain);
    }
  }
  return out;
}

// Where the studies put the bodies of a and b, as the matrices that carry
// each from where it stands now, at every solved sample, body by body when
// a side's bodies move apart (a flexible placement's parts). A study job to
// wait for when one is not current (nothing filled then). Throws when a
// sample did not solve: the answer there is unknown, not the best of the
// rest.
uint64_t StudyPoses(ui::AppState& state, const motion::ChainBodies& A,
                    const motion::ChainBodies& B,
                    const std::vector<uint64_t>& sids, const Ctx& ctx,
                    std::vector<ClearanceInputs::Pose>& poses, bool& turns) {
  std::vector<motion::StudyRun> runs;
  if (const uint64_t job = StudyRuns(state, sids, ctx, runs))
    return job;
  turns = runs.front().turns;
  std::vector<motion::LeafKey> keys(A.leaves.begin(), A.leaves.end());
  keys.insert(keys.end(), B.leaves.begin(), B.leaves.end());
  std::sort(keys.begin(), keys.end());
  keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
  const auto moves =
      motion::MovesOver(*state.assembly, ui::PartResolverFor(state),
                        ui::AssemblyResolverFor(state), runs, keys);
  if (!moves)
    throw std::runtime_error(moves.error());
  // One matrix for a side whose bodies move together, else one per body.
  const auto side = [](const motion::Moves::At& at,
                       const std::vector<motion::LeafKey>& leaves,
                       glm::dmat4& all, std::vector<glm::dmat4>& per) {
    per.clear();
    bool same = true;
    for (const motion::LeafKey& k : leaves) {
      const auto it = at.move.find(k);
      per.push_back(it != at.move.end() ? it->second : glm::dmat4(1.0));
      same = same && per.back() == per.front();
    }
    all = per.empty() ? glm::dmat4(1.0) : per.front();
    if (same)
      per.clear();
  };
  for (const motion::Moves::At& at : moves->samples) {
    ClearanceInputs::Pose p;
    side(at, A.leaves, p.xa, p.perA);
    side(at, B.leaves, p.xb, p.perB);
    p.driver = at.driver;
    p.study = at.study;
    p.sample = at.sample;
    p.turns = at.turns;
    poses.push_back(std::move(p));
  }
  if (poses.empty())
    throw std::runtime_error("no sample of motion study " +
                             std::to_string(sids.front()) +
                             " could be measured");
  return 0;
}

// The bodies a measure over a motion reads, the worker's own copies when it
// runs off the frame.
void TakeSide(const motion::ChainBodies& from, bool copies,
              std::vector<Body>& to) {
  for (const Body& body : from.bodies) {
    Body nb = body;
    if (copies && !body.IsMesh())
      nb.shape = body.shape.DetachedUnlocated().LocatedLike(body.shape);
    to.push_back(std::move(nb));
  }
}

Taken MeasureClearance(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  t.unit = "mm";
  const std::vector<uint64_t> a = req::OccurrenceChain(m.at("a"), "a"),
                              b = req::OccurrenceChain(m.at("b"), "b");
  auto in = std::make_shared<ClearanceInputs>();
  in->mesh = m.value("mode", std::string("mesh")) == "mesh";
  // Off the frame, the worker gets its own copies: a boolean and an
  // extrema WRITE p-curves and triangulations into their arguments, and the
  // frame is drawing these bodies
  // (docs/inspect/README.md#query-booleans-are-non-destructive).
  in->copies = ctx.async;
  in->holdMs = TestHoldMs();
  if (!ctx.async)
    in->maxThreads = PosesCap();
  const std::vector<uint64_t> sids = StudiesOf(m);
  // A side that places no matter is its reference envelopes: a swept
  // volume, a hull (docs/requirements/README.md#pairs-of-occurrences).
  motion::ChainBodies sa, sb;
  if (sids.empty()) {
    sa.bodies = ui::OccurrenceChainVolume(state, a);
    sb.bodies = ui::OccurrenceChainVolume(state, b);
  } else {
    sa = SideBodies(state, a, /*volume=*/true);
    sb = SideBodies(state, b, /*volume=*/true);
  }
  TakeSide(sa, in->copies, in->A);
  TakeSide(sb, in->copies, in->B);
  if (in->A.empty() || in->B.empty())
    throw std::runtime_error("one side places no visible matter (hidden, or a "
                             "part with no bodies), so there is no gap");
  // A mesh body's triangles are its geometry: the kernel has no faces of it
  // to measure exactly.
  if (!in->mesh)
    for (const std::vector<Body>* side : {&in->A, &in->B})
      if (const std::string why = meshmeasure::ExactRefusal(*side);
          !why.empty())
        throw std::runtime_error(why);
  if (sids.empty()) {
    in->poses.push_back({});
  } else {
    // The smallest gap over the studies' samples: each body moved from
    // where it stands now to where the study put it.
    in->studyId = sids.front();
    in->overStudy = true;
    in->manyStudies = sids.size() > 1;
    if ((t.waitJob =
             StudyPoses(state, sa, sb, sids, ctx, in->poses, in->turns)))
      return t;
  }
  if (ctx.async) {
    t.work = [in](Taken& out, const std::atomic<bool>& cancel,
                  std::atomic<double>& fraction) {
      in->maxThreads = PosesCap();
      SmallestGap(*in, out, cancel, fraction);
    };
    return t;
  }
  std::atomic<bool> never{false};
  std::atomic<double> fraction{0.0};
  SmallestGap(*in, t, never, fraction);
  return t;
}

// An `interference` answer read as a contact's evidence.
void TakeContact(Taken& t, const json& r, const std::string& want) {
  const std::string st = r.value("state", std::string());
  t.pass = want == "not_clashing" ? st != "clash" && !st.empty() : st == want;
  t.detail = {{"state", st}};
  for (const char* k : {"volume_mm3", "distance", "press_fits"})
    if (r.contains(k))
      t.detail[k] = r.at(k);
}

Taken MeasureContact(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  // One id goes as a number, a chain as the path interference reads
  // (a bare string would be a name to it).
  const auto side = [&](const char* key) -> json {
    const std::vector<uint64_t> c = req::OccurrenceChain(m.at(key), key);
    return c.size() == 1 ? json(c.front()) : json(req::OccurrenceChainText(c));
  };
  json params{{"a", side("a")}, {"b", side("b")}};
  // One body of a side's part (docs/inspect/README.md#one-body-of-a-part).
  for (const char* key : {"a_body", "b_body"})
    if (m.contains(key))
      params[key] = m.at(key);
  const std::string want = m.at("expect").get<std::string>();
  // Off the frame, the boolean goes to a worker on deep copies, as a parked
  // `interference` call's does; a pair the meshes prove apart is answered
  // here, and anything the handler would refuse or answer otherwise is
  // asked on the frame below.
  if (ctx.async)
    if (auto named = PrepareNamedInterference(state, params)) {
      if (named->answered) {
        TakeContact(t, *named->answered, want);
        return t;
      }
      t.work = [compute = std::move(named->compute),
                want](Taken& out, const std::atomic<bool>&,
                      std::atomic<double>& fraction) {
        TakeContact(out, compute(), want);
        fraction.store(1.0);
      };
      return t;
    }
  TakeContact(t, Call(state, "interference", params), want);
  return t;
}

// A seal (docs/inspect/README.md#seals): the widest ring the contact of a
// and b closes round its axis, by its narrowest -- 0 when none closes -- at
// the worst sample of a motion study when one is named.
struct SealInputs {
  std::vector<Body> A, B;
  std::vector<ClearanceInputs::Pose> poses;
  bool copies = false, turns = false, overStudy = false, manyStudies = false;
  SealInputs() = default;
  SealInputs(const SealInputs&) = delete;
  SealInputs& operator=(const SealInputs&) = delete;
};

// A side's bodies where a pose puts them: placed copies when its bodies
// move apart (a flexible placement's parts), else the side as it is.
std::vector<Body> PosedSide(const std::vector<Body>& side,
                            const std::vector<glm::dmat4>& per) {
  std::vector<Body> out;
  if (per.empty())
    return out;
  out.reserve(side.size());
  for (size_t i = 0; i < side.size(); i++)
    out.push_back(PlacedBody(side[i], per[i]));
  return out;
}

// Where a reading over several studies was worst: the study and sample,
// and the driver value in its own unit.
void NoteWorstAt(json& detail, const ClearanceInputs::Pose& p, bool turns,
                 bool many) {
  if (turns)
    detail["worst_at_driver_deg"] = angles::ToDegrees(p.driver);
  else
    detail["worst_at_driver_mm"] = p.driver;
  if (many) {
    detail["worst_at_study"] = p.study;
    detail["worst_at_sample"] = p.sample;
  }
}

void SealOver(const SealInputs& in, Taken& t, const std::atomic<bool>& cancel,
              std::atomic<double>& fraction) {
  t.unit = "mm";
  double worst = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < in.poses.size(); i++) {
    const auto& p = in.poses[i];
    const std::vector<Body> pa = PosedSide(in.A, p.perA),
                            pb = PosedSide(in.B, p.perB);
    const auto r = Measure::Seal(
        p.perA.empty() ? in.A : pa, p.perA.empty() ? p.xa : glm::dmat4(1.0),
        p.perB.empty() ? in.B : pb, p.perB.empty() ? p.xb : glm::dmat4(1.0),
        720, 1e-3, &cancel);
    if (cancel.load())
      throw std::runtime_error("cancelled");
    // Nothing touching is no seal: a reading of 0, and why.
    const double v =
        r ? (r->rings.empty() ? 0.0 : r->rings[0].leastWidthMm) : 0.0;
    if (v < worst) {
      worst = v;
      t.detail = r ? SealJson(*r)
                   : json{{"sealed", false},
                          {"least_width_mm", 0.0},
                          {"why", r.error()}};
      if (in.overStudy)
        NoteWorstAt(t.detail, p, in.manyStudies ? p.turns : in.turns,
                    in.manyStudies);
    }
    fraction.store(static_cast<double>(i + 1) /
                   static_cast<double>(in.poses.size()));
  }
  if (in.overStudy)
    t.detail["samples"] = in.poses.size();
  t.value = worst;
}

Taken MeasureSeal(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  t.unit = "mm";
  const std::vector<uint64_t> a = req::OccurrenceChain(m.at("a"), "a"),
                              b = req::OccurrenceChain(m.at("b"), "b");
  auto in = std::make_shared<SealInputs>();
  in->copies = ctx.async;
  const std::vector<uint64_t> sids = StudiesOf(m);
  motion::ChainBodies sa, sb;
  if (sids.empty()) {
    sa.bodies = ui::OccurrenceChainBodies(state, a);
    sb.bodies = ui::OccurrenceChainBodies(state, b);
  } else {
    sa = SideBodies(state, a);
    sb = SideBodies(state, b);
  }
  TakeSide(sa, in->copies, in->A);
  TakeSide(sb, in->copies, in->B);
  if (in->A.empty() || in->B.empty())
    throw std::runtime_error("one side places no visible matter (hidden, or a "
                             "part with no bodies), so there is no seal");
  if (sids.empty()) {
    in->poses.push_back({});
  } else {
    in->overStudy = true;
    in->manyStudies = sids.size() > 1;
    if ((t.waitJob =
             StudyPoses(state, sa, sb, sids, ctx, in->poses, in->turns)))
      return t;
  }
  if (ctx.async) {
    t.work = [in](Taken& out, const std::atomic<bool>& cancel,
                  std::atomic<double>& fraction) {
      SealOver(*in, out, cancel, fraction);
    };
    return t;
  }
  std::atomic<bool> never{false};
  std::atomic<double> fraction{0.0};
  SealOver(*in, t, never, fraction);
  return t;
}

// An insertion (docs/inspect/README.md#insertion): a slid to its seat on b
// with no more travel under interference than its own press.
struct InsertionInputs {
  std::vector<Body> A, B;
  remote::InsertionCall call;
  InsertionInputs() = default;
  InsertionInputs(const InsertionInputs&) = delete;
  InsertionInputs& operator=(const InsertionInputs&) = delete;
};

void InsertionOver(const InsertionInputs& in, Taken& t,
                   const std::atomic<bool>& cancel,
                   std::atomic<double>& fraction) {
  const auto r = Measure::Insertion(in.A, glm::dmat4(1.0), in.B,
                                    glm::dmat4(1.0), in.call.point, in.call.dir,
                                    in.call.opt, &cancel, &fraction);
  if (cancel.load())
    throw std::runtime_error("cancelled");
  if (!r)
    throw std::runtime_error(r.error());
  t.pass = r->pass;
  t.detail = remote::InsertionJson(*r, in.call.axisFrom);
}

Taken MeasureInsertion(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const std::vector<uint64_t> a = req::OccurrenceChain(m.at("a"), "a"),
                              b = req::OccurrenceChain(m.at("b"), "b");
  auto in = std::make_shared<InsertionInputs>();
  in->call = remote::ReadInsertionCall(state, m, a, b);
  // A side with nothing to slide is refused by name: a frames-only part, a
  // hidden one (docs/inspect/README.md#insertion).
  for (const std::vector<uint64_t>& side : {a, b})
    if (const std::string why = remote::NoMatterWhy(state, side); !why.empty())
      throw std::runtime_error(why + ", so nothing slides");
  for (const auto& [chain, side] :
       {std::pair{&a, &in->A}, std::pair{&b, &in->B}})
    for (const Body& body : ui::OccurrenceChainBodies(state, *chain)) {
      Body nb = body;
      if (ctx.async)
        nb.shape = body.shape.DetachedUnlocated().LocatedLike(body.shape);
      side->push_back(std::move(nb));
    }
  if (in->A.empty() || in->B.empty())
    throw std::runtime_error("one side places no visible matter (hidden, or a "
                             "part with no bodies), so nothing slides");
  if (ctx.async) {
    t.work = [in](Taken& out, const std::atomic<bool>& cancel,
                  std::atomic<double>& fraction) {
      InsertionOver(*in, out, cancel, fraction);
    };
    return t;
  }
  std::atomic<bool> never{false};
  std::atomic<double> fraction{0.0};
  InsertionOver(*in, t, never, fraction);
  return t;
}

// An assembly sequence (docs/assemblies/README.md#assembly-sequences):
// every step goes home against everything placed before it.
Taken MeasureSequence(ui::AppState& state, const Ctx& ctx) {
  Taken t;
  auto check = remote::ReadSequenceCheck(state);
  const auto over = [check](Taken& out, const std::atomic<bool>& cancel,
                            std::atomic<double>& fraction) {
    json r = remote::RunSequenceCheck(*check, cancel, fraction);
    if (cancel.load())
      throw std::runtime_error("cancelled");
    out.pass = r.at("pass").get<bool>();
    out.detail = std::move(r);
  };
  if (ctx.async) {
    t.work = over;
    return t;
  }
  std::atomic<bool> never{false};
  std::atomic<double> fraction{0.0};
  over(t, never, fraction);
  return t;
}

Taken MeasureMass(ui::AppState& state, const json& m, bool mass) {
  Taken t;
  double volume = 0.0;
  std::optional<double> grams;
  const auto slot = ui::SlotIndexById(state, m.at("document").get<uint64_t>());
  if (slot && state.parts[*slot].kind == ui::DocKind::Part) {
    // A part through the function mass_properties answers with, on a const
    // Document, which a design sweep's point reads too.
    const Document* doc = ui::SlotDoc(state, *slot);
    if (doc == nullptr)
      throw std::runtime_error("the part is not loaded");
    const Measure::LaidUpBodies laid = ui::LaidUpOf(state, *doc);
    const Measure::DocumentMass dm = partmeasure::MassOf(*doc, &laid);
    volume = dm.volume;
    if (dm.massKnown)
      grams = dm.massG;
  } else {
    json params = json::object();
    if (state.document)
      params["part"] = m.at("document");
    const json r = Call(state, "mass_properties", params);
    const json& total = r.at("total");
    volume = total.at("volume_mm3").get<double>();
    if (total.contains("mass_g") && !total.at("mass_g").is_null())
      grams = total.at("mass_g").get<double>();
  }
  if (mass) {
    if (!grams)
      throw std::runtime_error("no mass: a body has no material density");
    t.value = *grams;
    t.unit = "g";
  } else {
    t.value = volume;
    t.unit = "mm3";
  }
  return t;
}

// mass, centre_of_mass and moment_of_inertia
// (docs/requirements/README.md#mass-budgets): the total's, a mass group's
// or a selection's, through mass_properties.
Taken MeasureMassShare(ui::AppState& state, const json& m,
                       const std::string& kind) {
  const bool selects = m.contains("group") || m.contains("occurrences") ||
                       m.contains("excluding");
  const auto slot = ui::SlotIndexById(state, m.at("document").get<uint64_t>());
  const bool assembly =
      slot && state.parts[*slot].kind == ui::DocKind::Assembly;
  if (selects && !assembly)
    throw std::runtime_error("a mass group or a selection of occurrences is "
                             "an assembly's; this document is a part");
  if (kind == "mass" && !selects)
    return MeasureMass(state, m, true);
  json params{{"part", m.at("document")}};
  for (const char* key : {"occurrences", "excluding"})
    if (m.contains(key))
      params[key] = m.at(key);
  const json r = Call(state, "mass_properties", params);
  json row = r.at("total");
  std::string what = "the total";
  if (m.contains("group")) {
    const uint64_t id = m.at("group").get<uint64_t>();
    bool found = false;
    for (const json& g : r.value("groups", json::array()))
      if (g.value("id", uint64_t{0}) == id) {
        row = g;
        found = true;
      }
    if (!found)
      throw std::runtime_error("mass group " + std::to_string(id) +
                               " is gone (get_mass_groups)");
    what = "mass group '" + row.value("name", std::string()) + "'";
  } else if (selects) {
    row = r.at("selection");
    what = "the selection";
  }
  Taken t;
  if (!row.contains("mass_g") || row.at("mass_g").is_null()) {
    std::string unknown;
    for (const json& u : row.value("unknown", json::array()))
      unknown += (unknown.empty() ? "" : "; ") + u.get<std::string>();
    throw std::runtime_error(
        "no mass for " + what + (unknown.empty() ? "" : " (" + unknown + ")") +
        (kind == "centre_of_mass"
             ? ": its centre would be a volume centroid, not a centre of mass"
             : ""));
  }
  if (kind == "mass") {
    t.value = row.at("mass_g").get<double>();
    t.unit = "g";
  } else if (kind == "centre_of_mass") {
    if (!row.contains("center_of_mass_mm"))
      throw std::runtime_error(what + " weighs nothing: it has no centre");
    const std::string axis = m.at("axis").get<std::string>();
    t.value = row.at("center_of_mass_mm")
                  .at(axis == "x"   ? 0
                      : axis == "y" ? 1
                                    : 2)
                  .get<double>();
    t.unit = "mm";
  } else {
    if (!row.contains("inertia_g_mm2"))
      throw std::runtime_error(
          what + " has no inertia: " +
          row.value("inertia_why", std::string("it "
                                               "weighs "
                                               "nothing")));
    const std::string axis = m.at("axis").get<std::string>();
    const int k = axis == "xx" ? 0 : axis == "yy" ? 1 : 2;
    // g mm2 to kg m2: a car's is millions of g mm2 per kg m2.
    t.value = row.at("inertia_g_mm2").at(k).at(k).get<double>() * 1e-9;
    t.unit = "kg m2";
  }
  return t;
}

// A part's own document, read where it is, without visiting its tab: what
// body_count and bbox measure (and a batch's `expect`, which must not move
// the caller's tab).
const Document& PartToMeasure(ui::AppState& state, const json& m) {
  const auto slot = ui::SlotIndexById(state, m.at("document").get<uint64_t>());
  const Document* doc = slot && state.parts[*slot].kind == ui::DocKind::Part
                            ? ui::SlotDoc(state, *slot)
                            : nullptr;
  if (doc == nullptr)
    throw std::runtime_error("document " + m.at("document").dump() +
                             " is not a loaded part");
  return *doc;
}

// body_count: the part's bodies, reference ones not counted.
Taken MeasureBodyCount(ui::AppState& state, const json& m) {
  Taken t;
  t.value =
      static_cast<double>(partmeasure::BodyCount(PartToMeasure(state, m)));
  t.unit = "bodies";
  return t;
}

// bbox: the part's measured box along one axis, as the digest's.
Taken MeasureBox(ui::AppState& state, const json& m) {
  Taken t;
  const glm::dvec3 size = partmeasure::BoxSize(PartToMeasure(state, m));
  const std::string axis = m.at("axis").get<std::string>();
  t.value = axis == "x" ? size.x : axis == "y" ? size.y : size.z;
  t.unit = "mm";
  return t;
}

Taken MeasureCheckFits(ui::AppState& state, const json& m) {
  Taken t;
  const json r = Call(state, "check_fits", json::object());
  const int failed = r.value("failed", 0),
            unverified = r.value("unverified", 0);
  // No fit judged is not a pass: "every fit holds" over none says nothing.
  if (r.value("fits", json::array()).empty())
    throw std::runtime_error("the assembly declares no fit to check (a fit "
                             "is a round mate whose two faces both carry a "
                             "tolerance)");
  t.pass =
      failed == 0 && (unverified == 0 || m.value("allow_unverified", false));
  t.detail = json::object();
  for (const char* k :
       {"status", "passed", "warned", "failed", "reported", "unverified"})
    if (r.contains(k))
      t.detail[k] = r.at(k);
  json bad = json::array();
  for (const json& f : r.value("fits", json::array()))
    if (f.value("status", std::string()) == "fail" ||
        f.value("status", std::string()) == "unverified")
      bad.push_back({{"mate", f.value("mate_name", std::string())},
                     {"status", f.at("status")},
                     {"reason", f.value("reason", std::string())}});
  if (!bad.empty())
    t.detail["findings"] = bad;
  return t;
}

Taken MeasureFitClass(ui::AppState& state, const json& m) {
  Taken t;
  const json r = Call(state, "check_fits", json::object());
  const uint64_t mate = m.at("mate").get<uint64_t>();
  for (const json& f : r.value("fits", json::array()))
    if (f.value("mate", uint64_t{0}) == mate) {
      const std::string kind = f.value("kind", std::string());
      const std::string st = f.value("status", std::string());
      t.pass = kind == m.at("class").get<std::string>() && st != "fail" &&
               st != "unverified";
      t.detail = {{"kind", kind}, {"status", st}};
      if (f.contains("reason"))
        t.detail["reason"] = f.at("reason");
      return t;
    }
  throw std::runtime_error("mate " + std::to_string(mate) +
                           " declares no fit: check_fits judges a round mate "
                           "whose two faces both carry a tolerance");
}

Taken MeasureCheckSeat(ui::AppState& state, const json& m) {
  Taken t;
  t.pass = true;
  const bool allowUnverified = m.value("allow_unverified", false);
  json rows = json::array();
  for (const json& occ : m.at("occurrences")) {
    const json r = Call(state, "check_seat", {{"occurrence", occ}});
    std::set<std::string> rings;
    json bad = json::array();
    for (const json& seat : r.value("seats", json::array())) {
      if (seat.contains("error") || !seat.contains("part"))
        bad.push_back("no seat for the " +
                      seat.value("ring", std::string("?")) + " ring");
      else
        rings.insert(seat.value("ring", std::string()));
    }
    if (rings != std::set<std::string>{"inner", "outer"})
      bad.push_back("both rings were not seated");
    for (const json& c : r.value("checks", json::array())) {
      const std::string st = c.value("status", std::string());
      if (st == "pass" || (st == "unverified" && allowUnverified))
        continue;
      bad.push_back(c.value("characteristic", std::string()) + " " + st +
                    (c.contains("reason")
                         ? ": " + c.at("reason").get<std::string>()
                         : std::string()));
    }
    if (!bad.empty())
      t.pass = false;
    json row{{"occurrence", occ},
             {"designation", r.value("designation", std::string())},
             {"status", r.value("status", std::string())}};
    if (!bad.empty())
      row["findings"] = bad;
    rows.push_back(std::move(row));
  }
  t.detail = {{"bearings", rows}};
  return t;
}

// The smallest bore of the listed bearings: each read off its own catalogue
// row through check_seat, which names the bearing an occurrence places, so a
// bearing swapped for another row is measured as the row it is now. Bounded
// at_least the shaft's own minimum, it says the bearings still take the
// shaft the design asks for: a bearing is a catalogue row and does not
// follow a variable, so a heavier load regenerates the shaft's minimum past
// it without anything else saying so.
Taken MeasureBearingBore(ui::AppState& state, const json& m) {
  Taken t;
  json rows = json::array();
  std::optional<double> smallest;
  for (const json& occ : m.at("occurrences")) {
    const json r = Call(state, "check_seat", {{"occurrence", occ}});
    const double d = r.at("d").get<double>();
    smallest = smallest ? std::min(*smallest, d) : d;
    rows.push_back({{"occurrence", occ},
                    {"designation", r.value("designation", std::string())},
                    {"d", d}});
  }
  t.value = *smallest;
  t.unit = "mm";
  t.detail = {{"bearings", rows}};
  return t;
}

// A section's area through the `section` RPC: the material the plane
// crosses, or the area that material rings (the floor inside a building's
// outer walls, which a listing quotes and a plan scale gets wrong without
// anything saying so).
Taken MeasureSectionArea(ui::AppState& state, const json& m) {
  Taken t;
  const auto slot = ui::SlotIndexById(state, m.at("document").get<uint64_t>());
  const Document* doc = slot ? ui::SlotDoc(state, *slot) : nullptr;
  if (doc == nullptr)
    throw std::runtime_error("the part is not loaded");
  const partmeasure::SectionReading r =
      partmeasure::SectionAreaMeasure(*doc, m);
  t.value = r.value;
  t.unit = "mm2";
  t.detail = r.detail;
  return t;
}

// stack_up: one method's min or max, or Monte Carlo's samples outside the
// limits in ppm, through the stack_up RPC
// (docs/requirements/README.md#tolerance-stacks).
Taken MeasureStackUp(ui::AppState& state, const json& m) {
  Taken t;
  json params = {{"terms", m.at("terms")}};
  for (const char* key : {"trials", "seed", "limits_mm"})
    if (m.contains(key))
      params[key] = m.at(key);
  const json r = Call(state, "stack_up", params);
  const std::string method = m.at("method").get<std::string>();
  const std::string quantity = m.at("quantity").get<std::string>();
  const json& answer = r.at(method);
  if (quantity == "outside_ppm") {
    t.value = answer.at("outside_ppm").get<double>();
    t.unit = "ppm";
  } else {
    // Monte Carlo's min and max are its ±3σ equivalents, as RSS's are.
    const char* key = method != "monte_carlo" ? quantity.c_str()
                      : quantity == "min"     ? "p0_135"
                                              : "p99_865";
    t.value = answer.at(key).get<double>();
    t.unit = "mm";
  }
  // The answer, less its terms: the measure states them.
  t.detail = json::object();
  for (const char* key :
       {"nominal", "worst_case", "rss", "monte_carlo", "limits_mm", "note"})
    if (r.contains(key))
      t.detail[key] = r.at(key);
  return t;
}

Taken MeasureCheckFasteners(ui::AppState& state, const json& m) {
  Taken t;
  const json r = Call(state, "check_fasteners", json::object());
  const json allow = m.value("allow", json::array());
  json unexpected = json::array(), allowed = json::array();
  std::vector<int64_t> used(allow.size(), 0);
  for (const json& f : r.value("findings", json::array())) {
    const std::string part = f.value("part", std::string());
    const std::string why = f.value("why", std::string());
    bool ok = false;
    for (size_t k = 0; k < allow.size() && !ok; k++) {
      const json& a = allow[k];
      if (a.contains("max") && used[k] >= a.at("max").get<int64_t>())
        continue; // this entry has allowed all it may
      const bool partOk = !a.contains("part") ||
                          part.starts_with(a.at("part").get<std::string>());
      const bool whyOk =
          !a.contains("why") ||
          why.find(a.at("why").get<std::string>()) != std::string::npos;
      if (partOk && whyOk) {
        ok = true;
        used[k]++;
      }
    }
    (ok ? allowed : unexpected).push_back(f);
  }
  const auto count = [](const json& v) -> int64_t {
    return v.is_array()    ? static_cast<int64_t>(v.size())
           : v.is_number() ? v.get<int64_t>()
                           : 0;
  };
  const int64_t examined = count(r.value("examined", json(0)));
  const int64_t skipped = count(r.value("skipped", json(0)));
  t.pass = examined > 0 && unexpected.empty() &&
           (skipped == 0 || m.value("allow_skipped", false));
  t.detail = {{"examined", examined}, {"skipped", skipped}};
  if (!unexpected.empty())
    t.detail["findings"] = unexpected;
  if (!allowed.empty())
    t.detail["allowed"] = allowed;
  if (examined == 0)
    t.detail["note"] = "no fastener was examined";
  return t;
}

// Every loaded bolt holds (docs/requirements/README.md#fasteners):
// check_fasteners {loads}, a study's solved first when the loads are read
// off one. No row failing, none unchecked unless allowed, and at least one
// bolt loaded.
Taken MeasureFasteners(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const json& loads = m.at("loads");
  if (loads.is_object())
    if ((t.waitJob = RunStudy(state, "run_study", "id",
                              loads.at("study").get<uint64_t>(), ctx)))
      return t;
  json params = {{"loads", loads}};
  if (m.contains("slip_friction"))
    params["slip_friction"] = m.at("slip_friction");
  const json r = Call(state, "check_fasteners", params);
  const json counts = r.value("rows", json::object());
  const int fail = counts.value("fail", 0);
  const int unchecked = counts.value("unchecked", 0);
  const json bolts = r.value("bolts", json::array());
  t.pass = !bolts.empty() && fail == 0 &&
           (unchecked == 0 || m.value("allow_unchecked", false));
  json failing = json::array(), open = json::array();
  for (const json& b : bolts)
    for (const json& row : b.value("rows", json::array())) {
      const std::string v = row.value("verdict", std::string());
      if (v == "pass")
        continue;
      json e = {{"occurrence", b.value("occurrence", 0)},
                {"part", b.value("part", std::string())},
                {"check", row.value("check", std::string())}};
      for (const char* k : {"value", "limit", "unit", "why", "layer", "plane"})
        if (row.contains(k))
          e[k] = row.at(k);
      (v == "fail" ? failing : open).push_back(std::move(e));
    }
  t.detail = {{"bolts", bolts.size()}, {"rows", counts}};
  for (const char* k : {"study", "load_case"})
    if (r.contains(k))
      t.detail[k] = r.at(k);
  if (!failing.empty())
    t.detail["failing"] = failing;
  if (!open.empty())
    t.detail["unchecked"] = open;
  if (bolts.empty())
    t.detail["note"] = "no bolt was loaded";
  return t;
}

// Every BOM row bought or made, with what makes it, through check_sources
// (docs/assemblies/README.md#part-sources). The failing rows are the detail.
Taken MeasureSourced(ui::AppState& state, const json& m) {
  Taken t;
  const json r = Call(state, "check_sources", {{"assembly", m.at("document")}});
  t.pass = r.value("ok", false);
  json failing = json::array();
  for (const json& row : r.value("rows", json::array()))
    if (!row.value("ok", false))
      failing.push_back({{"part", row.value("part", std::string())},
                         {"why", row.value("why", std::string())}});
  t.detail = {{"by_source", r.value("by_source", json::object())},
              {"rows", r.value("rows", json::array()).size()}};
  if (!failing.empty())
    t.detail["failing"] = failing;
  return t;
}

// Every part (or the listed ones) held to the ground
// (docs/requirements/README.md#attached). A ground the check refuses (none
// named and `fixed` in several pieces) throws, so the row is unresolved
// with the check's own words.
void TakeAttached(Taken& t, const json& r) {
  t.pass = r.value("ok", false);
  json findings = json::array();
  for (const json& piece : r.value("floating", json::array()))
    findings.push_back(piece.value("line", std::string()));
  t.detail = {{"checked", r.value("checked", 0)},
              {"held", r.value("held", 0)},
              {"ground", r.value("ground", json::array())}};
  if (!findings.empty())
    t.detail["findings"] = findings;
  if (!r.value("refused", json::array()).empty())
    t.detail["refused"] = r.at("refused");
}

// Off the frame (Ctx::async), the check's graph runs on the measure's
// worker over the copies taken here, as check_attachment's own job does.
Taken MeasureAttached(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  if (!ctx.async || !state.assembly) {
    json params = json::object();
    for (const char* key : {"ground", "occurrences"})
      if (m.contains(key))
        params[key] = m.at(key);
    TakeAttached(t, Call(state, "check_attachment", params));
    return t;
  }
  const auto refs = [&](const char* key) {
    std::vector<attach::LeafRef> out;
    if (!m.contains(key))
      return out;
    for (const json& e : m.at(key)) {
      attach::LeafRef r;
      if (e.is_number_unsigned())
        r.occurrence = e.get<uint64_t>();
      else if (e.is_string())
        r.path = e.get<std::string>();
      else
        throw std::runtime_error(std::string("attached `") + key +
                                 "`: an occurrence id or a path of names, "
                                 "not " +
                                 e.dump());
      out.push_back(std::move(r));
    }
    return out;
  };
  ui::AttachmentRun run =
      ui::PrepareActiveAttachment(state, refs("ground"), refs("occurrences"));
  t.work = [input = std::move(run.input)](Taken& out,
                                          const std::atomic<bool>& cancel,
                                          std::atomic<double>& fraction) {
    TakeAttached(
        out, remote::AttachmentJson(attach::Run(*input, &cancel, &fraction)));
  };
  return t;
}

Taken MeasureCheckLiterals(ui::AppState& state, const json& m) {
  Taken t;
  std::vector<uint64_t> parts;
  if (m.contains("document"))
    parts.push_back(m.at("document").get<uint64_t>());
  else if (m.contains("documents"))
    parts = m.at("documents").get<std::vector<uint64_t>>();
  else
    for (const ui::PartSlot& s : state.parts)
      if (s.kind == ui::DocKind::Part)
        parts.push_back(s.id);
  json rows = json::array();
  size_t found = 0;
  for (uint64_t id : parts) {
    const json r = Call(state, "check_literals", {{"part", id}});
    const size_t n = r.value("literals", json::array()).size() +
                     r.value("placements", json::array()).size();
    found += n;
    if (n > 0) {
      const auto slot = ui::SlotIndexById(state, id);
      rows.push_back(
          {{"part", slot ? state.parts[*slot].name : ""},
           {"literals", r.value("literals", json::array()).size()},
           {"placements", r.value("placements", json::array()).size()}});
    }
  }
  t.pass = found == 0;
  t.detail = {{"parts", parts.size()}};
  if (!rows.empty())
    t.detail["findings"] = rows;
  return t;
}

// A contact relation's follower over a study's run
// (docs/requirements/README.md#follower): one number of check_followers.
Taken MeasureFollower(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t sid = m.at("study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_motion_study", "study", sid, ctx)))
    return t;
  const uint64_t rid = m.at("relation").get<uint64_t>();
  const std::string q = m.at("quantity").get<std::string>();
  std::optional<double> speed, limit;
  if (m.contains("speed_rpm"))
    speed = m.at("speed_rpm").get<double>();
  if (m.contains("max_pressure_angle_deg"))
    limit = m.at("max_pressure_angle_deg").get<double>();
  const json all = CheckFollowers(state, sid, {rid}, speed, limit);
  const json& r = all.at("relations").at(0);
  const bool turn = r.contains("clash_deg");
  const std::string sfx = turn ? "_deg" : "_mm";
  const auto unitOf = [&](const std::string& want) {
    if ((want == "_deg") != turn)
      throw std::runtime_error("follower: relation " + std::to_string(rid) +
                               "'s follower " +
                               (turn ? "turns: its quantity is in degrees (" +
                                           q.substr(0, q.rfind('_')) + "_deg)"
                                     : "slides: its quantity is in mm (" +
                                           q.substr(0, q.rfind('_')) + "_mm)"));
  };
  t.detail = r;
  t.detail.erase("per_sample");
  if (q == "liftoff_rpm") {
    const json& l = r.at("gravity").at("liftoff_rpm");
    // Never leaving is a reading too: no speed loses it.
    t.value =
        l.is_null() ? std::numeric_limits<double>::max() : l.get<double>();
    if (!r.at("gravity").at("held").get<bool>())
      t.value = 0.0; // gravity pushes it off somewhere at any speed
    t.unit = "rpm";
  } else if (q == "drop_rpm") {
    const json& drops = r.at("gravity").at("drops");
    if (drops.empty())
      throw std::runtime_error("follower: relation " + std::to_string(rid) +
                               "'s cam has no drop");
    double worst = std::numeric_limits<double>::max();
    for (const json& d : drops)
      worst = std::min(worst, d.at("drop_rpm").get<double>());
    t.value = worst;
    t.unit = "rpm";
  } else if (q == "pressure_angle_deg") {
    t.value = r.at("pressure_angle").at("max_deg").get<double>();
    t.unit = "deg";
  } else if (q == "deviation_mm" || q == "deviation_deg") {
    unitOf(q.substr(q.rfind('_')));
    if (!r.contains("deviation" + sfx))
      throw std::runtime_error(
          "follower: relation " + std::to_string(rid) +
          "'s cam was not cut by a CamProfile: there is no designed motion "
          "to compare with");
    t.value = r.at("deviation" + sfx).get<double>();
    t.unit = turn ? "deg" : "mm";
  } else { // gap_mm | gap_deg: the worst a sample stands off or into it
    unitOf(q.substr(q.rfind('_')));
    t.value = std::max(r.at("gap" + sfx).get<double>(),
                       r.at("clash" + sfx).get<double>());
    t.unit = turn ? "deg" : "mm";
  }
  return t;
}

// What a mate carries in an assembly's reaction cases, the largest over
// them (docs/requirements/README.md#mate-reactions): mate_reactions' row
// for the mate in each case.
Taken MeasureMateReaction(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t mateId = m.at("mate").get<uint64_t>();
  const std::string q = m.at("quantity").get<std::string>();
  const AssemblyDocument* a = state.assembly.get();
  if (a == nullptr)
    throw std::runtime_error("mate_reaction measures an assembly");
  // A case standing at a motion study's sample reads its run: run first.
  for (const uint64_t cid : MateReactionCaseIds(m))
    if (const ReactionCase* c = a->FindReactionCaseById(cid);
        c != nullptr && c->motionStudy != 0 &&
        a->FindMotionStudyById(c->motionStudy) != nullptr &&
        !ui::CurrentMotionRun(state, *a, c->motionStudy))
      if ((t.waitJob = RunStudy(state, "run_motion_study", "study",
                                c->motionStudy, ctx)))
        return t;
  ReqMateReaction d{};
  d.mate = mateId;
  d.quantity = q;
  d.indeterminate = false;
  double worst = -1.0;
  for (const uint64_t cid : MateReactionCaseIds(m)) {
    const json r = Call(state, "mate_reactions", {{"case", cid}});
    const json* row = nullptr;
    for (const json& mr : r.at("poses").at(0).at("mates"))
      if (mr.at("mate").get<uint64_t>() == mateId)
        row = &mr;
    if (row == nullptr)
      throw std::runtime_error(
          "mate " + std::to_string(mateId) +
          " carries nothing the statics can know in reaction case " +
          std::to_string(cid) +
          " (suppressed, or between two fixed occurrences)");
    d.mate_name = row->at("name").get<std::string>();
    const auto mag = [](const json& v) {
      return std::hypot(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    };
    double v = 0.0;
    if (q == "force")
      v = row->at("force_magnitude_n").get<double>();
    else if (q == "shear")
      v = row->at("shear_n").get<double>();
    else if (q == "axial")
      v = std::abs(row->at("axial_n").get<double>());
    else if (q == "moment")
      v = row->at("moment_magnitude_n_mm").get<double>();
    else if (q == "bending")
      v = row->at("bending_n_mm").get<double>();
    else if (q == "torque")
      v = std::abs(row->at("torque_n_mm").get<double>());
    else { // hold
      if (!row->contains("held"))
        throw std::runtime_error("mate '" + d.mate_name +
                                 "' is not held in reaction case " +
                                 std::to_string(cid) +
                                 ": `hold` reads what a held mate carries "
                                 "along its free DOFs");
      v = mag(row->at("held").at("force_n"));
    }
    const bool shared = row->at("indeterminate").get<bool>();
    d.indeterminate = d.indeterminate || shared;
    d.cases.push_back(
        ReqMateReactionCase{.case_ = cid,
                            .name = a->FindReactionCaseById(cid) != nullptr
                                        ? a->FindReactionCaseById(cid)->name
                                        : std::string(),
                            .value = v,
                            .indeterminate = shared});
    if (v > worst) {
      worst = v;
      d.worst_case = cid;
    }
  }
  t.value = worst;
  t.unit = q == "moment" || q == "bending" || q == "torque" ? "N*mm" : "N";
  if (d.indeterminate)
    d.finding = "the mate shares a load with another (indeterminate): its "
                "share is the least-norm split, which the parts' "
                "stiffness may not follow";
  t.detail = remote::result::Encode(d);
  return t;
}

// A reading over a motion study's run, and one number of its curve
// (docs/requirements/README.md#motion-values): the study is run, or its
// result reused, then read by motion_value.
Taken MeasureMotionValue(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t sid = m.at("study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_motion_study", "study", sid, ctx)))
    return t;
  json p = {{"study", sid}};
  for (const char* k :
       {"reading", "readings", "expression", "unit", "against", "take", "at"})
    if (m.contains(k))
      p[k] = m.at(k);
  const json r = Call(state, "motion_value", p);
  t.value = r.at("value").get<double>();
  t.unit = r.at("unit").get<std::string>();
  // What a reader needs beside the number: where on the curve it was
  // taken, and what the curve spans. The curve itself is the RPC's.
  t.detail = json::object();
  for (const char* k : {"take", "at", "sample", "at_driver", "driver_unit",
                        "x_unit", "y_unit", "x_range", "y_range"})
    if (r.contains(k))
      t.detail[k] = r.at(k);
  t.detail["samples"] = r.at("samples").size();
  return t;
}

// The sharpest convex turn of a part's surface
// (docs/requirements/README.md#edge-radius).
Taken MeasureMinRadius(ui::AppState& state, const json& m) {
  Taken t;
  const partmeasure::RadiusReading r =
      partmeasure::MinRadius(PartToMeasure(state, m), m);
  t.value = r.value;
  t.unit = "mm";
  t.detail = r.detail;
  return t;
}

// How far a lies outside the volume b, through check_containment's own
// function (docs/requirements/README.md#inside-a-volume). Off the frame on a
// worker's copies, as a clearance is: the cut writes into its arguments.
struct ContainmentInputs {
  std::vector<Body> A, B;
  // Over a motion: each pose's placement of a and of b.
  std::vector<ClearanceInputs::Pose> poses;
  bool turns = false, manyStudies = false;
};

void ContainmentOf(const ContainmentInputs& in, Taken& t,
                   const std::atomic<bool>& cancel,
                   std::atomic<double>& fraction) {
  t.unit = "mm";
  if (in.poses.empty()) {
    const auto r = Measure::Containment(in.A, in.B, &cancel);
    if (!r)
      throw std::runtime_error("contained_in: " + r.error());
    t.value = r->protrusionMm;
    t.detail = ContainmentJson(*r);
    return;
  }
  // The worst reach outside the volume over the samples.
  double worst = -std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < in.poses.size(); i++) {
    const ClearanceInputs::Pose& p = in.poses[i];
    const auto place = [](const std::vector<Body>& side, const glm::dmat4& all,
                          const std::vector<glm::dmat4>& per) {
      std::vector<Body> out;
      for (size_t k = 0; k < side.size(); k++)
        out.push_back(PlacedBody(side[k], per.empty() ? all : per[k]));
      return out;
    };
    const auto r = Measure::Containment(place(in.A, p.xa, p.perA),
                                        place(in.B, p.xb, p.perB), &cancel);
    if (cancel.load())
      throw std::runtime_error("cancelled");
    if (!r)
      throw std::runtime_error("contained_in at sample " +
                               std::to_string(p.sample) + ": " + r.error());
    if (r->protrusionMm > worst) {
      worst = r->protrusionMm;
      t.detail = ContainmentJson(*r);
      NoteWorstAt(t.detail, p, in.manyStudies ? p.turns : in.turns,
                  in.manyStudies);
    }
    fraction.store(static_cast<double>(i + 1) /
                   static_cast<double>(in.poses.size()));
  }
  t.detail["samples"] = in.poses.size();
  t.value = worst;
}

Taken MeasureContainedIn(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  t.unit = "mm";
  auto in = std::make_shared<ContainmentInputs>();
  const std::vector<uint64_t> sids = StudiesOf(m);
  const std::vector<uint64_t> ca = req::OccurrenceChain(m.at("a"), "a"),
                              cb = req::OccurrenceChain(m.at("b"), "b");
  motion::ChainBodies sa, sb;
  // Either side may be an envelope: a reference part's hull or swept volume.
  if (sids.empty()) {
    sa.bodies = ui::OccurrenceChainVolume(state, ca);
    sb.bodies = ui::OccurrenceChainVolume(state, cb);
  } else {
    sa = SideBodies(state, ca, /*volume=*/true);
    sb = SideBodies(state, cb, /*volume=*/true);
  }
  TakeSide(sa, ctx.async, in->A);
  TakeSide(sb, ctx.async, in->B);
  if (in->A.empty() || in->B.empty())
    throw std::runtime_error("one side places no visible matter (hidden, or "
                             "a part with no bodies), so nothing is inside "
                             "anything");
  if (!sids.empty()) {
    in->manyStudies = sids.size() > 1;
    if ((t.waitJob =
             StudyPoses(state, sa, sb, sids, ctx, in->poses, in->turns)))
      return t;
  }
  if (ctx.async) {
    t.work = [in](Taken& out, const std::atomic<bool>& cancel,
                  std::atomic<double>& fraction) {
      ContainmentOf(*in, out, cancel, fraction);
      fraction.store(1.0);
    };
    return t;
  }
  std::atomic<bool> never{false};
  std::atomic<double> fraction{0.0};
  ContainmentOf(*in, t, never, fraction);
  return t;
}

// The least gap between what moves and what is around it over one or
// several motion studies (docs/requirements/README.md
// #nearest-approach-over-a-motion): motion_clearance's nearest pair. Nothing
// within within_mm reads within_mm, and says so: the gap is at least that.
Taken MeasureMotionClearance(ui::AppState& state, const json& m,
                             const Ctx& ctx) {
  Taken t;
  t.unit = "mm";
  const NearestCall call = ReadNearestCall(m, "study");
  std::vector<motion::StudyRun> runs;
  if ((t.waitJob = StudyRuns(state, call.studies, ctx, runs)))
    return t;
  auto in = std::make_shared<motion::NearestIn>();
  if (const auto ok = motion::PrepareNearest(
          *state.assembly, ui::PartResolverFor(state),
          ui::AssemblyResolverFor(state), runs, call.ask, ctx.async, *in);
      !ok)
    throw std::runtime_error(ok.error());
  const auto over = [in, call](Taken& out, const std::atomic<bool>& cancel,
                               std::atomic<double>& fraction) {
    const motion::NearestOut got = motion::Nearest(*in, cancel, fraction);
    if (cancel.load())
      throw std::runtime_error("cancelled");
    if (got.pairsScreened == 0)
      throw std::runtime_error(
          "nothing it names moves relative to what it is measured against "
          "over the studies, so no motion brings anything nearer");
    out.unit = "mm";
    out.detail = remote::Answer(NearestAnswerOf(call, *in, got));
    if (!got.pairs.empty() && got.pairs.front().clash) {
      out.pass = false;
      out.value.reset();
      return;
    }
    out.value = got.pairs.empty() ? in->withinMm : got.pairs.front().gapMm;
  };
  if (ctx.async) {
    t.work = over;
    return t;
  }
  std::atomic<bool> never{false};
  std::atomic<double> fraction{0.0};
  over(t, never, fraction);
  return t;
}

Taken MeasureLineOfSight(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const bool hasGroups =
      m.at("from").is_object() && m.at("from").contains("groups");
  t.unit = hasGroups ? "groups" : "lines";
  json callParams{
      {"from", m.at("from")}, {"to", m.at("to")}, {"expect", m.at("expect")}};
  for (const char* k : {"by", "ignore", "spacing_mm"})
    if (m.contains(k))
      callParams[k] = m.at(k);
  if (!m.contains("motion_study")) {
    const json ans = Call(state, "line_of_sight", callParams);
    t.value = static_cast<double>(ans.at("failing").get<size_t>());
    t.detail = ans;
    return t;
  }
  const uint64_t sid = m.at("motion_study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_motion_study", "study", sid, ctx)))
    return t;
  const motion::Result* res = ui::MotionResultFor(state, sid);
  if (!res)
    throw std::runtime_error("motion study " + std::to_string(sid) +
                             " has no result");
  const MotionStudy* study = state.assembly->FindMotionStudyById(sid);
  const bool turns = study && study->driverDof == MateDof::Rotation;
  size_t unsolved = 0;
  for (const motion::Sample& s : res->samples)
    if (!s.solved)
      unsolved++;
  if (unsolved > 0)
    throw std::runtime_error(std::to_string(unsolved) + " of " +
                             std::to_string(res->samples.size()) +
                             " samples of motion study " + std::to_string(sid) +
                             " did not solve, so the answer there is unknown");
  if (res->samples.empty())
    throw std::runtime_error("motion study " + std::to_string(sid) +
                             " has no samples");

  // Every pose resolved and sampled here, on the main thread, each scene
  // holding copies of the shapes (one per shape across the poses); cast on
  // a worker when the check runs off the frame, as other long requirement
  // measures are (docs/ui/long-operations.md).
  struct Poses {
    std::vector<std::shared_ptr<const PreparedLineOfSight>> prepared;
    std::vector<double> at;
  };
  auto poses = std::make_shared<Poses>();
  std::unordered_map<const void*, CADShape> copies;
  for (const motion::Sample& s : res->samples) {
    const AssemblyDocument posed = route::PosedAt(*state.assembly, s);
    poses->prepared.push_back(PrepareLineOfSight(
        state, posed, callParams, ctx.async ? &copies : nullptr));
    poses->at.push_back(s.value);
  }
  const auto worstOf =
      [poses, turns, unit = t.unit](Taken& out, const std::atomic<bool>* cancel,
                                    std::atomic<double>* fraction) {
        out.unit = unit;
        size_t worstFailing = 0;
        double worstAt = poses->at.front();
        json worstAns;
        bool haveWorst = false;
        for (size_t i = 0; i < poses->prepared.size(); i++) {
          if (cancel && cancel->load())
            throw std::runtime_error("cancelled");
          json ans = EvaluateLineOfSight(*poses->prepared[i]);
          const size_t failing = ans.at("failing").get<size_t>();
          if (!haveWorst || failing > worstFailing) {
            haveWorst = true;
            worstFailing = failing;
            worstAt = poses->at[i];
            worstAns = std::move(ans);
          }
          if (fraction)
            fraction->store(static_cast<double>(i + 1) /
                            static_cast<double>(poses->prepared.size()));
        }
        worstAns["samples"] = poses->prepared.size();
        if (turns)
          worstAns["worst_at_driver_deg"] = angles::ToDegrees(worstAt);
        else
          worstAns["worst_at_driver_mm"] = worstAt;
        out.value = static_cast<double>(worstFailing);
        out.detail = std::move(worstAns);
        out.sightOverlay = true;
      };
  if (ctx.async) {
    t.work = [worstOf](Taken& out, const std::atomic<bool>& cancel,
                       std::atomic<double>& fraction) {
      worstOf(out, &cancel, &fraction);
    };
    return t;
  }
  worstOf(t, nullptr, nullptr);
  UpdateSightOverlayFromAnswer(state, *state.assembly, t.detail);
  return t;
}

// The `route` measure `m`'s reading of route_report's answer `rep`.
void JudgeRoute(Taken& t, const json& m, const json& rep) {
  const json& row = rep.at("routes").at(0);
  std::vector<std::string> want;
  if (m.contains("checks"))
    for (const json& c : m.at("checks"))
      want.push_back(c.get<std::string>());
  bool pass = !row.contains("error");
  json findings = json::array(), checks = json::array();
  std::set<std::string> seen;
  for (const json& c : row.at("checks")) {
    const std::string name = c.at("name").get<std::string>();
    if (!want.empty() &&
        std::find(want.begin(), want.end(), name) == want.end())
      continue;
    seen.insert(name);
    checks.push_back(c);
    if (c.at("status") == "fail") {
      pass = false;
      findings.push_back(name + ": " + c.at("note").get<std::string>());
    }
  }
  for (const std::string& w : want)
    if (!seen.count(w)) {
      // a check the route does not make is not a pass
      pass = false;
      findings.push_back(w + ": route '" + row.at("name").get<std::string>() +
                         "' makes no such check" +
                         (w == "clearance" || w == "route_clearance"
                              ? std::string(" (give it clearance_mm)")
                          : w == "clip_spacing"
                              ? std::string(" (give it max_unsupported_mm)")
                          : w == "does_not_reach" || w == "length_change"
                              ? std::string(" (a hose's or cable's chain: "
                                            "fixed_length_mm, or a study)")
                              : std::string()));
    }
  if (row.contains("error"))
    findings.push_back(row.at("error"));
  t.pass = pass;
  t.detail = {{"route", row.at("name")}, {"checks", checks}};
  if (!findings.empty())
    t.detail["findings"] = findings;
  if (!pass && !findings.empty())
    t.detail["reason"] = findings.at(0);
  if (m.contains("study"))
    t.detail["study"] = m.at("study");
  if (m.contains("studies"))
    t.detail["studies"] = m.at("studies");
}

// A route's checks, where its parts stand or over a motion study
// (docs/requirements/README.md#route): route_report's answer for it, every
// check (or the listed ones) passing or unchecked.
Taken MeasureRoute(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  json params{{"route", m.at("route")}};
  if (m.contains("study")) {
    const uint64_t sid = m.at("study").get<uint64_t>();
    if ((t.waitJob = RunStudy(state, "run_motion_study", "study", sid, ctx)))
      return t;
    params["study"] = sid;
  }
  if (m.contains("studies")) {
    // over several (docs/requirements/README.md#over-several-studies):
    // each run current first, then route_report's worst over them all
    const std::vector<uint64_t> sids = StudiesOf(m, "study");
    for (uint64_t sid : sids)
      if ((t.waitJob = RunStudy(state, "run_motion_study", "study", sid, ctx)))
        return t;
    params["studies"] = sids;
  }
  if (m.contains("clearance_to"))
    params["clearance_to"] = m.at("clearance_to");
  // the test hold, where the measure runs
  const auto hold = [ms = TestHoldMs()](const std::atomic<bool>* cancel) {
    for (int waited = 0; waited < ms && !(cancel && cancel->load());
         waited += 10)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  };
  if (ctx.async) {
    // read here, solved and measured on the check's worker
    t.work = [report = RouteReportTask(state, params), m,
              hold](Taken& out, const std::atomic<bool>& cancel,
                    std::atomic<double>& fraction) {
      hold(&cancel);
      JudgeRoute(out, m, report(&cancel, &fraction));
    };
    return t;
  }
  hold(nullptr);
  JudgeRoute(t, m, RouteReportJson(state, params));
  return t;
}

Taken MeasureMotionClean(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t sid = m.at("study").get<uint64_t>();
  if ((t.waitJob = RunStudy(state, "run_motion_study", "study", sid, ctx)))
    return t;
  const motion::Result* res = ui::MotionResultFor(state, sid);
  if (!res)
    throw std::runtime_error("motion study " + std::to_string(sid) +
                             " has no result");
  if (!res->error.empty())
    throw std::runtime_error(res->error);
  // The findings, in the study's words: which pairs clash and from where,
  // which samples did not solve, where a branch jumped. A failed verdict
  // that names nothing sends the reader to re-run the study to find out.
  const MotionStudy* study = state.assembly->FindMotionStudyById(sid);
  const bool turns = study && study->driverDof == MateDof::Rotation;
  const auto driver = [turns](double v) {
    return turns ? std::format("{:.6g} deg", angles::ToDegrees(v))
                 : std::format("{:.6g} mm", v);
  };
  struct PairSeen {
    size_t samples = 0;
    double first = 0.0;
    bool rigid = false;
  };
  std::map<std::pair<std::string, std::string>, PairSeen> pairs;
  std::vector<double> unsolvedAt;
  json findings = json::array();
  size_t clashes = 0, unsolved = 0;
  for (const motion::Sample& s : res->samples) {
    clashes += s.clashes.size();
    if (!s.solved) {
      unsolved++;
      unsolvedAt.push_back(s.value);
    }
    for (const motion::Clash& c : s.clashes) {
      PairSeen& seen = pairs[std::minmax(c.aName, c.bName)];
      if (seen.samples++ == 0)
        seen.first = s.value;
      seen.rigid = seen.rigid || c.rigid;
    }
    if (s.branchJump)
      findings.push_back("'" + s.branchJump->name + "' jumped branch at " +
                         driver(s.branchJump->atValue));
  }
  for (const auto& [names, seen] : pairs)
    findings.push_back(
        "'" + names.first + "' clashes with '" + names.second + "' " +
        (seen.rigid ? std::string("(rigid to each other, a standing clash)")
                    : "at " + std::to_string(seen.samples) + " of " +
                          std::to_string(res->samples.size()) +
                          " samples, first at " + driver(seen.first)));
  if (!unsolvedAt.empty())
    findings.push_back(std::to_string(unsolvedAt.size()) +
                       " samples did not solve, first at " +
                       driver(unsolvedAt.front()));
  if (res->cancelled)
    findings.push_back("the run was cancelled");
  if (res->stoppedBy)
    findings.push_back(motion::LimitStopText(*res->stoppedBy, turns));
  // `whole_range` (docs/requirements/README.md#a-mates-whole-range): the
  // study must drive its driver over the driver's whole limit, so a clean
  // run proves the range the generator stated is reachable without a
  // clash. A range edited since, or a study that stops short, says so.
  bool covers = true;
  if (m.value("whole_range", false) && study) {
    std::string why;
    const Mate* d = assembly::MateAtPath(*state.assembly, study->driverPath,
                                         study->driverMate,
                                         ui::AssemblyResolverFor(state), &why);
    const RangedValue rv = turns ? RangedValue::Rotation : RangedValue::Offset;
    const std::optional<MateRange> r =
        d ? assembly::RangeOf(*d, rv) : std::nullopt;
    const double lo = std::min(study->from, study->to);
    const double hi = std::max(study->from, study->to);
    const double tol = turns ? 1e-9 : 1e-6;
    if (d == nullptr) {
      covers = false;
      findings.push_back("whole_range: " + why);
    } else if (!r) {
      covers = false;
      findings.push_back("whole_range: '" + d->name + "' has no " +
                         assembly::RangedValueName(rv) +
                         " range to cover (set one with set_mate)");
    } else if (lo > r->min + tol || hi < r->max - tol) {
      covers = false;
      findings.push_back("whole_range: the study drives '" + d->name +
                         "' over " + assembly::FormatRangedValue(rv, lo) +
                         " .. " + assembly::FormatRangedValue(rv, hi) +
                         ", not its whole range " +
                         assembly::FormatRangedValue(rv, r->min) + " .. " +
                         assembly::FormatRangedValue(rv, r->max));
    }
  }
  t.pass = res->clean && !res->cancelled && covers;
  t.detail = {{"samples", res->samples.size()},
              {"clashes", clashes},
              {"unsolved", unsolved},
              {"pairs_checked", res->pairsChecked}};
  if (!t.pass)
    t.detail["findings"] = findings;
  return t;
}

Taken MeasureCamVerify(ui::AppState& state, const json& m, const Ctx& ctx) {
  Taken t;
  const uint64_t setupId = m.at("setup").get<uint64_t>();
  if (ctx.async && state.job) {
    // The passes a verify reads, cut on the workers rather than on the
    // frame: this setup's and every other setup's (cam_verify posts them
    // all). Measured once none is owed.
    bool owed = false;
    for (const cam::Setup& s : state.job->GetSetups())
      if (s.id == setupId || !s.operations.empty())
        owed |= ui::QueueCamPassesFor(state, s);
    if (owed || ui::CamPassesBusy(state)) {
      t.waitCam = true;
      return t;
    }
  }
  json params{{"setup", setupId}};
  if (m.contains("resolution"))
    params["resolution"] = m.at("resolution");
  const json r = Call(state, "cam_verify", params);
  json problems = json::array();
  if (!r.value("ok", false))
    problems.push_back("not safe (a gouge, a crash, or out of travel)");
  if (!r.value("complete", false))
    problems.push_back("not complete (material left on the part)");
  if (r.value("cuts_nothing", false))
    problems.push_back("the program cuts nothing");
  for (const json& f : r.value("failed_ops", json::array()))
    problems.push_back(
        "operation " + f.value("op", json()).dump() +
        " produced no toolpath: " + f.value("error", std::string()));
  for (const json& th : r.value("threads", json::array()))
    if (!(th.value("judged", false) && th.value("in_band", false)))
      problems.push_back("thread " + th.value("designation", std::string()) +
                         " not judged in its band");
  for (const json& f : r.value("fits", json::array()))
    if (!f.value("in_band", false))
      problems.push_back(f.value("class", std::string()) +
                         " wall not cut in its band");
  const json allow = m.value("allow_uncut", json::array());
  for (const json& u : r.value("uncut", json::array())) {
    const std::string what = u.value("what", std::string());
    bool ok = false;
    for (const json& a : allow)
      ok = ok || (a.is_string() && what.starts_with(a.get<std::string>()));
    if (!ok)
      problems.push_back("not cut: " + what);
  }
  t.pass = problems.empty();
  t.detail = {{"ok", r.value("ok", false)},
              {"complete", r.value("complete", false)}};
  for (const char* k : {"max_gouge_mm", "max_leftover_mm", "resolution_mm"})
    if (r.contains(k))
      t.detail[k] = r.at(k);
  if (!problems.empty())
    t.detail["findings"] = problems;
  return t;
}

// An `expression` requirement's reading: the formula in its scope, and
// every identifier it read with its value then.
Taken MeasureExpression(ui::AppState& state, const req::Requirement& r) {
  Taken t;
  ExprScope scope;
  ScopeOf(state, r, scope);
  if (!scope.why.empty())
    throw std::runtime_error(scope.why);
  const req::ExpressionReading reading = req::EvaluateIn(
      r.measure.at("expression").get<std::string>(), scope.Table());
  if (!reading.value)
    throw std::runtime_error("'" +
                             r.measure.at("expression").get<std::string>() +
                             "': " + reading.error);
  t.value = reading.value;
  t.unit = r.measure.value("unit", std::string("mm"));
  t.detail = scope.detail;
  json inputs = json::object();
  for (const auto& [name, v] : reading.inputs)
    inputs[name] = v;
  t.detail["inputs"] = inputs;
  return t;
}

Taken MeasureOn(ui::AppState& state, const req::Requirement& r,
                const Ctx& ctx) {
  const std::string kind = r.Kind();
  const json& m = r.measure;
  if (kind == "expression")
    return MeasureExpression(state, r); // reads values, visits no tab
  if (kind == "check_literals") {
    if (m.contains("document"))
      Activate(state, r.Document());
    else if (m.contains("documents"))
      Activate(state, m.at("documents").at(0).get<uint64_t>());
    else
      ActivateFirstPart(state);
    return MeasureCheckLiterals(state, m);
  }
  Activate(state, r.Document());
  if (kind == "study_probe")
    return MeasureStudyProbe(state, m, ctx);
  if (kind == "flexure")
    return MeasureFlexure(state, m, ctx);
  if (kind == "study_result")
    return MeasureStudyResult(state, m, ctx);
  if (kind == "clearance")
    return MeasureClearance(state, m, ctx);
  if (kind == "contact")
    return MeasureContact(state, m, ctx);
  if (kind == "seal")
    return MeasureSeal(state, m, ctx);
  if (kind == "insertion")
    return MeasureInsertion(state, m, ctx);
  if (kind == "assembly_sequence")
    return MeasureSequence(state, ctx);
  if (kind == "mass" || kind == "centre_of_mass" || kind == "moment_of_inertia")
    return MeasureMassShare(state, m, kind);
  if (kind == "volume")
    return MeasureMass(state, m, false);
  if (kind == "body_count")
    return MeasureBodyCount(state, m);
  if (kind == "bbox")
    return MeasureBox(state, m);
  if (kind == "fit_class")
    return MeasureFitClass(state, m);
  if (kind == "check_fits")
    return MeasureCheckFits(state, m);
  if (kind == "check_seat")
    return MeasureCheckSeat(state, m);
  if (kind == "bearing_bore")
    return MeasureBearingBore(state, m);
  if (kind == "section_area")
    return MeasureSectionArea(state, m);
  if (kind == "stack_up")
    return MeasureStackUp(state, m);
  if (kind == "check_fasteners")
    return MeasureCheckFasteners(state, m);
  if (kind == "sourced")
    return MeasureSourced(state, m);
  if (kind == "attached")
    return MeasureAttached(state, m, ctx);
  if (kind == "fasteners")
    return MeasureFasteners(state, m, ctx);
  if (kind == "motion_clean")
    return MeasureMotionClean(state, m, ctx);
  if (kind == "follower")
    return MeasureFollower(state, m, ctx);
  if (kind == "route")
    return MeasureRoute(state, m, ctx);
  if (kind == "motion_value")
    return MeasureMotionValue(state, m, ctx);
  if (kind == "mate_reaction")
    return MeasureMateReaction(state, m, ctx);
  if (kind == "min_radius")
    return MeasureMinRadius(state, m);
  if (kind == "contained_in")
    return MeasureContainedIn(state, m, ctx);
  if (kind == "motion_clearance")
    return MeasureMotionClearance(state, m, ctx);
  if (kind == "line_of_sight")
    return MeasureLineOfSight(state, m, ctx);
  if (kind == "cam_verify")
    return MeasureCamVerify(state, m, ctx);
  if (kind == "reported")
    throw std::runtime_error(
        "a reported requirement is computed outside the app (report_evidence)");
  throw std::runtime_error("unknown measure kind '" + kind + "'");
}

std::string Now() {
  return std::format("{:%FT%TZ}", std::chrono::floor<std::chrono::seconds>(
                                      std::chrono::system_clock::now()));
}

// A reading judged against the requirement's bound, into `e`. Throws when
// the reading has no value or a bound expression does not evaluate.
void Judge(ui::AppState& state, const req::Requirement& r, const Taken& t,
           req::Evidence& e) {
  e.value = t.value;
  e.unit = t.unit;
  (void)RequirementDetailOf(r.Kind(), t.detail); // its struct holds it
  e.detail = t.detail;
  if (!r.IsNumeric()) {
    e.pass = t.pass;
    return;
  }
  // An exact clearance on two bodies that overlap: the gap is below zero by
  // a depth not measured, and no number stands in for it.
  const bool clash =
      !t.value && t.detail.is_object() && t.detail.value("clash", false);
  if (!t.value && !clash)
    throw std::runtime_error("the measure returned no value");
  const req::Bound& b = r.bound;
  double lim = b.value, lo = b.min, hi = b.max;
  // An expression requirement's bound reads the scope its formula reads;
  // every other bound reads the project's variables.
  ExprScope scope;
  if (r.Kind() == "expression") {
    ScopeOf(state, r, scope);
    if (!scope.why.empty())
      throw std::runtime_error(scope.why);
  }
  const auto side = [&](const std::string& text, const char* what) {
    if (r.Kind() != "expression")
      return Evaluate(state, text, {}, what);
    const req::ExpressionReading v = req::EvaluateIn(text, scope.Table());
    if (!v.value)
      throw std::runtime_error(std::string(what) + " '" + text +
                               "': " + v.error);
    return *v.value;
  };
  if (!b.value.expr.empty())
    lim = side(b.value.expr, "bound");
  if (!b.min.expr.empty())
    lo = side(b.min.expr, "bound min");
  if (!b.max.expr.empty())
    hi = side(b.max.expr, "bound max");
  if (b.kind == "within") {
    e.limitMin = lo;
    e.limitMax = hi;
  } else {
    e.limit = lim;
  }
  if (clash) {
    // Decided only where every negative gap gives one answer: at least a
    // gap of zero or more fails, at most one passes. A bound that lets an
    // overlap through (at_least -0.5) turns on the depth, which is unknown.
    if ((b.kind == "at_least" && lim >= 0.0) ||
        (b.kind == "within" && lo >= 0.0)) {
      e.pass = false;
      return;
    }
    if (b.kind == "at_most" && lim >= 0.0) {
      e.pass = true;
      return;
    }
    throw std::runtime_error(
        "the two overlap (" +
        std::format("{:.6g}", t.detail.value("overlap_volume_mm3", 0.0)) +
        " mm^3) by a depth that is not measured, and this bound allows "
        "some overlap, so it cannot be judged");
  }
  e.pass = req::Holds(b, *t.value, lim, lo, hi);
}

// A measure's worker (Taken::work), and what it measured for: the
// requirement, its revision and the input hash when its copies were taken.
// Owned by the check's run; destroying it stops and joins the worker.
struct Pending {
  uint64_t id = 0, revision = 0, hash = 0;
  Work work;
  Taken taken;
  std::string error;
  std::atomic<bool> cancel{false};
  std::atomic<bool> done{false}; // the worker sets it LAST
  std::atomic<double> fraction{0.0};
  std::thread thread;
  Pending() = default;
  Pending(const Pending&) = delete;
  Pending& operator=(const Pending&) = delete;
  ~Pending() {
    cancel.store(true);
    if (thread.joinable())
      thread.join();
  }
  void Start() {
    thread = std::thread([this] {
      ArmOccSignalHandlers();
      g_measuring.fetch_add(1);
      struct Done {
        ~Done() { g_measuring.fetch_sub(1); }
      } measuring;
      try {
        work(taken, cancel, fraction);
      } catch (const Standard_Failure& e) {
        error = std::string("the measure failed: ") +
                (e.GetMessageString() ? e.GetMessageString()
                                      : "OpenCASCADE failure");
      } catch (const std::exception& e) {
        error = e.what();
      }
      work = nullptr; // the copies go on the worker, not the frame
      done.store(true, std::memory_order_release);
    });
  }
};

// One requirement measured and its evidence written. Returns a job or a CAM
// wait instead when the measure has to wait for one, or the measure's
// worker when it asked for one (Ctx::async only).
struct StepOutcome {
  uint64_t waitJob = 0;
  bool waitCam = false;
  std::unique_ptr<Pending> work;
};

StepOutcome CheckOne(ui::AppState& state, req::Requirement& r, const Ctx& ctx) {
  req::Evidence e;
  e.taken = true;
  e.revision = r.revision;
  e.checkedAt = Now();
  std::string why;
  CurrentHash(state, r, why);
  if (!why.empty()) {
    e.error = why;
  } else {
    try {
      Taken t = MeasureOn(state, r, ctx);
      if (t.waitJob || t.waitCam)
        return {t.waitJob, t.waitCam, nullptr};
      if (t.work) {
        StepOutcome o;
        o.work = std::make_unique<Pending>();
        o.work->id = r.id;
        o.work->revision = r.revision;
        // What the copies are of: an edit while the worker measures moves
        // the hash, and the evidence reads stale rather than describing a
        // model nobody measured.
        o.work->hash = CurrentHash(state, r, why);
        o.work->work = std::move(t.work);
        return o;
      }
      Judge(state, r, t, e);
    } catch (const std::exception& ex) {
      e.error = ex.what();
      e.pass = false;
    }
  }
  // The hash of what was measured, taken AFTER measuring: a run settles
  // nothing the hash reads, and a reference that vanished reads 0.
  e.inputHash = CurrentHash(state, r, why);
  r.evidence = std::move(e);
  MarkRequirementsEdited(state);
  return {};
}

// A worker's reading, landed as its requirement's evidence. Nothing when the
// requirement was removed or edited meanwhile: the reading is about one
// that no longer exists. Returns whether it landed.
bool Land(ui::AppState& state, Pending& p) {
  req::Requirement* r = FindRequirement(state, p.id);
  if (r == nullptr || r->revision != p.revision)
    return false;
  req::Evidence e;
  e.taken = true;
  e.revision = p.revision;
  e.checkedAt = Now();
  if (!p.error.empty()) {
    e.error = p.error;
  } else {
    try {
      Judge(state, *r, p.taken, e);
    } catch (const std::exception& ex) {
      e.error = ex.what();
      e.pass = false;
    }
  }
  e.inputHash = p.hash;
  r->evidence = std::move(e);
  MarkRequirementsEdited(state);
  // A line of sight's failing lines onto the overlay, if they are still of
  // the model as it stands.
  std::string why;
  if (p.error.empty() && p.taken.sightOverlay && state.assembly &&
      p.hash == CurrentHash(state, *r, why))
    UpdateSightOverlayFromAnswer(state, *state.assembly, p.taken.detail);
  return true;
}

// The state the evidence alone says: what a row read before the values
// moved.
std::string EvidenceState(const req::Requirement& r) {
  const req::Evidence& e = r.evidence;
  if (!e.taken || e.revision != r.revision)
    return "unchecked";
  if (!e.error.empty())
    return "unresolved";
  return e.pass ? "pass" : "fail";
}

RequirementChange ChangeOfRow(const RequirementRow& row) {
  RequirementChange out;
  out.id = row.id;
  out.name = row.name;
  out.state = row.state;
  // A mutating call answers this row beside its own: what changed and how
  // it stands, the rest in list_requirements
  // (docs/scripting/rpc.md#what-a-response-carries).
  if (row.value) {
    out.bound = row.bound;
    out.value = row.value;
    out.unit = row.unit;
    out.limit = row.limit;
    out.limit_min = row.limit_min;
    out.limit_max = row.limit_max;
  }
  const bool awaitsScript = IsReportedKind(row.measure.value) &&
                            (row.state == "stale" || row.state == "unchecked");
  if (!awaitsScript)
    out.note = row.note;
  std::string finding;
  for (const std::string& line : req::FindingLines(Answer(row)))
    finding += (finding.empty() ? "" : "; ") + line;
  if (!finding.empty() && finding != row.note.value_or(""))
    out.finding = finding;
  return out;
}

// Every `expression` requirement whose input hash moved, measured in place
// (docs/requirements/README.md#expression): it costs microseconds, so it
// never waits for a Check. Answers the rows whose state that changed, in
// the shape a mutating call answers them: {id, name, state, value?, unit?,
// bound, limit?, note?, finding?}.
std::vector<RequirementChange> ChangedExpressions(ui::AppState& state) {
  std::vector<RequirementChange> changed;
  for (req::Requirement& r : state.requirements) {
    if (r.Kind() != "expression")
      continue;
    std::string why;
    const uint64_t hash = CurrentHash(state, r, why);
    const req::Evidence& e = r.evidence;
    if (e.taken && e.revision == r.revision && e.inputHash == hash &&
        (why.empty() || e.error == why))
      continue;
    const std::string before = EvidenceState(r);
    CheckOne(state, r, Ctx{});
    if (EvidenceState(r) == before)
      continue;
    changed.push_back(ChangeOfRow(RowOf(state, r)));
  }
  return changed;
}

json RefreshExpressions(ui::AppState& state) {
  return json(ChangedExpressions(state));
}

bool Current(ui::AppState& state, const req::Requirement& r) {
  std::string why;
  const uint64_t h = CurrentHash(state, r, why);
  const std::string st = req::StateOf(r, why, h);
  return st == "pass" || st == "fail";
}

receipt::Receipt ReceiptFor(const std::vector<RequirementRow>& rows) {
  receipt::Receipt rec;
  for (const RequirementRow& row : rows) {
    const std::string& st = row.state;
    const std::string kind = row.measure.value.value("kind", std::string());
    receipt::Oracle oracle{"designer/requirement/" + kind, "1"};
    receipt::Basis basis = receipt::Basis::Verified;
    if (kind == "reported") {
      const std::string by =
          row.reported ? row.reported->by
                       : row.measure.value.value("by", std::string("script"));
      const std::string ver = (row.reported && row.reported->version)
                                  ? *row.reported->version
                                  : std::string();
      oracle = receipt::Oracle{"script/" + by, ver};
      basis = receipt::Basis::Reported;
    }
    if (st == "pass" || st == "fail") {
      receipt::Claim c(row.name, oracle,
                       st == "pass" ? receipt::Verdict::Pass
                                    : receipt::Verdict::Fail);
      c.basis = basis;
      c.value = row.value;
      c.unit = row.unit.value_or(std::string());
      rec.Add(std::move(c));
    } else {
      receipt::Claim c(row.name, oracle, receipt::Verdict::Unverifiable);
      c.basis = basis;
      c.note = st + ": " + row.note.value_or(st);
      rec.Add(std::move(c));
    }
  }
  return rec;
}

// The log's line for every requirement a check was asked about that does
// not pass: its name, its state and its whole finding, the lines the panel
// shows under the row (req::FindingLines). A failing check read from the log
// says why, not just that.
void LogFindings(ui::AppState& state, const std::vector<uint64_t>& ids) {
  for (uint64_t id : ids) {
    const req::Requirement* r = FindRequirement(state, id);
    if (r == nullptr)
      continue;
    const json row = Row(state, *r);
    const std::vector<std::string> lines = req::FindingLines(row);
    if (lines.empty())
      continue;
    std::string text;
    for (const std::string& l : lines)
      text += (text.empty() ? "" : "; ") + l;
    LOG_WARN("requirement '{}' {}: {}", r->name,
             row.at("state").get<std::string>(), text);
  }
}

bool AnyStudyJobRunning(ui::AppState& state, uint64_t except) {
  for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(state))
    if (j.id != except &&
        (j.kind == "motion" || j.kind == "topo" || j.kind == "study" ||
         j.kind == "mesh" || j.kind == "check"))
      return true;
  return false;
}

// The measures whose worker reads only its own deep copies (taken on the
// main thread): any number of them may measure at once, and beside the
// main thread reading and measuring the model.
bool CopiesItsInputs(const std::string& kind) {
  return kind == "clearance" || kind == "seal" || kind == "insertion" ||
         kind == "contained_in" || kind == "contact" ||
         kind == "line_of_sight" || kind == "motion_clearance" ||
         kind == "route";
}

// The requirements a check may start while workers of the kinds above are
// still measuring: those that measure copies themselves, and those that
// read the model on the main thread and no other requirement's evidence
// (an `expression` reads variables). Any other kind waits for every worker
// to land: an `attached` or `assembly_sequence` worker reads the model's
// own shapes, and a kind not listed here has not been looked at.
bool BesideWorkers(const std::string& kind) {
  return CopiesItsInputs(kind) || kind == "contact" || kind == "motion_value" ||
         kind == "expression";
}

// How many measures a check runs at once. Each is one thread and some run
// booleans, so on a kernel that shares its error-handler lock it is half
// the machine (cad/KernelThreads.h); LOBOLE_SWEEP_THREADS=1 measures one at
// a time, as the check did before.
size_t CheckWorkers() {
  return cad::BooleanWorkers(parallel::MachineWorkers());
}

// The check as a job (docs/requirements/README.md#checking-is-a-job). Its
// `finish` steps through the requirements on the main thread, one a frame;
// it waits on the study jobs and CAM passes the measures start, and on the
// worker a measure hands its expensive half to (Pending), so the main
// thread only reads the model and writes evidence.
struct CheckRun {
  std::vector<uint64_t> ids;
  std::vector<uint64_t> asked; // ids and the current ones answered as they lie
  size_t next = 0;
  bool recompute = false;
  bool recomputeThis = false; // this requirement's first run, not its retry
  uint64_t waitJob = 0;
  bool waitCam = false;
  // The workers measuring now, each on its own copies: requirements started
  // before ids[next] and not landed yet (docs/requirements/README.md
  // #checking-is-a-job). Several at once only while each is a kind that
  // measures copies (BesideWorkers); joined before the run returns true or
  // when it is dropped.
  std::vector<std::unique_ptr<Pending>> pending;
  bool pendingShared = false; // a pending worker reads the model's shapes
  // The studies this run has re-run (recompute): run once, they are as
  // current for the next requirement over them as a re-run would make them.
  std::set<std::pair<uint64_t, uint64_t>> rerun; // {document, study}
  int returnTo = -1;
  bool busy = false;
  size_t checked = 0, reused = 0;
  // The line-of-sight rows settle their grazes on the same faces.
  std::shared_ptr<sight::FaceIntersectors> faces =
      sight::FaceIntersectors::Hold();
};

void Restore(ui::AppState& state, int slot) {
  if (slot >= 0 && static_cast<size_t>(slot) < state.parts.size() &&
      slot != state.activePart) {
    const bool framed = state.parts[slot].everFramed;
    state.parts[slot].everFramed = true;
    ui::SetActivePart(state, static_cast<size_t>(slot));
    state.parts[slot].everFramed = framed;
  }
}

bool StepCheck(ui::AppState& state, CheckRun& run, ui::BackgroundJob& job) {
  if (run.busy)
    return false; // a handler this step called reaped the registry
  run.busy = true;
  struct Unbusy {
    bool& b;
    ~Unbusy() { b = false; }
  } unbusy{run.busy};
  const double count = static_cast<double>(run.ids.size());
  if (!run.pending.empty()) {
    // Measures on their workers. Cancel is a request each reads between
    // its pieces; the job ends once every one has stopped, so nothing
    // outlives it. A finished worker's reading lands as it finishes, in
    // whatever order they finish: evidence is per requirement.
    const bool cancelled = job.cancel.load();
    if (cancelled)
      for (const auto& p : run.pending)
        if (!p->cancel.exchange(true))
          job.label = "Cancelling the requirements check";
    double running = 0.0;
    for (auto it = run.pending.begin(); it != run.pending.end();) {
      Pending& p = **it;
      if (!p.done.load(std::memory_order_acquire)) {
        running += std::clamp(p.fraction.load(), 0.0, 1.0);
        ++it;
        continue;
      }
      p.thread.join();
      if (!cancelled) {
        Land(state, p);
        run.checked++;
      }
      it = run.pending.erase(it);
    }
    if (run.pending.empty())
      run.pendingShared = false;
    job.fraction.store(
        (static_cast<double>(run.next - run.pending.size()) + running) / count);
    if (cancelled && !run.pending.empty())
      return false;
  }
  if (job.cancel.load()) {
    if (run.waitJob)
      ui::CancelBackgroundJobById(state, run.waitJob,
                                  job.cancelReason.empty() ? "cancel_study"
                                                           : job.cancelReason);
    Restore(state, run.returnTo);
    LogFindings(state, run.asked);
    return true;
  }
  if (run.waitJob) {
    if (ui::FindBackgroundJobById(state, run.waitJob))
      return false;
    const ui::FinishedJob* f = ui::FinishedJobById(state, run.waitJob);
    run.waitJob = 0;
    run.recomputeThis = false;
    if (f && f->outcome != "done" && run.next < run.ids.size()) {
      // The run failed or was cancelled: that is the evidence, not a
      // reason to start it again.
      if (req::Requirement* r = FindRequirement(state, run.ids[run.next])) {
        req::Evidence e;
        e.taken = true;
        e.revision = r->revision;
        e.checkedAt = Now();
        e.error = "its study " + f->outcome +
                  (f->error.empty() ? std::string() : ": " + f->error);
        std::string why;
        e.inputHash = CurrentHash(state, *r, why);
        r->evidence = std::move(e);
        MarkRequirementsEdited(state);
        run.checked++;
      }
      run.next++;
      run.recomputeThis = run.recompute;
      return false;
    }
  }
  if (run.waitCam) {
    if (ui::CamPassesBusy(state))
      return false;
    run.waitCam = false;
  }
  if (AnyStudyJobRunning(state, job.id))
    return false; // one run at a time: wait for whoever is running
  while (run.next < run.ids.size()) {
    req::Requirement* r = FindRequirement(state, run.ids[run.next]);
    if (r == nullptr || (!run.recompute && Current(state, *r))) {
      run.reused += r ? 1 : 0;
      run.next++;
      run.recomputeThis = run.recompute;
      continue;
    }
    // Beside workers still measuring, only a requirement that cannot
    // meet them: they hold copies, it reads the model (or copies its own),
    // and no worker of theirs reads the model's shapes. Anything else
    // waits for them to land.
    if (!run.pending.empty() &&
        (run.pendingShared || !BesideWorkers(r->Kind()) ||
         run.pending.size() >= CheckWorkers()))
      return false;
    job.label = "Checking '" + r->name + "' (" + std::to_string(run.next + 1) +
                " of " + std::to_string(run.ids.size()) + ")";
    job.fraction.store(static_cast<double>(run.next) / count);
    const json& m = r->measure;
    const std::pair<uint64_t, uint64_t> study{
        r->Document(), m.contains("study") ? m.at("study").get<uint64_t>()
                       : m.contains("motion_study")
                           ? m.at("motion_study").get<uint64_t>()
                           : 0};
    const bool recompute =
        run.recomputeThis && (study.second == 0 || !run.rerun.contains(study));
    if (run.recomputeThis && study.second != 0)
      run.rerun.insert(study);
    StepOutcome o = CheckOne(state, *r, Ctx{true, recompute});
    if (o.waitJob || o.waitCam) {
      run.waitJob = o.waitJob;
      run.waitCam = o.waitCam;
      return false;
    }
    if (o.work) {
      o.work->Start();
      run.pendingShared = run.pendingShared || !CopiesItsInputs(r->Kind());
      run.pending.push_back(std::move(o.work));
      run.next++;
      run.recomputeThis = run.recompute;
      return false;
    }
    run.checked++;
    run.next++;
    run.recomputeThis = run.recompute;
    return false; // one measured requirement per frame
  }
  if (!run.pending.empty())
    return false; // the last of them still measuring
  Restore(state, run.returnTo);
  LogFindings(state, run.asked);
  job.fraction.store(1.0);
  return true;
}

std::shared_ptr<CheckRun> StartCheck(ui::AppState& state,
                                     std::vector<uint64_t> ids,
                                     std::vector<uint64_t> asked,
                                     bool recompute, uint64_t owner,
                                     uint64_t* jobId) {
  auto run = std::make_shared<CheckRun>();
  run->ids = std::move(ids);
  run->asked = std::move(asked);
  run->recompute = recompute;
  run->recomputeThis = recompute;
  run->returnTo = state.activePart;
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = kJobKind;
  job->label = "Checking requirements";
  job->cancellable = true;
  job->owner = owner;
  job->started = std::chrono::steady_clock::now();
  job->fraction.store(0.0);
  ui::BackgroundJob* raw = job.get();
  job->finish = [run, raw](ui::AppState& s) {
    return StepCheck(s, *run, *raw);
  };
  // No thread of the registry's: `finish` is the job, and the workers it
  // starts are the run's (CheckRun::pending), joined before it returns true
  // or when the run is dropped.
  job->done.store(true);
  *jobId = ui::StartBackgroundJob(state, std::move(job)).id;
  return run;
}

// A synchronous check_requirements, parked on the check's job
// (ParkRequirementsRequest): answered, as the synchronous form answers,
// once the job is reaped.
class CheckWait : public Parking {
public:
  CheckWait(uint64_t job, std::shared_ptr<CheckRun> run,
            std::vector<uint64_t> ids)
      : m_job(job), m_run(std::move(run)), m_ids(std::move(ids)) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    if (ui::FindBackgroundJobById(state, m_job))
      return Next::Wait;
    // Read as the handler reads them, so the server finds no unknown key.
    if (p.contains("ids"))
      (void)p.at("ids");
    (void)p.value("recompute", false);
    (void)p.value("async", false);
    (void)p.value("outlive_client", false);
    (void)p.value("detail", false);
    const ui::FinishedJob* f = ui::FinishedJobById(state, m_job);
    if (f && f->outcome != "done")
      throw std::runtime_error(
          "the requirements check (job " + std::to_string(m_job) + ") " +
          f->outcome +
          (f->cancelReason.empty() ? std::string()
                                   : " (" + f->cancelReason + ")") +
          (f->error.empty() ? std::string() : ": " + f->error) +
          "; what it measured before is kept (list_requirements)");
    RequirementsCheck out =
        CheckOf(RowsOf(state, &m_ids, p.value("detail", false)));
    out.checked = m_run->checked;
    const size_t waitScript = out.needs_script ? out.needs_script->size() : 0;
    out.reused =
        m_ids.size() - std::min(m_ids.size(), m_run->checked + waitScript);
    out.receipt = ReceiptOf(ReceiptFor(out.requirements));
    answer = Answer(out);
    return Next::Answer;
  }

private:
  uint64_t m_job;
  std::shared_ptr<CheckRun> m_run;
  std::vector<uint64_t> m_ids;
};

// ---- Clearance assertions, as requirements
// ------------------------------------

AssemblyDocument& RequireAssembly(ui::AppState& state) {
  if (!state.assembly)
    throw std::runtime_error(
        "declared clearances live on an ASSEMBLY — switch tabs with "
        "set_active_part (see list_parts)");
  return *state.assembly;
}

uint64_t ActiveSlotId(const ui::AppState& state) {
  return state.activePart >= 0 &&
                 static_cast<size_t>(state.activePart) < state.parts.size()
             ? state.parts[state.activePart].id
             : 0;
}

bool IsAssertionOf(const req::Requirement& r, uint64_t asmId) {
  return r.Kind() == "clearance" && r.Document() == asmId &&
         !r.measure.contains("motion_study") && r.bound.kind == "at_least" &&
         r.bound.value.expr.empty();
}

// An occurrence as the measure names it: an id, or an id chain.
std::variant<uint64_t, std::string> OccurrenceOf(const json& v) {
  if (v.is_string())
    return v.get<std::string>();
  return v.get<uint64_t>();
}

AssertionRow AssertionRowOf(ui::AppState& state, const req::Requirement& r) {
  std::string why;
  const uint64_t hash = CurrentHash(state, r, why);
  const std::string st = req::StateOf(r, why, hash);
  const std::string standing = st == "pass"         ? "holds"
                               : st == "fail"       ? "violated"
                               : st == "unresolved" ? "unverifiable"
                               : st == "stale"      ? "stale"
                                                    : "never";
  AssertionRow j;
  j.id = r.id;
  j.name = r.name;
  j.a = OccurrenceOf(r.measure.at("a"));
  j.b = OccurrenceOf(r.measure.at("b"));
  j.min_mm = r.bound.value;
  j.mode = r.measure.value("mode", std::string("mesh"));
  j.standing = standing;
  if (!r.source.empty())
    j.why = r.source;
  if (r.evidence.taken && r.evidence.revision == r.revision) {
    j.measured_mm = r.evidence.value;
    j.last_verdict = !r.evidence.error.empty() ? "unverifiable"
                     : r.evidence.pass         ? "holds"
                                               : "violated";
  }
  const std::string note = NoteFor(r, st, why);
  if (!note.empty() && standing != "holds" && standing != "violated")
    j.note = note;
  return j;
}

// A `document` written as a tab's NAME is refused like any wrong type (an id
// is what a requirement keeps: a name repoints silently on a rename), but
// when the name is an open tab the refusal says which id that is, so the fix
// is one copy rather than a trip to list_parts.
void RefuseDocumentByName(const ui::AppState& state, const json& measure) {
  if (!measure.is_object() || !measure.contains("document") ||
      !measure.at("document").is_string())
    return;
  const std::string name = measure.at("document").get<std::string>();
  for (const auto& slot : state.parts)
    if (slot.name == name)
      throw std::runtime_error(
          "`measure.document` is the id of the document it measures, not "
          "its name: '" +
          name + "' is document " + std::to_string(slot.id) +
          " (a name repoints silently on a rename)");
}

RequirementRow AddRequirement(ui::AppState& state, req::Requirement r) {
  RefuseDocumentByName(state, r.measure);
  if (r.Kind() == "line_of_sight" && r.measure.is_object()) {
    if (const auto slot = DocSlot(state, r.Document(), "assembly", nullptr)) {
      if (const AssemblyDocument* a = ui::SlotAssembly(state, *slot))
        r.measure = CanonicalizeLineOfSightMeasure(state, *a, r.measure);
    }
  }
  req::Validate(r.measure, r.bound);
  RefuseUnresolvable(state, r);
  r.id = state.nextRequirementId++;
  r.revision = 1;
  r.evidence = {};
  state.requirements.push_back(std::move(r));
  MarkRequirementsEdited(state);
  RefreshExpressions(state); // an expression is measured as it is stated
  return RowOf(state, state.requirements.back());
}

// ---- The design sweep (docs/requirements/README.md#design-sweep) ----------

constexpr const char* kSweepKind = "design_sweep";
constexpr const char* kOptimizeKind = "optimize";

struct PlannedVar {
  std::string name;
  uint64_t part = 0;
  double value = 0.0;
  bool discrete = false;
  double min = 0.0, max = 0.0;
  std::vector<double> values;
};

struct PlannedModel {
  std::vector<size_t> slots;
  std::vector<req::Requirement> measured;
  std::vector<sweep::StudyMeasure> studies;
  std::vector<SweepStudyRequirement> studyRows;
  std::vector<sweep::MotionMeasure> motions;
  std::vector<SweepMotionRequirement> motionRows;
  std::vector<uint64_t> activeAssemblies;
  std::vector<SweepNotSwept> notSwept;
  double studyEstimateS = 0.0;
  double motionEstimateS = 0.0;
};

// What design_sweep runs, checked before anything starts: the variables and
// their ranges, the parts/assemblies copied, the requirements measured at
// every point, and those it does not, with why.
struct SweepPlan {
  sweep::Spec spec;
  PlannedModel model;
  double studyBudgetS = 0.0;
  double motionBudgetS = 0.0;
  size_t planned = 0, cap = sweep::kDefaultMaxPoints;
  std::vector<SweepVariable> variables;
};

struct OptimizePlan {
  optimize::Spec spec;
  PlannedModel model;
  bool apply = false;
  std::vector<OptimizeVariable> variables;
};

// A finished sweep: its answer, or why it failed.
struct KeptSweepAnswer {
  std::optional<DesignSweepAnswer> answer;
  std::string error;
};

struct KeptOptimizeAnswer {
  std::optional<OptimizeAnswer> answer;
  std::string error;
};

// The sweeps kept in memory: their answers by job, newest last.
struct SweepStore {
  std::deque<std::pair<uint64_t, KeptSweepAnswer>> answers;
  uint64_t last = 0;
};
SweepStore& Sweeps() {
  static SweepStore store;
  return store;
}

struct OptimizeStore {
  std::deque<std::pair<uint64_t, KeptOptimizeAnswer>> answers;
  uint64_t last = 0;
};
OptimizeStore& Optimizes() {
  static OptimizeStore store;
  return store;
}

// The studies sweeps solved this session, by their run's input hash: a
// rerun of a sweep answers each point it already solved from here.
std::shared_ptr<sweep::StudyCache> SweepStudyCache() {
  static auto cache = std::make_shared<sweep::StudyCache>();
  return cache;
}

std::shared_ptr<sweep::MotionCache> SweepMotionCache() {
  static auto cache = std::make_shared<sweep::MotionCache>();
  return cache;
}

void KeepSweep(uint64_t job, KeptSweepAnswer answer) {
  SweepStore& s = Sweeps();
  s.answers.emplace_back(job, std::move(answer));
  while (s.answers.size() > 8)
    s.answers.pop_front();
  s.last = job;
}

void KeepOptimize(uint64_t job, KeptOptimizeAnswer answer) {
  OptimizeStore& s = Optimizes();
  s.answers.emplace_back(job, std::move(answer));
  while (s.answers.size() > 8)
    s.answers.pop_front();
  s.last = job;
}

std::atomic<int> g_testSweepHoldMs{-1};
int TestSweepHoldMs() {
  int ms = g_testSweepHoldMs.load();
  if (ms < 0) {
    const char* env = std::getenv("LOBOLE_TEST_SWEEP_MS");
    ms = env ? std::max(0, std::atoi(env)) : 0;
    g_testSweepHoldMs.store(ms);
  }
  return ms;
}

// The project variables a variable reaches: itself and every one whose
// expression reads it, directly or through others.
std::set<std::string> Reached(const std::vector<Parameter>& params,
                              const std::string& name) {
  std::set<std::string> out{name};
  for (bool grew = true; grew;) {
    grew = false;
    for (const Parameter& p : params) {
      if (out.contains(p.name))
        continue;
      for (const std::string& d : req::IdentifiersOf(p.expression))
        if (out.contains(d)) {
          out.insert(p.name);
          grew = true;
          break;
        }
    }
  }
  return out;
}

// Whether part `doc` reads any of `names` -- its variables or features --
// where they mean the project's (no local one of the name shadows it), or,
// `local`, its own.
bool PartReads(Document& doc, const std::set<std::string>& names, bool local) {
  for (const std::string& n : names) {
    if (!local && doc.FindParameter(n) != nullptr)
      continue;
    if (!doc.FindParameterReferences(n).empty())
      return true;
  }
  return false;
}

bool AssemblyReads(AssemblyDocument& doc, const std::set<std::string>& names) {
  bool reads = false;
  doc.VisitExprs([&](const std::string&, const ExprSlot& slot) {
    if (reads || !slot.Bound())
      return;
    for (const std::string& id : req::IdentifiersOf(slot.Expr()))
      if (names.contains(id)) {
        reads = true;
        return;
      }
  });
  return reads;
}

double SweepEnd(const json& v, const SymbolTable& scope,
                const std::string& what) {
  double out = 0.0;
  if (v.is_number()) {
    out = v.get<double>();
  } else if (v.is_string()) {
    const auto r =
        ExpressionEngine::Default().EvaluateText(v.get<std::string>(), scope);
    if (!r)
      throw std::runtime_error(what + " '" + v.get<std::string>() +
                               "': " + r.error().message);
    out = *r;
  } else {
    throw std::runtime_error(what +
                             " is a number or an expression in the "
                             "variable's base units (mm, degrees), not " +
                             v.dump());
  }
  if (!std::isfinite(out))
    throw std::runtime_error(what + " is not a finite number");
  return out;
}

struct ResolvedVarScope {
  uint64_t part = 0;
  const SymbolTable* scope = nullptr;
  double value = 0.0;
};

std::string VariablesInScopeList(ui::AppState& state) {
  std::vector<std::string> v;
  for (const Parameter& q : state.projectParameters)
    v.push_back(q.name);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (const Document* d = ui::SlotDoc(state, i))
      for (const Parameter& q : d->GetParameters())
        v.push_back(q.name + " (part " + std::to_string(state.parts[i].id) +
                    ", '" + state.parts[i].name + "')");
  return KnownList(v, 40);
}

ResolvedVarScope ResolveSweepVariableScope(ui::AppState& state,
                                           const std::string& name,
                                           const json* scope) {
  Document* active = state.document.get();
  const uint64_t activeId =
      state.activePart >= 0 &&
              static_cast<size_t>(state.activePart) < state.parts.size()
          ? state.parts[state.activePart].id
          : 0;
  const Parameter* proj = ui::FindProjectParameter(state, name);
  const auto local = [&](uint64_t partId) -> ResolvedVarScope {
    const auto slot = ui::SlotIndexById(state, partId);
    Document* d = slot && state.parts[*slot].kind == ui::DocKind::Part
                      ? ui::SlotDoc(state, *slot)
                      : nullptr;
    if (d == nullptr)
      throw std::runtime_error("variable '" + name + "': part " +
                               std::to_string(partId) + " is not a part (" +
                               DocumentCandidates(state) + ")");
    const Parameter* q = d->FindParameter(name);
    if (q == nullptr)
      throw std::runtime_error(
          "part '" + state.parts[*slot].name + "' has no variable '" + name +
          "'; variables in scope: " + VariablesInScopeList(state));
    return {partId, &d->Symbols(), q->value};
  };
  if (scope == nullptr) {
    if (proj)
      return {0, &state.projectSymbols, proj->value};
    if (active && active->FindParameter(name))
      return local(activeId);
    throw std::runtime_error(
        "no variable '" + name +
        "'; variables in scope: " + VariablesInScopeList(state));
  }
  if (scope->is_string() && scope->get<std::string>() == "project") {
    if (!proj)
      throw std::runtime_error(
          "no project variable '" + name +
          "'; variables in scope: " + VariablesInScopeList(state));
    return {0, &state.projectSymbols, proj->value};
  }
  if (scope->is_string() && scope->get<std::string>() == "part") {
    if (!active)
      throw std::runtime_error("variable '" + name +
                               "': scope \"part\" is the active part's, and "
                               "the active tab is not a part; give the "
                               "part's id as `scope`");
    return local(activeId);
  }
  if (scope->is_number_integer() && scope->get<int64_t>() >= 0)
    return local(scope->get<uint64_t>());
  throw std::runtime_error("variable '" + name +
                           "': `scope` is \"project\", \"part\" (the active "
                           "part's) or a part's id, not " +
                           scope->dump());
}

PlannedModel PlanModelEffects(ui::AppState& state, const RpcParams& p,
                              const std::vector<PlannedVar>& vars) {
  PlannedModel plan;
  std::vector<std::set<std::string>> reach;
  for (const PlannedVar& v : vars)
    reach.push_back(v.part == 0 ? Reached(state.projectParameters, v.name)
                                : std::set<std::string>{v.name});

  const auto reqReads = [&](const req::Requirement& r, size_t k) {
    const PlannedVar& v = vars[k];
    const bool partScope =
        r.Kind() == "expression" && r.measure.contains("document");
    if (v.part != 0 && (!partScope || r.Document() != v.part))
      return false;
    if (v.part == 0 && partScope) {
      const auto slot = ui::SlotIndexById(state, r.Document());
      const Document* d = slot ? ui::SlotDoc(state, *slot) : nullptr;
      if (d && d->FindParameter(v.name))
        return false;
    }
    for (const std::string& n : reach[k])
      if (req::ReadsName(r, n))
        return true;
    return false;
  };

  std::set<size_t> slots;
  if (p.contains("documents")) {
    const json& ds = p.at("documents");
    if (!ds.is_array() || ds.empty())
      throw std::runtime_error("`documents` is a non-empty list of part ids "
                               "(list_parts)");
    for (const json& id : ds) {
      std::string why;
      if (!id.is_number_integer() || id.get<int64_t>() < 0)
        throw std::runtime_error("`documents` lists part ids (list_parts), "
                                 "not " +
                                 id.dump());
      const auto slot = DocSlot(state, id.get<uint64_t>(), "part", &why);
      if (!slot)
        throw std::runtime_error("documents: " + why +
                                 ". Documents: " + DocumentCandidates(state));
      slots.insert(*slot);
    }
  } else {
    for (size_t i = 0; i < state.parts.size(); i++) {
      if (state.parts[i].kind != ui::DocKind::Part)
        continue;
      Document* d = ui::SlotDoc(state, i);
      if (d == nullptr)
        continue;
      for (size_t k = 0; k < vars.size(); k++) {
        const PlannedVar& v = vars[k];
        const bool reads = v.part != 0 ? v.part == state.parts[i].id
                                       : PartReads(*d, reach[k], false);
        bool reqOn = false;
        for (const req::Requirement& r : state.requirements)
          reqOn = reqOn ||
                  (r.Kind() == "expression" && r.measure.contains("document") &&
                   r.Document() == state.parts[i].id && reqReads(r, k));
        if (reads || reqOn)
          slots.insert(i);
      }
    }
  }
  plan.slots.assign(slots.begin(), slots.end());

  std::set<uint64_t> rebuilt;
  for (size_t i : plan.slots)
    rebuilt.insert(state.parts[i].id);

  // A part that follows a link (a Derived feature) to a rebuilt part copies
  // that part's geometry when the app refreshes its links; the sweep's copies
  // carry no links between them, so its copy keeps the source as it is now.
  // What reads such a part is not swept, saying why. Transitive: a link to a
  // part that follows one is the same.
  std::map<uint64_t, std::string> followsRebuilt; // part -> the source named
  for (bool grew = true; grew;) {
    grew = false;
    for (size_t i = 0; i < state.parts.size(); i++) {
      if (state.parts[i].kind != ui::DocKind::Part ||
          followsRebuilt.contains(state.parts[i].id))
        continue;
      const Document* d = ui::SlotDoc(state, i);
      if (d == nullptr)
        continue;
      for (const auto& f : d->GetFeatures()) {
        const uint64_t src = derived::LinkSource(*f);
        if (src == 0 || src == state.parts[i].id || !derived::LinkFollows(*f))
          continue;
        const auto ss = ui::SlotIndexById(state, src);
        if (!ss)
          continue;
        if (rebuilt.contains(src) || followsRebuilt.contains(src)) {
          followsRebuilt[state.parts[i].id] = state.parts[*ss].name;
          grew = true;
          break;
        }
      }
    }
  }
  const auto linkWhy = [&](uint64_t pid) -> std::string {
    const auto it = followsRebuilt.find(pid);
    if (it == followsRebuilt.end())
      return {};
    const auto ps = ui::SlotIndexById(state, pid);
    return "'" + (ps ? state.parts[*ps].name : std::to_string(pid)) +
           "' follows a link to '" + it->second +
           "', which the sweep rebuilds: its copies carry no links, so it "
           "would keep the geometry it has now";
  };

  // Determine which assemblies are affected by the variables (either placing a
  // rebuilt part in their subtree or reading a reached variable via
  // VisitExprs).
  std::set<uint64_t> affectedAssemblies;
  std::map<uint64_t, std::set<size_t>> asmReachedByVar;
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].kind != ui::DocKind::Assembly)
      continue;
    AssemblyDocument* topAsm = ui::SlotAssembly(state, i);
    if (topAsm == nullptr)
      continue;
    const ui::SubtreeRefs sub = ui::WalkSubtree(state, *topAsm);
    bool anyPartRebuilt = false;
    for (const auto& [pid, cfg] : sub.partConfigs) {
      (void)cfg;
      if (rebuilt.contains(pid)) {
        anyPartRebuilt = true;
        break;
      }
    }
    if (anyPartRebuilt) {
      affectedAssemblies.insert(state.parts[i].id);
      for (size_t k = 0; k < vars.size(); k++) {
        const PlannedVar& v = vars[k];
        for (const auto& [pid, cfg] : sub.partConfigs) {
          (void)cfg;
          if (!rebuilt.contains(pid))
            continue;
          const auto ps = ui::SlotIndexById(state, pid);
          Document* pd = ps ? ui::SlotDoc(state, *ps) : nullptr;
          if (pd &&
              (v.part != 0 ? v.part == pid : PartReads(*pd, reach[k], false)))
            asmReachedByVar[state.parts[i].id].insert(k);
        }
      }
    }
    for (size_t k = 0; k < vars.size(); k++) {
      if (vars[k].part != 0)
        continue;
      bool readsExpr = AssemblyReads(*topAsm, reach[k]);
      if (!readsExpr) {
        for (const uint64_t subId : sub.assemblies) {
          if (AssemblyDocument* subAsm = ui::AssemblyDocById(state, subId);
              subAsm && AssemblyReads(*subAsm, reach[k])) {
            readsExpr = true;
            break;
          }
        }
      }
      if (readsExpr) {
        affectedAssemblies.insert(state.parts[i].id);
        asmReachedByVar[state.parts[i].id].insert(k);
      }
    }
  }

  // Each variable must reach something, and no rebuilt part may override it.
  for (size_t k = 0; k < vars.size(); k++) {
    const PlannedVar& v = vars[k];
    bool reached = false;
    for (size_t i : plan.slots) {
      Document* d = ui::SlotDoc(state, i);
      if (v.part != 0 ? v.part == state.parts[i].id
                      : PartReads(*d, reach[k], false))
        reached = true;
      if (v.part != 0 && v.part != state.parts[i].id)
        continue;
      if (const Configuration* c = d->ActiveConfig())
        if (c->OverrideFor(v.name) != nullptr)
          throw std::runtime_error(
              "'" + state.parts[i].name + "' is in configuration '" + c->name +
              "', which overrides '" + v.name +
              "': the sweep would change nothing there. Activate its base "
              "(set_active_configuration {id: 0}) or leave it out of "
              "`documents`");
    }
    for (const auto& [asmId, kset] : asmReachedByVar)
      if (kset.contains(k))
        reached = true;
    for (const req::Requirement& r : state.requirements)
      if (r.Kind() == "expression" && reqReads(r, k))
        reached = true;
    if (!reached)
      throw std::runtime_error(
          "no part or assembly reads '" + v.name +
          "' (directly or through other variables)" +
          (p.contains("documents") ? std::string(" among `documents`")
                                   : std::string()) +
          ", and no expression requirement does: sweeping it changes "
          "nothing");
  }

  std::set<uint64_t> activeAssemblies;
  const auto addMotionStudy = [&](const req::Requirement& r, uint64_t asmId,
                                  const AssemblyDocument& asmDoc, uint64_t sid,
                                  bool needClashes) {
    const MotionStudy* st = asmDoc.FindMotionStudyById(sid);
    if (st == nullptr)
      return std::string("motion study " + std::to_string(sid) + " is gone");
    if (const std::string mWhy =
            motion::WhyNot(asmDoc, *st, ui::AssemblyResolverFor(state));
        !mWhy.empty())
      return mWhy;
    bool found = false;
    for (sweep::MotionMeasure& mm : plan.motions) {
      if (mm.assembly == asmId && mm.study == sid) {
        mm.needClashes = mm.needClashes || needClashes;
        found = true;
      }
    }
    if (!found)
      plan.motions.push_back({asmId, sid, needClashes});
    SweepMotionRequirement row{r.id,     r.name,       asmId,       sid,
                               st->name, !needClashes, std::nullopt};
    if (asmId == ActiveSlotId(state))
      if (const motion::Result* mr = ui::MotionResultFor(state, sid);
          mr && mr->seconds > 0.0)
        row.last_solve_s = mr->seconds;
    plan.motionRows.push_back(std::move(row));
    return std::string();
  };

  for (const req::Requirement& r : state.requirements) {
    const std::string kind = r.Kind();
    std::string why;
    if (r.measure.contains("document") && kind != "expression") {
      const uint64_t doc = r.Document();
      const auto ds = ui::SlotIndexById(state, doc);
      if (ds && state.parts[*ds].kind == ui::DocKind::Assembly) {
        if (const AssemblyDocument* ad = ui::SlotAssembly(state, *ds))
          for (const auto& [pid, cfg] :
               ui::WalkSubtree(state, *ad).partConfigs) {
            (void)cfg;
            if (why = linkWhy(pid); !why.empty())
              break;
          }
      } else {
        why = linkWhy(doc);
      }
      if (!why.empty()) {
        plan.notSwept.push_back({r.id, r.name, kind, why});
        continue;
      }
    }
    if (kind == "expression") {
      if (r.measure.contains("document") && !rebuilt.contains(r.Document()))
        why = "its part is not rebuilt, so none of the swept variables "
              "reaches it";
    } else if (kind == "mass" || kind == "volume" || kind == "section_area" ||
               kind == "body_count" || kind == "bbox" || kind == "min_radius" ||
               kind == "centre_of_mass" || kind == "moment_of_inertia") {
      const auto slot = ui::SlotIndexById(state, r.Document());
      if (slot && state.parts[*slot].kind == ui::DocKind::Assembly)
        why = "an assembly reads every part it places; only assembly "
              "motion/clearance requirements are swept on assemblies";
      else if (!rebuilt.contains(r.Document()))
        why = "its part is not rebuilt, so none of the swept variables "
              "reaches it";
    } else if (kind == "study_probe" || kind == "study_result") {
      const uint64_t sid = r.measure.at("study").get<uint64_t>();
      const fem::SimDocument* sim = SimulationHolding(state, r.Document(), sid);
      const fem::Study* st = sim ? sim->FindStudy(sid) : nullptr;
      const std::string q = r.measure.value("quantity", std::string());
      if (!rebuilt.contains(r.Document()))
        why = "its part is not rebuilt, so none of the swept variables "
              "reaches it";
      else if (st == nullptr)
        why = "study " + std::to_string(sid) + " is gone";
      else if (sim->Subject().kind != fem::SubjectKind::Part)
        why = "an assembly simulation's study: the sweep rebuilds parts";
      else if (st->type != fem::AnalysisType::Static)
        why = std::string("a sweep solves a static study at each point; "
                          "this one is ") +
              fem::AnalysisTypeToString(st->type);
      else if (fem::EffectiveSolver(*st) == fem::Solver::Calculix)
        why = "a CalculiX study per point (an external program, run again "
              "at each); a sweep solves in-house";
      else if (st->IsBeam() && kind != "study_result")
        why = "a beam study answers study_result";
      else if (st->IsBeam() && !fem::beam::IsBeamQuantity(q))
        why = "a beam study answers " + fem::beam::BeamQuantityList() + "; " +
              q + " is not swept";
      else if (!st->IsBeam() && kind == "study_probe" &&
               (r.measure.contains("readings") || r.measure.contains("at")))
        why = "a formula over several faces, or a motion carried to a "
              "point, is not swept: a sweep reads one face's translation, "
              "rotation or stress";
      else if (!st->IsBeam() && kind == "study_result" &&
               q != "max_displacement" && q != "max_von_mises" &&
               q != "factor_of_safety")
        why = "a sweep reads max_displacement, max_von_mises and "
              "factor_of_safety; " +
              q + " is not swept";
      else if (!st->IsBeam() && st->converge == fem::ConvergeMode::Always)
        throw std::runtime_error(
            "requirement '" + r.name + "' reads study '" + st->name +
            "', which converges always: each point would refine round its "
            "peak until it settles, however long that takes, so the sweep "
            "has no bound. Set the study's converge to auto (it stops for "
            "time) or never, or leave the requirement out");
      if (why.empty()) {
        sweep::StudyMeasure sm;
        sm.requirement = r;
        sm.part = r.Document();
        sm.study = sid;
        auto copy = std::make_shared<fem::SimDocument>(sim->Clone());
        for (const uint64_t id : copy->ResultIds())
          copy->DropStudyResults(id);
        sm.sim = std::move(copy);
        plan.studies.push_back(std::move(sm));
        SweepStudyRequirement row{r.id, r.name, sid, st->name, std::nullopt};
        if (const fem::StudyRuntime* rt = sim->StudyResults(sid);
            rt && rt->solveSeconds > 0.0)
          row.last_solve_s = rt->solveSeconds;
        plan.studyRows.push_back(std::move(row));
        continue;
      }
    } else if (kind == "motion_value" || kind == "motion_clean" ||
               kind == "clearance") {
      const uint64_t asmId = r.Document();
      const auto slot = DocSlot(state, asmId, "assembly", &why);
      const AssemblyDocument* asmDoc =
          slot ? ui::SlotAssembly(state, *slot) : nullptr;
      if (asmDoc == nullptr) {
        if (why.empty())
          why = "its assembly is not loaded";
      } else if (!affectedAssemblies.contains(asmId)) {
        why = "none of the swept variables reaches its assembly";
      } else if (kind == "motion_value") {
        const uint64_t sid = r.measure.at("study").get<uint64_t>();
        try {
          const motionvalue::Spec spec =
              motionvalue::ParseSpec(r.measure, /*needTake=*/true);
          if (const std::string bad = motionvalue::WhyNot(*asmDoc, spec);
              !bad.empty())
            why = bad;
          else
            why = addMotionStudy(r, asmId, *asmDoc, sid, /*needClashes=*/false);
        } catch (const std::exception& e) {
          why = e.what();
        }
      } else if (kind == "motion_clean") {
        const uint64_t sid = r.measure.at("study").get<uint64_t>();
        why = addMotionStudy(r, asmId, *asmDoc, sid, /*needClashes=*/true);
      } else { // clearance
        const std::vector<uint64_t> a =
            req::OccurrenceChain(r.measure.at("a"), "a");
        const std::vector<uint64_t> b =
            req::OccurrenceChain(r.measure.at("b"), "b");
        const auto asms = ui::AssemblyResolverFor(state);
        bool flexA = false, flexB = false;
        std::string whyA, whyB;
        if (assembly::OccurrenceAtChain(*asmDoc, a, asms, &whyA, &flexA) ==
            nullptr)
          why = whyA;
        else if (assembly::OccurrenceAtChain(*asmDoc, b, asms, &whyB, &flexB) ==
                 nullptr)
          why = whyB;
        else if (r.measure.contains("studies")) {
          why = "a clearance over several studies is not swept";
        } else if (r.measure.contains("motion_study")) {
          if (flexA || flexB) {
            why = "an occurrence inside a flexible placement moves on its own";
          } else {
            const uint64_t sid = r.measure.at("motion_study").get<uint64_t>();
            why = addMotionStudy(r, asmId, *asmDoc, sid, /*needClashes=*/false);
          }
        }
      }
      if (why.empty())
        activeAssemblies.insert(asmId);
    } else if (kind == "follower" || kind == "motion_clearance" ||
               (kind == "route" && (r.measure.contains("study") ||
                                    r.measure.contains("studies")))) {
      why = "a " + kind + " requirement is not swept";
    } else if (kind == "stack_up") {
      why = "a stack's statistics per point are not swept; check the "
            "requirement at the point chosen";
    } else if (kind == "cam_verify") {
      why = "a CAM job's verification per point is minutes";
    } else if (kind == "check_literals") {
      why = "it reads how the features are written, which a sweep does not "
            "change";
    } else if (kind == "reported") {
      why = "computed outside the app by '" +
            r.measure.value("by", std::string()) +
            "': a design sweep does not run external scripts";
    } else {
      why = "an assembly reads every part it places; only motion_value, "
            "motion_clean and clearance are swept on assemblies";
    }
    if (why.empty())
      plan.measured.push_back(r);
    else
      plan.notSwept.push_back({r.id, r.name, kind, why});
  }

  // Keep motionRows' kinematics_only accurate when another requirement uses
  // clashes on the same (assembly, study).
  for (SweepMotionRequirement& row : plan.motionRows)
    for (const sweep::MotionMeasure& mm : plan.motions)
      if (mm.assembly == row.assembly && mm.study == row.study &&
          mm.needClashes)
        row.kinematics_only = false;

  // A measured assembly is solved on copies of every part it places; one
  // left out of `documents` is copied as it stands. If it reads a swept
  // variable, the assembly would be measured with its old geometry at every
  // point: a plausible, wrong reading. Refused, naming it.
  for (const uint64_t asmId : activeAssemblies) {
    const auto slot = ui::SlotIndexById(state, asmId);
    const AssemblyDocument* top =
        slot ? ui::SlotAssembly(state, *slot) : nullptr;
    if (top == nullptr)
      continue;
    for (const auto& [pid, cfg] : ui::WalkSubtree(state, *top).partConfigs) {
      (void)cfg;
      if (rebuilt.contains(pid))
        continue;
      const auto ps = ui::SlotIndexById(state, pid);
      Document* pd = ps ? ui::SlotDoc(state, *ps) : nullptr;
      if (pd == nullptr)
        continue;
      for (size_t k = 0; k < vars.size(); k++)
        if (vars[k].part == pid ||
            (vars[k].part == 0 && PartReads(*pd, reach[k], false)))
          throw std::runtime_error(
              "assembly '" + state.parts[*slot].name + "' places '" +
              state.parts[*ps].name + "', which reads '" + vars[k].name +
              "' (directly or through other variables) but is not among "
              "`documents`: its copy would keep the "
              "geometry it has now at every point. Add part " +
              std::to_string(pid) +
              " to `documents`, or leave `documents` "
              "out");
    }
  }

  plan.activeAssemblies.assign(activeAssemblies.begin(),
                               activeAssemblies.end());
  return plan;
}

sweep::Inputs BuildSweepInputs(ui::AppState& state, const sweep::Spec& spec,
                               const PlannedModel& model, double studyBudgetS,
                               double motionBudgetS,
                               const std::filesystem::path& dir) {
  sweep::Inputs in;
  in.spec = spec;
  in.projectParameters = state.projectParameters;
  in.tables = state.projectTables;
  in.requirements = model.measured;
  in.studies = model.studies;
  in.motions = model.motions;
  in.activeAssemblies = model.activeAssemblies;
  in.studyBudgetS = studyBudgetS;
  in.motionBudgetS = motionBudgetS;
  in.convergeAutoS = state.settings.convergeAutoS;
  in.studyCache = SweepStudyCache();
  in.motionCache = SweepMotionCache();
  for (const sweep::StudyMeasure& sm : model.studies) {
    const fem::SimDocument* sim = SimulationHolding(state, sm.part, sm.study);
    if (sim == nullptr)
      continue;
    const fem::StudyRuntime* rt = sim->StudyResults(sm.study);
    if (rt && rt->inputHash != 0 && !rt->cancelled &&
        !ui::SimStudyStale(state, *sim, sm.study))
      in.studyCache->Put(rt->inputHash,
                         std::make_shared<const fem::StudyRuntime>(*rt));
  }
  in.holdMs = TestSweepHoldMs();
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  std::set<uint64_t> rebuiltIds;
  for (size_t i : model.slots) {
    rebuiltIds.insert(state.parts[i].id);
    const Document* d = ui::SlotDoc(state, i);
    sweep::PartCopy copy{
        state.parts[i].id, state.parts[i].name,
        dir / ("part-" + std::to_string(state.parts[i].id) + ".json")};
    if (auto saved = DocumentIO::Save(*d, copy.file.string()); !saved)
      throw std::runtime_error("the copy of '" + copy.name +
                               "' could not be written: " + saved.error());
    in.parts.push_back(std::move(copy));
  }
  if (!model.activeAssemblies.empty()) {
    std::set<uint64_t> savedAssemblies;
    std::set<std::pair<uint64_t, uint64_t>> savedStaticParts;
    const assembly::PartResolver resolvePart = ui::PartResolverFor(state);
    const auto saveAsm = [&](uint64_t id, const std::string& name,
                             const AssemblyDocument& ad) {
      if (!savedAssemblies.insert(id).second)
        return;
      sweep::AssemblyCopy copy{id, name,
                               dir / ("asm-" + std::to_string(id) + ".json")};
      if (auto saved = DocumentIO::SaveAssembly(ad, copy.file.string()); !saved)
        throw std::runtime_error("the copy of assembly '" + name +
                                 "' could not be written: " + saved.error());
      in.assemblies.push_back(std::move(copy));
    };
    for (const uint64_t asmId : model.activeAssemblies) {
      const auto slot = ui::SlotIndexById(state, asmId);
      const AssemblyDocument* top =
          slot ? ui::SlotAssembly(state, *slot) : nullptr;
      if (top == nullptr)
        continue;
      saveAsm(asmId, state.parts[*slot].name, *top);
      const ui::SubtreeRefs sub = ui::WalkSubtree(state, *top);
      for (const uint64_t subId : sub.assemblies) {
        if (const AssemblyDocument* subAsm =
                ui::AssemblyDocById(state, subId)) {
          const auto subSlot = ui::SlotIndexById(state, subId);
          saveAsm(subId,
                  subSlot ? state.parts[*subSlot].name : std::to_string(subId),
                  *subAsm);
        }
      }
      for (const auto& [partId, cfg] : sub.partConfigs) {
        if (rebuiltIds.contains(partId) ||
            !savedStaticParts.insert({partId, cfg}).second)
          continue;
        const Document* pd = resolvePart(partId, cfg);
        if (pd == nullptr)
          continue;
        const std::filesystem::path file =
            dir / std::format("static-{}-{}.lob", partId, cfg);
        std::expected<void, std::string> saved;
        if (pd->CommitGeometry()) {
          saved = DocumentIO::Save(*pd, file.string());
        } else {
          auto copy = Document::CopyWithGeometry(*pd);
          copy->SetCommitGeometry(true);
          saved = DocumentIO::Save(*copy, file.string());
        }
        if (!saved)
          throw std::runtime_error("the static copy of part " +
                                   std::to_string(partId) +
                                   " could not be written: " + saved.error());
        in.staticParts.push_back({partId, cfg, file});
      }
    }
  }
  return in;
}

// design_sweep's request, read and refused before anything starts
// (docs/scripting/rpc.md#a-refused-call-changes-nothing).
SweepPlan PlanSweep(ui::AppState& state, const RpcParams& p) {
  SweepPlan plan;
  if (ui::BackgroundJob* running = ui::FindBackgroundJob(state, kSweepKind))
    throw std::runtime_error(
        "a design sweep is already running (job " +
        std::to_string(running->id) +
        "): study_status {job} follows it, cancel_study {job} stops it");
  const auto whole = [&](const char* key, int fallback, int lo, int hi) {
    if (!p.contains(key))
      return fallback;
    const json& v = p.at(key);
    if (!v.is_number_integer() || v.get<int64_t>() < lo ||
        v.get<int64_t>() > hi)
      throw std::runtime_error(std::string("`") + key +
                               "` is a whole number from " +
                               std::to_string(lo) + " to " +
                               std::to_string(hi) + ", not " + v.dump());
    return static_cast<int>(v.get<int64_t>());
  };
  const auto flag = [&](const char* key) {
    if (!p.contains(key))
      return false;
    if (!p.at(key).is_boolean())
      throw std::runtime_error(std::string("`") + key +
                               "` is true or false, not " + p.at(key).dump());
    return p.at(key).get<bool>();
  };
  plan.spec.samples =
      whole("samples", sweep::kDefaultSamples, 2, sweep::kMaxSamples);
  plan.spec.refine = whole("refine", 0, 0, sweep::kMaxRefine);
  plan.spec.corners = flag("corners");
  plan.cap = static_cast<size_t>(
      whole("max_points", static_cast<int>(sweep::kDefaultMaxPoints), 1,
            static_cast<int>(sweep::kMaxPointsCeiling)));
  const bool fromRequirements = flag("from_requirements");
  (void)flag("async");
  (void)flag("outlive_client");
  const auto readBudget = [&](const char* key,
                              const char* what) -> std::optional<double> {
    if (!p.contains(key))
      return std::nullopt;
    const json& v = p.at(key);
    if (!v.is_number() || !std::isfinite(v.get<double>()) ||
        !(v.get<double>() > 0.0) || v.get<double>() > 86400.0)
      throw std::runtime_error(std::string("`") + key + "` is the seconds a " +
                               what + " above 0 and at most 86400, not " +
                               v.dump());
    return v.get<double>();
  };
  const std::optional<double> studyBudget =
      readBudget("study_budget_s", "sweep may spend solving its FEM studies,");
  const std::optional<double> motionBudget = readBudget(
      "motion_budget_s", "sweep may spend solving its motion studies,");

  struct Entry {
    std::string name;
    uint64_t part = 0;
    double value = 0.0;
    std::optional<double> min, max;
    std::string minFrom, maxFrom;
  };
  std::vector<Entry> entries;
  const auto entryFor = [&](const std::string& name, uint64_t part) -> Entry* {
    for (Entry& e : entries)
      if (e.name == name && e.part == part)
        return &e;
    return nullptr;
  };
  if (p.contains("variables")) {
    const json& vs = p.at("variables");
    if (!vs.is_array())
      throw std::runtime_error("`variables` is a list of {name, min, max, "
                               "scope?}, not " +
                               vs.dump());
    for (const json& v : vs) {
      if (!v.is_object() || !v.contains("name") || !v.at("name").is_string())
        throw std::runtime_error("a swept variable is {name, min, max, "
                                 "scope?}, not " +
                                 v.dump());
      for (const auto& [k, x] : v.items())
        if (k != "name" && k != "min" && k != "max" && k != "scope")
          throw std::runtime_error("variables: unknown key '" + k +
                                   "' (accepted: name, min, max, scope)");
      const std::string name = v.at("name").get<std::string>();
      const ResolvedVarScope f = ResolveSweepVariableScope(
          state, name, v.contains("scope") ? &v.at("scope") : nullptr);
      if (entryFor(name, f.part) != nullptr)
        throw std::runtime_error("variable '" + name + "' is listed twice");
      Entry e{name, f.part, f.value, std::nullopt, std::nullopt, {}, {}};
      if (v.contains("min"))
        e.min = SweepEnd(v.at("min"), *f.scope, "'" + name + "' min");
      if (v.contains("max"))
        e.max = SweepEnd(v.at("max"), *f.scope, "'" + name + "' max");
      entries.push_back(std::move(e));
    }
  }
  if (fromRequirements) {
    std::vector<std::string> looked;
    size_t taken = 0;
    for (const req::Requirement& r : state.requirements) {
      if (r.Kind() != "expression")
        continue;
      std::string text = r.measure.at("expression").get<std::string>();
      looked.push_back("'" + r.name + "' (" + text + ")");
      const auto first = text.find_first_not_of(" \t");
      const auto last = text.find_last_not_of(" \t");
      text = first == std::string::npos ? ""
                                        : text.substr(first, last - first + 1);
      if (!ExpressionEngine::Default().IsValidParameterName(text) ||
          r.bound.kind == "pass")
        continue;
      ExprScope scope;
      ScopeOf(state, r, scope);
      if (!scope.why.empty())
        continue;
      uint64_t part = 0;
      if (r.measure.contains("document")) {
        const auto slot = ui::SlotIndexById(state, r.Document());
        const Document* d = slot ? ui::SlotDoc(state, *slot) : nullptr;
        if (d && d->FindParameter(text))
          part = r.Document();
      }
      if (part == 0 && !ui::FindProjectParameter(state, text))
        continue;
      Entry* e = entryFor(text, part);
      if (e == nullptr) {
        const json scopeJ = part == 0 ? json("project") : json(part);
        const ResolvedVarScope f =
            ResolveSweepVariableScope(state, text, &scopeJ);
        entries.push_back(
            {text, part, f.value, std::nullopt, std::nullopt, {}, {}});
        e = &entries.back();
      }
      const auto end = [&](const std::string& expr, double literal) {
        if (expr.empty())
          return literal;
        const auto v = req::EvaluateIn(expr, scope.Table());
        if (!v.value)
          throw std::runtime_error("requirement '" + r.name + "': bound '" +
                                   expr + "': " + v.error);
        return *v.value;
      };
      if (r.bound.kind == "within" || r.bound.kind == "at_least")
        if (!e->min) {
          e->min = end(r.bound.kind == "within" ? r.bound.min.expr
                                                : r.bound.value.expr,
                       r.bound.kind == "within" ? r.bound.min : r.bound.value);
          e->minFrom = r.name;
        }
      if (r.bound.kind == "within" || r.bound.kind == "at_most")
        if (!e->max) {
          e->max = end(r.bound.kind == "within" ? r.bound.max.expr
                                                : r.bound.value.expr,
                       r.bound.kind == "within" ? r.bound.max : r.bound.value);
          e->maxFrom = r.name;
        }
      taken++;
    }
    if (taken == 0)
      throw std::runtime_error(
          "from_requirements: no expression requirement bounds one bare "
          "variable (an expression that is just its name, bounded within "
          "{min, max}); looked at: " +
          KnownList(looked));
  }
  if (entries.empty())
    throw std::runtime_error("design_sweep needs `variables` [{name, min, "
                             "max}] or from_requirements: true");
  std::vector<PlannedVar> plannedVars;
  for (const Entry& e : entries) {
    if (!e.min || !e.max) {
      const std::string from = !e.minFrom.empty()   ? e.minFrom
                               : !e.maxFrom.empty() ? e.maxFrom
                                                    : "";
      const char* missing = !e.min ? "min" : "max";
      if (!from.empty())
        throw std::runtime_error("requirement '" + from + "' bounds '" +
                                 e.name + "' on one side only; give its " +
                                 missing + " in variables [{" + "name: \"" +
                                 e.name + "\", " + missing + ": ...}]");
      throw std::runtime_error("variable '" + e.name +
                               "' needs both `min` and `max`");
    }
    if (*e.min > *e.max)
      throw std::runtime_error(
          "variable '" + e.name + "': min " + std::format("{:.6g}", *e.min) +
          " is above max " + std::format("{:.6g}", *e.max));
    plan.spec.variables.push_back({e.name, *e.min, *e.max, e.part, e.value});
    plannedVars.push_back({e.name, e.part, e.value, false, *e.min, *e.max, {}});
  }
  if (plan.spec.corners && plan.spec.variables.size() >
                               static_cast<size_t>(sweep::kMaxCornerVariables))
    throw std::runtime_error("corners: true takes up to " +
                             std::to_string(sweep::kMaxCornerVariables) +
                             " variables (2^n corners), not " +
                             std::to_string(plan.spec.variables.size()));

  plan.model = PlanModelEffects(state, p, plannedVars);
  plan.planned = sweep::PlannedCount(plan.spec);

  if (!plan.model.studies.empty()) {
    double perPoint = 0.0;
    std::string names;
    for (const SweepStudyRequirement& row : plan.model.studyRows) {
      perPoint += row.last_solve_s.value_or(0.0);
      names += (names.empty() ? "'" : ", '") + row.study_name + "'";
    }
    plan.model.studyEstimateS =
        perPoint * static_cast<double>(plan.planned + 1);
    if (!studyBudget)
      throw std::runtime_error(
          "this sweep solves " + names + " at each of its " +
          std::to_string(plan.planned) +
          " points (and its base): state study_budget_s, the seconds of "
          "solving it may spend" +
          (perPoint > 0.0
               ? std::format(" (the last solves took {:.3g} s, so about "
                             "{:.3g} s for every point)",
                             perPoint, plan.model.studyEstimateS)
               : std::string(" (none has been timed in this session)")));
    plan.studyBudgetS = *studyBudget;
  } else if (studyBudget) {
    throw std::runtime_error("study_budget_s bounds the studies a sweep "
                             "solves, and this one solves none (its study "
                             "requirements, if any, are in not_swept)");
  }

  if (!plan.model.motions.empty()) {
    double perPoint = 0.0;
    std::set<std::pair<uint64_t, uint64_t>> counted;
    std::string names;
    for (const SweepMotionRequirement& row : plan.model.motionRows) {
      if (!counted.insert({row.assembly, row.study}).second)
        continue;
      perPoint += row.last_solve_s.value_or(0.0);
      names += (names.empty() ? "'" : ", '") + row.study_name + "'";
    }
    plan.model.motionEstimateS =
        perPoint * static_cast<double>(plan.planned + 1);
    if (!motionBudget)
      throw std::runtime_error(
          "this sweep solves motion studies " + names + " at each of its " +
          std::to_string(plan.planned) +
          " points (and its base): state motion_budget_s, the seconds of "
          "solving it may spend" +
          (perPoint > 0.0
               ? std::format(" (the last solves took {:.3g} s, so about "
                             "{:.3g} s for every point)",
                             perPoint, plan.model.motionEstimateS)
               : std::string(" (none has been timed in this session)")));
    plan.motionBudgetS = *motionBudget;
  } else if (motionBudget) {
    throw std::runtime_error("motion_budget_s bounds the motion studies a "
                             "sweep solves, and this one solves none (its "
                             "motion requirements, if any, are in not_swept)");
  }

  if (plan.planned > plan.cap)
    throw std::runtime_error(
        "the sweep would run " + std::to_string(plan.planned) +
        " points, over the cap of " + std::to_string(plan.cap) +
        " (max_points, at most " + std::to_string(sweep::kMaxPointsCeiling) +
        "); fewer samples or variables, no corners, less refine, or a "
        "higher max_points");
  for (const sweep::Variable& v : plan.spec.variables) {
    SweepVariable j{v.name, v.min, v.max, v.value, std::string("project")};
    if (v.part != 0)
      j.scope = v.part;
    plan.variables.push_back(std::move(j));
  }
  return plan;
}

// design_sweep's answer before it runs: the plan.
DesignSweepAnswer PlanAnswer(const SweepPlan& plan) {
  DesignSweepAnswer out;
  out.planned = plan.planned;
  out.cap = plan.cap;
  out.variables = plan.variables;
  out.not_swept = plan.model.notSwept;
  out.job = 0;
  if (!plan.model.studies.empty()) {
    out.study_requirements = plan.model.studyRows;
    out.study_budget_s = plan.studyBudgetS;
    if (plan.model.studyEstimateS > 0.0)
      out.estimate_s = plan.model.studyEstimateS;
  }
  if (!plan.model.motions.empty()) {
    out.motion_requirements = plan.model.motionRows;
    out.motion_budget_s = plan.motionBudgetS;
    if (plan.model.motionEstimateS > 0.0 && !out.estimate_s)
      out.estimate_s = plan.model.motionEstimateS;
    else if (plan.model.motionEstimateS > 0.0 && out.estimate_s)
      *out.estimate_s += plan.model.motionEstimateS;
  }
  return out;
}

sweep::Inputs SweepInputs(ui::AppState& state, const SweepPlan& plan,
                          const std::filesystem::path& dir) {
  return BuildSweepInputs(state, plan.spec, plan.model, plan.studyBudgetS,
                          plan.motionBudgetS, dir);
}

std::filesystem::path SweepDir() {
  static std::atomic<uint64_t> counter{0};
  return std::filesystem::temp_directory_path() /
         std::format("lobole-sweep-{}-{}", static_cast<long>(::getpid()),
                     counter.fetch_add(1));
}

// What sweep::Run answers, read into its structs (core/DesignSweep.cpp
// Record, MeasureOn, Run).
template <class T> std::optional<T> OptionalOf(const json& j, const char* key) {
  if (!j.contains(key))
    return std::nullopt;
  return j.at(key).get<T>();
}

remote::Nullable<double> NullableNumber(const json& v) {
  remote::Nullable<double> out;
  if (!v.is_null())
    out = v.get<double>();
  return out;
}

SweepPart SweepPartOf(const json& p) {
  SweepPart out;
  out.document = p.at("document").get<uint64_t>();
  out.name = p.at("name").get<std::string>();
  out.regen = p.at("regen").get<std::string>();
  if (p.contains("broken")) {
    std::vector<SweepBroken>& broken = out.broken.emplace();
    for (const json& b : p.at("broken"))
      broken.push_back({b.at("feature_id").get<uint64_t>(),
                        b.at("name").get<std::string>(),
                        b.at("error").get<std::string>()});
  }
  if (p.contains("sketches")) {
    std::vector<SweepSketch>& sketches = out.sketches.emplace();
    for (const json& k : p.at("sketches"))
      sketches.push_back({k.at("feature_id").get<uint64_t>(),
                          k.at("name").get<std::string>(),
                          k.at("ok").get<bool>(),
                          k.at("dof").get<int>(), // checked: the sweep's
                          k.at("conflicting").get<std::vector<size_t>>(),
                          OptionalOf<std::string>(k, "why")});
  }
  out.volume_mm3 = NullableNumber(p.at("volume_mm3"));
  out.mass_g = NullableNumber(p.at("mass_g"));
  out.mass_note = OptionalOf<std::string>(p, "mass_note");
  return out;
}

SweepReading SweepReadingOf(const json& r) {
  SweepReading out;
  out.id = r.at("id").get<uint64_t>();
  out.name = r.at("name").get<std::string>();
  out.state = r.at("state").get<std::string>();
  out.value = OptionalOf<double>(r, "value");
  out.unit = OptionalOf<std::string>(r, "unit");
  out.note = OptionalOf<std::string>(r, "note");
  out.input_hash = OptionalOf<std::string>(r, "input_hash");
  out.reused = OptionalOf<bool>(r, "reused");
  out.solve_s = OptionalOf<double>(r, "solve_s");
  return out;
}

SweepPoint SweepPointOf(const json& p) {
  SweepPoint out;
  for (const json& part : p.at("parts"))
    out.parts.push_back(SweepPartOf(part));
  for (const json& r : p.at("requirements"))
    out.requirements.push_back(SweepReadingOf(r));
  out.ok = p.at("ok").get<bool>();
  out.why = OptionalOf<std::vector<std::string>>(p, "why");
  out.values = p.at("values").get<std::map<std::string, double>>();
  return out;
}

DesignSweepAnswer AnswerOf(const SweepPlan& plan, const json& run,
                           double seconds, uint64_t job) {
  DesignSweepAnswer out;
  std::vector<SweepPoint>& points = out.points.emplace();
  for (const json& p : run.at("points"))
    points.push_back(SweepPointOf(p));
  remote::Nullable<SweepPoint> base;
  if (!run.at("base").is_null())
    base = SweepPointOf(run.at("base"));
  out.base = std::move(base);
  std::map<std::string, SweepFailure>& failures = out.first_failure.emplace();
  for (const auto& [name, sides] : run.at("first_failure").items()) {
    SweepFailure& f = failures[name];
    for (const auto& [side, bound] :
         {std::pair{"below", &f.below}, std::pair{"above", &f.above}})
      if (sides.contains(side)) {
        const json& b = sides.at(side);
        *bound = SweepBound{NullableNumber(b.at("last_ok")),
                            b.at("failed").get<double>(),
                            b.at("why").get<std::string>()};
      }
  }
  out.cancelled = run.at("cancelled").get<bool>();
  if (run.contains("studies")) {
    const json& st = run.at("studies");
    SweepStudies studies{st.at("solved").get<size_t>(),
                         st.at("reused").get<size_t>(),
                         st.at("solve_seconds").get<double>(),
                         st.at("budget_s").get<double>(),
                         st.at("budget_spent").get<bool>(),
                         {},
                         std::nullopt};
    if (!plan.model.studies.empty()) {
      studies.requirements = plan.model.studyRows;
      if (plan.model.studyEstimateS > 0.0)
        studies.estimate_s = plan.model.studyEstimateS;
    }
    out.studies = std::move(studies);
  }
  if (run.contains("motions")) {
    const json& mt = run.at("motions");
    SweepMotions motions{mt.at("solved").get<size_t>(),
                         mt.at("reused").get<size_t>(),
                         mt.at("solve_seconds").get<double>(),
                         mt.at("budget_s").get<double>(),
                         mt.at("budget_spent").get<bool>(),
                         {},
                         std::nullopt};
    if (!plan.model.motions.empty()) {
      motions.requirements = plan.model.motionRows;
      if (plan.model.motionEstimateS > 0.0)
        motions.estimate_s = plan.model.motionEstimateS;
    }
    out.motions = std::move(motions);
  }
  out.planned = plan.planned;
  out.cap = plan.cap;
  out.variables = plan.variables;
  out.not_swept = plan.model.notSwept;
  out.seconds = seconds;
  out.job = job;
  return out;
}

// A synchronous sweep not parked (a caller in-process, a test): run here,
// on copies all the same, and kept as job 0.
DesignSweepAnswer RunSweepHere(ui::AppState& state, const SweepPlan& plan) {
  const auto started = std::chrono::steady_clock::now();
  const std::filesystem::path dir = SweepDir();
  struct Cleanup {
    std::filesystem::path dir;
    ~Cleanup() {
      std::error_code ec;
      std::filesystem::remove_all(dir, ec);
    }
  } cleanup{dir};
  const sweep::Inputs in = SweepInputs(state, plan, dir);
  sweep::Progress progress;
  const json run = sweep::Run(in, progress);
  const double seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
          .count();
  DesignSweepAnswer out = AnswerOf(plan, run, seconds, 0);
  KeepSweep(0, KeptSweepAnswer{out, {}});
  return out;
}

// A sweep on its job: the walk on a thread of its own, polled from the
// job's `finish` on the main thread, which carries its progress to the
// registry and keeps its answer when it ends.
struct SweepRun {
  SweepPlan plan;
  sweep::Inputs inputs;
  sweep::Progress progress;
  std::filesystem::path dir;
  std::thread thread;
  std::atomic<bool> finished{false};
  json answer;
  std::string error;
  std::chrono::steady_clock::time_point started;
  SweepRun() = default;
  SweepRun(const SweepRun&) = delete;
  SweepRun& operator=(const SweepRun&) = delete;
  ~SweepRun() {
    progress.cancel.store(true);
    if (thread.joinable())
      thread.join();
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
  }
};

uint64_t StartSweep(ui::AppState& state, SweepPlan plan, uint64_t owner) {
  auto run = std::make_shared<SweepRun>();
  run->dir = SweepDir();
  run->inputs = SweepInputs(state, plan, run->dir);
  run->plan = std::move(plan);
  run->started = std::chrono::steady_clock::now();
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = kSweepKind;
  job->label = "Design sweep: reading the copies";
  job->cancellable = true;
  job->owner = owner;
  job->fraction.store(0.0);
  ui::BackgroundJob* raw = job.get();
  job->finish = [run, raw](ui::AppState&) {
    if (raw->cancel.load())
      run->progress.cancel.store(true);
    {
      std::lock_guard lock(run->progress.mutex);
      if (!run->progress.label.empty())
        raw->label = "Design sweep: " + run->progress.label;
    }
    raw->fraction.store(std::min(
        1.0, static_cast<double>(run->progress.done.load()) /
                 static_cast<double>(std::max<size_t>(1, run->plan.planned))));
    if (!run->finished.load(std::memory_order_acquire))
      return false;
    run->thread.join();
    const double seconds = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - run->started)
                               .count();
    if (!run->error.empty()) {
      raw->error = run->error;
      KeepSweep(raw->id, KeptSweepAnswer{std::nullopt, run->error});
    } else {
      KeepSweep(raw->id,
                KeptSweepAnswer{
                    AnswerOf(run->plan, run->answer, seconds, raw->id), {}});
    }
    return true;
  };
  job->done.store(true);
  const uint64_t id = ui::StartBackgroundJob(state, std::move(job)).id;
  run->thread = std::thread([r = run.get()] {
    try {
      r->answer = sweep::Run(r->inputs, r->progress);
    } catch (const std::exception& e) {
      r->error = e.what();
    }
    r->finished.store(true, std::memory_order_release);
  });
  return id;
}

const KeptSweepAnswer* KeptSweep(uint64_t job) {
  for (const auto& [id, answer] : Sweeps().answers)
    if (id == job)
      return &answer;
  return nullptr;
}

DesignSweepAnswer SweepAnswer(uint64_t job) {
  const KeptSweepAnswer* a = KeptSweep(job);
  if (a == nullptr)
    throw std::runtime_error("design sweep " + std::to_string(job) +
                             " has no answer kept");
  if (!a->answer)
    throw std::runtime_error("the design sweep (job " + std::to_string(job) +
                             ") failed: " + a->error);
  return *a->answer;
}

DesignSweepResult SweepResultOf(const DesignSweepAnswer& a) {
  DesignSweepResult out;
  out.base = a.base;
  out.cancelled = a.cancelled;
  out.cap = a.cap;
  out.first_failure = a.first_failure;
  out.job = a.job;
  out.motions = a.motions;
  out.not_swept = a.not_swept;
  out.planned = a.planned;
  out.points = a.points;
  out.seconds = a.seconds;
  out.studies = a.studies;
  out.variables = a.variables;
  return out;
}

class SweepWait : public Parking {
public:
  explicit SweepWait(uint64_t job) : m_job(job) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    if (ui::FindBackgroundJobById(state, m_job))
      return Next::Wait;
    for (const char* k :
         {"variables", "from_requirements", "samples", "corners", "refine",
          "documents", "max_points", "motion_budget_s", "async",
          "outlive_client", "study_budget_s"})
      if (p.contains(k))
        (void)p.at(k);
    answer = Answer(SweepAnswer(m_job));
    return Next::Answer;
  }

private:
  uint64_t m_job;
};

// ---- Design optimization (docs/requirements/README.md#optimize) ------------

OptimizePlan PlanOptimize(ui::AppState& state, const RpcParams& p) {
  OptimizePlan plan;
  if (ui::BackgroundJob* running = ui::FindBackgroundJob(state, kOptimizeKind))
    throw std::runtime_error(
        "an optimize search is already running (job " +
        std::to_string(running->id) +
        "): study_status {job} follows it, cancel_study {job} stops it");

  if (!p.contains("max_evaluations"))
    throw std::runtime_error(
        "optimize requires `max_evaluations` (positive integer cap)");
  {
    const json& v = p.at("max_evaluations");
    if (!v.is_number_integer() || v.get<int64_t>() < 1 ||
        v.get<int64_t>() > 100000)
      throw std::runtime_error(
          "`max_evaluations` is an integer from 1 to 100000, not " + v.dump());
    plan.spec.maxEvaluations = static_cast<size_t>(v.get<int64_t>());
  }
  if (!p.contains("budget_s"))
    throw std::runtime_error(
        "optimize requires `budget_s` (seconds limit above 0)");
  {
    const json& v = p.at("budget_s");
    if (!v.is_number() || !std::isfinite(v.get<double>()) ||
        !(v.get<double>() > 0.0) || v.get<double>() > 86400.0)
      throw std::runtime_error(
          "`budget_s` is seconds above 0 and at most 86400, not " + v.dump());
    plan.spec.budgetS = v.get<double>();
  }

  if (p.contains("starts")) {
    const json& v = p.at("starts");
    if (!v.is_number_integer() || v.get<int64_t>() < 1 || v.get<int64_t>() > 64)
      throw std::runtime_error("`starts` is an integer from 1 to 64, not " +
                               v.dump());
    plan.spec.starts = static_cast<int>(v.get<int64_t>());
  }
  if (p.contains("seed")) {
    const json& v = p.at("seed");
    if (!v.is_number_integer() || v.get<int64_t>() < 0)
      throw std::runtime_error("`seed` is a non-negative integer, not " +
                               v.dump());
    plan.spec.seed = static_cast<uint64_t>(v.get<int64_t>());
  }
  if (p.contains("apply")) {
    if (!p.at("apply").is_boolean())
      throw std::runtime_error("`apply` is true or false, not " +
                               p.at("apply").dump());
    plan.apply = p.at("apply").get<bool>();
  }
  if (p.contains("async") && !p.at("async").is_boolean())
    throw std::runtime_error("`async` is true or false, not " +
                             p.at("async").dump());
  if (p.contains("outlive_client") && !p.at("outlive_client").is_boolean())
    throw std::runtime_error("`outlive_client` is true or false, not " +
                             p.at("outlive_client").dump());

  if (!p.contains("variables") || !p.at("variables").is_array() ||
      p.at("variables").empty())
    throw std::runtime_error("optimize requires a non-empty `variables` list");

  std::vector<PlannedVar> plannedVars;
  bool hasContinuous = false;
  bool hasDiscrete = false;
  for (const json& v : p.at("variables")) {
    if (!v.is_object() || !v.contains("name") || !v.at("name").is_string())
      throw std::runtime_error(
          "each variable is {name, min, max, scope?} | {name, values, "
          "scope?} | {name, table, column, scope?}");
    for (const auto& [k, val] : v.items()) {
      (void)val;
      if (k != "name" && k != "min" && k != "max" && k != "values" &&
          k != "table" && k != "column" && k != "scope")
        throw std::runtime_error("variables: unknown key '" + k +
                                 "' (accepted: name, min, max, values, table, "
                                 "column, scope)");
    }
    const std::string name = v.at("name").get<std::string>();
    const ResolvedVarScope f = ResolveSweepVariableScope(
        state, name, v.contains("scope") ? &v.at("scope") : nullptr);
    for (const auto& existing : plan.spec.variables)
      if (existing.name == name && existing.part == f.part)
        throw std::runtime_error("variable '" + name + "' is listed twice");

    const bool hasRange = v.contains("min") || v.contains("max");
    const bool hasValues = v.contains("values");
    const bool hasTable = v.contains("table") || v.contains("column");
    const int forms =
        (hasRange ? 1 : 0) + (hasValues ? 1 : 0) + (hasTable ? 1 : 0);
    if (forms != 1)
      throw std::runtime_error(
          "variable '" + name +
          "' must specify exactly one of {min, max}, {values}, or {table, "
          "column}");

    optimize::Variable ov;
    ov.name = name;
    ov.part = f.part;
    ov.value = f.value;

    OptimizeVariable jv;
    jv.name = name;
    jv.value = f.value;
    if (f.part != 0)
      jv.scope = f.part;
    else
      jv.scope = std::string("project");

    if (hasRange) {
      if (!v.contains("min") || !v.contains("max"))
        throw std::runtime_error("variable '" + name +
                                 "' needs both `min` and `max`");
      ov.min = SweepEnd(v.at("min"), *f.scope, "'" + name + "' min");
      ov.max = SweepEnd(v.at("max"), *f.scope, "'" + name + "' max");
      if (ov.min > ov.max)
        throw std::runtime_error(
            "variable '" + name + "': min " + std::format("{:.6g}", ov.min) +
            " is above max " + std::format("{:.6g}", ov.max));
      ov.discrete = false;
      hasContinuous = true;
      jv.kind = "range";
      jv.min = ov.min;
      jv.max = ov.max;
    } else if (hasValues) {
      const json& vs = v.at("values");
      if (!vs.is_array() || vs.empty())
        throw std::runtime_error("variable '" + name +
                                 "': `values` must be a non-empty list");
      for (const json& elem : vs)
        ov.values.push_back(SweepEnd(elem, *f.scope, "'" + name + "' values"));
      std::sort(ov.values.begin(), ov.values.end());
      ov.values.erase(std::unique(ov.values.begin(), ov.values.end()),
                      ov.values.end());
      ov.discrete = true;
      ov.min = ov.values.front();
      ov.max = ov.values.back();
      hasDiscrete = true;
      jv.kind = "values";
      jv.values = ov.values;
    } else {
      if (!v.contains("table") || !v.contains("column") ||
          !v.at("table").is_string() || !v.at("column").is_string())
        throw std::runtime_error("variable '" + name +
                                 "': table variable needs string `table` and "
                                 "`column`");
      const std::string tblName = v.at("table").get<std::string>();
      const std::string colName = v.at("column").get<std::string>();
      const lookuptable::Table* tbl =
          lookuptable::Find(state.projectTables, tblName);
      if (tbl == nullptr)
        throw std::runtime_error("variable '" + name + "': no lookup table '" +
                                 tblName + "'");
      int colIdx = -1;
      for (size_t c = 0; c < tbl->columns.size(); c++)
        if (tbl->columns[c] == colName)
          colIdx = static_cast<int>(c);
      if (colIdx < 0)
        throw std::runtime_error("table '" + tblName + "' has no column '" +
                                 colName + "'");
      for (const lookuptable::Row& row : tbl->rows)
        if (static_cast<size_t>(colIdx) < row.values.size())
          ov.values.push_back(row.values[colIdx]);
      if (ov.values.empty())
        throw std::runtime_error("table '" + tblName + "' column '" + colName +
                                 "' has no candidate values");
      std::sort(ov.values.begin(), ov.values.end());
      ov.values.erase(std::unique(ov.values.begin(), ov.values.end()),
                      ov.values.end());
      ov.discrete = true;
      ov.min = ov.values.front();
      ov.max = ov.values.back();
      hasDiscrete = true;
      jv.kind = "table";
      jv.values = ov.values;
    }
    plan.spec.variables.push_back(ov);
    plan.variables.push_back(std::move(jv));
    plannedVars.push_back(
        {ov.name, ov.part, ov.value, ov.discrete, ov.min, ov.max, ov.values});
  }

  size_t gridProduct = 1;
  bool gridOverflow = false;
  if (!hasContinuous) {
    for (const optimize::Variable& v : plan.spec.variables) {
      if (gridProduct > std::numeric_limits<size_t>::max() / v.values.size()) {
        gridOverflow = true;
        break;
      }
      gridProduct *= v.values.size();
    }
  }

  if (p.contains("method")) {
    if (!p.at("method").is_string())
      throw std::runtime_error("`method` must be lm, grid, or pattern");
    const std::string ms = p.at("method").get<std::string>();
    if (!optimize::MethodFromString(ms, plan.spec.method))
      throw std::runtime_error("unknown method '" + ms +
                               "'; accepted: lm, grid, pattern");
    if (plan.spec.method == optimize::Method::LM && hasDiscrete)
      throw std::runtime_error(
          "method 'lm' requires continuous variables only; use 'pattern' for "
          "discrete/mixed variables or 'grid' for discrete variables");
    if (plan.spec.method == optimize::Method::Grid) {
      if (hasContinuous)
        throw std::runtime_error(
            "method 'grid' requires discrete variables only");
      if (gridOverflow || gridProduct > plan.spec.maxEvaluations)
        throw std::runtime_error("grid has " +
                                 (gridOverflow ? std::string("overflowing")
                                               : std::to_string(gridProduct)) +
                                 " combinations, over max_evaluations (" +
                                 std::to_string(plan.spec.maxEvaluations) +
                                 ")");
    }
  } else {
    if (!hasDiscrete)
      plan.spec.method = optimize::Method::LM;
    else if (!hasContinuous && !gridOverflow &&
             gridProduct <= plan.spec.maxEvaluations)
      plan.spec.method = optimize::Method::Grid;
    else
      plan.spec.method = optimize::Method::Pattern;
  }

  plan.model = PlanModelEffects(state, p, plannedVars);

  std::set<uint64_t> measurableIds;
  std::map<uint64_t, const req::Requirement*> measurableById;
  for (const req::Requirement& r : plan.model.measured) {
    measurableIds.insert(r.id);
    measurableById[r.id] = &r;
  }
  for (const sweep::StudyMeasure& sm : plan.model.studies) {
    measurableIds.insert(sm.requirement.id);
    measurableById[sm.requirement.id] = &sm.requirement;
  }
  std::map<uint64_t, std::string> notMeasuredReason;
  for (const SweepNotSwept& nm : plan.model.notSwept)
    notMeasuredReason[nm.id] = nm.why;

  if (p.contains("satisfy")) {
    const json& sat = p.at("satisfy");
    if (!sat.is_array())
      throw std::runtime_error("`satisfy` is a list of requirement ids");
    std::set<uint64_t> seenSat;
    for (const json& item : sat) {
      if (!item.is_number_integer() || item.get<int64_t>() < 0)
        throw std::runtime_error("`satisfy` holds requirement ids, not " +
                                 item.dump());
      const uint64_t id = item.get<uint64_t>();
      NeedRequirement(state, id);
      if (!measurableIds.contains(id)) {
        const auto whyIt = notMeasuredReason.find(id);
        throw std::runtime_error("satisfy requirement " + std::to_string(id) +
                                 " cannot be measured in this search: " +
                                 (whyIt != notMeasuredReason.end()
                                      ? whyIt->second
                                      : std::string("not measurable")));
      }
      if (seenSat.insert(id).second)
        plan.spec.satisfy.push_back(id);
    }
  } else {
    for (const uint64_t id : measurableIds)
      plan.spec.satisfy.push_back(id);
  }

  std::set<uint64_t> neededReqIds(plan.spec.satisfy.begin(),
                                  plan.spec.satisfy.end());

  if (p.contains("minimise")) {
    const json& minJ = p.at("minimise");
    if (!minJ.is_array())
      throw std::runtime_error(
          "`minimise` is a list of requirement ids or {expression} objects");
    for (const json& item : minJ) {
      if (item.is_number_integer() && item.get<int64_t>() >= 0) {
        const uint64_t id = item.get<uint64_t>();
        const req::Requirement& req = NeedRequirement(state, id);
        if (!req.IsNumeric())
          throw std::runtime_error("minimise requirement " +
                                   std::to_string(id) +
                                   " is a verdict requirement, not numeric");
        if (!measurableIds.contains(id)) {
          const auto whyIt = notMeasuredReason.find(id);
          throw std::runtime_error("minimise requirement " +
                                   std::to_string(id) +
                                   " cannot be measured in this search: " +
                                   (whyIt != notMeasuredReason.end()
                                        ? whyIt->second
                                        : std::string("not measurable")));
        }
        plan.spec.minimise.push_back({true, id, {}});
        neededReqIds.insert(id);
      } else if (item.is_object() && item.contains("expression") &&
                 item.at("expression").is_string()) {
        for (const auto& [k, v] : item.items()) {
          (void)v;
          if (k != "expression")
            throw std::runtime_error("minimise object takes only `expression`, "
                                     "not `" +
                                     k + "`");
        }
        const std::string expr = item.at("expression").get<std::string>();
        SymbolTable testScope = state.projectSymbols;
        for (const optimize::Variable& ov : plan.spec.variables)
          testScope[ov.name] = ov.value;
        const auto ev =
            ExpressionEngine::Default().EvaluateText(expr, testScope);
        if (!ev)
          throw std::runtime_error("minimise expression '" + expr +
                                   "': " + ev.error().message);
        plan.spec.minimise.push_back({false, 0, expr});
      } else {
        throw std::runtime_error(
            "`minimise` entries must be requirement ids or {expression}");
      }
    }
  }

  if (plan.spec.satisfy.empty() && plan.spec.minimise.empty())
    throw std::runtime_error(
        "optimize requires at least one measurable requirement in `satisfy` or "
        "target in `minimise`");

  // Prune unrequested requirements, studies, and motions so unselected slow
  // checks don't run at every candidate evaluation.
  std::erase_if(plan.model.measured, [&](const req::Requirement& r) {
    return !neededReqIds.contains(r.id);
  });
  std::erase_if(plan.model.studies, [&](const sweep::StudyMeasure& sm) {
    return !neededReqIds.contains(sm.requirement.id);
  });
  std::erase_if(plan.model.motions, [&](const sweep::MotionMeasure& mm) {
    for (const req::Requirement& r : plan.model.measured)
      if ((r.Kind() == "motion_value" || r.Kind() == "motion_clean") &&
          r.Document() == mm.assembly &&
          r.measure.at("study").get<uint64_t>() == mm.study)
        return false;
      else if (r.Kind() == "clearance" && r.Document() == mm.assembly &&
               r.measure.contains("motion_study") &&
               r.measure.at("motion_study").get<uint64_t>() == mm.study)
        return false;
    return true;
  });
  // Refresh needClashes & activeAssemblies after pruning.
  for (sweep::MotionMeasure& mm : plan.model.motions) {
    mm.needClashes = false;
    for (const req::Requirement& r : plan.model.measured)
      if (r.Kind() == "motion_clean" && r.Document() == mm.assembly &&
          r.measure.at("study").get<uint64_t>() == mm.study)
        mm.needClashes = true;
  }
  std::set<uint64_t> neededAsms;
  for (const req::Requirement& r : plan.model.measured)
    if (r.Kind() == "motion_value" || r.Kind() == "motion_clean" ||
        r.Kind() == "clearance")
      neededAsms.insert(r.Document());
  plan.model.activeAssemblies.assign(neededAsms.begin(), neededAsms.end());
  return plan;
}

OptimizePlan PlanOptimize(ui::AppState& state, const nlohmann::json& raw) {
  return PlanOptimize(state, RpcParams{raw});
}

OptimizeAnswer BuildOptimizeAnswer(const OptimizePlan& plan,
                                   const optimize::Output& optOut,
                                   double seconds, uint64_t job) {
  OptimizeAnswer out;
  out.job = job;
  out.method = optOut.method;
  out.feasible = optOut.feasible;
  out.evaluations = optOut.evaluations;
  out.stopped_by = optOut.stoppedBy;
  out.cancelled = optOut.cancelled;
  out.seconds = seconds;
  out.not_measured = plan.model.notSwept;
  out.variables = plan.variables;

  if (optOut.best) {
    OptimizePoint& bp = out.best.emplace();
    bp.cost = optOut.best->cost;
    for (size_t j = 0;
         j < plan.spec.variables.size() && j < optOut.best->values.size(); j++)
      bp.values[plan.spec.variables[j].name] = optOut.best->values[j];
    for (const optimize::RequirementResult& rr : optOut.best->requirements) {
      OptimizeRequirementReading r;
      r.id = rr.id;
      r.name = rr.name;
      r.state = rr.state;
      r.value = rr.value;
      if (!rr.unit.empty())
        r.unit = rr.unit;
      r.residual = rr.residual;
      if (!rr.note.empty())
        r.note = rr.note;
      bp.requirements.push_back(std::move(r));
    }
  }
  auto& startsOut = out.starts.emplace();
  for (const optimize::StartResult& sr : optOut.starts) {
    OptimizeStart s;
    s.cost = sr.cost;
    s.evaluations = sr.evaluations;
    for (size_t j = 0; j < plan.spec.variables.size() && j < sr.values.size();
         j++)
      s.values[plan.spec.variables[j].name] = sr.values[j];
    startsOut.push_back(std::move(s));
  }
  return out;
}

std::vector<RequirementChange> CollectRequirementChanges(
    ui::AppState& state,
    const std::vector<std::pair<uint64_t, std::string>>& beforeReported) {
  std::vector<RequirementChange> changed;
  for (const req::Requirement& r : state.requirements)
    if (r.Kind() == "expression") {
      changed = ChangedExpressions(state);
      break;
    }
  for (const auto& [id, beforeState] : beforeReported) {
    const req::Requirement* r = FindRequirement(state, id);
    if (r == nullptr)
      continue;
    const RequirementRow row = RowOf(state, *r);
    if (row.state != beforeState)
      changed.push_back(ChangeOfRow(row));
  }
  return changed;
}

// `overtaken`: the documents moved on while a search off the frame ran
// (ui::ProjectStamp), so its best point is for the model as it was.
void ApplyOptimizeAnswer(ui::AppState& state, const OptimizePlan& plan,
                         const optimize::Output& optOut, OptimizeAnswer& out,
                         bool overtaken = false) {
  if (!plan.apply)
    return;
  if (overtaken && optOut.best && !optOut.cancelled && optOut.feasible) {
    out.applied = false;
    out.not_applied = "the project changed while it searched (an edit, an "
                      "undo, a tab opened or closed): the best point is for "
                      "the model as it was, so it is left unapplied";
    return;
  }
  if (!optOut.best || optOut.cancelled || !optOut.feasible) {
    out.applied = false;
    out.not_applied = optOut.cancelled ? "the search was cancelled"
                      : !optOut.best
                          ? "nothing was evaluated"
                          : "no point it evaluated meets every requirement "
                            "in satisfy; best is the nearest, unapplied";
    return;
  }
  const auto beforeRep = SnapshotReportedStates(state);
  std::vector<ui::BatchVariableEdit> edits;
  edits.reserve(plan.spec.variables.size());
  for (size_t j = 0;
       j < plan.spec.variables.size() && j < optOut.best->values.size(); j++)
    edits.push_back({plan.spec.variables[j].name, plan.spec.variables[j].part,
                     sweep::ValueText(optOut.best->values[j])});
  const bool applied = ui::ApplyVariableEdits(state, edits);
  out.applied = applied;
  if (!applied) {
    out.not_applied = "a variable searched is no longer there to set";
    return;
  }
  if (state.document != nullptr) {
    static_cast<RegenSummary&>(out.regen.emplace()) =
        RegenSummaryOf(*state.document);
  } else {
    ProjectRegenSummary& reg = out.regen.emplace();
    reg.ok = true;
    for (size_t idx : plan.model.slots) {
      if (const Document* d = ui::SlotDoc(state, idx)) {
        const RegenSummary rs = RegenSummaryOf(*d);
        if (!rs.ok) {
          reg.ok = false;
          reg.failed.insert(reg.failed.end(), rs.failed.begin(),
                            rs.failed.end());
        }
      }
    }
  }
  AddProjectRegen(state, out.regen);
  std::vector<RequirementChange> moved =
      CollectRequirementChanges(state, beforeRep);
  if (!moved.empty())
    out.requirements = std::move(moved);
}

struct OptimizeRun {
  OptimizePlan plan;
  optimize::Inputs inputs;
  optimize::Progress progress;
  std::filesystem::path dir;
  std::thread thread;
  std::atomic<bool> finished{false};
  optimize::Output output;
  std::string error;
  std::chrono::steady_clock::time_point started;
  uint64_t stamp = 0; // ui::ProjectStamp of what it copied
  OptimizeRun() = default;
  OptimizeRun(const OptimizeRun&) = delete;
  OptimizeRun& operator=(const OptimizeRun&) = delete;
  ~OptimizeRun() {
    progress.cancel.store(true);
    if (thread.joinable())
      thread.join();
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
  }
};

optimize::Inputs OptimizeInputs(ui::AppState& state, const OptimizePlan& plan,
                                const std::filesystem::path& dir) {
  optimize::Inputs in;
  in.spec = plan.spec;
  sweep::Spec sweepSpec;
  for (const optimize::Variable& ov : plan.spec.variables)
    sweepSpec.variables.push_back({ov.name, ov.min, ov.max, ov.part, ov.value});
  in.sweep = BuildSweepInputs(state, sweepSpec, plan.model, plan.spec.budgetS,
                              plan.spec.budgetS, dir);
  return in;
}

OptimizeAnswer RunOptimizeHere(ui::AppState& state, const OptimizePlan& plan) {
  const auto started = std::chrono::steady_clock::now();
  const std::filesystem::path dir = SweepDir();
  struct Cleanup {
    std::filesystem::path dir;
    ~Cleanup() {
      std::error_code ec;
      std::filesystem::remove_all(dir, ec);
    }
  } cleanup{dir};
  const optimize::Inputs in = OptimizeInputs(state, plan, dir);
  optimize::Progress progress;
  const optimize::Output optOut = optimize::Run(in, progress);
  const double seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
          .count();
  OptimizeAnswer out = BuildOptimizeAnswer(plan, optOut, seconds, 0);
  ApplyOptimizeAnswer(state, plan, optOut, out);
  KeepOptimize(0, KeptOptimizeAnswer{out, {}});
  return out;
}

uint64_t StartOptimize(ui::AppState& state, OptimizePlan plan, uint64_t owner) {
  auto run = std::make_shared<OptimizeRun>();
  run->dir = SweepDir();
  run->inputs = OptimizeInputs(state, plan, run->dir);
  run->plan = std::move(plan);
  run->started = std::chrono::steady_clock::now();
  run->stamp = ui::ProjectStamp(state);
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = kOptimizeKind;
  job->label = "Optimize: reading the copies";
  job->cancellable = true;
  job->owner = owner;
  job->fraction.store(0.0);
  ui::BackgroundJob* raw = job.get();
  job->finish = [run, raw](ui::AppState& st) {
    if (raw->cancel.load())
      run->progress.cancel.store(true);
    {
      std::lock_guard lock(run->progress.mutex);
      if (!run->progress.label.empty())
        raw->label = "Optimize: " + run->progress.label;
    }
    raw->fraction.store(
        std::min(1.0, static_cast<double>(run->progress.evaluations.load()) /
                          static_cast<double>(std::max<size_t>(
                              1, run->plan.spec.maxEvaluations))));
    if (!run->finished.load(std::memory_order_acquire))
      return false;
    run->thread.join();
    const double seconds = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - run->started)
                               .count();
    if (!run->error.empty()) {
      raw->error = run->error;
      KeepOptimize(raw->id, KeptOptimizeAnswer{std::nullopt, run->error});
    } else {
      OptimizeAnswer ans =
          BuildOptimizeAnswer(run->plan, run->output, seconds, raw->id);
      ApplyOptimizeAnswer(st, run->plan, run->output, ans,
                          ui::ProjectStamp(st) != run->stamp);
      KeepOptimize(raw->id, KeptOptimizeAnswer{ans, {}});
    }
    return true;
  };
  job->done.store(true);
  const uint64_t id = ui::StartBackgroundJob(state, std::move(job)).id;
  run->thread = std::thread([r = run.get()] {
    try {
      r->output = optimize::Run(r->inputs, r->progress);
    } catch (const std::exception& e) {
      r->error = e.what();
    }
    r->finished.store(true, std::memory_order_release);
  });
  return id;
}

const KeptOptimizeAnswer* KeptOptimize(uint64_t job) {
  for (const auto& [id, answer] : Optimizes().answers)
    if (id == job)
      return &answer;
  return nullptr;
}

OptimizeAnswer OptimizeAnswerFor(uint64_t job) {
  const KeptOptimizeAnswer* a = KeptOptimize(job);
  if (a == nullptr)
    throw std::runtime_error("optimize job " + std::to_string(job) +
                             " has no answer kept");
  if (!a->answer)
    throw std::runtime_error("optimize (job " + std::to_string(job) +
                             ") failed: " + a->error);
  return *a->answer;
}

OptimizeResult OptimizeResultOf(const OptimizeAnswer& a) {
  OptimizeResult out;
  out.applied = a.applied;
  out.best = a.best;
  out.cancelled = a.cancelled;
  out.evaluations = a.evaluations;
  out.feasible = a.feasible;
  out.job = a.job;
  out.method = a.method;
  out.not_applied = a.not_applied;
  out.not_measured = a.not_measured;
  out.regen = a.regen;
  out.requirements = a.requirements;
  out.seconds = a.seconds;
  out.starts = a.starts;
  out.stopped_by = a.stopped_by;
  out.variables = a.variables;
  return out;
}

class OptimizeWait : public Parking {
public:
  explicit OptimizeWait(uint64_t job) : m_job(job) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    if (ui::FindBackgroundJobById(state, m_job))
      return Next::Wait;
    for (const char* k :
         {"apply", "async", "budget_s", "documents", "max_evaluations",
          "method", "minimise", "outlive_client", "satisfy", "seed", "starts",
          "variables"})
      if (p.contains(k))
        (void)p.at(k);
    answer = Answer(OptimizeAnswerFor(m_job));
    return Next::Answer;
  }

private:
  uint64_t m_job;
};

json EnginePlan(ui::AppState& state, const json& params) {
  return Answer(PlanAnswer(PlanSweep(state, RpcParams{params})));
}

uint64_t EngineStart(ui::AppState& state, const json& params) {
  ui::RefreshLinks(state); // the gate (derived.md#copies-that-keep-up)
  return StartSweep(state, PlanSweep(state, RpcParams{params}), 0);
}

json EngineResult(ui::AppState&, uint64_t job) {
  const KeptSweepAnswer* a = KeptSweep(job);
  if (a == nullptr)
    return json();
  if (!a->answer)
    return json{{"job", job}, {"error", a->error}};
  return Answer(*a->answer);
}

uint64_t PanelOptimizeStart(ui::AppState& state, const json& params) {
  ui::RefreshLinks(state);
  return StartOptimize(state, PlanOptimize(state, params), 0);
}

json PanelOptimizeResult(ui::AppState&, uint64_t job) {
  const KeptOptimizeAnswer* a = KeptOptimize(job);
  if (a == nullptr)
    return json();
  if (!a->answer)
    return json{{"job", job}, {"error", a->error}};
  return Answer(*a->answer);
}

void EngineRefresh(ui::AppState& state) {
  for (const req::Requirement& r : state.requirements)
    if (r.Kind() == "expression") {
      RefreshExpressions(state);
      return;
    }
}

// The panel's rows take their input hashes on the frame, and the first of a
// session reads every placed body's digest (inputhash::ShapeDigest, a few
// BinTools round trips each): 2.2 s on the FS car. So the panel first takes
// the digests it has not got on a worker -- each on a deep copy, as the
// tessellation and the fit take theirs, the frame running meanwhile -- and
// draws its rows "checking" until they land
// (docs/requirements/README.md#the-panel).
constexpr const char* kDigestJobKind = "requirements-digests";
size_t g_panelWarmMin = 16; // fewer missing: taken on the frame, as before
uint64_t g_panelDigestsLanded = 0; // moves the panel's cache when they land

// Every body the rows can read: each part document's, and each assembly's
// placed parts in the configurations it places them in.
std::vector<CADShape> ShapesWithoutDigest(ui::AppState& state) {
  std::vector<CADShape> out;
  std::set<std::pair<const void*, uint64_t>> seen;
  const auto add = [&](const Document* d) {
    if (d == nullptr)
      return;
    for (const Body& b : d->GetBodies())
      if (b.shape.IsValid() &&
          seen.insert({b.shape.GeometryId(), b.shape.PlacementId()}).second &&
          !inputhash::KnowsShapeDigest(b.shape))
        out.push_back(b.shape);
  };
  const auto parts = ui::PartResolverFor(state);
  const auto assemblies = ui::AssemblyResolverFor(state);
  for (size_t i = 0; i < state.parts.size(); i++) {
    add(ui::SlotDoc(state, i));
    if (const AssemblyDocument* a = ui::SlotAssembly(state, i))
      for (const auto& [part, configuration] :
           assembly::SubtreePartConfigurations(*a, assemblies))
        add(parts(part, configuration));
  }
  return out;
}

bool StartPanelDigests(ui::AppState& state) {
  if (ui::BackgroundJobRunning(state, kDigestJobKind))
    return true;
  std::vector<CADShape> missing = ShapesWithoutDigest(state);
  if (missing.size() < g_panelWarmMin ||
      missing.size() > inputhash::kShapeMemoCapacity)
    return false; // a few, or more than the memo keeps: on the frame
  struct Item {
    CADShape shape;
    uint64_t digest = 0;
    bool ok = false;
  };
  auto items = std::make_shared<std::vector<Item>>();
  for (CADShape& s : missing)
    items->push_back({std::move(s)});
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = kDigestJobKind;
  job->label = "Reading the model for the requirements";
  job->cancellable = false;
  ui::BackgroundJob* raw = job.get();
  job->thread = std::thread([items, raw] {
    std::atomic<size_t> done{0};
    parallel::For(items->size(), [&](size_t k) {
      ArmOccSignalHandlers();
      Item& it = (*items)[k];
      try {
        const CADShape copy =
            it.shape.DetachedUnlocated().LocatedLike(it.shape);
        if (copy.IsValid()) {
          it.digest = inputhash::ShapeDigestOf(copy.GetShape());
          it.ok = true;
        }
      } catch (...) {
        it.ok = false; // left to the frame, which takes it as before
      }
      raw->fraction.store(static_cast<double>(done.fetch_add(1) + 1) /
                          static_cast<double>(items->size()));
    });
    raw->done.store(true); // last
  });
  job->finish = [items, raw](ui::AppState&) -> bool {
    size_t n = 0;
    for (const Item& it : *items)
      if (it.ok) {
        inputhash::RememberShapeDigest(it.shape, it.digest);
        n++;
      }
    g_panelDigestsLanded++;
    LOG_INFO("requirements: {} body digests taken off the frame in {:.2f} s", n,
             std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                           raw->started)
                 .count());
    return true;
  };
  ui::StartBackgroundJob(state, std::move(job));
  return true;
}

// Each requirement's row while the digests are taken: its last evidence as
// it stands, state "checking".
json CheckingRows(ui::AppState& state) {
  std::vector<RequirementRow> typed;
  json rows = json::array();
  for (const req::Requirement& r : state.requirements) {
    RequirementRow row = RowOf(state, r, "checking");
    rows.push_back(Answer(row));
    typed.push_back(std::move(row));
  }
  json rules = json::array();
  for (const RuleSummary& g : RulesOf(typed))
    rules.push_back(Answer(g));
  return {{"requirements", rows}, {"rules", rules}, {"summary", Summary(rows)}};
}

uint64_t g_panelRowsRev = 0;

const json& PanelRows(ui::AppState& state) {
  static uint64_t stamp = ~0ull, landed = ~0ull;
  static json cached;
  static json checkingCached;
  const uint64_t now = ContentStamp(state);
  if (now != stamp || landed != g_panelDigestsLanded) {
    if (StartPanelDigests(state)) {
      checkingCached = CheckingRows(state);
      g_panelRowsRev++;
      return checkingCached; // asked again each frame until they land
    }
    stamp = now;
    landed = g_panelDigestsLanded;
    cached = RowsJson(state, nullptr);
    g_panelRowsRev++;
  }
  return cached;
}

uint64_t PanelRowsVersion() { return g_panelRowsRev; }

uint64_t PanelCheck(ui::AppState& state, bool recompute) {
  return StartRequirementsCheck(state, recompute);
}

[[maybe_unused]] const bool kEngineInstalled = [] {
  ui::SetRequirementsEngine(
      {&PanelRows, &PanelRowsVersion, &PanelCheck, &EngineRefresh, &EnginePlan,
       &EngineStart, &EngineResult, &PanelOptimizeStart, &PanelOptimizeResult});
  return true;
}();

} // namespace

// ---- `expect` (docs/scripting/rpc.md#expect) -------------------------------
//
// What a build says it should produce, judged by the requirement code: one
// transient requirement per number, measured by the kind's own function and
// judged by Judge, as a stored one is. Nothing is stored and no evidence is
// written, so a requirement stating the same number and this agree by
// construction.

namespace {

constexpr const char* kExpectKeys[] = {
    "volume_mm3", "mass_g", "body_count", "bbox_mm", "tolerance_pct", "part"};

ContractError ExpectRefusal(const std::string& method, const std::string& key,
                            const json& expected, const json& observed,
                            const std::string& why) {
  return ContractError(method, "invalid_argument", "/params/expect/" + key,
                       expected, observed,
                       method + ": expect." + key + " " + why +
                           ". Nothing was run, and the document is unchanged.");
}

// The slot id of a part's live document.
uint64_t SlotIdOf(ui::AppState& state, const Document* doc) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (ui::SlotDoc(state, i) == doc)
      return state.parts[i].id;
  return 0;
}

std::string Number(double v) { return std::format("{:.6g}", v); }

} // namespace

Expectations ReadExpectations(ui::AppState& state, const json& spec,
                              const std::string& method) {
  if (!spec.is_object())
    throw ContractError(method, "invalid_argument", "/params/expect",
                        "an object", spec,
                        method + ": expect is {volume_mm3?, mass_g?, "
                                 "body_count?, bbox_mm?, tolerance_pct?, "
                                 "part?}");
  std::vector<std::string> accepted(std::begin(kExpectKeys),
                                    std::end(kExpectKeys));
  for (auto it = spec.begin(); it != spec.end(); ++it)
    if (std::find(accepted.begin(), accepted.end(), it.key()) ==
        accepted.end()) {
      ContractError e(method, "unknown_argument", "/params/expect/" + it.key(),
                      accepted, it.key(),
                      method + ": expect has no key '" + it.key() +
                          "' (accepted: " + KnownList(accepted) +
                          "). Nothing was run, and the document is "
                          "unchanged.");
      e.diagnostic["accepted"] = accepted;
      throw e;
    }
  const auto nonNegative = [&](const char* key) {
    if (spec.contains(key) &&
        !(spec.at(key).is_number() && spec.at(key).get<double>() >= 0.0))
      throw ExpectRefusal(method, key, "a number >= 0", spec.at(key),
                          "is a number, at least 0");
  };
  nonNegative("volume_mm3");
  nonNegative("mass_g");
  if (spec.contains("body_count") &&
      !(spec.at("body_count").is_number_integer() &&
        spec.at("body_count").get<int64_t>() >= 0))
    throw ExpectRefusal(method, "body_count", "an integer >= 0",
                        spec.at("body_count"), "is a count, a whole number");
  if (spec.contains("bbox_mm")) {
    const json& b = spec.at("bbox_mm");
    bool ok = b.is_array() && b.size() == 3;
    for (size_t i = 0; ok && i < 3; i++)
      ok = b[i].is_number() && b[i].get<double>() >= 0.0;
    if (!ok)
      throw ExpectRefusal(method, "bbox_mm", "[x, y, z], three numbers >= 0", b,
                          "is the size of the measured box, [x, y, z] in mm");
  }
  const bool numbers = spec.contains("volume_mm3") || spec.contains("mass_g") ||
                       spec.contains("bbox_mm");
  if (spec.contains("tolerance_pct") &&
      !(spec.at("tolerance_pct").is_number() &&
        spec.at("tolerance_pct").get<double>() >= 0.0))
    throw ExpectRefusal(method, "tolerance_pct", "a number >= 0",
                        spec.at("tolerance_pct"),
                        "is a percentage, at least 0");
  if (numbers && !spec.contains("tolerance_pct"))
    throw ExpectRefusal(method, "tolerance_pct", "a number >= 0", nullptr,
                        "is required beside volume_mm3, mass_g or bbox_mm: "
                        "how close your own arithmetic is, in percent, is "
                        "yours to state (body_count is exact)");
  if (!numbers && !spec.contains("body_count"))
    throw ExpectRefusal(method, "volume_mm3", "a number to check", nullptr,
                        "-- an expect states at least one of volume_mm3, "
                        "mass_g, body_count, bbox_mm");

  Expectations out;
  out.spec = spec;
  if (spec.contains("part")) {
    const Document* doc = nullptr;
    try {
      doc = ResolvePartParam(state, spec.at("part"));
    } catch (const std::exception& e) {
      throw ExpectRefusal(method, "part",
                          "a part's name, stable id or slot "
                          "index (list_parts)",
                          spec.at("part"),
                          std::string("names no part: ") + e.what());
    }
    out.document = SlotIdOf(state, doc);
  } else if (state.document) {
    out.document = SlotIdOf(state, state.document.get());
  } else if (state.assembly && state.activePart >= 0 &&
             state.activePart < static_cast<int>(state.parts.size())) {
    out.document = state.parts[state.activePart].id;
    out.assembly = true;
  } else {
    const char* tab = state.drawing ? "a drawing"
                      : state.job   ? "a CAM job"
                      : state.sim   ? "a simulation"
                                    : "no document";
    throw ExpectRefusal(method, "part", "a part or an assembly tab", nullptr,
                        std::string("-- the active tab is ") + tab +
                            ", which has no bodies to judge; name a part "
                            "with expect.part");
  }
  if (out.document == 0)
    throw ExpectRefusal(method, "part", "a loaded part",
                        spec.value("part", json()),
                        "names a part that is not loaded");
  if (out.assembly)
    for (const char* key : {"body_count", "bbox_mm"})
      if (spec.contains(key))
        throw ExpectRefusal(method, key, "volume_mm3 or mass_g", spec.at(key),
                            "is a part's: an assembly tab is judged on "
                            "volume_mm3 and mass_g (name a part with "
                            "expect.part)");
  return out;
}

ExpectAnswer ExpectAnswerOf(ui::AppState& state, const Expectations& x) {
  const json& spec = x.spec;
  const double tol = spec.value("tolerance_pct", 0.0);
  struct Ask {
    std::string quantity, kind, axis;
    double expected;
    bool exact;
  };
  std::vector<Ask> asks;
  if (spec.contains("volume_mm3"))
    asks.push_back({"volume_mm3", "volume", "",
                    spec.at("volume_mm3").get<double>(), false});
  if (spec.contains("mass_g"))
    asks.push_back(
        {"mass_g", "mass", "", spec.at("mass_g").get<double>(), false});
  if (spec.contains("body_count"))
    asks.push_back({"body_count", "body_count", "",
                    static_cast<double>(spec.at("body_count").get<int64_t>()),
                    true});
  if (spec.contains("bbox_mm"))
    for (int i = 0; i < 3; i++)
      asks.push_back({std::string("bbox_mm.") + "xyz"[i], "bbox",
                      std::string(1, "xyz"[i]),
                      spec.at("bbox_mm")[i].get<double>(), false});

  ExpectAnswer out;
  std::vector<std::string> missed;
  bool ok = true;
  for (const Ask& a : asks) {
    req::Requirement r;
    r.name = "expect " + a.quantity;
    r.measure = {{"kind", a.kind}, {"document", x.document}};
    if (!a.axis.empty())
      r.measure["axis"] = a.axis;
    const double band = a.exact ? 0.0 : std::abs(a.expected) * tol / 100.0;
    r.bound.kind = "within";
    r.bound.min = a.expected - band;
    r.bound.max = a.expected + band;
    ExpectCheck check;
    check.quantity = a.quantity;
    check.expected = a.expected;
    try {
      Taken t;
      if (a.kind == "volume" || a.kind == "mass")
        t = MeasureMass(state, r.measure, a.kind == "mass");
      else if (a.kind == "body_count")
        t = MeasureBodyCount(state, r.measure);
      else
        t = MeasureBox(state, r.measure);
      req::Evidence e;
      Judge(state, r, t, e);
      const double measured = *e.value;
      check.measured = measured;
      check.unit = e.unit;
      check.pass = e.pass;
      if (a.expected != 0.0)
        check.deviation_pct =
            (measured - a.expected) / std::abs(a.expected) * 100.0;
      if (!e.pass) {
        std::string why = a.quantity + ": measured " + Number(measured) +
                          ", expected " + Number(a.expected);
        std::vector<std::string> said;
        if (check.deviation_pct)
          said.push_back(std::format("{:+.2f} %", *check.deviation_pct));
        if (!a.exact)
          said.push_back("tolerance " + Number(tol) + " %");
        if (!said.empty())
          why += " (" + said[0] + (said.size() > 1 ? ", " + said[1] : "") + ")";
        missed.push_back(why);
      }
    } catch (const std::exception& e) {
      check.measured.reset();
      check.pass = false;
      check.error = e.what();
      missed.push_back(a.quantity + ": could not be measured: " + e.what());
    }
    ok = ok && check.pass;
    out.checks.push_back(std::move(check));
  }
  out.ok = ok;
  if (!ok)
    out.expect_failed = std::move(missed);
  return out;
}

json JudgeExpectations(ui::AppState& state, const Expectations& x) {
  return Answer(ExpectAnswerOf(state, x));
}

namespace {

// check_expect's params as the `expect` object batch takes.
json ExpectSpecOf(const RpcParams& p) {
  json spec = json::object();
  for (const char* k : kExpectKeys)
    if (p.contains(k))
      spec[k] = p.at(k);
  return spec;
}

// A verdict's bound, when a requirement does not spell it.
req::Bound PassBound() { return req::BoundFromJson(json{{"kind", "pass"}}); }

} // namespace

std::span<const MethodDoc> RequirementMethodDocs() {
  return RequirementMethods;
}

bool IsRequirementsMethod(const std::string& method) {
  for (const MethodDoc& d : RequirementMethods)
    if (method == d.name)
      return true;
  return false;
}

RequirementStanding StandingOf(ui::AppState& state, const req::Requirement& r) {
  RequirementStanding out;
  std::string why;
  const uint64_t hash = CurrentHash(state, r, why);
  out.state = req::StateOf(r, why, hash);
  out.note = NoteFor(r, out.state, why);
  if (out.note.empty())
    out.note = r.evidence.error;
  return out;
}

json RequirementRows(ui::AppState& state) { return RowsJson(state, nullptr); }

namespace testing {
nlohmann::json PanelRowsNow(ui::AppState& state) { return PanelRows(state); }
void SetPanelDigestMinimum(size_t n) { g_panelWarmMin = n == 0 ? 16 : n; }
uint64_t ReportedInputHashesTaken() { return g_reportedHashesTaken.load(); }
uint64_t RequirementInputHash(ui::AppState& state, uint64_t id) {
  for (const req::Requirement& r : state.requirements)
    if (r.id == id) {
      std::string why;
      return CurrentHash(state, r, why);
    }
  return 0;
}
} // namespace testing

void SetTestRequirementHold(int ms) { g_testHoldMs.store(std::max(0, ms)); }

void SetTestSweepHold(int ms) { g_testSweepHoldMs.store(std::max(0, ms)); }

json RefreshExpressionRequirements(ui::AppState& state) {
  for (const req::Requirement& r : state.requirements)
    if (r.Kind() == "expression")
      return RefreshExpressions(state);
  return json::array();
}

std::vector<std::pair<uint64_t, std::string>>
SnapshotReportedStates(ui::AppState& state) {
  std::vector<std::pair<uint64_t, std::string>> out;
  for (const req::Requirement& r : state.requirements)
    if (r.Kind() == "reported")
      out.emplace_back(r.id, RowOf(state, r).state);
  return out;
}

std::vector<RequirementChange> RequirementChangesAfterCall(
    ui::AppState& state,
    const std::vector<std::pair<uint64_t, std::string>>& beforeReported) {
  return CollectRequirementChanges(state, beforeReported);
}

nlohmann::json RefreshRequirementsAfterCall(
    ui::AppState& state,
    const std::vector<std::pair<uint64_t, std::string>>& beforeReported) {
  return json(CollectRequirementChanges(state, beforeReported));
}

uint64_t StartRequirementsCheck(ui::AppState& state, bool recompute) {
  ui::RefreshLinks(state); // the gate (derived.md#copies-that-keep-up)
  if (ui::FindBackgroundJob(state, kJobKind))
    return ui::FindBackgroundJob(state, kJobKind)->id;
  std::vector<uint64_t> ids, asked;
  for (const req::Requirement& r : state.requirements) {
    asked.push_back(r.id);
    if (r.Kind() != "reported" && (recompute || !Current(state, r)))
      ids.push_back(r.id);
  }
  if (ids.empty())
    return 0;
  uint64_t job = 0;
  StartCheck(state, std::move(ids), std::move(asked), recompute, 0, &job);
  return job;
}

std::unique_ptr<Parking> ParkRequirementsRequest(ui::AppState& state,
                                                 const std::string& m,
                                                 const json& request) {
  // A synchronous design_sweep: its job, waited on off the frame. One the
  // handler would refuse is left to it, in its own words.
  if (m == kSweepKind && request.is_object() &&
      request.value("async", json(false)) == json(false)) {
    try {
      ui::ReapBackgroundJobs(state);
      ui::RefreshLinks(state);
      const RpcParams p{request};
      SweepPlan plan = PlanSweep(state, p);
      const bool outlive =
          request.value("outlive_client", json(false)) == json(true);
      const uint64_t job =
          StartSweep(state, std::move(plan), outlive ? 0 : state.rpcConnection);
      return std::make_unique<SweepWait>(job);
    } catch (...) {
      return nullptr;
    }
  }
  if (m == kOptimizeKind && request.is_object() &&
      request.value("async", json(false)) == json(false)) {
    try {
      ui::ReapBackgroundJobs(state);
      ui::RefreshLinks(state);
      const RpcParams p{request};
      OptimizePlan plan = PlanOptimize(state, p);
      const bool outlive =
          request.value("outlive_client", json(false)) == json(true);
      const uint64_t job = StartOptimize(state, std::move(plan),
                                         outlive ? 0 : state.rpcConnection);
      return std::make_unique<OptimizeWait>(job);
    } catch (...) {
      return nullptr;
    }
  }
  // A synchronous check with something to measure: the same job the async
  // form starts, waited on off the frame. Anything the handler would refuse
  // (a requirement that does not exist, a check already running) or answer
  // at once (nothing to measure) is left to it, in its own words.
  if (m != "check_requirements" || !request.is_object() ||
      request.value("async", json(false)) != json(false))
    return nullptr;
  try {
    ui::ReapBackgroundJobs(state);
    if (ui::FindBackgroundJob(state, kJobKind))
      return nullptr;
    std::vector<uint64_t> ids;
    if (request.contains("ids")) {
      for (const json& v : request.at("ids")) {
        if (!v.is_number_unsigned() ||
            FindRequirement(state, v.get<uint64_t>()) == nullptr)
          return nullptr;
        ids.push_back(v.get<uint64_t>());
      }
    } else {
      for (const req::Requirement& r : state.requirements)
        ids.push_back(r.id);
    }
    const bool recompute =
        request.value("recompute", json(false)) == json(true);
    const bool outlive =
        request.value("outlive_client", json(false)) == json(true);
    std::vector<uint64_t> todo;
    for (uint64_t id : ids) {
      const req::Requirement& req = *FindRequirement(state, id);
      if (req.Kind() != "reported" && (recompute || !Current(state, req)))
        todo.push_back(id);
    }
    if (todo.empty())
      return nullptr;
    uint64_t job = 0;
    auto run = StartCheck(state, std::move(todo), ids, recompute,
                          outlive ? 0 : state.rpcConnection, &job);
    return std::make_unique<CheckWait>(job, std::move(run), std::move(ids));
  } catch (...) {
    return nullptr; // the handler says what is wrong
  }
}

namespace {

bool HasDeclaredInputs(const req::Requirement& r) {
  if (!r.measure.contains("inputs") || !r.measure.at("inputs").is_object())
    return false;
  const json& in = r.measure.at("inputs");
  for (const char* k : {"documents", "studies", "motion_studies", "variables"})
    if (in.contains(k) && in.at(k).is_array() && !in.at(k).empty())
      return true;
  return false;
}

ReportedEvidenceAnswer ReportEvidence(ui::AppState& state, const RpcParams& p) {
  const json& rows = p.at("rows");
  if (!rows.is_array())
    throw std::runtime_error(
        "report_evidence: `rows` is a list of {id, input_hash, value? | pass?, "
        "values?, detail?, version?, error?}");

  struct PendingReport {
    size_t index = 0;
    req::Evidence evidence;
  };
  std::vector<PendingReport> pending;
  pending.reserve(rows.size());
  std::set<uint64_t> seenIds;

  for (size_t i = 0; i < rows.size(); ++i) {
    const json& raw = rows[i];
    readctx::RefuseUnknownKeys(raw,
                               {"id", "input_hash", "value", "pass", "values",
                                "detail", "version", "error"},
                               "report_evidence row");
    if (!raw.contains("id") || !readctx::IsWhole(raw.at("id")))
      throw std::runtime_error(
          "report_evidence row: `id` must be a requirement id (whole number)");
    const uint64_t id = raw.at("id").get<uint64_t>();
    const req::Requirement& live = NeedRequirement(state, id);
    if (!seenIds.insert(id).second)
      throw std::runtime_error("report_evidence: requirement " +
                               std::to_string(id) +
                               " appears more than once in `rows`");
    if (live.Kind() != "reported")
      throw std::runtime_error("report_evidence: requirement " +
                               std::to_string(id) + " ('" + live.name +
                               "') has measure kind '" + live.Kind() +
                               "', not 'reported'");

    if (!raw.contains("input_hash") || !raw.at("input_hash").is_string())
      throw std::runtime_error(
          "report_evidence: requirement " + std::to_string(id) +
          " needs string `input_hash` (0x + 16 hex digits)");
    const std::string hashText = raw.at("input_hash").get<std::string>();
    uint64_t reportedHash = 0;
    if (!inputhash::FromHex(hashText, reportedHash))
      throw std::runtime_error("report_evidence: requirement " +
                               std::to_string(id) + " input_hash '" + hashText +
                               "' is not 0x + 16 hex digits");

    std::string why;
    const uint64_t current = CurrentHash(state, live, why);
    if (!why.empty())
      throw std::runtime_error("report_evidence: requirement " +
                               std::to_string(id) + " ('" + live.name +
                               "') is unresolved: " + why);
    if (reportedHash != current)
      throw ContractError(
          "report_evidence", "stale_revision",
          "/params/rows/" + std::to_string(i) + "/input_hash",
          inputhash::Hex(current), hashText,
          "report_evidence: requirement " + std::to_string(id) + " ('" +
              live.name + "') is stale: reported against " + hashText +
              ", current input_hash is " + inputhash::Hex(current));

    req::Evidence ev;
    ev.taken = true;
    ev.inputHash = current;
    ev.revision = live.revision;
    ev.checkedAt = Now();

    std::string version;
    if (raw.contains("version")) {
      if (!raw.at("version").is_string())
        throw std::runtime_error("report_evidence: requirement " +
                                 std::to_string(id) +
                                 " `version` must be a string");
      version = raw.at("version").get<std::string>();
    }
    ev.reported = req::Evidence::Reported{
        live.measure.value("by", std::string()), std::move(version)};

    json detail = json::object();
    if (raw.contains("detail")) {
      if (!raw.at("detail").is_object())
        throw std::runtime_error("report_evidence: requirement " +
                                 std::to_string(id) +
                                 " `detail` must be a JSON object");
      detail = raw.at("detail");
      if (detail.contains("findings")) {
        const json& f = detail.at("findings");
        if (!f.is_array() ||
            !std::all_of(f.begin(), f.end(),
                         [](const json& s) { return s.is_string(); }))
          throw std::runtime_error(
              "report_evidence: requirement " + std::to_string(id) +
              " `detail.findings` must be a list of strings");
      }
      if (detail.contains("values")) {
        const json& v = detail.at("values");
        if (!v.is_object() ||
            !std::all_of(v.begin(), v.end(), [](const json& x) {
              return (x.is_number() && std::isfinite(x.get<double>())) ||
                     x.is_string();
            }))
          throw std::runtime_error(
              "report_evidence: requirement " + std::to_string(id) +
              " `detail.values` must be an object {name: number | string}");
      }
    }

    if (raw.contains("values")) {
      const json& vals = raw.at("values");
      if (!vals.is_object())
        throw std::runtime_error(
            "report_evidence: requirement " + std::to_string(id) +
            " `values` must be an object {name: number | string}");
      for (const auto& [k, v] : vals.items()) {
        if (!((v.is_number() && std::isfinite(v.get<double>())) ||
              v.is_string()))
          throw std::runtime_error("report_evidence: requirement " +
                                   std::to_string(id) + " `values['" + k +
                                   "']` must be a finite number or string");
      }
      if (!vals.empty()) {
        if (detail.contains("values"))
          throw std::runtime_error(
              "report_evidence: requirement " + std::to_string(id) +
              " names `values` both at top level and in `detail.values`");
        detail["values"] = vals;
      }
    }

    if (raw.contains("error")) {
      if (!raw.at("error").is_string() ||
          raw.at("error").get<std::string>().empty())
        throw std::runtime_error("report_evidence: requirement " +
                                 std::to_string(id) +
                                 " `error` must be a non-empty string");
      if (raw.contains("value") || raw.contains("pass"))
        throw std::runtime_error(
            "report_evidence: requirement " + std::to_string(id) +
            " cannot set `error` alongside `value` or `pass`");
      ev.error = raw.at("error").get<std::string>();
      ev.pass = false;
      ev.detail = std::move(detail);
    } else {
      // `values` are numbers the script held, not something the app can
      // watch: only declared inputs make the row go stale when they move.
      if (!HasDeclaredInputs(live))
        throw std::runtime_error(
            "report_evidence: requirement " + std::to_string(id) + " ('" +
            live.name +
            "') declares no `inputs`: name the documents, studies or "
            "variables it was computed from (set_requirement)");

      if (live.IsNumeric()) {
        if (raw.contains("pass"))
          throw std::runtime_error(
              "report_evidence: requirement " + std::to_string(id) +
              " is a numeric requirement (bound `" + live.bound.kind +
              "`): report `value`, not `pass`");
        if (!raw.contains("value") || !raw.at("value").is_number() ||
            !std::isfinite(raw.at("value").get<double>()))
          throw std::runtime_error("report_evidence: requirement " +
                                   std::to_string(id) +
                                   " is numeric: finite `value` is required");
        Taken t;
        t.value = raw.at("value").get<double>();
        t.unit = live.measure.value("unit", std::string());
        t.detail = std::move(detail);
        Judge(state, live, t, ev);
      } else {
        if (raw.contains("value"))
          throw std::runtime_error(
              "report_evidence: requirement " + std::to_string(id) +
              " is a verdict requirement (bound `pass`): report `pass`, not "
              "`value`");
        if (!raw.contains("pass") || !raw.at("pass").is_boolean())
          throw std::runtime_error("report_evidence: requirement " +
                                   std::to_string(id) +
                                   " is a verdict: boolean `pass` is required");
        ev.pass = raw.at("pass").get<bool>();
        ev.detail = std::move(detail);
      }
    }

    const size_t idx = static_cast<size_t>(&live - state.requirements.data());
    pending.push_back({idx, std::move(ev)});
  }

  for (PendingReport& pr : pending)
    state.requirements[pr.index].evidence = std::move(pr.evidence);
  if (!pending.empty())
    MarkRequirementsEdited(state);

  RequirementList list = RowsOf(state, nullptr, p.value("detail", false));
  ReportedEvidenceAnswer out;
  out.receipt = ReceiptOf(ReceiptFor(list.requirements));
  out.all_pass = list.all_pass;
  out.not_converged = std::move(list.not_converged);
  out.requirements = std::move(list.requirements);
  out.rules = std::move(list.rules);
  out.summary = list.summary;
  return out;
}

} // namespace

std::optional<json> HandleRequirementsRpc(ui::AppState& state,
                                          const std::string& m,
                                          const RpcParams& p) {
  if (m == "check_expect") {
    // rpc-params: bbox_mm, body_count, mass_g, part, tolerance_pct, volume_mm3
    const ExpectAnswer answer =
        ExpectAnswerOf(state, ReadExpectations(state, ExpectSpecOf(p), m));
    return remote::Answer(answer);
  }
  if (m == "add_requirement") {
    req::Requirement r;
    r.name = p.at("name").get<std::string>();
    if (r.name.empty())
      throw std::runtime_error("a requirement needs a name: what it is");
    r.source = p.value("source", std::string());
    r.rule = p.value("rule", std::string());
    r.measure = p.at("measure");
    // A verdict (contact, insertion, contained_in, sourced...) has one
    // bound, `pass`, so it need not be spelled; a number's must be.
    const std::string kind = r.measure.is_object() &&
                                     r.measure.contains("kind") &&
                                     r.measure.at("kind").is_string()
                                 ? r.measure.at("kind").get<std::string>()
                                 : std::string();
    const bool verdictReported = kind == "reported" && r.measure.is_object() &&
                                 !r.measure.contains("unit");
    if (!p.contains("bound") && !kind.empty() &&
        (verdictReported ||
         (kind != "reported" && !req::MeasureKeys(kind).empty() &&
          !req::IsNumericKind(kind))))
      r.bound = PassBound();
    else if (!p.contains("bound") && kind == "line_of_sight") {
      r.bound.kind = "at_most";
      r.bound.value = ExprValue(0.0);
    } else
      r.bound = req::BoundFromJson(p.at("bound"));
    RequirementAdded added;
    added.requirement = AddRequirement(state, std::move(r));
    added.id = added.requirement.id;
    return remote::Answer(added);
  }
  if (m == "set_requirement") {
    req::Requirement& live = NeedRequirement(state, p.at("id").get<uint64_t>());
    req::Requirement r = live;
    if (p.contains("name"))
      r.name = p.at("name").get<std::string>();
    if (p.contains("source"))
      r.source = p.at("source").get<std::string>();
    if (p.contains("rule"))
      r.rule = p.at("rule").get<std::string>();
    if (p.contains("measure"))
      r.measure = p.at("measure");
    if (p.contains("bound"))
      r.bound = req::BoundFromJson(p.at("bound"));
    RefuseDocumentByName(state, r.measure);
    if (r.Kind() == "line_of_sight" && r.measure.is_object()) {
      if (const auto slot = DocSlot(state, r.Document(), "assembly", nullptr)) {
        if (const AssemblyDocument* a = ui::SlotAssembly(state, *slot))
          r.measure = CanonicalizeLineOfSightMeasure(state, *a, r.measure);
      }
    }
    req::Validate(r.measure, r.bound);
    RefuseUnresolvable(state, r);
    r.revision = live.revision + 1;
    // The old evidence was about the old requirement.
    r.evidence = {};
    live = std::move(r);
    MarkRequirementsEdited(state);
    RefreshExpressions(state);
    const RequirementSet answer{RowOf(state, live)};
    return remote::Answer(answer);
  }
  if (m == "remove_requirement") {
    const uint64_t id = p.at("id").get<uint64_t>();
    NeedRequirement(state, id);
    std::erase_if(state.requirements,
                  [id](const req::Requirement& r) { return r.id == id; });
    MarkRequirementsEdited(state);
    const RequirementRemoved answer{id};
    return remote::Answer(answer);
  }
  if (m == "list_requirements") {
    const RequirementList answer =
        RowsOf(state, nullptr, p.value("detail", false));
    return remote::Answer(answer);
  }
  if (m == "report_evidence") {
    // rpc-params: detail, rows
    const ReportedEvidenceAnswer answer = ReportEvidence(state, p);
    return remote::Answer(answer);
  }
  if (m == "check_requirements") {
    ui::ReapBackgroundJobs(state);
    std::vector<uint64_t> ids;
    if (p.contains("ids")) {
      for (const json& v : p.at("ids")) {
        NeedRequirement(state, v.get<uint64_t>());
        ids.push_back(v.get<uint64_t>());
      }
    } else {
      for (const req::Requirement& r : state.requirements)
        ids.push_back(r.id);
    }
    const bool recompute = p.value("recompute", false);
    const bool async = p.value("async", false);
    const bool outlive = p.value("outlive_client", false);
    const bool detail = p.value("detail", false);
    if (ui::FindBackgroundJob(state, kJobKind))
      throw std::runtime_error(
          "a requirements check is already running (job " +
          std::to_string(ui::FindBackgroundJob(state, kJobKind)->id) +
          "): study_status {job} follows it, cancel_study {job} stops it");
    std::vector<uint64_t> todo;
    for (uint64_t id : ids) {
      const req::Requirement& req = *FindRequirement(state, id);
      if (req.Kind() != "reported" && (recompute || !Current(state, req)))
        todo.push_back(id);
    }
    if (async && !todo.empty()) {
      uint64_t job = 0;
      StartCheck(state, todo, ids, recompute, outlive ? 0 : state.rpcConnection,
                 &job);
      RequirementsCheck out = CheckOf(RowsOf(state, &ids, detail));
      out.job = job;
      out.kind = kJobKind;
      out.started = true;
      out.checking = todo.size();
      out.all_pass.reset(); // not yet: the job is measuring
      return remote::Answer(out);
    }
    const int returnTo = state.activePart;
    size_t checked = 0;
    for (uint64_t id : todo) {
      req::Requirement* r = FindRequirement(state, id);
      CheckOne(state, *r, Ctx{false, recompute});
      checked++;
    }
    Restore(state, returnTo);
    LogFindings(state, ids);
    RequirementsCheck out = CheckOf(RowsOf(state, &ids, detail));
    out.checked = checked;
    const size_t waitScript = out.needs_script ? out.needs_script->size() : 0;
    out.reused = ids.size() - std::min(ids.size(), checked + waitScript);
    out.receipt = ReceiptOf(ReceiptFor(out.requirements));
    return remote::Answer(out);
  }

  if (m == "design_sweep") {
    // rpc-params: async, corners, documents, from_requirements, max_points
    // rpc-params: motion_budget_s, outlive_client, refine, samples
    // rpc-params: study_budget_s, variables
    ui::ReapBackgroundJobs(state);
    ui::RefreshLinks(state);
    SweepPlan plan = PlanSweep(state, p);
    const bool async = p.value("async", false);
    const bool outlive = p.value("outlive_client", false);
    if (async) {
      DesignSweepAnswer out = PlanAnswer(plan);
      out.job =
          StartSweep(state, std::move(plan), outlive ? 0 : state.rpcConnection);
      out.kind = kSweepKind;
      out.started = true;
      return remote::Answer(out);
    }
    // Not parked (a caller in-process, a test): run it here, on copies all
    // the same.
    const DesignSweepAnswer out = RunSweepHere(state, plan);
    return remote::Answer(out);
  }
  if (m == "design_sweep_result") {
    ui::ReapBackgroundJobs(state);
    const uint64_t job =
        p.contains("job") ? p.at("job").get<uint64_t>() : Sweeps().last;
    if (ui::BackgroundJob* j = ui::FindBackgroundJobById(state, job);
        j != nullptr && j->kind == kSweepKind) {
      DesignSweepResult running;
      running.job = job;
      running.running = true;
      running.fraction = j->fraction.load();
      running.label = j->label;
      return remote::Answer(running);
    }
    if (KeptSweep(job) == nullptr) {
      std::vector<std::string> have;
      for (const auto& [id, a] : Sweeps().answers)
        have.push_back(std::to_string(id));
      throw std::runtime_error((p.contains("job")
                                    ? "no design sweep " + std::to_string(job)
                                    : std::string("no design sweep has run")) +
                               "; the sweeps kept: " + KnownList(have));
    }
    const DesignSweepResult answer = SweepResultOf(SweepAnswer(job));
    return remote::Answer(answer);
  }
  if (m == "optimize") {
    // rpc-params: apply, async, budget_s, documents, max_evaluations, method
    // rpc-params: minimise, outlive_client, satisfy, seed, starts, variables
    ui::ReapBackgroundJobs(state);
    ui::RefreshLinks(state);
    OptimizePlan plan = PlanOptimize(state, p);
    const bool async = p.value("async", false);
    const bool outlive = p.value("outlive_client", false);
    if (async) {
      OptimizeAnswer out;
      out.kind = kOptimizeKind;
      out.method = optimize::MethodName(plan.spec.method);
      out.started = true;
      out.not_measured = plan.model.notSwept;
      out.variables = plan.variables;
      out.job = StartOptimize(state, std::move(plan),
                              outlive ? 0 : state.rpcConnection);
      return remote::Answer(out);
    }
    // Not parked (a caller in-process, a test): run it here, on copies all
    // the same. A client's synchronous call is parked on the job instead
    // (ParkRequirementsRequest), off the frame.
    const OptimizeAnswer out = RunOptimizeHere(state, plan);
    return remote::Answer(out);
  }
  if (m == "optimize_result") {
    ui::ReapBackgroundJobs(state);
    const uint64_t job =
        p.contains("job") ? p.at("job").get<uint64_t>() : Optimizes().last;
    if (ui::BackgroundJob* j = ui::FindBackgroundJobById(state, job);
        j != nullptr && j->kind == kOptimizeKind) {
      OptimizeResult running;
      running.job = job;
      running.running = true;
      running.fraction = j->fraction.load();
      running.label = j->label;
      return remote::Answer(running);
    }
    if (KeptOptimize(job) == nullptr) {
      std::vector<std::string> have;
      for (const auto& [id, a] : Optimizes().answers)
        have.push_back(std::to_string(id));
      throw std::runtime_error((p.contains("job")
                                    ? "no optimize job " + std::to_string(job)
                                    : std::string("no optimize has run")) +
                               "; the jobs kept: " + KnownList(have));
    }
    const OptimizeResult answer = OptimizeResultOf(OptimizeAnswerFor(job));
    return remote::Answer(answer);
  }

  // The declared clearances (v97), as clearance requirements.
  if (m == "add_assertion") {
    RequireAssembly(state);
    req::Requirement r;
    r.name = p.at("name").get<std::string>();
    r.source = p.value("why", std::string());
    r.measure = {{"kind", "clearance"},
                 {"document", ActiveSlotId(state)},
                 {"a", p.at("a").get<uint64_t>()},
                 {"b", p.at("b").get<uint64_t>()},
                 {"mode", p.value("mode", std::string("mesh"))}};
    r.bound.kind = "at_least";
    r.bound.value = p.at("min_mm").get<double>();
    if (!(r.bound.value >= 0.0))
      throw std::runtime_error("min_mm must be zero or positive");
    if (r.name.empty())
      throw std::runtime_error(
          "an assertion needs a `name` — it is what the clearance IS (\"prop "
          "tip to arm\"), and it is what a failure will be reported as");
    const RequirementRow row = AddRequirement(state, std::move(r));
    const AssertionAdded answer{row.id, row.name};
    return remote::Answer(answer);
  }
  if (m == "list_assertions") {
    RequireAssembly(state);
    const uint64_t me = ActiveSlotId(state);
    AssertionList answer;
    for (const req::Requirement& r : state.requirements)
      if (IsAssertionOf(r, me))
        answer.assertions.push_back(AssertionRowOf(state, r));
    return remote::Answer(answer);
  }
  if (m == "remove_assertion") {
    RequireAssembly(state);
    const uint64_t id = p.at("id").get<uint64_t>();
    const req::Requirement* r = FindRequirement(state, id);
    if (!r || !IsAssertionOf(*r, ActiveSlotId(state)))
      throw std::runtime_error("no declared clearance " + std::to_string(id) +
                               " on this assembly (list_assertions)");
    std::erase_if(state.requirements,
                  [id](const req::Requirement& x) { return x.id == id; });
    MarkRequirementsEdited(state);
    return remote::Answer(RequirementRemoved{id});
  }
  if (m == "verify_assertions") {
    RequireAssembly(state);
    const uint64_t me = ActiveSlotId(state);
    const bool one = p.contains("id");
    const uint64_t only = p.value("id", uint64_t{0});
    AssertionsVerified out;
    receipt::Receipt rec;
    bool found = false;
    for (req::Requirement& r : state.requirements) {
      if (!IsAssertionOf(r, me) || (one && r.id != only))
        continue;
      found = true;
      // Always measured now: "verify" is the act of looking again.
      CheckOne(state, r, Ctx{false, true});
      AssertionRow row = AssertionRowOf(state, r);
      const receipt::Oracle oracle{
          row.mode == "mesh" ? "designer/mesh-gap" : "designer/exact-gap", "1"};
      if (row.standing == "holds" || row.standing == "violated") {
        receipt::Claim c(r.name, oracle,
                         row.standing == "holds" ? receipt::Verdict::Pass
                                                 : receipt::Verdict::Fail);
        // No number for a clash: its depth is not measured.
        c.value = row.measured_mm;
        c.unit = "mm";
        c.note = row.mode == "mesh"
                     ? "off the tessellations, with the combined deflection "
                       "already subtracted"
                     : "exact, on the B-Rep";
        if (!c.value)
          c.note += "; the two overlap, by a depth that is not measured";
        rec.Add(std::move(c));
      } else {
        rec.Unverifiable(r.name, oracle, row.note.value_or(std::string()));
      }
      out.assertions.push_back(std::move(row));
    }
    if (one && !found)
      throw std::runtime_error("no declared clearance " + std::to_string(only) +
                               " on this assembly (list_assertions)");
    out.receipt = ReceiptOf(rec);
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
