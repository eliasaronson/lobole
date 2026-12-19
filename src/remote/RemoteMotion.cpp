// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteMotion.h"
#include "remote/ExprArgs.h"

#include "core/Angles.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteHelpers.h"

#include "core/AssemblySolve.h"
#include "core/ContactFollower.h"
#include "core/Conventions.h"
#include "core/FollowerCheck.h"
#include "core/InputHash.h"
#include "core/MassProps.h"
#include "core/MateRange.h"
#include "core/MotionStudy.h"
#include "core/MotionValue.h"
#include "core/Occurrence.h"
#include "core/Requirements.h"
#include "core/features/CamProfileFeature.h"
#include "core/io/Serialization.h"
#include "remote/RemotePrint.h"
#include "remote/RemoteSprings.h"
#include "remote/results/MotionResults.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/MotionActions.h"
#include "ui/SequencePlayback.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <span>

using json = nlohmann::json;

namespace remote {
namespace {

// A motion study's from/to speak the JOINT's unit: DEGREES on the wire for a
// rotational dof, millimetres for a sliding one. The wire says degrees so the
// caller never has to know which kind the joint is; storage is radians either
// way, and MotionSample::value is documented "radians or mm" for that reason.
double RotAwareAngle(double wire, bool rot) {
  return rot ? angles::ToRadians(wire) : wire;
}

// describe: one row per `m ==` branch below — extend together.
constexpr MethodDoc MotionMethods[] = {
    {"add_motion_study",
     "Define a motion study on the active assembly: ONE mate's degree of "
     "freedom driven over a range, the assembly solved at every sample, and "
     "every occurrence pair checked for a clash. {driver: mate id, "
     "driver_path? ([occurrence id] of a FLEXIBLE sub-assembly placement: "
     "`driver` is then a mate of that sub-assembly, by its own id — an "
     "engine turning its pump's camshaft), dof?: "
     "rotation|offset (inferred from a revolute or slider; a cylindrical "
     "mate must say which), from, to — DEGREES for a rotation, mm for an "
     "offset — samples? (default 48), check_clash? (default true), "
     "clash_mode?: mesh (default, ~10x faster) | exact (the boolean), "
     "clash_deflection_mm? (mesh only: the tessellation the mesh check "
     "decides on, default 0.2% of each body's bounding diagonal — set it "
     "under the smallest running gap, or a gap finer than the triangles "
     "reads either way), "
     "configuration? (an assembly configuration id the study runs, is "
     "judged and is scrubbed UNDER, whatever is active; 0 = the base, with "
     "nothing held or suppressed; omitted = whichever is active when it "
     "runs — so a study that measures one load or one variant should name "
     "it), max_refine? (how many times a step may be halved where a free "
     "joint jumps between samples, 0..12, default 6: down to a 64th of the "
     "step; docs/assemblies/README.md#branch-jumps), holds? ([{mate, "
     "path?: [placement], value_deg | value_mm}]: other mates held at a "
     "value for the run, a rack at lock while the wheel heaves; the driver, "
     "a mate that does not move or one the configuration holds is refused; "
     "docs/assemblies/README.md#holding-a-second-mate), name?}. Returns the "
     "study and, if it cannot run, `why_not` -- among them a from..to that "
     "crosses the driver's own limit (docs/assemblies/README.md"
     "#mate-limits), which run_motion_study then refuses. Nothing "
     "runs until run_motion_study. ONE driver moves the whole mechanism "
     "when the rest follows through mates and RELATIONS (add_relation): a "
     "geared pair turns because the relation propagates, not because two "
     "DOFs were driven. Pick the driver with care where a mechanism has a "
     "SINGULAR configuration — a symmetric linkage that can also move "
     "antisymmetrically passes through one — because the solve continues "
     "from the previous sample and can come out of it on the other branch "
     "(reported as a branch_jump, below). "
     "The run watches every free joint: a step whose joint RATES change "
     "too much is re-solved at half the step, down to max_refine halvings, "
     "so a step too coarse for its seed no longer lands on a mirror branch; "
     "a jump that stays at the finest step is a singular pose, reported as "
     "the sample's `branch_jump`, and the study does not pass. from_expr, "
     "to_expr (degrees for a rotation), samples_expr and "
     "clash_deflection_mm_expr bind those to the project's variables "
     "(docs/assemblies/README.md#numbers-that-are-expressions); the study "
     "answers each beside its number.",
     "check_clash?:bool, clash_deflection_mm?:number|null, "
     "clash_deflection_mm_expr?:string, clash_mode?:string, "
     "configuration?:int|null, holds?:object[], max_refine?:int>=0, "
     "name?:string, samples?:int, samples_expr?:string, "
     "from_expr?:string, to_expr?:string, dof?:string, driver:int, "
     "driver_path?:int[], from?:number, to?:number, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<MotionStudyEdited>()},
    {"set_motion_study",
     "Edit a study {study, name?, from?, to?, samples?, check_clash?, "
     "clash_mode?, clash_deflection_mm? (mm, null = derived per body "
     "again), configuration? (an id, 0 = the base, null = whichever "
     "is active), max_refine? (0..12), holds? (as add_motion_study; [] "
     "holds none)}; a stored "
     "result is dropped, since it described the old definition. from_expr, "
     "to_expr, samples_expr, clash_deflection_mm_expr as add_motion_study "
     "takes them; a number alone unbinds.",
     "check_clash?:bool, clash_deflection_mm?:number|null, "
     "clash_deflection_mm_expr?:string, clash_mode?:string, "
     "configuration?:int|null, holds?:object[], max_refine?:int>=0, "
     "name?:string, samples?:int, samples_expr?:string, "
     "from_expr?:string, to_expr?:string, from?:number, study:int, "
     "to?:number, expect_revision?:revision",
     remote::NoFlags, remote::Returns<MotionStudyEdited>()},
    {"remove_motion_study", "Remove a study by id.",
     "study:int, expect_revision?:revision", remote::NoFlags,
     remote::Returns<MotionStudyRemoved>()},
    {"list_motion_studies",
     "Every study, with whether it has a result and whether one is running.",
     "", remote::ReadOnly, remote::Returns<MotionStudyList>()},
    {"run_motion_study",
     "Run it: {study, async?, include_poses?, leave_at?, leave_at_deg?, "
     "leave_at_mm?, recompute?, outlive_client?}. A run whose INPUTS hash "
     "the same as a stored result -- this session's, or the one a saved "
     "project carries -- (the study's definition, "
     "every occurrence and its placement, every mate and its current "
     "value, relations, configurations, and the placed parts' exact "
     "geometry, materials and size bands) is answered from it, `reused: "
     "true`, nothing "
     "computed; `input_hash` names the inputs; `recompute: true` runs "
     "anyway. Synchronous by default and "
     "returns the COLLISION TABLE — per sample: the driver value, whether "
     "it solved, the loop residual, and the clashing pairs (each with "
     "`rigid`, and under an EXACT check its `volume_mm3`, `centroid_mm` and "
     "`bbox_min_mm`/`bbox_max_mm` — the overlap's centre and world bounds "
     "in mm, which is how a pair of names becomes something to act on; a "
     "mesh check knows only THAT, and gives `within_min_mm`/`within_max_mm`, "
     "the region the two bodies' boxes share, rather than a zero that reads "
     "like a measurement). Pairs RIGID to each other over the whole study "
     "(fastened, or carried together) cannot be made to collide by the "
     "motion, so they are checked ONCE, exactly whatever clash_mode says, "
     "at `rigid_checked_at_sample` (the first sample), and skipped after "
     "(`pairs_rigid` counts the skips, `pairs_rigid_checked` the checks); a "
     "clash there is a STANDING clash, marked `rigid: true` and listed in "
     "`rigid_clashes`, and the study is not clean. Plus "
     "`clean`, `seated_contacts` and `appeared` (what TURNING changed: a "
     "mesh check cannot relieve a thread or a press fit, so the pairs "
     "already clashing at the first sample are counted and the rest are "
     "listed). A mesh check calls a pair that meets only on the surface "
     "-- a face seated on a face, no triangle piercing another -- `touching`, "
     "listed per sample {a, b, a_name, b_name}, not a clash, as an exact "
     "check calls it touching. `worst_sample`, "
     "`table` (the same as text, for a report), "
     "`deflection_mm` for a mesh check (the coarsest tessellation it "
     "decided on: the study's clash_deflection_mm when it sets one), and "
     "`pairs_checked` -- of them `pairs_cached` (held from an earlier run), "
     "`pairs_repeated` (an earlier sample's pose, the same up to a pin's turn "
     "in its bore or a ball's tilt in its socket) and `pairs_executed`, whose "
     "`exact_checks` ran a boolean: the rest, under an exact check, the two "
     "bodies' meshes proved apart (absent on a run read back from a file). "
     "An exact "
     "check relieves an engaged thread, a ring in its groove and a PRESS "
     "FIT (two coaxial round faces whose size bands allow the overlap, "
     "docs/tolerances/README.md#press-fits); `press_fits` lists each "
     "relieved pair once {a, b, a_name, b_name, fit, interference_mm, "
     "max_interference_mm, volume_mm3}, and a mesh run says it relieves "
     "none (`relieves`) except on rigid pairs. It relieves a SNAP HOOK's "
     "nose through another part the same way "
     "(docs/inspect/README.md#designed-overlaps): `snap_engagements` lists "
     "each pair and hook once {a, b, a_name, b_name, hook, hook_id, "
     "max_depth_mm (the deepest the other part reached into the nose, of "
     "undercut_mm), first_sample, last_sample, engaged_at_end (the nose was "
     "still in at the run's last sample, where a latch that has closed is "
     "clear again)}; what reaches past the nose is a clash as ever. "
     "Every free joint is watched between samples "
     "(docs/assemblies/README.md#branch-jumps): `refined_samples` counts the "
     "samples whose step was re-solved finer (each marked `refined`), and a "
     "sample that still jumped at the finest step carries `branch_jump` "
     "{mate, name, path?, dof, jump_deg|jump_mm (its move over that step), "
     "expected_deg|expected_mm (what its rate gave), at_deg|at_mm, "
     "step_deg|step_mm}: the linkage passes a singular pose there, "
     "`branch_jumps` counts them, and the study is not clean. "
     "A JOINT mate the motion pulls apart (docs/assemblies/solver.md"
     "#holding-mates: a weld between a part the mechanism moves and one it "
     "does not) is reported per sample as clashes are: "
     "`joints_held_apart` (how many) and `held_apart` (their mate ids), "
     "with `samples_with_joints_held_apart` over the run; a check, not a "
     "failed solve, and not counted against `clean`. "
     "A follower that reaches its LIMIT (docs/assemblies/README.md"
     "#mate-limits) stops the run at that sample: `stopped_by` {reason: "
     "'limit', mate, name, path?, value, limit_deg|limit_mm, at_deg|at_mm "
     "(the driver value), sample, text}; that sample is the last, unsolved, "
     "and the study is not clean. "
     "include_poses adds, per sample, every occurrence's placement "
     "(`poses`: position mm, orientation quaternion [x,y,z,w], and "
     "`mirrored: true` on a mirrored occurrence, whose bodies are its "
     "part's reflected in the part's own XZ plane, S = diag(1, -1, 1), "
     "before that rigid placement) and every "
     "moving mate's value (`mates`: {mate, name, rotation_deg, offset} — "
     "what the study actually turned and slid, so no angle has to be "
     "recovered from a quaternion). Inside a FLEXIBLE sub-assembly "
     "placement each moving occurrence is a pose of its own keyed by "
     "`path` [placement, occurrence] (no `occurrence` key: that id is the "
     "sub-assembly's), each of its mates carries `path` [placement], and "
     "clashes are checked between its leaves — a plunger against its "
     "barrel — with `a_path`/`b_path` naming which. A study that names a "
     "configuration runs "
     "under it. "
     "{async: true} runs it as a background JOB and answers `job` (its id: "
     "study_status {job} reports it, cancel_study {job} stops it, and "
     "motion_status {study} reads the result when it lands). The job is "
     "cancelled when the connection that started it closes, unless "
     "`outlive_client: true` -- a script that starts a run and exits "
     "without it has stopped the run. A "
     "sample that does not solve is reported unsolved with its residual — "
     "never drawn in the last good pose's place. The run happens on a COPY, "
     "so the assembly is left where it was; `leave_at` (\"last\", "
     "\"start\", or a sample INDEX) poses it at one of the samples "
     "afterwards, which is how anything about the far end of the travel — a "
     "section, a mass property, a measurement — can be asked at all: the "
     "placements and mate values the run recorded there, and ONE solve "
     "(with unchanged inputs the run itself is reused, so asking again with "
     "leave_at costs that solve and nothing more). A pose left this way is "
     "on the run's own path, so the result stays the answer from there: "
     "the next run_motion_study {leave_at} is reused too and the result is "
     "not stale, while a scrub, a drag or any other edit is an input again. "
     "To leave it at a driver "
     "VALUE instead, `leave_at_deg` (a rotation study, degrees) or "
     "`leave_at_mm` (an offset study, millimetres), within the study's "
     "range: the nearest sample's pose and one solve stepping from it, so a "
     "slider-crank stays on the branch the run found. The reply says "
     "`left_at` (the sample), `left_at_value` and `left_solves`. leave_at "
     "with async is refused: its samples do not exist yet. "
     "`trace` [{name, occurrence (or path [placement, occurrence] inside a "
     "flexible placement), point_mm}] follows each point -- given in the "
     "occurrence's own part coordinates, mm -- through every sample: the "
     "reply's `trace` gives each its `points_mm` (world mm, one per "
     "sample, null where the sample did not solve -- never the last good "
     "pose), `min_mm`/`max_mm`/`extent_mm` over the solved samples, and "
     "`unsolved_samples`. A foot's path, a coupler point, a follower's tip "
     "(docs/assemblies/README.md#tracing-a-point). An unknown occurrence, "
     "an empty or repeated name, or an inner occurrence that does not move "
     "is refused naming what there is; trace with async is refused (ask "
     "motion_status {study, trace} once it lands).",
     "study:int>=0, async?:bool, include_poses?:bool, leave_at?:string|int, "
     "leave_at_deg?:number, leave_at_mm?:number, outlive_client?:bool, "
     "recompute?:bool, trace?:object[]",
     remote::NoFlags, remote::Returns<MotionRun>()},
    {"motion_status",
     "{study}: whether a run of THIS study is in progress (with its `job` "
     "id and `fraction` while it is), and the stored result if one has "
     "landed (the same shape run_motion_study returns, `trace` included "
     "when asked: {study, trace}; with include_poses a sample's mates give "
     "rotation_deg and offset, mm).",
     "include_poses?:bool, study:int, trace?:object[]",
     remote::ReadOnly | remote::BuildAware, remote::Returns<MotionStatus>()},
    {"check_followers",
     "Whether each follower stays on its cam, over a motion study's STORED "
     "run (run_motion_study first; a stale or missing run is refused) "
     "(docs/assemblies/relations.md#the-follower-check). {study, "
     "relations?: [contact relation ids] (omitted = every one), "
     "speed_rpm? (the study driver's speed, rpm), max_pressure_angle_deg? "
     "(the limit; omitted = unchecked)}. Per contact relation: `touching` "
     "(at every sample the follower enters no cut across the shared width "
     "by more than the contact tolerance — `clash_mm`|`clash_deg` the "
     "deepest — and stands where the geometry puts it, `gap_mm`|`gap_deg`; "
     "the samples where the study itself listed the pair as a clash), "
     "`pressure_angle` {max_deg, at_cam_deg, limit_deg?, ok? | unchecked}, "
     "`curvature` {min_cam_convex_mm, min_cam_concave_mm, "
     "follower_radius_mm, bridges_deg}, for a cam cut by a CamProfile "
     "`deviation_mm`|`deviation_deg` (the realised motion against the "
     "designed, a constant mate zero removed; drops' corners left out) with "
     "the profile's `fit_deviation_mm`, and `gravity` from the masses that "
     "move with the follower (materials or printed mass; refused naming an "
     "occurrence with none): `liftoff_rpm` (the driver speed above which "
     "gravity can no longer hold it on; null = never; guide friction not "
     "modelled, so an upper bound), `held` and `not_held_deg` (where its "
     "weight pushes it off at any speed), and per drop {at_cam_deg, "
     "height_mm|height_deg, fall_s, dwell_deg, drop_rpm (the speed it just "
     "lands within its dwell), turn_deg and lands at speed_rpm, jams (a step "
     "met from below: the cam turns against the way it was cut)}; "
     "`holds_at_speed` with a speed. With a speed, the loads "
     "(docs/assemblies/relations.md#contact-forces): per sample clear of a "
     "drop `contact_force_n` (the normal force at the contact, (M q'' + "
     "1/2 M' q'^2) w^2 - Q along b carried onto the normal through the "
     "pressure angle; negative = a pull the contact cannot give), "
     "`force_along_follower_n` (`_n_m` for a turning follower), "
     "`cam_torque_n_mm` (what the cam's shaft puts in, about its axis in "
     "the sense it turns), `driver_torque_n_mm` (the same at the study's "
     "driver), `contact_mm` and `force_on_cam_n` (world, at the sample) "
     "and `in_cam_part` {contact_mm, force_on_cam_n} (the cam part's own "
     "frame, for a part study); per relation `forces` {speed_rpm, "
     "samples_known, max_contact_force_n and max_driver_torque_n_mm "
     "{value, sample, cam_deg}} (`checked: false` without a speed); and "
     "`driver_torque` {per_sample [{sample, driver_torque_n_mm}], max} "
     "summed over the relations, at the samples every one has a force.",
     "study:int>=0, relations?:int[], speed_rpm?:number>0, "
     "max_pressure_angle_deg?:number>0",
     remote::ReadOnly, remote::Returns<FollowerCheckAnswer>()},
    {"motion_value",
     "A geometric reading at every sample of a motion study's STORED run "
     "(run_motion_study first; a stale or missing run is refused), and one "
     "number of its curve (docs/requirements/README.md#motion-values): "
     "camber, toe, a damper's length, a wheel centre's height, a roll centre, "
     "a mate's value, or a formula over named readings. {study, reading | "
     "(readings, expression, unit?), against?, take?, at?}. A reading is "
     "{quantity: angle, a, b: directions, about?: [x, y, z]} (deg: the "
     "angle between, or with `about` the signed angle from b to a seen "
     "along it, followed through 180) | {quantity: distance, a, b: points, "
     "along?: [x, y, z]} (mm: between them, or the signed component of a - "
     "b along it) | {quantity: position, a: a point, along: [x, y, z]} "
     "(mm: its coordinate along it) | {quantity: mate, mate} (a revolute's "
     "deg, a slider's mm) | {quantity: extent, of: an occurrence id or id "
     "chain \"2/17\" or a list of them, along: [x, y, z]} (mm: the farthest "
     "the bodies under them reach along it, a B-Rep's tight box, a mesh "
     "body's farthest vertex; take max for a swept reach). A point is "
     "{occurrence, point_mm: [x, y, z] in "
     "its part's coordinates}, {occurrence, anchor} (a mate anchor's origin), "
     "or a construction: {intersect: [line, line], plane: {normal, through?}} "
     "(projected crossing; unresolved when parallel within 1e-9), "
     "{instant_centre: {of: occurrence, relative_to?: occurrence, plane}}, "
     "{lowest_on: {circle: {centre, axis, radius_mm}, along}}, or "
     "{mirror: {point, plane}}. A line is {through: [point, point]} or "
     "{point, direction}. A direction is [x, y, z] in the assembly's frame "
     "(fixed), {occurrence, direction} (part coordinates), {occurrence, "
     "anchor} (its Z), or a construction: {velocity: {of: point, "
     "relative_to?: occurrence}}, {square_to: {direction, in: {normal}}}, or "
     "{mirror: {direction, plane}}. Only top-level occurrences, which the run "
     "places. A formula reading passes `readings` ({name: reading}), "
     "`expression` (evaluated per sample alongside project variables; trig in "
     "deg) and optional `unit` (default unitless). `against` is a second "
     "reading the first is a function of (the driver, deg or mm, when "
     "omitted). `take`: at (interpolated) | slope (d reading / d against at "
     "`at`, a parabola through the three samples round it: camber gain "
     "deg/mm, motion ratio mm/mm) | min | max | span (max - min). `at` is in "
     "the against reading's unit (the driver's: deg or mm), required by at "
     "and slope and refused by the rest; one outside the sampled range or an "
     "against that turns back is refused, never extrapolated. An unsolved "
     "sample is refused. Answers `samples` [{driver, x, y}], `points_mm` "
     "(world mm per sample when the reading constructs points), and with a "
     "take `value` and `unit` (the reading's, or y_unit/x_unit for a slope).",
     "study:int>=0, reading?:object, readings?:object, expression?:string, "
     "unit?:string, against?:object, take?:string, at?:number",
     remote::ReadOnly, remote::Returns<MotionValueAnswer>()},
    {"motion_clearance",
     "What comes nearest to what over one or several motion studies, "
     "through flexible placements (docs/assemblies/README.md"
     "#nearest-approach-over-a-motion): {study | studies: [ids], of?: "
     "[occurrence ids or id chains \"2/17\"] (default: every part that "
     "moves over the runs), against?: [the same] (default: every visible "
     "part), except?: [[a, b], ...] pairs left out, within_mm: how near a "
     "pair must come to be measured, mode?: mesh (default) | exact, limit?: "
     "how many pairs to answer (default 10)}. Pairs rigid to each other "
     "over the runs are dropped (pairs_rigid); the rest are screened on "
     "their boxes at every sample (pairs_screened), and those within "
     "within_mm measured (pairs_measured): mesh distances with each "
     "tessellation's deflection subtracted, or in exact mode the kernel at "
     "the samples whose mesh floor can still hold the least gap. Answers "
     "`pairs` [{a, b, a_name, b_name, gap_mm | clash with volume_mm3 (an "
     "overlap is a clash, never a negative gap), study, sample, driver_deg "
     "| driver_mm}], clashes first, then nearest first, `pairs_within` "
     "(all of them before `limit`). A job (`motion_clearance`, "
     "background_jobs): a study whose stored run is missing or stale is run "
     "first, then the pairs are measured off the frame, and the call "
     "answers when it lands; an unsolved sample, an occurrence that does not "
     "resolve or places no matter, and a request that leaves nothing moving "
     "relative to anything are refused naming why.",
     "within_mm:number>0, study?:int>=0, studies?:int[], of?:any[], "
     "against?:any[], except?:any[], mode?:'mesh'|'exact', limit?:int>=1",
     remote::ReadOnly, remote::Returns<MotionClearanceAnswer>()},
    {"mate_range",
     "A mate's range from where the parts first collide "
     "(docs/assemblies/README.md#finding-a-mates-range): the mate's DOF "
     "driven each way from where it stands, the assembly re-solved at every "
     "step (what relations and loops move, moves), until a pair of parts the "
     "motion moved first touches, by boxes, then the collision meshes, then "
     "the exact check bisected to the first touch (touching is not a "
     "clash). {mate, dof?: rotation | offset (a cylindrical's must be "
     "named), step_deg? | step_mm? (default derived: the fastest moving "
     "point travels half the thinnest body in reach per step), apply?: "
     "write the range found as the mate's limits, one undo step, margin_deg? "
     "| margin_mm? pulling each end in}. Revolute, slider and cylindrical "
     "only; a ball, planar or fastened mate is refused. Answers `max` and "
     "`min` {state: collides | free (nothing within a full turn, or the "
     "assembly's size of travel) | locked (the solve fails: a loop that "
     "cannot close) | limit (another mate's own limit), limit_deg | "
     "limit_mm, clash_at_*, pair {a, b, a_name, b_name, volume_mm3, "
     "centroid_mm}, why, text}, `excluded` (pairs already clashing where "
     "the mate stands, left out), the step, bound and resolution, rate_mm "
     "(mm the fastest point moves per degree or mm), thin_mm, and the cost "
     "(solves, pairs_screened, mesh_checks, exact_checks, exact_reused: "
     "pairs a seat answered with no boolean -- a pose already found clear "
     "up to the bodies' own turns, or a ball turning in its socket -- "
     "seconds). A job "
     "(`mate_range`, background_jobs): the call answers when it lands; "
     "one asked while another runs, inside a batch too, is refused. It "
     "searches copies: when the assembly or a part it reads changed "
     "meanwhile, `apply` is refused writing nothing, and an answer without "
     "it carries `overtaken` (it is for the assembly as it was asked). "
     "Without apply nothing changes.",
     "mate:int>=0, dof?:'rotation'|'offset', step_deg?:number>0, "
     "step_mm?:number>0, apply?:bool, margin_deg?:number>=0, "
     "margin_mm?:number>=0",
     remote::NoFlags, remote::Returns<MateRangeAnswer>()},
    {"set_motion_pose",
     "Scrub: drive the study's mate to {t} (0..1 along the range) and "
     "re-solve, so the viewport and every query show that pose. No undo "
     "step, like the explode slider — a scrub is a look, not an edit — "
     "EXCEPT that a study naming a configuration first activates it (an "
     "undo step), since its poses only exist under it.",
     "study:int, t:number", remote::NotInBatch,
     remote::Returns<MotionPoseSet>()},
    {"export_motion",
     "Write the run as a GLB with a glTF animation {study, path}: one node "
     "per occurrence (and per moving occurrence inside a flexible "
     "placement), translation + rotation keyframes at every sample, "
     "24 frames per second, in METRES and Y-up as glTF defines (one root "
     "node carries both). Refuses without a run, and refuses when any "
     "sample is unsolved.",
     "path:string, study:int", remote::NotInBatch,
     remote::Returns<MotionGlbExport>()},
    {"export_motion_video",
     "Film the study: {study, path, format?, width?, height?, fps?, frames?, "
     "quality?, async?}. It plays as the Motion window's Play does — the "
     "run's poses at 24 samples per second, interpolated between samples — "
     "and each frame is the VIEWPORT's own render of the model (its "
     "materials, shadows, ambient occlusion, outlines and anti-aliasing; no "
     "sketches, gizmos, selection or panels) from the CURRENT camera, at "
     "width x height PIXELS — so set the camera first. It needs no run: "
     "without a fresh one it makes its own, collision-free, and does not "
     "store it. `format`: mp4 (H.264), webm (VP9) or gif (one palette for "
     "the whole animation) — encoded by ffmpeg, which must be on PATH "
     "(ping's features.ffmpeg says) and is REFUSED by name when it is not — "
     "or png, numbered frames written into a FOLDER (`path`), needing "
     "nothing. Omitted, the format is the path's extension; a format and an "
     "extension that disagree are refused. Defaults: width and height the "
     "viewport's (pixels; mp4/webm need both even), `fps` (frames per "
     "SECOND) 60, `frames` as many as Play takes at that rate ((samples - "
     "1) / 24 seconds), `quality` medium (low|medium|high: x264 CRF "
     "23/18/14, VP9 CRF 36/30/24, GIF 64/128/256 colours; not png). The "
     "assembly is not moved. Synchronous by default, answering {path, "
     "format, frames, width, height, fps, bytes, seconds, warnings?}, and "
     "refusing with ffmpeg's own last lines when it fails; {async: true} "
     "runs it as a background job ('motion-video' in background_jobs, "
     "cancellable) and motion_video_status reads the outcome. `speed` and "
     "`highlight` are export_assembly_video's and are refused here.",
     "async?:bool, format?:string, fps?:number, frames?:int, "
     "height?:int, path:string, quality?:string, width?:int, study:int",
     remote::NotInBatch | remote::NeedsRenderer,
     remote::Returns<MotionVideo>()},
    {"export_assembly_video",
     "Film the assembly SEQUENCE going together: {path, format?, width?, "
     "height?, fps?, frames?, quality?, speed?, highlight?, async?}, the "
     "request, the job "
     "('motion-video') and the answer of export_motion_video. Each step's "
     "occurrences appear at its turn, still for a moment where they start, "
     "then travel home along the path the sequence CHECK took -- its line, "
     "its way and its distance from clear, turned by the step's turn_deg "
     "or, going on by a thread, a turn a pitch -- and stay home after; a "
     "group moves as one, and a pose step turns and slides what is shown "
     "through the check's own solve of it, later parts going home to the "
     "posed seats. One "
     "speed for the whole film, from the assembly's size (its bounds' "
     "diagonal in 3 s), so its length (`frames`, null in an async answer "
     "until then) is known once the check has run, which it does inside "
     "the job (the timeline Play made is reused while the assembly is "
     "unchanged). A sequence that does not check is REFUSED, naming its "
     "first failing step (or what no step places). The assembly is not "
     "moved; the frames are the viewport's render from the current camera, "
     "width x height PIXELS, `fps` frames per SECOND (60). The step's "
     "moving parts -- travelling home, or turned by a pose -- are drawn in "
     "the selection's colour and go back to their own once home "
     "(`highlight`, default true); `speed` is the pace, a RATIO of the "
     "timeline's own (default 1; 2 films it in half the frames). Parts not "
     "yet put in are hidden, their section caps too, and a section's caps "
     "move with the parts they cut.",
     "async?:bool, format?:string, fps?:number, frames?:int, "
     "height?:int, path:string, quality?:string, width?:int, "
     "highlight?:bool, speed?:number",
     remote::NotInBatch | remote::NeedsRenderer,
     remote::Returns<MotionVideo>()},
    {"motion_video_status",
     "The video export in progress, if any ({running, fraction}), and the "
     "last one to finish (`last`: the same shape export_motion_video answers, "
     "plus ok and error).",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<MotionVideoStatus>()},
};

// `clash_deflection_mm`: a positive number of mm, or null to derive it per
// body again. Checked against the study's clash_mode as it will be, so
// clash_mode and the deflection can change in one call.
void ReadClashDeflection(const RpcParams& p, MotionStudy& s) {
  if (p.contains("clash_deflection_mm")) {
    const json& v = p.at("clash_deflection_mm");
    if (v.is_null()) {
      s.clashDeflectionMm = 0.0;
    } else if (!v.is_number()) {
      throw std::runtime_error(
          "clash_deflection_mm is a number of millimetres, or null to derive "
          "it from each body's size; got " +
          v.dump());
    } else {
      s.clashDeflectionMm = v.get<double>();
      if (!(s.clashDeflectionMm > 0.0))
        throw std::runtime_error(
            "clash_deflection_mm must be a positive number of millimetres "
            "(null derives it from each body's size); got " +
            v.dump());
    }
  }
  if (const std::string why = MotionStudyDeflectionProblem(s); !why.empty())
    throw std::runtime_error(why);
}

// `max_refine`: how many times a step may be halved where a joint jumps
// (docs/assemblies/README.md#branch-jumps), 0 to kMaxMaxRefine.
void ReadMaxRefine(const RpcParams& p, MotionStudy& s) {
  if (!p.contains("max_refine"))
    return;
  const json& v = p.at("max_refine");
  if (!v.is_number_integer() || v.get<int64_t>() < 0 ||
      v.get<int64_t>() > MotionStudy::kMaxMaxRefine)
    throw std::runtime_error(
        "max_refine " + v.dump() + " is not a number of halvings from 0 to " +
        std::to_string(MotionStudy::kMaxMaxRefine) + " (default " +
        std::to_string(MotionStudy::kDefaultMaxRefine) +
        ": down to a 64th of the step)");
  s.maxRefine = static_cast<int>(v.get<int64_t>());
}

// `holds` [{mate, path?, value_deg | value_mm}]: other mates held at a
// value for the run (docs/assemblies/README.md#holding-a-second-mate), each
// checked as the run will see it; [] holds none.
void ReadHolds(ui::AppState& state, const AssemblyDocument& asmDoc,
               const RpcParams& p, MotionStudy& s) {
  if (!p.contains("holds"))
    return;
  const json& v = p.at("holds");
  if (!v.is_array())
    throw std::runtime_error("holds is a list of {mate, path?, value_deg | "
                             "value_mm}, not " +
                             v.dump());
  std::vector<MotionHold> holds;
  for (const json& hj : v) {
    if (!hj.is_object() || !hj.contains("mate") ||
        !hj.at("mate").is_number_unsigned())
      throw std::runtime_error("a hold is {mate: a mate id, path?: "
                               "[placement], value_deg | value_mm}, not " +
                               hj.dump());
    for (const auto& [k, x] : hj.items())
      if (k != "mate" && k != "path" && k != "value_deg" && k != "value_mm")
        throw std::runtime_error("hold: unknown key '" + k +
                                 "' (accepted: mate, path, value_deg, "
                                 "value_mm)");
    if (hj.contains("value_deg") == hj.contains("value_mm"))
      throw std::runtime_error(
          "hold on mate " + hj.at("mate").dump() +
          ": ONE of value_deg (its rotation, degrees) and value_mm (its "
          "offset, mm)");
    MotionHold h;
    h.mate = hj.at("mate").get<uint64_t>();
    if (hj.contains("path")) {
      const json& pj = hj.at("path");
      if (!pj.is_array() || pj.size() != 1 || !pj[0].is_number_unsigned())
        throw std::runtime_error("hold path is [placement]: the flexible "
                                 "placement the mate is inside, not " +
                                 pj.dump());
      h.path = pj.get<std::vector<uint64_t>>();
    }
    const json& val =
        hj.contains("value_deg") ? hj.at("value_deg") : hj.at("value_mm");
    if (!val.is_number() || !std::isfinite(val.get<double>()))
      throw std::runtime_error("hold on mate " + std::to_string(h.mate) +
                               ": the value is a number, not " + val.dump());
    h.dof = hj.contains("value_deg") ? MateDof::Rotation : MateDof::Offset;
    h.value = h.dof == MateDof::Rotation ? angles::ToRadians(val.get<double>())
                                         : val.get<double>();
    holds.push_back(std::move(h));
  }
  MotionStudy probe = s;
  probe.holds = holds;
  for (size_t k = 0; k < holds.size(); k++)
    if (const std::string why =
            motion::WhyNotHold(asmDoc, probe, k, ui::PartResolverFor(state),
                               ui::AssemblyResolverFor(state));
        !why.empty())
      throw std::runtime_error(why);
  s.holds = std::move(holds);
}

// The numbers a motion study takes that may be expressions: `from` and `to`
// in degrees for a rotation, as their numbers are.
const std::vector<std::string> kMotionExprKeys = {"from", "to", "samples",
                                                  "clash_deflection_mm"};

// The call's texts onto the study, evaluated in the units it holds them in
// (radians for a rotation's range). Refused, naming the key, when one does
// not stand.
void BindMotion(const ExprArgs& ex, MotionStudy& s, const SymbolTable& sym) {
  ex.Bind("from", s.from.expr);
  ex.Bind("to", s.to.expr);
  ex.Bind("samples", s.samples.expr);
  ex.Bind("clash_deflection_mm", s.clashDeflectionMm.expr);
  const bool rot = s.driverDof == MateDof::Rotation;
  const auto range = [&](ExprValue& v, const char* key) {
    return rot ? ExprSlot::Radians(v.expr, v.value, key)
               : ExprSlot(v, ExprQuantity::Length, key);
  };
  for (const ExprSlot& slot :
       {range(s.from, "from"), range(s.to, "to"),
        ExprSlot(s.samples, "samples"),
        ExprSlot(s.clashDeflectionMm, ExprQuantity::Length,
                 "clash_deflection_mm")})
    if (std::string why = assembly::EvaluateOne(slot, sym); !why.empty())
      throw std::runtime_error(slot.Path() + "_expr '" + slot.Expr() +
                               "': " + why);
  if (s.samples < 2)
    throw std::runtime_error("samples must be at least 2");
}

// A study as list_motion_studies lists it, without what only the list
// says (`has_result`, `running`, and the result's `stale`, `clean` and
// `collision_checked`), which the caller fills. The definition's keys are
// DocumentIO::MotionStudyToJson's.
MotionStudyRow MotionStudyRowOf(ui::AppState& state,
                                const AssemblyDocument& asmDoc,
                                const MotionStudy& s) {
  MotionStudyRow j{};
  j.type = "MotionStudy";
  j.id = s.id;
  j.name = s.name;
  j.driver_mate = s.driverMate;
  j.driver_dof = DocumentIO::MateDofToString(s.driverDof);
  if (!s.driverPath.empty())
    j.driver_path = s.driverPath; // v129
  if (s.from.Bound())
    j.from_expr = s.from.expr;
  if (s.to.Bound())
    j.to_expr = s.to.expr;
  j.samples = s.samples.value;
  if (!s.samples.expr.empty())
    j.samples_expr = s.samples.expr;
  j.check_clash = s.checkClash;
  j.clash_mode = s.clashMode;
  if (s.clashDeflectionMm > 0.0 || s.clashDeflectionMm.Bound()) { // v167
    j.clash_deflection_mm = s.clashDeflectionMm.value;
    if (s.clashDeflectionMm.Bound())
      j.clash_deflection_mm_expr = s.clashDeflectionMm.expr;
  }
  if (s.configuration)
    j.configuration = *s.configuration; // v128; 0 = the base
  const bool rot = s.driverDof == MateDof::Rotation;
  // The document stores the DOF's own unit; the surface speaks degrees for
  // a rotation. Both are shown so nobody has to remember which this is.
  j.unit = rot ? "deg" : "mm";
  j.from = rot ? angles::ToDegrees(s.from) : s.from.value;
  j.to = rot ? angles::ToDegrees(s.to) : s.to.value;
  j.max_refine = s.maxRefine;
  if (!s.holds.empty()) {
    std::vector<MotionHoldRow>& hs = j.holds.emplace();
    for (const MotionHold& h : s.holds) {
      MotionHoldRow r{};
      r.mate = h.mate;
      if (!h.path.empty())
        r.path = h.path;
      if (h.dof == MateDof::Rotation)
        r.value_deg = angles::ToDegrees(h.value);
      else
        r.value_mm = h.value;
      hs.push_back(std::move(r));
    }
  }
  const std::string why =
      motion::WhyNot(asmDoc, s, ui::AssemblyResolverFor(state));
  if (!why.empty())
    j.why_not = why;
  return j;
}

// add_motion_study's and set_motion_study's answer: the study without the
// list's `has_result` and `running`.
MotionStudyEdited StudyEditedOf(ui::AppState& state,
                                const AssemblyDocument& asmDoc,
                                const MotionStudy& s) {
  const MotionStudyRow r = MotionStudyRowOf(state, asmDoc, s);
  return MotionStudyEdited{.check_clash = r.check_clash,
                           .clash_mode = r.clash_mode,
                           .driver_dof = r.driver_dof,
                           .driver_mate = r.driver_mate,
                           .driver_path = r.driver_path,
                           .from = r.from,
                           .id = r.id,
                           .max_refine = r.max_refine,
                           .name = r.name,
                           .samples = r.samples,
                           .to = r.to,
                           .type = r.type,
                           .unit = r.unit,
                           .clash_deflection_mm = r.clash_deflection_mm,
                           .configuration = r.configuration,
                           .why_not = r.why_not,
                           .from_expr = r.from_expr,
                           .to_expr = r.to_expr,
                           .samples_expr = r.samples_expr,
                           .clash_deflection_mm_expr =
                               r.clash_deflection_mm_expr,
                           .requirements = {},
                           .holds = r.holds};
}

// A side inside a flexible placement (v129) also says its path, {root,
// occurrence}: `a`/`b` stay the top-level ids every caller keys on.
std::optional<std::array<uint64_t, 2>> SidePath(uint64_t top, uint64_t inner) {
  if (inner == 0)
    return std::nullopt;
  return std::array<uint64_t, 2>{top, inner};
}

// A pair of occurrences, in the vocabulary `interference` and
// `contact_report` use.
template <class T> MotionPair PairOf(const T& c) {
  return MotionPair{.a = c.a,
                    .b = c.b,
                    .a_name = c.aName,
                    .b_name = c.bName,
                    .a_path = SidePath(c.a, c.aInner),
                    .b_path = SidePath(c.b, c.bInner)};
}

// One clash. An exact check knows how much and where; a mesh one only
// knows THAT, and says where it COULD be rather than a zero that reads like
// a measurement.
MotionClash ClashOf(const motion::Clash& c) {
  MotionClash j{.a = c.a,
                .b = c.b,
                .a_name = c.aName,
                .b_name = c.bName,
                .rigid = c.rigid,
                .a_path = SidePath(c.a, c.aInner),
                .b_path = SidePath(c.b, c.bInner)};
  if (c.known) {
    j.volume_mm3 = c.volume;
    j.centroid_mm = remote::Xyz(c.centroid);
    j.bbox_min_mm = remote::Xyz(c.bboxMin);
    j.bbox_max_mm = remote::Xyz(c.bboxMax);
  } else {
    j.within_min_mm = remote::Xyz(c.withinMin);
    j.within_max_mm = remote::Xyz(c.withinMax);
  }
  return j;
}

// `trace: [{name, occurrence, path?, point_mm}]`: the points a run follows
// (motion::TracePoint). Read and checked against the assembly BEFORE the run,
// so a typo is refused without costing one.
std::vector<motion::TracePoint> ReadTrace(const AssemblyDocument& asmDoc,
                                          const RpcParams& p) {
  std::vector<motion::TracePoint> out;
  if (!p.contains("trace"))
    return out;
  const json& t = p.at("trace");
  if (!t.is_array())
    throw std::runtime_error(
        "trace is a list of {name, occurrence, point_mm} (or {name, path: "
        "[placement, occurrence], point_mm} inside a flexible placement); "
        "got " +
        t.dump());
  for (size_t i = 0; i < t.size(); i++) {
    const json& e = t[i];
    const std::string at = "trace " + std::to_string(i + 1) + ": ";
    if (!e.is_object())
      throw std::runtime_error(at +
                               "each traced point is {name, occurrence | "
                               "path, point_mm}; got " +
                               e.dump());
    for (const auto& [key, v] : e.items())
      if (key != "name" && key != "occurrence" && key != "path" &&
          key != "point_mm")
        throw std::runtime_error(at + "unknown key '" + key +
                                 "'; accepted: name, occurrence, path, "
                                 "point_mm");
    if (!e.contains("name") || !e.at("name").is_string())
      throw std::runtime_error(at + "name (a string) is required");
    if (!e.contains("point_mm"))
      throw std::runtime_error(at + "point_mm [x, y, z] is required: the "
                                    "point in the occurrence's own (part) "
                                    "coordinates, mm");
    if (e.contains("occurrence") == e.contains("path"))
      throw std::runtime_error(
          at + "name the point's occurrence by `occurrence` (a top-level "
               "id) or `path` ([placement, occurrence] inside a flexible "
               "placement), exactly one of them");
    motion::TracePoint tp;
    tp.name = e.at("name").get<std::string>();
    tp.pointMm = Vec3Param(e.at("point_mm"), at + "point_mm");
    if (e.contains("occurrence")) {
      if (!e.at("occurrence").is_number_unsigned())
        throw std::runtime_error(at + "occurrence is an occurrence id; got " +
                                 e.at("occurrence").dump());
      tp.occurrence = e.at("occurrence").get<uint64_t>();
    } else {
      const json& path = e.at("path");
      if (!path.is_array() || path.size() != 2 ||
          !path[0].is_number_unsigned() || !path[1].is_number_unsigned())
        throw std::runtime_error(at +
                                 "path is [placement, occurrence], two ids; "
                                 "got " +
                                 path.dump());
      tp.occurrence = path[0].get<uint64_t>();
      tp.inner = path[1].get<uint64_t>();
    }
    out.push_back(std::move(tp));
  }
  if (const std::string why = motion::WhyNotTrace(asmDoc, out); !why.empty())
    throw std::runtime_error(why);
  return out;
}

// Each traced path: a point per sample (null where it did not solve) and its
// extent over the solved ones.
std::vector<MotionTrace> TracesOf(const std::vector<motion::TracePoint>& points,
                                  const std::vector<motion::TracePath>& paths) {
  std::vector<MotionTrace> out;
  for (size_t i = 0; i < paths.size(); i++) {
    const motion::TracePath& t = paths[i];
    const motion::TracePoint& p = points[i];
    // Null where the sample did not solve: the row grammar has no array of
    // a nullable, so the list is open data (rpc_results_baseline.json).
    nlohmann::json pts = nlohmann::json::array();
    for (const auto& q : t.points)
      pts.push_back(q ? nlohmann::json(remote::Xyz(*q))
                      : nlohmann::json(nullptr));
    MotionTrace j{.name = t.name,
                  .occurrence = {},
                  .path = {},
                  .point_mm = remote::Xyz(p.pointMm),
                  .points_mm = {std::move(pts)},
                  .unsolved_samples = t.unsolved,
                  .min_mm = {},
                  .max_mm = {},
                  .extent_mm = {}};
    if (p.inner != 0)
      j.path = std::array<uint64_t, 2>{p.occurrence, p.inner};
    else
      j.occurrence = p.occurrence;
    if (t.any) {
      j.min_mm = remote::Xyz(t.min);
      j.max_mm = remote::Xyz(t.max);
      j.extent_mm = remote::Xyz(t.max - t.min);
    }
    out.push_back(std::move(j));
  }
  return out;
}

std::vector<MotionTrace>
TraceResultOf(const std::vector<motion::TracePoint>& points,
              const motion::Result& r) {
  std::vector<motion::TracePath> paths;
  std::string why;
  if (!motion::TracePoints(r, points, &paths, &why))
    throw std::runtime_error(why);
  return TracesOf(points, paths);
}

MotionResult ResultOf(const AssemblyDocument& asmDoc, const motion::Result& r,
                      const MotionStudy& s, bool includePoses) {
  MotionResult out{};
  const bool rot = s.driverDof == MateDof::Rotation;
  for (size_t i = 0; i < r.samples.size(); i++) {
    const motion::Sample& sm = r.samples[i];
    MotionSample sj{.index = i,
                    .t = sm.t,
                    .value = rot ? angles::ToDegrees(sm.value) : sm.value,
                    .solved = sm.solved,
                    .errored_mates = sm.erroredMates,
                    .residual_mm = sm.residualMm,
                    .clashes = {},
                    // Joint mates the motion pulled apart: a check, like a
                    // clash (docs/assemblies/solver.md#holding-mates).
                    .joints_held_apart = sm.heldApart.size(),
                    .held_apart = sm.heldApart};
    for (const motion::Clash& c : sm.clashes)
      sj.clashes.push_back(ClashOf(c));
    if (!sm.errors.empty())
      sj.errors = SolveErrorRowsOf(sm.errors);
    if (sm.refined)
      sj.refined = true;
    if (const auto& b = sm.branchJump) {
      const auto shown = [&](double v, bool r) {
        return r ? angles::ToDegrees(v) : v;
      };
      MotionBranchJump bj{.mate = b->mate,
                          .name = b->name,
                          .dof = b->rotation ? "rotation" : "offset"};
      (b->rotation ? bj.jump_deg : bj.jump_mm) = shown(b->jump, b->rotation);
      (b->rotation ? bj.expected_deg : bj.expected_mm) =
          shown(b->expected, b->rotation);
      (rot ? bj.at_deg : bj.at_mm) = shown(b->atValue, rot);
      (rot ? bj.step_deg : bj.step_mm) = shown(b->stepValue, rot);
      if (!b->path.empty())
        bj.path = b->path;
      sj.branch_jump = std::move(bj);
    }
    // A mesh check's pairs that met on the surface only: seated, not
    // clashing (docs/inspect/README.md#touching-is-not-a-clash).
    for (const motion::Touch& t : sm.touching)
      sj.touching.push_back(PairOf(t));
    for (const auto& c : sm.unknownContacts)
      sj.unknown_contacts.push_back(
          MotionUnknownContact{.a = c.a,
                               .b = c.b,
                               .a_name = c.aName,
                               .b_name = c.bName,
                               .reason = c.reason,
                               .a_path = SidePath(c.a, c.aInner),
                               .b_path = SidePath(c.b, c.bInner)});
    if (includePoses) {
      auto& poses = sj.poses.emplace();
      for (const auto& [occId, m] : sm.worlds) {
        const glm::dquat q = glm::normalize(glm::quat_cast(glm::dmat3(m)));
        MotionPose pose{.occurrence = occId,
                        .path = {},
                        .position = {m[3].x, m[3].y, m[3].z},
                        .orientation = {q.x, q.y, q.z, q.w},
                        .mirrored = {}};
        // A mirrored occurrence's bodies are its part's reflected in the
        // part's own XZ plane before this rigid placement
        // (docs/assemblies/README.md#mirrored-occurrences): said, so a
        // caller placing its geometry from the pose need not look it up.
        if (const Occurrence* o = asmDoc.FindById(occId); o && o->mirror)
          pose.mirrored = true;
        poses.push_back(std::move(pose));
      }
      // Inside a flexible placement (v129): each moving occurrence by its
      // PATH, and no `occurrence` key — its id is the sub-assembly's and
      // would collide with this document's.
      for (const motion::Sample::LeafWorld& l : sm.leaves) {
        const glm::dmat4& m = l.world;
        const glm::dquat q = glm::normalize(glm::quat_cast(glm::dmat3(m)));
        poses.push_back(
            MotionPose{.occurrence = {},
                       .path = std::array<uint64_t, 2>{l.root, l.occurrence},
                       .position = {m[3].x, m[3].y, m[3].z},
                       .orientation = {q.x, q.y, q.z, q.w},
                       .mirrored = {}});
      }
      auto& mates = sj.mates.emplace();
      for (const motion::Sample::MateValue& v : sm.mates) {
        MotionMateValue mj{.mate = v.mate, .name = v.name};
        if (!v.path.empty())
          mj.path = v.path; // a mate of that placement's sub-assembly
        if (v.turns)
          mj.rotation_deg = angles::ToDegrees(v.rotation);
        if (v.slides)
          mj.offset = v.offset;
        mates.push_back(std::move(mj));
      }
    }
    out.samples.push_back(std::move(sj));
  }
  // What TURNING changed. A mesh sweep called touching a clash, and at rest
  // a propeller touches its motor, its nut and four screws -- so a study of
  // a working machine was never "clean" and the caller had to work out
  // which contacts were news. A face seated on a face now reads touching
  // (each sample's `touching`), but a mesh check still cannot relieve a
  // thread or a press fit, so: the pairs clashing at the FIRST sample are
  // seated, and anything else that shows up appeared.
  //
  // A RIGID pair's clash is neither: the two never move relative to each
  // other, so it is a standing clash, checked once, and listed on its own.
  // Keyed by both sides' paths: two leaves of one flexible placement share
  // their top-level id.
  using Side = std::pair<uint64_t, uint64_t>;
  const auto pairKey = [](const motion::Clash& c) {
    const Side a{c.a, c.aInner}, b{c.b, c.bInner};
    return std::pair{std::min(a, b), std::max(a, b)};
  };
  std::set<std::pair<Side, Side>> seated;
  if (!r.samples.empty())
    for (const motion::Clash& c : r.samples.front().clashes)
      if (!c.rigid)
        seated.insert(pairKey(c));
  for (const motion::Sample& sm : r.samples)
    for (const motion::Clash& c : sm.clashes)
      if (c.rigid)
        out.rigid_clashes.push_back(ClashOf(c));
  std::set<std::pair<Side, Side>> appeared;
  for (const motion::Sample& sm : r.samples)
    for (const motion::Clash& c : sm.clashes) {
      const auto key = pairKey(c);
      if (c.rigid || seated.count(key) || !appeared.insert(key).second)
        continue;
      out.appeared.push_back(PairOf(c));
    }
  out.clean = r.clean && r.checkedClashes && !r.cancelled && r.error.empty();
  // A spring solid or past its maximum at a sample refuses the run
  // (docs/assemblies/README.md#springs): read from the poses, so a stored
  // run answers for the springs as they are defined now.
  if (!asmDoc.GetSprings().empty()) {
    out.springs = SpringsOverRun(asmDoc, r, false, std::nullopt);
    for (const MotionSpring& ms : *out.springs)
      if (ms.refused)
        out.clean = false;
  }
  out.seated_contacts = seated.size();
  out.worst_sample = r.worstSample;
  out.pairs_checked = r.pairsChecked;
  out.pairs_cached = r.pairsCached;
  out.pairs_repeated = r.pairsRepeated;
  out.pairs_executed = r.pairsChecked - r.pairsCached - r.pairsRepeated;
  out.exact_checks = r.exactChecks;
  out.pairs_unknown = r.pairsUnknown;
  out.collision_status = !r.error.empty()    ? "error"
                         : !r.checkedClashes ? "not_checked"
                         : r.cancelled       ? "incomplete"
                         : r.pairsUnknown    ? "unverified"
                         : r.clean           ? "passed"
                                             : "failed";
  out.pairs_rigid = r.pairsRigid;
  out.pairs_rigid_checked = r.pairsRigidChecked;
  if (r.rigidCheckedAt >= 0)
    out.rigid_checked_at_sample = r.rigidCheckedAt;
  out.seconds = r.seconds;
  out.refined_samples = r.refinedSamples;
  out.branch_jumps = r.branchJumps;
  out.samples_with_joints_held_apart = std::count_if(
      r.samples.begin(), r.samples.end(),
      [](const motion::Sample& sm) { return !sm.heldApart.empty(); });
  out.unit = rot ? "deg" : "mm";
  out.table = motion::Table(r, s);
  // Exact too when a mesh body took part: its pairs hold to it.
  if ((s.clashMode == "mesh" || r.deflectionMm > 0.0) && s.checkClash)
    out.deflection_mm = r.deflectionMm;
  // Why the run ended before its last sample, when it did
  // (docs/assemblies/README.md#mate-limits): a follower at its limit.
  if (r.stoppedBy) {
    const motion::Result::LimitStop& l = *r.stoppedBy;
    const bool deg =
        l.value == RangedValue::Rotation || l.value == RangedValue::Cone;
    MotionLimitStop st{.reason = "limit",
                       .mate = l.mate,
                       .name = l.name,
                       .value = assembly::RangedValueName(l.value),
                       .sample = l.sample,
                       .text = motion::LimitStopText(l, rot)};
    if (!l.path.empty())
      st.path = l.path;
    if (deg)
      st.limit_deg = angles::ToDegrees(l.bound);
    else
      st.limit_mm = l.bound;
    if (rot)
      st.at_deg = angles::ToDegrees(l.atValue);
    else
      st.at_mm = l.atValue;
    out.stopped_by = std::move(st);
  }
  // The press fits an exact check relieved, once per pair: not clashes, and
  // listed so a clean run still says what it took to be deliberate
  // (docs/tolerances/README.md#press-fits). A mesh check relieves none.
  if (s.checkClash) {
    auto& fits = out.press_fits.emplace();
    for (const motion::PressFit& f : r.pressFits)
      fits.push_back(MotionPressFit{.a = f.a,
                                    .b = f.b,
                                    .a_name = f.aName,
                                    .b_name = f.bName,
                                    .fit = f.fit,
                                    .interference_mm = f.interference,
                                    .max_interference_mm = f.maxInterference,
                                    .volume_mm3 = f.volume,
                                    .a_path = SidePath(f.a, f.aInner),
                                    .b_path = SidePath(f.b, f.bInner)});
    // A snap hook's nose through another part, once per pair and hook
    // (docs/inspect/README.md#designed-overlaps).
    auto& snaps = out.snap_engagements.emplace();
    for (const motion::SnapEngaged& e : r.snapEngagements)
      snaps.push_back(MotionSnapEngagement{.a = e.a,
                                           .b = e.b,
                                           .a_name = e.aName,
                                           .b_name = e.bName,
                                           .hook = e.hook,
                                           .hook_id = e.hookId,
                                           .max_depth_mm = e.maxDepth,
                                           .undercut_mm = e.undercut,
                                           .first_sample = e.firstSample,
                                           .last_sample = e.lastSample,
                                           .engaged_at_end = e.engagedAtEnd,
                                           .a_path = SidePath(e.a, e.aInner),
                                           .b_path = SidePath(e.b, e.bInner)});
    if (s.clashMode == "mesh")
      out.relieves = "nothing: a mesh check sees an engaged thread, a ring "
                     "in its groove, a press fit and a snap hook's nose as "
                     "the overlap they are, except on a rigid pair, which "
                     "is checked exactly";
  }
  if (r.cancelled)
    out.cancelled = true;
  if (!r.error.empty())
    out.error = r.error;
  if (r.inputHash != 0)
    out.input_hash = inputhash::Hex(r.inputHash);

  // The receipt (core/Receipt.h). This handler had the discipline first and
  // alone — `collision_status` has told error / not_checked / incomplete /
  // unverified / passed / failed apart since v87, and `unverified` there is
  // neither a pass nor a failure. The receipt is that vocabulary made common,
  // so a caller reads one field the same way across twelve RPCs instead of
  // learning this one's.
  //
  // Mapping is deliberately total: every state of collision_status lands
  // somewhere, and the four that are not verdicts land on Unverifiable with
  // their reason, never on Pass.
  {
    receipt::Receipt receipt;
    const receipt::Oracle oracle{s.clashMode == "mesh"
                                     ? "designer/motion-mesh-clash"
                                     : "designer/motion-exact-clash",
                                 "1"};
    const std::string claim =
        "no pair comes into contact that was not touching at rest, and no "
        "pair rigid to each other overlaps";
    if (!r.error.empty()) {
      receipt.Unverifiable(claim, oracle, "the study errored: " + r.error);
    } else if (!s.checkClash) {
      receipt.Unverifiable(
          claim, oracle,
          "this study was asked for kinematics only "
          "(check_clash false), so nothing looked for contact");
    } else if (r.cancelled) {
      receipt.Unverifiable(claim, oracle,
                           "cancelled after " +
                               std::to_string(out.samples.size()) + " of " +
                               std::to_string(s.samples) +
                               " samples — the poses not reached were not "
                               "checked");
    } else if (r.pairsUnknown) {
      receipt.Unverifiable(claim, oracle,
                           std::to_string(r.pairsUnknown) +
                               " exact pair checks could not be verified");
    } else {
      receipt::Claim c(claim, oracle,
                       r.clean ? receipt::Verdict::Pass
                               : receipt::Verdict::Fail);
      // A mesh sweep answers off the tessellations. It is the right question
      // for "are there millimetres" and it is not the B-Rep, so it says so.
      c.basis = receipt::Basis::Verified;
      c.value = static_cast<double>(out.appeared.size());
      c.unit = "new contacts";
      c.note = std::to_string(r.pairsChecked) + " pair checks over " +
               std::to_string(out.samples.size()) + " samples, " +
               std::to_string(out.rigid_clashes.size()) +
               " standing clashes between rigid pairs (checked once, "
               "exactly)" +
               (s.clashMode == "mesh"
                    ? ", off the tessellations at " +
                          std::to_string(r.deflectionMm) + " mm deflection"
                    : ", exact on the B-Rep");
      receipt.Add(std::move(c));
    }
    out.receipt = ReceiptOf(receipt);
  }
  return out;
}

// `leave_at_deg` / `leave_at_mm`: the live assembly left at a driver VALUE
// rather than at a sample. Refused when it names the wrong unit for the
// driver, falls outside the range the run walked, or comes with `leave_at`
// as well — two answers to one question, and neither would be the other.
//
// The checks need only the study, so the handler makes them BEFORE the run
// (CheckLeaveAtValue) as well as here: the run is the expensive half, and a
// refusal of the pose it should end on used to arrive after it.
void CheckLeaveAtValue(const MotionStudy& s, const RpcParams& p);

// The sample it left the assembly at, and the value asked.
struct LeftAt {
  int sample = 0;
  double value = 0.0;
};
LeftAt LeaveAtValue(ui::AppState& state, const MotionStudy& s,
                    const motion::Result& r, const RpcParams& p) {
  CheckLeaveAtValue(s, p);
  const bool rot = s.driverDof == MateDof::Rotation;
  const char* want = rot ? "leave_at_deg" : "leave_at_mm";
  const double wire = p.at(want).get<double>();
  const double value = RotAwareAngle(wire, rot);
  const int n = static_cast<int>(r.samples.size());
  if (n < 2)
    throw std::runtime_error(std::string(want) +
                             ": the run has fewer than two samples");
  const double t = (value - s.from) / (s.to - s.from);
  const int nearest =
      std::clamp(static_cast<int>(std::lround(t * (n - 1))), 0, n - 1);
  std::string err;
  if (!ui::ApplyMotionSample(state, s.id, r, static_cast<size_t>(nearest),
                             &value, &err))
    throw std::runtime_error(err);
  return LeftAt{nearest, wire};
}

void CheckLeaveAtValue(const MotionStudy& s, const RpcParams& p) {
  const bool rot = s.driverDof == MateDof::Rotation;
  const char* want = rot ? "leave_at_deg" : "leave_at_mm";
  const char* other = rot ? "leave_at_mm" : "leave_at_deg";
  if (p.contains(other))
    throw std::runtime_error(
        std::string(other) + ": this study drives " +
        (rot ? "a rotation, in degrees — use leave_at_deg"
             : "an offset, in millimetres — use leave_at_mm"));
  if (p.contains("leave_at"))
    throw std::runtime_error(
        std::string("leave_at and ") + want +
        " both say where to leave the assembly; pass one — leave_at is a "
        "sample index, \"start\" or \"last\", " +
        want + " a driver value");
  const double wire = p.at(want).get<double>();
  const double value = RotAwareAngle(wire, rot);
  const double lo = std::min(s.from, s.to), hi = std::max(s.from, s.to);
  const double slack = 1e-9 * std::max(1.0, hi - lo);
  if (value < lo - slack || value > hi + slack) {
    const double shownLo = rot ? angles::ToDegrees(lo) : lo;
    const double shownHi = rot ? angles::ToDegrees(hi) : hi;
    char range[128];
    std::snprintf(range, sizeof range, "%.6g..%.6g %s", shownLo, shownHi,
                  rot ? "deg" : "mm");
    throw std::runtime_error(std::string(want) + ": " + p.at(want).dump() +
                             " is outside the study's range " + range +
                             " — the run never walked there, so it has no "
                             "branch to keep; widen the study's from/to");
  }
}

AssemblyDocument& NeedAssembly(ui::AppState& state) {
  if (!state.assembly)
    throw std::runtime_error(
        "the active document is not an assembly — switch tabs with "
        "set_active_part (see list_parts)");
  return *state.assembly;
}

MotionStudy& NeedStudy(AssemblyDocument& asmDoc, const RpcParams& p) {
  const uint64_t id = p.at("study").get<uint64_t>();
  MotionStudy* s = asmDoc.FindMotionStudyById(id);
  if (!s) {
    std::vector<std::string> have;
    for (const MotionStudy& cand : asmDoc.GetMotionStudies())
      have.push_back(std::to_string(cand.id) + " (" + cand.name + ")");
    throw std::runtime_error("no motion study with id " + std::to_string(id) +
                             "; studies here: " + KnownList(have));
  }
  return *s;
}

// ---- check_followers -------------------------------------------------------

// An occurrence's mass as built — printed where its part is printed, else
// solid from its materials — in its part's frame: grams, the centre (mm)
// and the inertia about it (g mm^2, part axes).
struct OwnMass {
  bool known = false;
  double g = 0.0;
  glm::dvec3 com{0.0};
  glm::dmat3 inertia{0.0};
  std::string why;
};
OwnMass MassOf(ui::AppState& state, const Occurrence& o) {
  OwnMass out;
  const Document* part = o.refKind == OccurrenceRef::Part
                             ? ui::OccurrencePartDoc(state, o)
                             : nullptr;
  if (part == nullptr) {
    out.why = "it is not a part that is loaded";
    return out;
  }
  std::string err;
  const auto mass = Measure::MassOfPart(*part, &err, o.material);
  std::vector<assembly::PointInertia> bodies;
  bool printed = false;
  size_t i = 0;
  for (const Body& b : part->GetBodies()) {
    if (b.reference)
      continue;
    const Measure::BodyMass* bm =
        mass && i < mass->bodies.size() ? &mass->bodies[i] : nullptr;
    i++;
    const json pr = PrintedMassJson(state, *part, b,
                                    bm && bm->massKnown ? bm->density : 0.0);
    if (pr.is_null())
      continue;
    printed = true;
    if (!pr.contains("mass_g") || pr["mass_g"].is_null()) {
      out.why =
          pr.value("why", std::string("its filament's density is unknown"));
      return out;
    }
    const double g = pr["mass_g"].get<double>();
    const double v = pr["volume_mm3"].get<double>();
    const auto& c = pr["center_of_mass_mm"];
    const auto& in = pr["inertia"];
    glm::dmat3 own(0.0);
    for (int r = 0; r < 3; r++)
      for (int col = 0; col < 3; col++)
        own[col][r] = in[r][col].get<double>() * (v > 0 ? g / v : 0.0);
    bodies.push_back(
        {g, {c[0].get<double>(), c[1].get<double>(), c[2].get<double>()}, own});
  }
  if (!printed) {
    if (!mass || !mass->massKnown) {
      out.why = "its solid mass is unknown (a body with no material)";
      return out;
    }
    size_t k = 0;
    for (const Body& b : part->GetBodies()) {
      if (b.reference)
        continue;
      const Measure::BodyMass& bm = mass->bodies[k++];
      glm::dmat3 own(0.0);
      for (int r = 0; r < 3; r++)
        for (int col = 0; col < 3; col++)
          own[col][r] = bm.inertia[r][col] * bm.density * 1e-6;
      bodies.push_back({bm.massG, bm.centerOfMass, own});
    }
  }
  for (const auto& b : bodies) {
    out.g += b.massG;
    out.com += b.massG * b.centre;
  }
  if (out.g > 0.0)
    out.com /= out.g;
  out.inertia = assembly::InertiaAbout(bodies, out.com);
  out.known = true;
  return out;
}

// The generalised inertia and gravity force on b's DOF of everything that
// moves with it — the follower and what it carries through mate loops —
// from the assembly solved with b pinned and the contact relation left
// out, at a few values of b across its travel.
std::function<follower::MassAt(double)>
MassFunction(ui::AppState& state, const Relation& r, const contact::Model& m,
             std::vector<FollowerMovingRow>* moving) {
  AssemblyDocument copy = *state.assembly;
  copy.RemoveRelation(r.id);
  const auto parts = ui::PartResolverFor(state);
  const auto asms = ui::AssemblyResolverFor(state);
  double lo = 1e300, hi = -1e300;
  for (const contact::Table::Node& n : m.table.nodes) {
    lo = std::min(lo, n.q);
    hi = std::max(hi, n.q);
  }
  const int grid = hi - lo > 1e-9 ? 9 : 1;
  // The step of the central difference. A mate loop closes to
  // kCloseTolMm (1e-3 mm) and in practice stops some 1e-5 mm short, so a
  // step of that order read the loop's leftover as motion: a figure
  // fastened to the box "moved" a milliradian per micrometre of the rod and
  // swamped the inertia. A fiftieth of a millimetre (a milliradian turning)
  // puts that leftover four orders under the step, and the central
  // difference's own error, O(h^2), stays negligible over a cam's stroke.
  const double h = m.turn ? 1e-3 : 2e-2;   // b's unit
  const double unit = m.turn ? 1.0 : 1e-3; // to SI
  struct Node {
    double q, M, Q;
  };
  std::vector<Node> nodes;
  std::map<uint64_t, OwnMass> masses;
  std::set<uint64_t> moved;
  // What is rigid with b's base (the ground the follower slides or turns
  // on) cannot move with b, however a loop's solve leaves it.
  std::set<uint64_t> ground;
  if (const Mate* mb = copy.FindMateById(r.mateB)) {
    // b's base is rigid with the cam's axle (m.base); the follower may be
    // a roller on a pin, on neither side of b.
    const std::vector<uint64_t> axle = contact::RigidGroup(copy, m.base);
    const bool aIsBase =
        std::find(axle.begin(), axle.end(), mb->a.occurrenceId) != axle.end();
    const uint64_t base = aIsBase ? mb->a.occurrenceId : mb->b.occurrenceId;
    for (uint64_t id : contact::RigidGroup(copy, base))
      ground.insert(id);
  }
  // Each side of the difference is solved from the same pose, the one at
  // q, so the two carry the same starting point into the solve.
  const auto poses = [&](AssemblyDocument& doc, double q) {
    Mate* mb = doc.FindMateById(r.mateB);
    assembly::SetMateDof(*mb, r.dofB, q);
    assembly::Solve(doc, parts, asms, {r.mateB, r.dofB, {}}, false);
    std::map<uint64_t, glm::dmat4> out;
    for (const Occurrence& o : doc.GetOccurrences())
      out[o.id] = o.Rigid();
    return out;
  };
  for (int k = 0; k < grid; k++) {
    const double q = grid == 1 ? lo : lo + (hi - lo) * k / (grid - 1);
    poses(copy, q);
    AssemblyDocument lower = copy, upper = copy;
    const auto a = poses(lower, q - h), b = poses(upper, q + h);
    // A body counts as moving with b when it moves at more than a
    // thousandth of the follower's own rate: less is the solve's leftover.
    double own = 0.0;
    if (a.count(m.follower))
      for (int c = 0; c < 4; c++)
        own = std::max(own,
                       glm::length(b.at(m.follower)[c] - a.at(m.follower)[c]));
    double M = 0.0, Q = 0.0;
    for (const auto& [id, wa] : a) {
      if (ground.count(id))
        continue;
      const glm::dmat4& wb = b.at(id);
      double diff = 0.0;
      for (int c = 0; c < 4; c++)
        diff = std::max(diff, glm::length(wb[c] - wa[c]));
      if (diff < std::max(1e-12, 1e-3 * own))
        continue;
      moved.insert(id);
      auto it = masses.find(id);
      if (it == masses.end())
        it = masses.emplace(id, MassOf(state, *copy.FindById(id))).first;
      const OwnMass& om = it->second;
      if (!om.known)
        throw std::runtime_error(
            "check_followers: '" + copy.FindById(id)->name +
            "' moves with the follower and its mass is not known (" + om.why +
            "): liftoff depends on it — give it a material");
      const glm::dvec3 ca = glm::dvec3(wa * glm::dvec4(om.com, 1.0));
      const glm::dvec3 cb = glm::dvec3(wb * glm::dvec4(om.com, 1.0));
      const glm::dvec3 v = (cb - ca) * 1e-3 / (2.0 * h * unit); // m per q(SI)
      const glm::dmat3 ra(wa), rb(wb);
      const glm::dmat3 dr = rb * glm::transpose(ra);
      const glm::dvec3 w{dr[1][2] - dr[2][1], dr[2][0] - dr[0][2],
                         dr[0][1] - dr[1][0]}; // 2 sin(angle) * axis
      const glm::dvec3 omega = 0.5 * w / (2.0 * h * unit);
      const double kg = om.g * 1e-3;
      const glm::dmat3 Iw = glm::dmat3(wa) * om.inertia *
                            glm::transpose(glm::dmat3(wa)) * 1e-9; // kg m^2
      M += kg * glm::dot(v, v) + glm::dot(omega, Iw * omega);
      Q += kg * glm::dot(conv::kGravity, v);
    }
    nodes.push_back({q, M, Q});
  }
  if (moving) {
    moving->clear();
    for (uint64_t id : moved)
      moving->push_back(
          FollowerMovingRow{id, copy.FindById(id)->name, masses.at(id).g});
  }
  return [nodes, unit](double q) {
    follower::MassAt out;
    if (nodes.size() == 1) {
      out.M = nodes[0].M;
      out.Q = nodes[0].Q;
      return out;
    }
    size_t i = 0;
    while (i + 2 < nodes.size() && q > nodes[i + 1].q)
      i++;
    const Node& a = nodes[i];
    const Node& b = nodes[i + 1];
    const double t = (q - a.q) / (b.q - a.q);
    out.M = a.M + t * (b.M - a.M);
    out.Q = a.Q + t * (b.Q - a.Q);
    out.dM = (b.M - a.M) / ((b.q - a.q) * unit);
    return out;
  };
}

// An occurrence's world placement at a stored sample (the document's own
// where the run kept none for it).
glm::dmat4 WorldAt(const AssemblyDocument& asmDoc, const motion::Sample& smp,
                   uint64_t occ) {
  for (const auto& [id, w] : smp.worlds)
    if (id == occ)
      return w;
  const Occurrence* o = asmDoc.FindById(occ);
  return o ? o->Rigid() : glm::dmat4(1.0);
}

std::vector<std::array<double, 2>>
RangesOf(const std::vector<follower::Range>& rs) {
  std::vector<std::array<double, 2>> out;
  for (const follower::Range& r : rs)
    out.push_back({r.fromDeg, r.toDeg});
  return out;
}

} // namespace

void CheckNearestCall(ui::AppState& state, const AssemblyDocument& asmDoc,
                      const NearestCall& call) {
  const auto asms = ui::AssemblyResolverFor(state);
  // Every study there and able to run, before any of them runs.
  for (uint64_t sid : call.studies) {
    const MotionStudy* s = asmDoc.FindMotionStudyById(sid);
    if (s == nullptr) {
      std::vector<std::string> have;
      for (const MotionStudy& o : asmDoc.GetMotionStudies())
        have.push_back(std::to_string(o.id) + " (" + o.name + ")");
      throw std::runtime_error("motion_clearance: no motion study " +
                               std::to_string(sid) +
                               "; motion studies: " + KnownList(have));
    }
    if (const std::string why = motion::WhyNot(asmDoc, *s, asms); !why.empty())
      throw std::runtime_error("motion_clearance: study " +
                               std::to_string(sid) + " cannot run: " + why);
  }
  for (const auto& chains : {call.ask.of, call.ask.against})
    for (const std::vector<uint64_t>& c : chains) {
      std::string why;
      if (assembly::OccurrenceAtChain(asmDoc, c, asms, &why) == nullptr)
        throw std::runtime_error("motion_clearance: occurrence " +
                                 req::OccurrenceChainText(c) +
                                 " does not resolve: " + why);
    }
}

namespace {
// mate_range's request (docs/assemblies/README.md#finding-a-mates-range),
// read and checked before anything runs: the units of the step and the
// margin must be the DOF's, and a margin needs apply.
struct RangeCall {
  motion::RangeAsk ask;
  bool apply = false;
  double margin = 0.0; // rad or mm
};

RangeCall ReadRangeCall(ui::AppState& state, const RpcParams& p) {
  const auto refuse = [](const std::string& why) {
    throw std::runtime_error("mate_range: " + why);
  };
  AssemblyDocument& asmDoc = NeedAssembly(state);
  RangeCall c;
  c.ask.mate = p.at("mate").get<uint64_t>();
  std::optional<MateDof> dof;
  if (p.contains("dof")) {
    const std::string word = p.at("dof").get<std::string>();
    if (word != "rotation" && word != "offset")
      refuse("unknown dof '" + word + "' (accepted: rotation, offset)");
    dof = word == "offset" ? MateDof::Offset : MateDof::Rotation;
  }
  MateDof resolved = MateDof::Rotation;
  if (std::string why = motion::WhyNotRange(
          asmDoc, c.ask.mate, dof, ui::AssemblyResolverFor(state), &resolved);
      !why.empty())
    refuse(why);
  c.ask.dof = resolved;
  const bool turns = resolved == MateDof::Rotation;
  const char* own = turns ? "_deg" : "_mm";
  const char* other = turns ? "_mm" : "_deg";
  for (const char* base : {"step", "margin"}) {
    const std::string mine = std::string(base) + own;
    const std::string wrong = std::string(base) + other;
    if (p.contains(wrong))
      refuse("`" + wrong + "`: the mate's " +
             (turns ? "rotation turns, so its " : "offset slides, so its ") +
             base + " is `" + mine + "`");
  }
  if (p.contains(std::string("step") + own)) {
    const double v = p.at(std::string("step") + own).get<double>();
    c.ask.step = turns ? angles::ToRadians(v) : v;
  }
  c.apply = p.value("apply", false);
  if (p.contains(std::string("margin") + own)) {
    if (!c.apply)
      refuse(std::string("`margin") + own +
             "` pulls in the limits `apply` writes; without apply nothing "
             "is written");
    const double v = p.at(std::string("margin") + own).get<double>();
    c.margin = turns ? angles::ToRadians(v) : v;
  }
  return c;
}

MateRangePair RangePairRow(const motion::RangePair& r) {
  MateRangePair row{};
  row.a = req::OccurrenceChainText(
      r.aInner ? std::vector<uint64_t>{r.a, r.aInner} : std::vector{r.a});
  row.b = req::OccurrenceChainText(
      r.bInner ? std::vector<uint64_t>{r.b, r.bInner} : std::vector{r.b});
  row.a_name = r.aName;
  row.b_name = r.bName;
  row.volume_mm3 = r.volume;
  row.centroid_mm = {r.centroid.x, r.centroid.y, r.centroid.z};
  return row;
}

// The answer, and with `apply` the range written (one undo step): refused,
// nothing written, when an end is free or the margin closes it.
MateRangeAnswer RangeAnswer(ui::AppState& state, const RangeCall& call,
                            const std::string& name,
                            const motion::RangeResult& r) {
  if (r.cancelled)
    throw std::runtime_error("mate_range was cancelled "
                             "(cancel_background_job): nothing was found");
  if (!r.error.empty())
    throw std::runtime_error("mate_range: " + r.error);
  const bool deg = r.turns;
  const auto unit = [deg](double v) { return deg ? angles::ToDegrees(v) : v; };
  const auto put = [deg](std::optional<double>& d, std::optional<double>& mm,
                         double v) {
    (deg ? d : mm) = deg ? angles::ToDegrees(v) : v;
  };
  MateRangeAnswer a{};
  a.mate = call.ask.mate;
  a.name = name;
  a.dof = deg ? "rotation" : "offset";
  put(a.start_deg, a.start_mm, r.start);
  const auto end = [&](const motion::RangeEnd& e) {
    MateRangeEndRow row{};
    using S = motion::RangeEnd::State;
    row.state = e.state == S::Collides ? "collides"
                : e.state == S::Free   ? "free"
                : e.state == S::Locked ? "locked"
                                       : "limit";
    put(row.limit_deg, row.limit_mm, e.value);
    if (e.state == S::Collides) {
      put(row.clash_at_deg, row.clash_at_mm, e.clashAt);
      row.pair = RangePairRow(e.pair);
    }
    if (!e.why.empty())
      row.why = e.why;
    row.steps = e.steps;
    row.text = motion::RangeEndText(r, e);
    return row;
  };
  a.max = end(r.up);
  a.min = end(r.down);
  for (const motion::RangePair& x : r.excluded)
    a.excluded.push_back(RangePairRow(x));
  a.moving = r.moving;
  put(a.step_deg, a.step_mm, r.step);
  put(a.bound_deg, a.bound_mm, r.bound);
  put(a.resolution_deg, a.resolution_mm, r.resolution);
  a.step_stated = r.stepStated;
  a.rate_mm = deg ? r.rateMm / unit(1.0) : r.rateMm;
  a.thin_mm = r.thinMm;
  a.solves = r.solves;
  a.pairs_screened = r.pairsScreened;
  a.mesh_checks = r.meshChecks;
  a.exact_checks = r.exactChecks;
  a.exact_reused = r.exactReused;
  a.seconds = r.seconds;
  if (call.apply) {
    std::string why;
    const auto lim = ui::FoundLimits(r, call.margin, &why);
    if (!lim || !ui::ApplyMateRange(state, call.ask.mate, call.ask.dof,
                                    lim->first, lim->second, &why))
      throw std::runtime_error("mate_range: nothing written: " + why +
                               " (found: max " + a.max.text + "; min " +
                               a.min.text + ")");
    a.applied = true;
    (deg ? a.limits_deg : a.limits_mm) =
        std::array<double, 2>{unit(lim->first), unit(lim->second)};
  }
  return a;
}

// A mate_range parked on its `mate_range` job.
class RangeWait : public Parking {
public:
  struct Run {
    bool done = false;
    RangeCall call;
    ui::MateRangeOutcome outcome;
  };
  explicit RangeWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState& state, const RpcParams&, json& answer) override {
    if (!m_run->done)
      return Next::Wait;
    const ui::MateRangeOutcome& o = m_run->outcome;
    if (o.error == "cancelled")
      throw std::runtime_error("mate_range was cancelled "
                               "(cancel_background_job): nothing was found");
    if (!o.error.empty())
      throw std::runtime_error("mate_range: " + o.error);
    // Searched on copies: what it found is for the assembly as it was
    // asked, and nothing is written from it once that has moved on.
    if (o.overtaken && m_run->call.apply)
      throw std::runtime_error(std::string("mate_range: nothing written: ") +
                               ui::kMateRangeOvertaken + "; ask again");
    MateRangeAnswer a = RangeAnswer(state, m_run->call, o.name, o.result);
    if (o.overtaken)
      a.overtaken = std::string(ui::kMateRangeOvertaken) +
                    ": this range is for the assembly as it was asked";
    answer = Answer(a);
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "its mate_range job (the mate driven each way)";
  }

private:
  std::shared_ptr<Run> m_run;
};

// A mate_range whose job was refused (one already runs, or the mate cannot
// be driven): answered with the refusal, not dispatched -- the handler's
// synchronous search is a `batch`'s, and run here it would block the frame
// for the search the job was refused.
class RangeRefused : public Parking {
public:
  explicit RangeRefused(std::string why) : m_why(std::move(why)) {}
  Next Poll(ui::AppState&, const RpcParams&, json&) override {
    throw std::runtime_error("mate_range: " + m_why);
  }

private:
  std::string m_why;
};

// A motion_clearance parked on its `motion_clearance` job: answered when it
// lands (docs/architecture.md#requests-that-wait).
class ClearanceWait : public Parking {
public:
  struct Run {
    bool done = false;
    NearestCall call;
    ui::MotionClearanceOutcome outcome;
  };
  explicit ClearanceWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams&, json& answer) override {
    if (!m_run->done)
      return Next::Wait;
    const ui::MotionClearanceOutcome& o = m_run->outcome;
    if (o.error == "cancelled")
      throw std::runtime_error(
          "motion_clearance was cancelled (cancel_background_job): nothing "
          "was measured");
    if (!o.error.empty())
      throw std::runtime_error("motion_clearance: " + o.error);
    answer = Answer(NearestAnswerOf(m_run->call, *o.in, o.out));
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "its motion_clearance job (the studies' runs, then the measure)";
  }

private:
  std::shared_ptr<Run> m_run;
};
} // namespace

namespace {
// A mate_range parked on its `mate_range` job: answered when it lands.
std::unique_ptr<Parking> ParkRangeRequest(ui::AppState& state,
                                          const std::string& m,
                                          const RpcParams& p) {
  if (m != "mate_range" || !state.assembly)
    return nullptr;
  try {
    // Read and checked on the frame, so a refused call starts no job.
    RangeCall call = ReadRangeCall(state, p);
    for (const char* k : {"mate", "dof", "step_deg", "step_mm", "apply",
                          "margin_deg", "margin_mm"})
      if (p.contains(k))
        (void)p.at(k);
    if (!p.UnknownKeys().empty())
      return nullptr; // refused by the server, against what was read
    auto wait = std::make_shared<RangeWait::Run>();
    wait->call = call;
    std::string why;
    if (!ui::StartMateRange(
            state, call.ask,
            [wait](ui::AppState&, const ui::MateRangeOutcome& o) {
              wait->outcome = o;
              wait->done = true;
            },
            &why, state.rpcConnection))
      return std::make_unique<RangeRefused>(std::move(why));
    return std::make_unique<RangeWait>(std::move(wait));
  } catch (...) {
    return nullptr; // the handler refuses it, in its own words
  }
}

} // namespace

std::unique_ptr<Parking> ParkMotionRequest(ui::AppState& state,
                                           const std::string& m,
                                           const RpcParams& p) {
  if (std::unique_ptr<Parking> range = ParkRangeRequest(state, m, p))
    return range;
  if (m != "motion_clearance" || !state.assembly)
    return nullptr;
  try {
    // Read and checked on the frame, so a refused call starts no job.
    NearestCall call = ReadNearestCall(p.raw_view(), "study");
    for (const char* k : {"study", "studies", "of", "against", "except",
                          "within_mm", "mode", "limit"})
      if (p.contains(k))
        (void)p.at(k);
    if (!p.UnknownKeys().empty())
      return nullptr; // refused by the server, against what was read
    CheckNearestCall(state, *state.assembly, call);
    auto wait = std::make_shared<ClearanceWait::Run>();
    wait->call = call;
    std::string why;
    if (!ui::StartMotionClearance(
            state, call.studies, call.ask,
            [wait](ui::AppState&, const ui::MotionClearanceOutcome& o) {
              wait->outcome = o;
              wait->done = true;
            },
            &why, state.rpcConnection))
      return nullptr; // the handler refuses it, in its own words
    return std::make_unique<ClearanceWait>(std::move(wait));
  } catch (...) {
    return nullptr; // the handler refuses it, in its own words
  }
}

NearestCall ReadNearestCall(const json& p, const char* one) {
  NearestCall c;
  const auto refuse = [](const std::string& why) {
    throw std::runtime_error("motion_clearance: " + why);
  };
  if (p.contains("studies") == p.contains(one))
    refuse(std::string("one study (`") + one +
           "`, its id) or several (`studies`, their ids): exactly one");
  if (p.contains("studies")) {
    const json& st = p.at("studies");
    if (!st.is_array() || st.empty())
      refuse("`studies` is a list of motion study ids, one or more");
    for (const json& v : st) {
      if (!v.is_number_unsigned())
        refuse("`studies` lists motion study ids, not " + v.dump());
      c.studies.push_back(v.get<uint64_t>());
    }
  } else {
    if (!p.at(one).is_number_unsigned())
      refuse(std::string("`") + one + "` is a motion study id, not " +
             p.at(one).dump());
    c.studies.push_back(p.at(one).get<uint64_t>());
  }
  if (!p.contains("within_mm") || !p.at("within_mm").is_number() ||
      !(p.at("within_mm").get<double>() > 0.0))
    refuse("`within_mm` (mm, more than 0) says how near a pair must come to "
           "be measured" +
           (p.contains("within_mm") ? ", not " + p.at("within_mm").dump()
                                    : std::string()));
  c.ask.withinMm = p.at("within_mm").get<double>();
  if (p.contains("mode")) {
    const json& md = p.at("mode");
    if (!md.is_string() || (md != "mesh" && md != "exact"))
      refuse("unknown mode " + md.dump() + " (accepted: mesh, exact)");
    c.ask.exact = md == "exact";
  }
  if (p.contains("limit")) {
    const json& l = p.at("limit");
    if (!l.is_number_integer() || l.get<int64_t>() < 1)
      refuse("`limit` is how many pairs to answer, a whole number of 1 or "
             "more, not " +
             l.dump());
    c.ask.limit = static_cast<size_t>(l.get<int64_t>());
  }
  for (const auto& [key, to] :
       {std::pair{"of", &c.ask.of}, std::pair{"against", &c.ask.against}})
    if (p.contains(key)) {
      const json& v = p.at(key);
      if (!v.is_array() || v.empty())
        refuse(std::string("`") + key +
               "` is a list of occurrence ids or id chains (\"2/17\")");
      for (const json& e : v)
        to->push_back(req::OccurrenceChain(e, key));
    }
  if (p.contains("except")) {
    const json& v = p.at("except");
    if (!v.is_array())
      refuse("`except` is a list of pairs [a, b] of occurrence ids or id "
             "chains");
    for (const json& pr : v) {
      if (!pr.is_array() || pr.size() != 2)
        refuse("`except` is a list of pairs [a, b] of occurrence ids or id "
               "chains, not " +
               pr.dump());
      c.ask.except.emplace_back(req::OccurrenceChain(pr[0], "except"),
                                req::OccurrenceChain(pr[1], "except"));
    }
  }
  return c;
}

MotionClearanceAnswer NearestAnswerOf(const NearestCall& call,
                                      const motion::NearestIn& in,
                                      const motion::NearestOut& out) {
  MotionClearanceAnswer a{};
  a.studies = call.studies;
  a.mode = in.exact ? "exact" : "mesh";
  a.within_mm = in.withinMm;
  a.pairs_within = out.pairsWithin;
  a.pairs_screened = out.pairsScreened;
  a.pairs_measured = out.pairsMeasured;
  a.pairs_rigid = out.pairsRigid;
  if (!in.exact && out.pairsMeasured > 0)
    a.deflection_mm = out.deflectionMm;
  for (const motion::NearestPair& np : out.pairs) {
    MotionClearancePair r{};
    r.a = req::OccurrenceChainText(in.leaves[np.a].key);
    r.b = req::OccurrenceChainText(in.leaves[np.b].key);
    r.a_name = in.leaves[np.a].name;
    r.b_name = in.leaves[np.b].name;
    if (np.clash) {
      r.clash = true;
      r.volume_mm3 = np.volumeMm3;
    } else {
      r.gap_mm = np.gapMm;
    }
    r.study = np.study;
    r.sample = np.sample;
    if (np.turns)
      r.driver_deg = angles::ToDegrees(np.driver);
    else
      r.driver_mm = np.driver;
    a.pairs.push_back(std::move(r));
  }
  if (!out.pairs.empty() && out.pairs.front().clash)
    a.clash = true;
  return a;
}

std::span<const MethodDoc> MotionMethodDocs() { return MotionMethods; }

FollowerCheckAnswer CheckFollowersOf(ui::AppState& state, uint64_t studyId,
                                     const std::vector<uint64_t>& relationIds,
                                     std::optional<double> speedRpm,
                                     std::optional<double> maxPressureDeg) {
  AssemblyDocument& asmDoc = NeedAssembly(state);
  const MotionStudy* study = asmDoc.FindMotionStudyById(studyId);
  if (!study)
    throw std::runtime_error("check_followers: no motion study with id " +
                             std::to_string(studyId));
  if (study->driverDof != MateDof::Rotation)
    throw std::runtime_error("check_followers: the study's driver slides; a "
                             "speed in rpm needs a driver that turns");
  const motion::Result* run = ui::MotionResultFor(state, studyId);
  if (!run || ui::MotionResultStale(state, studyId))
    throw std::runtime_error(
        "check_followers answers from a stored run, and study " +
        std::to_string(studyId) + " has " +
        (run ? "a stale one (" + ui::MotionStaleWhy(state, studyId) + ")"
             : std::string("none")) +
        ": run_motion_study first");
  std::vector<const Relation*> rels;
  for (const Relation& r : asmDoc.GetRelations())
    if (r.kind == RelationKind::Contact &&
        (relationIds.empty() ||
         std::find(relationIds.begin(), relationIds.end(), r.id) !=
             relationIds.end()))
      rels.push_back(&r);
  for (uint64_t id : relationIds) {
    const Relation* r = asmDoc.FindRelationById(id);
    if (!r || r->kind != RelationKind::Contact)
      throw std::runtime_error("check_followers: relation " +
                               std::to_string(id) +
                               " is not a contact relation here");
  }
  if (rels.empty())
    throw std::runtime_error(
        "check_followers: this assembly has no contact relation (add_relation "
        "type contact)");
  FollowerCheckAnswer out;
  out.study = studyId;
  if (speedRpm)
    out.speed_rpm = *speedRpm;
  std::map<size_t, std::vector<double>> driverTorque; // N mm, by sample
  for (const Relation* r : rels) {
    if (!r->error.empty() || !r->contactModel)
      throw std::runtime_error("check_followers: relation " +
                               std::to_string(r->id) +
                               " is broken: " + r->error);
    const contact::Model& m = *r->contactModel;
    if (m.slideA || m.barrel)
      throw std::runtime_error(
          "check_followers: relation " + std::to_string(r->id) +
          (m.barrel ? " is a barrel cam"
                    : "'s cam slides (a follower pushed "
                      "by a sliding follower)") +
          ": the check reads a disc or face cam turning in its plane; read "
          "this one's motion and clearance from the motion study "
          "(docs/assemblies/relations.md#grooves-barrel-and-face-cams)");
    const bool turn = m.turn;
    const double unit = turn ? angles::kDegPerRad : 1.0;
    // A turning follower's keys are `_deg`, a sliding one's `_mm`.
    const auto bySfx = [turn](std::optional<double>& mm,
                              std::optional<double>& deg,
                              double v) { (turn ? deg : mm) = v; };
    follower::Input in;
    in.model = &m;
    in.speedRpm = speedRpm;
    in.maxPressureDeg = maxPressureDeg;
    // The samples: the cam's angle and the follower's DOF as the run left
    // them, and the driver's ratio to the cam from them.
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (size_t i = 0; i < run->samples.size(); i++) {
      const motion::Sample& smp = run->samples[i];
      if (!smp.solved)
        continue;
      std::optional<double> a, b;
      for (const motion::Sample::MateValue& mv : smp.mates) {
        if (!mv.path.empty())
          continue;
        if (mv.mate == r->mateA)
          a = mv.rotation;
        if (mv.mate == r->mateB)
          b = r->dofB == MateDof::Rotation ? mv.rotation : mv.offset;
      }
      if (!a || !b)
        continue;
      in.samples.push_back({i, smp.value, *a, *b});
      sx += *a;
      sy += smp.value;
      sxx += *a * *a;
      sxy += *a * smp.value;
    }
    if (in.samples.size() < 2)
      throw std::runtime_error("check_followers: the study's run does not "
                               "move relation " +
                               std::to_string(r->id) +
                               "'s cam (fewer than two samples with it)");
    const double n = static_cast<double>(in.samples.size());
    const double den = n * sxx - sx * sx;
    if (std::abs(den) < 1e-12)
      throw std::runtime_error("check_followers: the study does not turn "
                               "relation " +
                               std::to_string(r->id) + "'s cam");
    in.driverPerCam = (n * sxy - sx * sy) / den;
    // The design, when the cam's body is a CamProfile's.
    const Occurrence* camOcc = asmDoc.FindById(m.cam);
    const Document* camPart =
        camOcc ? ui::PartResolverFor(state)(camOcc->partId,
                                            camOcc->configurationId)
               : nullptr;
    // The body's own CamProfile, or the one CamProfile fused into it (a
    // cam added to its hub keeps the hub's body).
    const CamProfileFeature* cp = nullptr;
    int added = 0;
    const CamProfileFeature* addedCp = nullptr;
    if (camPart)
      for (const auto& f : camPart->GetFeatures()) {
        const auto* c = dynamic_cast<const CamProfileFeature*>(f.get());
        if (!c)
          continue;
        if (c->GetId() == m.camBody)
          cp = c;
        else if (!c->newBody) {
          added++;
          addedCp = c;
        }
      }
    if (!cp && added == 1)
      cp = addedCp;
    if (cp && cp->report.valid) {
      follower::Designed d;
      d.motion = cp->report.motion;
      d.follower = cp->report.follower;
      d.ccw = cp->ccw;
      d.baseRadius = cp->report.baseRadius;
      d.fitDeviation = cp->report.fitDeviation;
      d.frameInCamPart = cp->report.frame;
      in.designed = d;
    }
    std::vector<FollowerMovingRow> moving;
    in.mass = MassFunction(state, *r, m, &moving);
    const follower::Report rep = follower::Check(in);

    // Across the width, at every sample; and the study's own clash list.
    std::string why;
    const auto levels = follower::Levels(m, &why);
    double worstClash = 0.0, worstGap = 0.0;
    FollowerRelationRow rj{};
    bool touching = !levels.empty();
    for (const follower::Sample& smp : in.samples) {
      const follower::Across x = follower::AcrossWidth(m, levels, smp.a, smp.b);
      worstClash = std::max(worstClash, x.clash);
      worstGap = std::max(worstGap, x.gap);
      if (!x.ok) {
        touching = false;
        if (rj.failures.size() < 12) {
          FollowerFailure f{};
          f.sample = smp.index;
          bySfx(f.clash_mm, f.clash_deg, x.clash * unit);
          bySfx(f.gap_mm, f.gap_deg, x.gap * unit);
          f.across_mm = x.atZ;
          rj.failures.push_back(f);
        }
      }
      for (const motion::Clash& c : run->samples[smp.index].clashes)
        if ((c.a == m.cam && c.b == m.follower) ||
            (c.a == m.follower && c.b == m.cam)) {
          rj.study_clashes.push_back(smp.index);
          touching = false;
        }
      FollowerSampleRow ps{};
      ps.sample = smp.index;
      ps.cam_deg = angles::ToDegrees(smp.a);
      for (const follower::SampleOut& so : rep.samples)
        if (so.index == smp.index) {
          ps.pressure_angle_deg = so.pressureDeg;
          if (rep.deviationKnown)
            bySfx(ps.deviation_mm, ps.deviation_deg, so.deviation * unit);
          if (so.forceKnown) {
            const auto& sm = run->samples[smp.index];
            const glm::dmat4 plane =
                WorldAt(asmDoc, sm, m.base) * m.planeInBase;
            const glm::dvec3 at(plane * glm::dvec4(so.point, m.z, 1.0));
            const glm::dvec3 onCam =
                -so.forceN *
                glm::normalize(glm::dvec3(plane * glm::dvec4(so.normal, 0, 0)));
            const glm::dmat4 camInv = glm::inverse(WorldAt(asmDoc, sm, m.cam));
            const glm::dvec3 atCam(camInv * glm::dvec4(at, 1.0));
            const glm::dvec3 onCamPart(camInv * glm::dvec4(onCam, 0.0));
            const double drv = so.camTorque / in.driverPerCam * 1e3;
            ps.contact_force_n = so.forceN;
            (turn ? ps.force_along_follower_n_m : ps.force_along_follower_n) =
                so.forceB;
            ps.cam_torque_n_mm = so.camTorque * 1e3;
            ps.driver_torque_n_mm = drv;
            ps.contact_mm = remote::Xyz(at);
            ps.force_on_cam_n = remote::Xyz(onCam);
            ps.in_cam_part =
                FollowerInCamPart{remote::Xyz(atCam), remote::Xyz(onCamPart)};
            driverTorque[smp.index].push_back(drv);
          }
        }
      rj.per_sample.push_back(std::move(ps));
    }
    rj.relation = r->id;
    rj.cam = m.cam;
    rj.follower = m.follower;
    rj.samples = in.samples.size();
    rj.samples_in_drops = rep.inDrop;
    rj.touching = touching;
    bySfx(rj.clash_mm, rj.clash_deg, worstClash * unit);
    bySfx(rj.gap_mm, rj.gap_deg, worstGap * unit);
    rj.tolerance_mm = m.tolerance;
    if (levels.empty())
      rj.touching_why = "the cuts across the width failed: " + why;
    rj.pressure_angle.max_deg = rep.maxPressureDeg;
    rj.pressure_angle.at_cam_deg = rep.maxPressureAtDeg;
    if (maxPressureDeg) {
      rj.pressure_angle.limit_deg = *maxPressureDeg;
      rj.pressure_angle.ok = *rep.pressureOk;
    } else {
      rj.pressure_angle.ok = std::string("unchecked");
    }
    rj.curvature = FollowerCurvature{rep.minCamConvex, rep.minCamConcave,
                                     rep.followerRadius, RangesOf(rep.bridges)};
    if (rep.deviationKnown) {
      bySfx(rj.deviation_mm, rj.deviation_deg, rep.deviation * unit);
      rj.deviation_at_cam_deg = rep.deviationAtDeg;
      rj.fit_deviation_mm = rep.fitDeviation;
      bySfx(rj.mate_zero_mm, rj.mate_zero_deg, rep.mateZero * unit);
    }
    FollowerGravity& g = rj.gravity;
    g.held = rep.notHeld.empty();
    g.not_held_deg = RangesOf(rep.notHeld);
    g.liftoff_rpm = rep.liftoffRpm;
    g.liftoff_cam_rpm = rep.liftoffCamRpm;
    g.liftoff_at_cam_deg = rep.liftoffAtDeg;
    g.driver_per_cam = in.driverPerCam;
    g.moving = std::move(moving);
    for (const follower::DropOut& d : rep.drops) {
      FollowerDrop dj{};
      dj.jams = d.jams;
      dj.at_cam_deg = d.atDeg;
      bySfx(dj.height_mm, dj.height_deg, d.height * unit);
      dj.fall_s = d.fallS;
      dj.dwell_deg = d.dwellDeg;
      dj.drop_rpm = d.dropRpm;
      if (d.turnDeg) {
        dj.turn_deg = *d.turnDeg;
        dj.lands = *d.lands;
      }
      g.drops.push_back(dj);
    }
    if (rep.holdsAtSpeed)
      rj.holds_at_speed = *rep.holdsAtSpeed;
    if (speedRpm) {
      FollowerForces f{};
      f.speed_rpm = *speedRpm;
      for (const follower::SampleOut& so : rep.samples)
        f.samples_known += so.forceKnown ? 1 : 0;
      const auto worst = [&](int k, double v) {
        const follower::SampleOut& so = rep.samples[k];
        return FollowerWorst{v, so.index, so.camDeg};
      };
      if (rep.maxForceAt >= 0)
        f.max_contact_force_n =
            worst(rep.maxForceAt, rep.samples[rep.maxForceAt].forceN);
      if (rep.maxTorqueAt >= 0)
        f.max_driver_torque_n_mm =
            worst(rep.maxTorqueAt, rep.samples[rep.maxTorqueAt].camTorque /
                                       in.driverPerCam * 1e3);
      rj.forces = f;
    } else {
      rj.forces =
          FollowerForcesUnchecked{false, "a contact force needs speed_rpm"};
    }
    out.relations.push_back(std::move(rj));
  }
  // What the driver must put in at each sample: every relation's torque
  // summed, at the samples where all of them have one.
  if (speedRpm) {
    FollowerDriverTorque dt;
    double worst = -1.0;
    for (const auto& [idx, ts] : driverTorque) {
      if (ts.size() != rels.size())
        continue;
      double sum = 0.0;
      for (double t : ts)
        sum += t;
      dt.per_sample.push_back(FollowerDriverTorqueSample{idx, sum});
      if (std::abs(sum) > worst) {
        worst = std::abs(sum);
        dt.max = FollowerDriverTorqueSample{idx, sum};
      }
    }
    out.driver_torque = std::move(dt);
  }
  return out;
}

json CheckFollowers(ui::AppState& state, uint64_t studyId,
                    const std::vector<uint64_t>& relationIds,
                    std::optional<double> speedRpm,
                    std::optional<double> maxPressureDeg) {
  return remote::Answer(
      CheckFollowersOf(state, studyId, relationIds, speedRpm, maxPressureDeg));
}

// run_motion_study's synchronous answer: the result, every key of it.
MotionRun RunOf(MotionResult&& r) {
  MotionRun out;
  out.clean = r.clean;
  out.seated_contacts = r.seated_contacts;
  out.appeared = std::move(r.appeared);
  out.samples = std::move(r.samples);
  out.worst_sample = r.worst_sample;
  out.pairs_checked = r.pairs_checked;
  out.pairs_cached = r.pairs_cached;
  out.pairs_repeated = r.pairs_repeated;
  out.pairs_executed = r.pairs_executed;
  out.exact_checks = r.exact_checks;
  out.pairs_unknown = r.pairs_unknown;
  out.collision_status = std::move(r.collision_status);
  out.pairs_rigid = r.pairs_rigid;
  out.pairs_rigid_checked = r.pairs_rigid_checked;
  out.rigid_checked_at_sample = r.rigid_checked_at_sample;
  out.rigid_clashes = std::move(r.rigid_clashes);
  out.seconds = r.seconds;
  out.refined_samples = r.refined_samples;
  out.branch_jumps = r.branch_jumps;
  out.samples_with_joints_held_apart = r.samples_with_joints_held_apart;
  out.unit = std::move(r.unit);
  out.table = std::move(r.table);
  out.deflection_mm = r.deflection_mm;
  out.stopped_by = std::move(r.stopped_by);
  out.press_fits = std::move(r.press_fits);
  out.snap_engagements = std::move(r.snap_engagements);
  out.relieves = std::move(r.relieves);
  out.cancelled = r.cancelled;
  out.error = std::move(r.error);
  out.input_hash = std::move(r.input_hash);
  out.receipt = std::move(r.receipt);
  out.trace = std::move(r.trace);
  out.springs = std::move(r.springs);
  return out;
}

// A video as planned: a sequence's length is known once its check has run,
// and a png has no quality.
MotionVideo VideoOf(const ui::MotionVideoPlan& pl) {
  MotionVideo out{.path = pl.path,
                  .format = pl.format,
                  .frames = {},
                  .width = static_cast<int>(pl.width),
                  .height = static_cast<int>(pl.height),
                  .fps = pl.fps,
                  .quality = {}};
  if (pl.frames > 0)
    out.frames = pl.frames;
  if (pl.format != "png")
    out.quality = pl.quality;
  return out;
}

std::optional<json> HandleMotionRpc(ui::AppState& state, const std::string& m,
                                    const RpcParams& p) {
  if (m == "add_motion_study") {
    // rpc-params: from_expr, to_expr, samples_expr, clash_deflection_mm_expr
    const ExprArgs ex(p, kMotionExprKeys, state.projectSymbols);
    const RpcParams& p = ex.Params();
    AssemblyDocument& asmDoc = NeedAssembly(state);
    MotionStudy s;
    const uint64_t driver = p.at("driver").get<uint64_t>();
    // v129: a driver inside a flexible placement, named {driver_path, driver}
    // — the pump's camshaft, turned from the engine.
    if (p.contains("driver_path"))
      s.driverPath = p.at("driver_path").get<std::vector<uint64_t>>();
    std::string pathWhy;
    const Mate* mate =
        s.driverPath.empty()
            ? asmDoc.FindMateById(driver)
            : assembly::MateAtPath(asmDoc, s.driverPath, driver,
                                   ui::AssemblyResolverFor(state), &pathWhy);
    if (!mate && !s.driverPath.empty())
      throw std::runtime_error("driver_path: " + pathWhy);
    if (!mate) {
      std::vector<std::string> have;
      for (const Mate& cand : asmDoc.GetMates())
        if (assembly::MateHasDof(cand.type, MateDof::Rotation) ||
            assembly::MateHasDof(cand.type, MateDof::Offset))
          have.push_back(std::to_string(cand.id) + " (" + cand.name + ")");
      throw std::runtime_error(
          "no mate with id " + std::to_string(driver) +
          "; mates with a degree of freedom: " + KnownList(have));
    }
    const bool canRot = assembly::MateHasDof(mate->type, MateDof::Rotation);
    const bool canSlide = assembly::MateHasDof(mate->type, MateDof::Offset);
    if (p.contains("dof")) {
      s.driverDof =
          DocumentIO::MateDofFromString(p.at("dof").get<std::string>());
    } else if (canRot && canSlide) {
      throw std::runtime_error("mate " + std::to_string(driver) +
                               " is cylindrical — it both turns and slides; "
                               "say dof: rotation or dof: offset");
    } else if (canRot) {
      s.driverDof = MateDof::Rotation;
    } else if (canSlide) {
      s.driverDof = MateDof::Offset;
    } else {
      throw std::runtime_error(
          "mate " + std::to_string(driver) + " (" +
          DocumentIO::MateToJson(*mate).at("mate_type").get<std::string>() +
          ") has no degree of freedom to drive — a revolute or cylindrical "
          "mate turns, a slider or cylindrical mate slides");
    }
    if ((s.driverDof == MateDof::Rotation && !canRot) ||
        (s.driverDof == MateDof::Offset && !canSlide))
      throw std::runtime_error("mate " + std::to_string(driver) + " has no " +
                               DocumentIO::MateDofToString(s.driverDof) +
                               " to drive");
    s.driverMate = driver;
    const bool rot = s.driverDof == MateDof::Rotation;
    s.from = RotAwareAngle(p.at("from").get<double>(), rot);
    s.to = RotAwareAngle(p.at("to").get<double>(), rot);
    if (std::abs(s.to - s.from) < 1e-12)
      throw std::runtime_error("from and to are equal — nothing would move");
    if (p.contains("samples"))
      s.samples = IntParam(p.at("samples"), "samples");
    if (s.samples < 2)
      throw std::runtime_error("samples must be at least 2");
    s.checkClash = p.value("check_clash", true);
    s.clashMode = p.value("clash_mode", std::string("mesh"));
    if (s.clashMode != "mesh" && s.clashMode != "exact")
      throw std::runtime_error("clash_mode '" + s.clashMode +
                               "' is not one of: mesh, exact");
    ReadClashDeflection(p, s);
    ReadMaxRefine(p, s);
    if (p.contains("configuration")) {
      // null clears it (whichever is active); 0 is the base; else an id.
      if (p.at("configuration").is_null()) {
        s.configuration.reset();
      } else {
        const uint64_t c = p.at("configuration").get<uint64_t>();
        if (c != 0 && asmDoc.FindConfiguration(c) == nullptr) {
          std::vector<std::string> have;
          for (const Configuration& cfg : asmDoc.GetConfigurations())
            have.push_back(std::to_string(cfg.id) + " (" + cfg.name + ")");
          throw std::runtime_error(
              "configuration: no configuration " + std::to_string(c) +
              "; configurations: " + KnownList(have) +
              " (0 = the base, null = whichever is active)");
        }
        s.configuration = c;
      }
    }
    s.name = p.value("name", std::string{});
    if (s.name.empty())
      s.name = "Motion " + std::to_string(asmDoc.GetMotionStudies().size() + 1);
    ReadHolds(state, asmDoc, p, s);
    BindMotion(ex, s, state.projectSymbols);
    ui::SnapshotAssembly(state);
    const uint64_t id = asmDoc.AddMotionStudy(std::move(s));
    return remote::Answer(
        StudyEditedOf(state, asmDoc, *asmDoc.FindMotionStudyById(id)));
  }
  if (m == "set_motion_study") {
    // rpc-params: from_expr, to_expr, samples_expr, clash_deflection_mm_expr
    const ExprArgs ex(p, kMotionExprKeys, state.projectSymbols);
    const RpcParams& p = ex.Params();
    AssemblyDocument& asmDoc = NeedAssembly(state);
    MotionStudy& live = NeedStudy(asmDoc, p);
    // Edited on a copy and written back only once every field has passed: a
    // refused call changes nothing
    // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
    MotionStudy s = live;
    const bool rot = s.driverDof == MateDof::Rotation;
    if (p.contains("name"))
      s.name = p.at("name").get<std::string>();
    if (p.contains("from"))
      s.from = RotAwareAngle(p.at("from").get<double>(), rot);
    if (p.contains("to"))
      s.to = RotAwareAngle(p.at("to").get<double>(), rot);
    if (p.contains("samples")) {
      s.samples = IntParam(p.at("samples"), "samples");
      if (s.samples < 2)
        throw std::runtime_error("samples must be at least 2");
    }
    if (p.contains("check_clash"))
      s.checkClash = p.at("check_clash").get<bool>();
    if (p.contains("clash_mode")) {
      s.clashMode = p.at("clash_mode").get<std::string>();
      if (s.clashMode != "mesh" && s.clashMode != "exact")
        throw std::runtime_error("clash_mode '" + s.clashMode +
                                 "' is not one of: mesh, exact");
    }
    ReadClashDeflection(p, s);
    ReadMaxRefine(p, s);
    if (p.contains("configuration")) {
      // null clears it (whichever is active); 0 is the base; else an id.
      if (p.at("configuration").is_null()) {
        s.configuration.reset();
      } else {
        const uint64_t c = p.at("configuration").get<uint64_t>();
        if (c != 0 && asmDoc.FindConfiguration(c) == nullptr) {
          std::vector<std::string> have;
          for (const Configuration& cfg : asmDoc.GetConfigurations())
            have.push_back(std::to_string(cfg.id) + " (" + cfg.name + ")");
          throw std::runtime_error(
              "configuration: no configuration " + std::to_string(c) +
              "; configurations: " + KnownList(have) +
              " (0 = the base, null = whichever is active)");
        }
        s.configuration = c;
      }
    }
    ReadHolds(state, asmDoc, p, s);
    BindMotion(ex, s, state.projectSymbols);
    ui::SnapshotAssembly(state);
    live = s;
    asmDoc.BumpVersion();
    ui::DropMotionResult(state, live.id); // it described the old definition
    return remote::Answer(StudyEditedOf(state, asmDoc, live));
  }
  if (m == "remove_motion_study") {
    AssemblyDocument& asmDoc = NeedAssembly(state);
    const MotionStudy& s = NeedStudy(asmDoc, p);
    const uint64_t id = s.id;
    ui::SnapshotAssembly(state);
    asmDoc.RemoveMotionStudy(id);
    ui::DropMotionResult(state, id);
    return remote::Answer(
        MotionStudyRemoved{.removed = id, .requirements = {}});
  }
  if (m == "list_motion_studies") {
    AssemblyDocument& asmDoc = NeedAssembly(state);
    MotionStudyList out;
    const ui::BackgroundJob* job = ui::FindBackgroundJob(state, "motion");
    for (const MotionStudy& s : asmDoc.GetMotionStudies()) {
      const bool running = job != nullptr && job->studyId == s.id;
      MotionStudyRow j = MotionStudyRowOf(state, asmDoc, s);
      const motion::Result* r = ui::MotionResultFor(state, s.id);
      j.has_result = r != nullptr;
      if (r) {
        const bool stale = ui::MotionResultStale(state, s.id);
        j.stale = stale;
        j.clean = r->clean && r->checkedClashes && !stale;
        for (const MotionSpring& ms : SpringsOverRun(asmDoc, *r, false, {}))
          if (ms.refused)
            j.clean = false;
        j.collision_checked = r->checkedClashes;
      }
      j.running = running;
      out.studies.push_back(std::move(j));
    }
    return remote::Answer(out);
  }
  if (m == "run_motion_study") {
    AssemblyDocument& asmDoc = NeedAssembly(state);
    MotionStudy& s = NeedStudy(asmDoc, p);
    const bool includePoses = p.value("include_poses", false);
    const std::vector<motion::TracePoint> trace = ReadTrace(asmDoc, p);
    const bool atValue =
        p.contains("leave_at_deg") || p.contains("leave_at_mm");
    // Who the run belongs to, and whether a stored answer may stand for it
    // (docs/simulation/README.md#studies-as-jobs).
    ui::JobStart start;
    start.recompute = p.value("recompute", false);
    start.owner = p.value("outlive_client", false) ? 0 : state.rpcConnection;
    // `leave_at`'s shape is checked BEFORE the run, not after it: the run is
    // the expensive half, and a typo in the pose to leave it at used to be
    // refused only once it had finished. (The index's range needs the run's
    // sample count, so that one is still checked after.)
    if (atValue) {
      CheckLeaveAtValue(s, p);
    } else if (p.contains("leave_at")) {
      const json& at = p.at("leave_at");
      const bool word = at.is_string() && (at.get<std::string>() == "last" ||
                                           at.get<std::string>() == "start");
      if (!word && !(at.is_number_integer() && at.get<int64_t>() >= 0))
        throw std::runtime_error(
            "leave_at: \"start\", \"last\", or a sample index from 0 — got " +
            at.dump());
    }
    if (p.value("async", false)) {
      if (!trace.empty())
        throw std::runtime_error(
            "trace needs the run's samples, and an async run has none yet "
            "-- poll motion_status, then motion_status {study, trace}");
      if (p.contains("leave_at") || atValue)
        throw std::runtime_error(
            "leave_at needs the run's samples, and an async run has none yet "
            "-- poll motion_status, then run_motion_study {study, leave_at} "
            "(the same inputs are answered from the stored run, and the pose "
            "is one solve)");
      std::string err;
      if (!ui::StartMotionRun(state, s.id, &err, nullptr, &start))
        throw std::runtime_error(err);
      MotionRun out;
      out.kind = "motion";
      if (start.reused) {
        out.started = false;
        out.running = false;
        out.reused = true;
        if (const motion::Result* r = ui::MotionResultFor(state, s.id))
          out.input_hash = inputhash::Hex(r->inputHash);
        return remote::Answer(out);
      }
      out.started = true;
      out.running = true;
      out.job = start.jobId;
      out.outlives_client = start.owner == 0;
      return remote::Answer(out);
    }
    const motion::Result r = ui::RunMotionNow(state, s.id, &start);
    if (!r.error.empty())
      throw std::runtime_error(r.error);
    MotionRun out = RunOf(ResultOf(NeedAssembly(state), r, s, includePoses));
    out.reused = start.reused;
    // Traced before anything is left anywhere: a point the run cannot trace
    // is refused with the assembly still where it was.
    if (!trace.empty())
      out.trace = TraceResultOf(trace, r);
    // A run happens on a COPY, so the assembly is left exactly where it was
    // -- which means nothing about the far end of the travel can be measured
    // afterwards. `leave_at` poses the live assembly at one of the run's
    // samples instead: the placements and mate values recorded there,
    // written in and solved ONCE, so it arrives on the branch the run found
    // without walking the travel again.
    const uint64_t solvesBefore = assembly::SolveCount();
    if (atValue) {
      const LeftAt left = LeaveAtValue(state, s, r, p);
      out.left_at = left.sample;
      out.left_at_value = left.value;
    }
    if (p.contains("leave_at") && !atValue) {
      const json& at = p.at("leave_at");
      const int n = static_cast<int>(r.samples.size());
      int idx = 0;
      if (at.is_string()) {
        const std::string w = at.get<std::string>();
        if (w == "last")
          idx = n - 1;
        else if (w == "start")
          idx = 0;
        else
          throw std::runtime_error(
              "leave_at: \"start\", \"last\", or a sample index 0.." +
              std::to_string(n - 1) + " — got " + at.dump());
      } else {
        idx = IntParam(at, "leave_at");
        if (idx < 0 || idx >= n)
          throw std::runtime_error("leave_at: sample " + std::to_string(idx) +
                                   " of a study with " + std::to_string(n) +
                                   " — the range is 0.." +
                                   std::to_string(n - 1));
      }
      std::string err;
      if (!ui::ApplyMotionSample(state, s.id, r, static_cast<size_t>(idx),
                                 nullptr, &err))
        throw std::runtime_error(err);
      out.left_at = idx;
    }
    if (p.contains("leave_at") || atValue)
      out.left_solves = assembly::SolveCount() - solvesBefore;
    return remote::Answer(out);
  }
  if (m == "motion_value") {
    // rpc-params: study, reading, readings, expression, unit, against, take, at
    AssemblyDocument& asmDoc = NeedAssembly(state);
    const motionvalue::Spec spec = motionvalue::ParseSpec(p.raw_view(), false);
    const MotionStudy& s = NeedStudy(asmDoc, p);
    for (const char* k :
         {"reading", "readings", "expression", "unit", "against", "take", "at"})
      if (p.contains(k))
        (void)p.at(k);
    if (const std::string why = motionvalue::WhyNot(asmDoc, spec); !why.empty())
      throw std::runtime_error("motion_value: " + why);
    const motion::Result* run = ui::MotionResultFor(state, s.id);
    if (!run || ui::MotionResultStale(state, s.id))
      throw std::runtime_error(
          "motion_value reads a stored run, and study " + std::to_string(s.id) +
          " has " + (run ? "a stale one (its inputs changed)" : "none") +
          ": run_motion_study first");
    const motionvalue::Series series = motionvalue::Evaluate(
        asmDoc, ui::PartResolverFor(state), ui::AssemblyResolverFor(state), s,
        *run, spec, state.projectSymbols);
    // The curve, as motionvalue::SeriesJson says it.
    MotionValueAnswer out;
    out.driver_unit = series.driverUnit;
    out.x_unit = series.xUnit;
    out.y_unit = series.yUnit;
    for (size_t i = 0; i < series.y.size(); i++)
      out.samples.push_back(
          MotionValueSample{series.driver[i], series.x[i], series.y[i]});
    if (series.pointsMm) {
      std::vector<std::array<double, 3>> pts;
      pts.reserve(series.pointsMm->size());
      for (const glm::dvec3& pt : *series.pointsMm)
        pts.push_back({pt.x, pt.y, pt.z});
      out.points_mm = std::move(pts);
    }
    out.study = s.id;
    const auto range = [](const std::vector<double>& v) {
      return std::array<double, 2>{*std::min_element(v.begin(), v.end()),
                                   *std::max_element(v.begin(), v.end())};
    };
    out.x_range = range(series.x);
    out.y_range = range(series.y);
    if (spec.take) {
      const motionvalue::Value v = motionvalue::TakeOf(series, spec);
      out.take = p.at("take").get<std::string>();
      if (spec.at)
        out.at = *spec.at;
      out.value = v.value;
      out.unit = v.unit;
      out.sample = v.sample;
      out.at_driver = series.driver[v.sample];
    }
    return remote::Answer(out);
  }
  if (m == "motion_clearance") {
    // rpc-params: study, studies, of, against, except, within_mm, mode, limit
    AssemblyDocument& asmDoc = NeedAssembly(state);
    const NearestCall call = ReadNearestCall(p.raw_view(), "study");
    for (const char* k : {"study", "studies", "of", "against", "except",
                          "within_mm", "mode", "limit"})
      if (p.contains(k))
        (void)p.at(k);
    const auto asms = ui::AssemblyResolverFor(state);
    CheckNearestCall(state, asmDoc, call);
    // Each run current, or run now: the synchronous path, which a `batch`
    // takes (any other call parks on the job, ParkMotionRequest).
    std::vector<motion::StudyRun> runs;
    for (uint64_t sid : call.studies) {
      if (!ui::MotionResultFor(state, sid) || ui::MotionResultStale(state, sid))
        (void)ui::RunMotionNow(state, sid);
      const motion::Result* r = ui::MotionResultFor(state, sid);
      if (r == nullptr || !r->error.empty())
        throw std::runtime_error("motion_clearance: study " +
                                 std::to_string(sid) + " did not run" +
                                 (r ? ": " + r->error : std::string()));
      if (r->cancelled)
        throw std::runtime_error("motion_clearance: the run of study " +
                                 std::to_string(sid) + " was cancelled");
      runs.push_back(
          {sid, asmDoc.FindMotionStudyById(sid)->driverDof == MateDof::Rotation,
           r});
    }
    motion::NearestIn in;
    if (const auto ok =
            motion::PrepareNearest(asmDoc, ui::PartResolverFor(state), asms,
                                   runs, call.ask, false, in);
        !ok)
      throw std::runtime_error("motion_clearance: " + ok.error());
    std::atomic<bool> never{false};
    std::atomic<double> fraction{0.0};
    const motion::NearestOut out = motion::Nearest(in, never, fraction);
    if (out.pairsScreened == 0)
      throw std::runtime_error(
          "motion_clearance: nothing it names moves relative to what it is "
          "measured against over the studies (" +
          std::to_string(out.pairsRigid) +
          " pairs stay rigid to each other), so no motion brings anything "
          "nearer; name the moving parts with `of`, or another study");
    return remote::Answer(NearestAnswerOf(call, in, out));
  }
  if (m == "mate_range") {
    // rpc-params: mate, dof, step_deg, step_mm, apply, margin_deg, margin_mm
    // The synchronous path, which a `batch` takes (any other call parks on
    // the job, or is refused there, ParkMotionRequest).
    const RangeCall call = ReadRangeCall(state, p);
    const Mate* mate = NeedAssembly(state).FindMateById(call.ask.mate);
    const std::string name = mate ? mate->name : std::string();
    const motion::RangeResult r = ui::MateRangeNow(state, call.ask);
    return remote::Answer(RangeAnswer(state, call, name, r));
  }
  if (m == "check_followers") {
    // rpc-params: study, relations, speed_rpm, max_pressure_angle_deg
    std::vector<uint64_t> rels;
    if (p.contains("relations"))
      rels = p.at("relations").get<std::vector<uint64_t>>();
    std::optional<double> speed, limit;
    if (p.contains("speed_rpm"))
      speed = p.at("speed_rpm").get<double>();
    if (p.contains("max_pressure_angle_deg"))
      limit = p.at("max_pressure_angle_deg").get<double>();
    return remote::Answer(CheckFollowersOf(state, p.at("study").get<uint64_t>(),
                                           rels, speed, limit));
  }
  if (m == "motion_status") {
    AssemblyDocument& asmDoc = NeedAssembly(state);
    const MotionStudy& s = NeedStudy(asmDoc, p);
    const bool includePoses = p.value("include_poses", false);
    const std::vector<motion::TracePoint> trace = ReadTrace(asmDoc, p);
    // The job running THIS study, if any: its id and how far it is.
    ui::BackgroundJob* job = ui::FindBackgroundJob(state, "motion");
    if (job != nullptr && job->studyId != s.id)
      job = nullptr;
    MotionStatus out{.running = job != nullptr, .has_result = false};
    if (job != nullptr) {
      out.job = job->id;
      out.fraction = job->fraction.load();
    }
    if (const motion::Result* r = ui::MotionResultFor(state, s.id)) {
      MotionResult& result =
          out.result.emplace(ResultOf(asmDoc, *r, s, includePoses));
      if (!trace.empty())
        result.trace = TraceResultOf(trace, *r);
      const bool stale = ui::MotionResultStale(state, s.id);
      out.stale = stale;
      if (stale) {
        result.last_clean = r->clean;
        result.clean = false;
        result.collision_status = "stale";
      }
      out.has_result = true;
    }
    return remote::Answer(out);
  }
  if (m == "set_motion_pose") {
    AssemblyDocument& asmDoc = NeedAssembly(state);
    const MotionStudy& s = NeedStudy(asmDoc, p);
    const double t = p.at("t").get<double>();
    if (t < 0.0 || t > 1.0)
      throw std::runtime_error("t is 0..1 along the study's range");
    std::string err;
    if (!ui::ApplyMotionPose(state, s.id, t, &err))
      throw std::runtime_error(err);
    const bool rot = s.driverDof == MateDof::Rotation;
    const double value = motion::ValueAt(s, t);
    MotionPoseSet out{.t = t,
                      .value = rot ? angles::ToDegrees(value) : value,
                      .unit = rot ? "deg" : "mm",
                      .errored_mates = 0};
    for (const Mate& mm : asmDoc.GetMates())
      if (MateErrored(mm))
        out.errored_mates++;
    return remote::Answer(out);
  }
  if (m == "export_motion") {
    AssemblyDocument& asmDoc = NeedAssembly(state);
    const MotionStudy& s = NeedStudy(asmDoc, p);
    const std::string path = p.at("path").get<std::string>();
    std::string err;
    size_t nodes = 0, frames = 0;
    if (!ui::ExportMotionGlb(state, s.id, path, &err, &nodes, &frames))
      throw std::runtime_error(err);
    return remote::Answer(
        MotionGlbExport{.path = path, .nodes = nodes, .frames = frames});
  }
  if (m == "export_motion_video" || m == "export_assembly_video") {
    // One request and one job for both (docs/assemblies/README.md
    // #motion-video): a study's run, or the assembly sequence's timeline.
    const bool sequence = m == "export_assembly_video";
    AssemblyDocument& asmDoc = NeedAssembly(state);
    ui::MotionVideoRequest req;
    if (m == "export_motion_video") {
      req.studyId = NeedStudy(asmDoc, p).id;
    }
    req.path = p.at("path").get<std::string>();
    req.format = p.value("format", std::string{});
    if (p.contains("width") || p.contains("height")) {
      if (!p.contains("width") || !p.contains("height"))
        throw std::runtime_error("width and height go together (pixels); "
                                 "pass both, or neither for the viewport's "
                                 "size");
      const int w = IntParam(p.at("width"), "width"),
                h = IntParam(p.at("height"), "height");
      if (w < 2 || h < 2)
        throw std::runtime_error("width and height are pixels, at least 2 "
                                 "each");
      req.width = static_cast<uint32_t>(w);
      req.height = static_cast<uint32_t>(h);
    }
    if (p.contains("fps")) {
      req.fps = p.at("fps").get<double>();
      if (!(req.fps > 0.0))
        throw std::runtime_error("fps must be a positive number of frames "
                                 "per second (omit it for 60)");
    }
    if (p.contains("frames")) {
      req.frames = IntParam(p.at("frames"), "frames");
      if (req.frames < 2)
        throw std::runtime_error("frames must be at least 2");
    }
    req.quality = p.value("quality", std::string{});
    // speed and highlight film an assembly sequence; a study plays at its
    // run's 24 samples a second, and export_motion_video's contract refuses
    // them before this runs.
    if (m == "export_assembly_video") {
      if (p.contains("speed")) {
        if (!p.at("speed").is_number() || !(p.at("speed").get<double>() > 0.0))
          throw std::runtime_error("speed is a ratio of the timeline's own "
                                   "pace (2 plays it twice as fast): a "
                                   "positive number");
        req.speed = p.at("speed").get<double>();
      }
      if (p.contains("highlight")) {
        if (!p.at("highlight").is_boolean())
          throw std::runtime_error("highlight is true or false");
        req.highlight = p.at("highlight").get<bool>();
      }
    }
    // Read before the job starts: a mistyped `async` refused AFTER it would
    // leave a video rendering behind an error.
    const bool async = p.value("async", false);
    ui::MotionVideoPlan plan;
    std::string err;
    if (!(sequence ? ui::StartAssemblyVideo(state, req, &err, &plan)
                   : ui::StartMotionVideo(state, req, &err, &plan)))
      throw std::runtime_error(err);
    if (async) {
      MotionVideo out = VideoOf(plan);
      out.started = true;
      out.job = "motion-video";
      return remote::Answer(out);
    }
    ui::JoinBackgroundJobs(state, "motion-video");
    const auto last = state.motionVideoLast;
    if (!last)
      throw std::runtime_error("the export ended without an outcome");
    if (!last->ok)
      throw std::runtime_error(m + ": " + last->error);
    MotionVideo out = VideoOf(last->plan);
    out.bytes = last->bytes;
    out.seconds = last->seconds;
    if (!last->warnings.empty())
      out.warnings = last->warnings;
    return remote::Answer(out);
  }
  if (m == "motion_video_status") {
    ui::ReapBackgroundJobs(state);
    MotionVideoStatus out{.running = false};
    if (ui::BackgroundJob* job = ui::FindBackgroundJob(state, "motion-video")) {
      out.running = true;
      out.fraction = job->fraction.load();
    }
    if (const auto last = state.motionVideoLast) {
      MotionVideoLast l{.ok = last->ok,
                        .path = last->plan.path,
                        .format = last->plan.format,
                        .frames = last->framesWritten,
                        .width = static_cast<int>(last->plan.width),
                        .height = static_cast<int>(last->plan.height),
                        .fps = last->plan.fps,
                        .bytes = last->bytes,
                        .seconds = last->seconds};
      if (!last->error.empty())
        l.error = last->error;
      if (last->cancelled)
        l.cancelled = true;
      if (!last->warnings.empty())
        l.warnings = last->warnings;
      out.last = std::move(l);
    }
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
