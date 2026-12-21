// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteAssembly.h"
#include "remote/AnswerReadBack.h"

#include "cad/CADMaterials.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Attachment.h"
#include "core/Command.h"
#include "core/ContactFollower.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/Handedness.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/Requirements.h"
#include "core/ThreadStandards.h"
#include "core/WormGear.h"
#include "core/catalog/Catalog.h"
#include "core/features/FrameFeature.h"
#include "core/io/ReadContext.h"
#include "core/io/Serialization.h"
#include "core/parts/BearingTable.h"
#include "core/parts/BoltJoint.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/HoseClampTable.h"
#include "core/parts/RetainingRingTable.h"
#include "core/parts/SphericalTable.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteProject.h"
#include "remote/results/AssemblyResults.h"
#include "remote/results/ModelingResults.h"
#include "ui/BoltLoads.h"
#include "ui/DisplayPose.h"
#include "ui/DocumentSlots.h"
#include "ui/SelectionPipeline.h"

#include "core/PatternMate.h"
#include "core/features/FastenerFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/parts/FastenerTable.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BearingActions.h"
#include "ui/DrawingActions.h" // ConfiguredPartDocument
#include "ui/FlexibleActions.h"
#include "ui/HoseClampActions.h"
#include "ui/JointTool.h"
#include "ui/PatternMateActions.h"
#include "ui/RetainingRingActions.h"
#include "ui/RouteActions.h"
#include "ui/SphericalActions.h"
#include "ui/SpringActions.h"
#include <map>
#include <set>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/cam/JobDocument.h"
#include "core/drawing/DrawingDocument.h"
#include "remote/ExprArgs.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/LiteralActions.h"
#include <algorithm>

#include <cctype>
#include <chrono>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using nlohmann::json;

namespace remote {

// Assembly RPCs (add_occurrence..) carved out of RemoteServer::HandleSemantic.
// Act on the active assembly tab / project.
// describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc AssemblyMethods[] = {
    {"set_active_part",
     "Switch the active tab {part: name|id|index} (legacy: name, index).",
     "part?:string|int, name?:string|int, index?:int>=0",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<ActiveTabAnswer>()},
    {"delete_part",
     "Delete a part/assembly/drawing tab {part: name|id|index} (legacy: "
     "index); refused while any assembly places it.",
     "part?:string|int, index?:int>=0", remote::NotInBatch,
     remote::Returns<PartDeleted>()},
    {"add_occurrence",
     "Place a part OR another assembly in the active assembly {part: name or "
     "slot id of either, transform?}. Returns {id, part_id, ref_kind}; a "
     "reference that would close a cycle is refused. {flexible: true} places "
     "a sub-assembly whose own mechanism MOVES here (see "
     "set_occurrence_flexible), and answers with the solve's errored_mates. "
     "{configuration: name|id} places it in that configuration of what it "
     "places (a part's or a sub-assembly's; see "
     "set_occurrence_configuration); {material: slug} makes this placement "
     "of that material (see set_occurrence_material). "
     "transform.position_expr ([x, y, z] texts, \"\" for a number of "
     "position) binds the coordinates to the project's variables "
     "(docs/assemblies/README.md#numbers-that-are-expressions). "
     "transform.mirror: true places the part's OPPOSITE HAND -- its bodies "
     "reflected about the part's own XZ plane, then placed by position and "
     "orientation as usual (docs/assemblies/README.md#mirrored-occurrences); "
     "on a sub-assembly, every part in it the other hand and its standard "
     "parts their own "
     "(docs/assemblies/README.md#mirrored-sub-assemblies); refused for a "
     "standard part. {mirror_of: "
     "{occurrence, plane}} instead of `part`/`transform` places a copy of "
     "that occurrence's part or sub-assembly, configuration and material "
     "(and a flexible unit's poses), of the other "
     "hand, where its reflection about `plane` stands -- \"XY\", \"XZ\" or "
     "\"YZ\" (the assembly's planes through its origin) or {origin_mm, "
     "normal}; it places once and does not follow the source. {in_bom: "
     "false} places a stand-in out of the bill of materials (see "
     "set_occurrence_in_bom).",
     "part?:string|int, name?:string, transform?:object, visible?:bool, "
     "fixed?:bool, configuration?:string|int|null, "
     "material?:string|null, flexible?:bool, mirror_of?:object, "
     "in_bom?:bool, expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceAdded>()},
    {"remove_occurrence",
     "Remove an occurrence. Takes `occurrence` as well as `id`.",
     "id^occ:int, occurrence^occ:int, expect_revision?:revision",
     remote::NoFlags, remote::Returns<ProjectEdit>()},
    {"list_occurrences",
     "List occurrences with transforms, state and ref_kind (part|assembly) "
     "(a rider's `attach_offset` in mm, `attach_rotation` a quaternion "
     "[x,y,z,w]); a "
     "rider (`attached_to`, a placed fastener) names the faces it is seated "
     "on (its hole) in `attach_seat`, says `attach_error` when they no longer "
     "resolve and `attach_warning` when it rides at a fixed offset; a "
     "sub-assembly also reports leaf_count and the leaves' paths; a "
     "flexible one its inner_poses and inner_mate_dofs (each `rotation` in "
     "radians, `ball_rotation` a quaternion [x,y,z,w]). "
     "{bounds: true} adds each one's WORLD bbox_min/bbox_max — the extent "
     "where it actually sits, which get_state cannot give you because its "
     "boxes are in the part's own space. For a single named point or axis "
     "use `frame` with an occurrence instead.",
     "bounds?:bool", remote::ReadOnly, remote::Returns<OccurrenceList>()},
    {"set_occurrence_transform",
     "Set an occurrence's world transform {id, transform: {position, "
     "orientation [x,y,z,w] OR rotate {axis, angle_deg}}}. Either half may "
     "be omitted and keeps its current value, so sliding a part along one "
     "axis needs no quaternion. transform.position_expr binds the "
     "coordinates to the project's variables, on an occurrence nothing else "
     "places (refused for one its mates place); a position alone unbinds. "
     "transform.mirror (bool) places it as its part's opposite hand or back "
     "as modelled, where it stands -- a sub-assembly whole, its standard "
     "parts kept in their hand (refused for a standard part; "
     "docs/assemblies/README.md#mirrored-occurrences). A "
     "mated occurrence keeps the new placement in what its mates leave "
     "free -- a ball's rotation, a revolute's turn, a slider's offset, a "
     "planar's spin and slide, each held to its limit -- and the solve puts "
     "back only what they hold; a value an expression or the active "
     "configuration drives is left to them. `solve.kept_in_mates` lists the "
     "mates that took it "
     "(docs/assemblies/README.md#a-placement-keeps-its-free-dofs), and "
     "`solve.held_apart` the joint mates the move pulled apart "
     "(docs/assemblies/solver.md#holding-mates)."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "id?:int>=0, occurrence?:int>=0, transform:object, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"set_display_pose",
     "Draw the active assembly at a pose WITHOUT changing the document "
     "(docs/assemblies/README.md#display-poses): no edit, no undo step, not "
     "dirty, not saved. `occurrences` [{path: [ids from the active assembly "
     "to the occurrence], transform: {position (mm), orientation [x,y,z,w] "
     "OR rotate {axis, angle_deg}}}] places occurrences nothing mates (or "
     "fixed ones); `mates` [{path?, mate, rotation_deg | offset_mm}] sets "
     "mate values, `path` as set_mate's (empty: the active assembly's own; "
     "ending at a flexible placement: its pose of the inner mate; through a "
     "rigid sub-assembly it reaches into it); "
     "`spins` [{path: [ids to a placed part], angle_deg, axis: x|y|z of its "
     "part frame, about?: [ids to another part whose frame gives the "
     "axis]}] turns a part, and what rides on it, about its own axis after "
     "the solve (a wheel fastened to its upright). Every assembly a value "
     "reaches is solved once, on a copy, every value given pinned; relations "
     "it breaks are in solved[].errors. One asked exactly what the pose "
     "shown asked of it (values, placements, the documents unchanged) "
     "takes that solve instead, solved[].reused true: a film's sub-frames "
     "that change only placements and spins cost no solve. The leaves are "
     "drawn "
     "where the copies put them, in the viewport, quick and path stills. "
     "A route whose nodes the pose moves is only DRAWN moved, never written: "
     "`routes` \"carried\" (default; its last run carried by its nodes' "
     "moves, an approximation: ends on their stops, length not held), "
     "\"solving\" (carried, and solved at the pose off the frame, each run "
     "swapped in when it lands), \"solved\" (the call waits for those "
     "solves) or \"kept\" (its last run). `stale_routes` names each with "
     "moved_mm, drawn (kept|carried|solved), solving and end_gap_mm; no "
     "check is run on a drawn run (route_report reads the document's). "
     "A spring or damper whose ends the pose moves is drawn stretched "
     "along its axis between them, its part scaled from the length it is "
     "built at (a torsion spring's coil turned with its hinge); `springs` "
     "names each with length_mm, built_length_mm, drawn "
     "(stretched|turned|kept) and error (why kept, or solid or past its "
     "maximum at the pose). "
     "The pose lasts until the next set_display_pose, {clear: "
     "true}, a tab switch or any edit; each call replaces it whole. "
     "Refused, changing nothing: an unknown path, mate or part, a DOF the "
     "mate lacks, a value outside its range or held by a configuration, a "
     "placement its mates decide, two paths reaching one shared "
     "sub-assembly, a leaf two spins turn, clear beside anything else.",
     "clear?:bool, mates?:object[], occurrences?:object[], spins?:object[], "
     "routes?:'kept'|'carried'|'solving'|'solved'",
     remote::NoFlags, remote::Returns<DisplayPoseShown>()},
    {"set_occurrence_visible",
     "Show/hide an occurrence. Takes `occurrence` as well as `id` — its "
     "neighbours here spell that argument `occurrence`, and one method "
     "spelling it differently is a refusal in the middle of a loop."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "id^occ:int, occurrence^occ:int, visible:bool, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"set_occurrence_flexible",
     "Make a placed SUB-ASSEMBLY flexible or rigid {occurrence, flexible} "
     "(docs/assemblies/README.md#flexible-sub-assemblies). Flexible: its "
     "occurrences, mates and relations join this assembly's solve and "
     "motion studies, instanced for THIS placement (two placements pose "
     "independently; the sub-assembly's document is not touched), under the "
     "configuration set_occurrence_configuration chose for it — which is "
     "what holds or suppresses its mates, never this assembly's. A relation "
     "or a study driver here then names one of its mates as {path: "
     "[occurrence], mate}; set_mate {id, path} poses one. Refused, naming "
     "why, for a part, a sub-assembly with nothing fixed, one holding a "
     "freewheel or a click, one that places something flexible itself, or "
     "when this assembly is itself placed flexibly — only one level moves. "
     "Rigid again drops the poses it kept. Answers the occurrence and "
     "`solve` {errored_mates, flexible: the solve_assembly row, its "
     "satisfied mates counted}."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "flexible:bool, id^occ:int, occurrence^occ:int, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"set_occurrence_in_bom",
     "Keep an occurrence in or out of the bill of materials {occurrence, "
     "in_bom}. Out (false): a stand-in that is no part of the product -- a "
     "driver dummy, a fixture, a test load -- leaves `bom`, `export_bom`, a "
     "drawing's parts list and `check_sources` (so the `sourced` "
     "requirement), while it still weighs in `mass_properties` (mass, centre "
     "of gravity), clashes, attaches and renders. On a sub-assembly it takes "
     "everything inside out. The BOM's total is then the product's mass, "
     "less than the assembly's (docs/assemblies/README.md#not-in-the-bom). "
     "Takes `occurrence` as well as `id`."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "id^occ:int, in_bom:bool, occurrence^occ:int, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>(), 1, "bom"},
    {"set_occurrence_fixed",
     "Fix/free an occurrence for the solver. Takes `occurrence` as well as "
     "`id`."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "fixed:bool, id^occ:int, occurrence^occ:int, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"attach_occurrence",
     "Make {occurrence} ride on {to} where it stands, or `to: null` free it "
     "(docs/parts/README.md#attached-and-mated). `seat` {face, axis: "
     "{feature_id, element} of `to`'s part, inner_path?} or \"hole\" seats "
     "it so it follows those faces. One undo step; refused for a fixed "
     "rider, a chain (one level) or a seat that does not resolve."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "occurrence:int>=0, to:int|null, seat?:object|'hole', "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"rename_occurrence",
     "Rename an occurrence. Takes `occurrence` as well as `id`."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "id^occ:int, occurrence^occ:int, name:string, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"set_occurrence_material",
     "What this placement of a part is made of {id, material: slug | \"\" "
     "for the part's own}: every body of it, for mass, the BOM and how it "
     "draws. One piece part placed in maple and in walnut is one part. A "
     "sub-assembly placement is refused (set its parts'); an unknown slug is "
     "refused, naming the known ones."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "id^occ:int, occurrence^occ:int, material:string|null, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"set_occurrence_configuration",
     "Choose which configuration of the placed part or sub-assembly this "
     "occurrence uses {id, configuration: name|id|null}; null = that "
     "document's active one. Two placements of one part can differ -- a "
     "pawn and a rook of one piece part -- and the part is drawn, measured, "
     "mated and listed in the BOM as that configuration; one it does not "
     "build in is refused, saying which feature fails. A part placement, "
     "or a FLEXIBLE one (which runs its mechanism under the configuration), "
     "is re-solved."
     " Answers the occurrence as list_occurrences lists it, less inner_poses "
     "(transform.position "
     "and attach_offset in mm, orientation, attach_rotation and an inner "
     "ball_rotation quaternions [x,y,z,w], an inner mate's rotation in radians "
     "and offset in mm).",
     "configuration?:int|string|null, id^occ:int, occurrence^occ:int, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<OccurrenceEdited>()},
    {"select_occurrence",
     "Select an occurrence in the UI; nothing (or 0) clears it. Takes "
     "`occurrence` as well as `id`.",
     "id^occ:int, occurrence^occ:int", remote::NoFlags,
     remote::Returns<SelectedAnswer>()},
    {"add_mate",
     "Add a mate {type: fastened|revolute|slider|cylindrical|planar|ball, "
     "a, b: connectors}. A connector is {occurrence: id|name, frame: <Frame "
     "id|name of that part, or {instance, name}: one a Template instance "
     "publishes>} (v86 — the mate as DESIGNED: a bolt-circle "
     "centre, a shaft axis; or a DatumPlane / DatumAxis of it, how a scan "
     "with no faces is mated: docs/modeling/README.md#datums-on-a-scan), "
     "{occurrence, face: {feature_id, element}, "
     "snap_edge?} (a face's centroid + normal, or a snapped hole centre), "
     "{occurrence, at_mm: [x, y, z], toward?: [dx, dy, dz]} (a point in "
     "assembly coordinates mm, resolved to the named face within 0.1 mm; "
     "`toward` breaks edge/corner ties), or "
     "{occurrence, origin: true}; inner_path? reaches into a sub-assembly. "
     "The mate's starting position along whatever it leaves free is "
     "`rotation_deg` (degrees), and `offset` in mm. On a "
     "FASTENED mate — which leaves nothing free — `rotation_deg` is still the "
     "authored twist about the connector axis: `flipped` says which side, "
     "`rotation_deg` says which way up, and two faces can be right on both "
     "counts and still land a quarter turn out. `flipped` "
     "DEFAULTS TO TRUE: the two connectors meet face to face with their "
     "normals opposed, which is what two touching FACES do and the opposite "
     "of what two seat FRAMES want — frame to frame, pass flipped:false, or "
     "the part lands turned over and sunk into whatever it was to sit on. "
     "A mate is ONE joint between two occurrences. To COUPLE two mates' "
     "degrees of freedom — a gear pair, a rack and pinion, a screw, a cam — "
     "the thing to add is a RELATION over those two mates (add_relation); "
     "that is also what drops a geared loop's DOF count. `describe` lists "
     "both vocabularies as `mate_types` and `relation_kinds`. "
     "`derive` READS those numbers off where the two occurrences already "
     "lie, for a fastened mate: 'twist' takes `flipped` and the rotation and "
     "leaves the anchors coincident (an exact joint, turned the way the part "
     "already roughly was — which is the answer to 'it landed a quarter turn "
     "out'), 'pose' takes all five so the mate holds the parts exactly where "
     "they are, reproducing any error in that placement — between ANY two "
     "frames: where they are not square to one axis the turn the twist "
     "cannot say is kept as the mate's ball_rotation. 'twist' is refused "
     "there, because no turn about the connector axis seats them and a "
     "nearest quarter turn would be a guess wearing a joint's clothes. "
     "LIMITS (docs/assemblies/README.md#mate-limits): "
     "rotation_range_deg [min, max] (revolute, cylindrical, a planar's "
     "spin), offset_range_mm (slider, cylindrical, a planar's gap), "
     "dx_range_mm / dy_range_mm (planar), cone_deg (a ball's half-angle "
     "from its seat); unset = free. A range on a value the type does not "
     "free, a min above its max, or a starting value outside its range is "
     "refused. "
     "EXPRESSIONS (docs/assemblies/README.md#numbers-that-are-expressions): "
     "`<key>_expr` beside each number binds it to the project's variables "
     "-- rotation_deg_expr (degrees), offset_expr, dx_expr, dy_expr, "
     "rotation_range_deg_expr etc. as [min, max] texts (\"\" for an end "
     "the range's number gives), cone_deg_expr -- evaluated now, refused "
     "naming a variable the project lacks; a number alone unbinds. "
     "A mate whose two sides lie in the SAME top-level placement (one "
     "occurrence, two inner paths) can place nothing there and is refused: "
     "author it in the lowest common sub-assembly's own document. "
     "JOINTS (docs/assemblies/README.md#joints-and-attachment): `joint` "
     "{kind: weld|braze|bond|press|clamp|clip (anything else refused naming "
     "them), weld?: {form?: fillet|butt|v|bevel|plug|spot, a_mm? (a "
     "fillet's throat), length_mm? (absent: all along), both_sides?}} makes "
     "the mate say what HOLDS its two parts where no fastener does. Each "
     "side is {occurrence, face?, at_mm?, toward?, inner_path?}: the face "
     "of each part where they meet (or `at_mm` in assembly mm, an edge tie "
     "broken by facing the other side or `toward`), refused more than 0.1 mm "
     "apart (the gap named); "
     "leave `face` out to join the parts WHERE THEY TOUCH -- one face "
     "pair, or one holding most of the contact, is joined, `all: true` "
     "joins each (one mate per pair, answered in `joints`), several alike "
     "are refused naming them. "
     "SETS OF PARTS: `a` (and `b`, optional -- omitted pairs `a` with itself) "
     "may be lists of occurrence ids or paths of names (\"Tabs\", "
     "\"Frame (car)/Frame\"): every leaf under `a` is paired with every leaf "
     "under `b`, pruned by leaf boxes and collision meshes, in one `join` job "
     "and one undo step; `per_body: true` requires every body of each leaf of "
     "`a` to touch something in `b`; `dry_run: true` answers the plan without "
     "making mates; the assembly or a part changed, or another tab in "
     "front, while the job ran refuses the call, making nothing. Pairs in "
     "one top-level placement refuse the call before "
     "anything is made, naming that sub-assembly's document (except on "
     "`dry_run`). Answers `mates` [{id?, a, b, face_a, face_b, gap_mm, "
     "contact_mm2}], `apart` [{path, body?, body_feature_id?, nearest?, "
     "gap_mm?}], `alike`, `same_placement` (dry_run), and `work`. A joint mate "
     "is fastened (a press fit or a "
     "clip may take a moving type) and its pose is read off where the "
     "parts stand (derive: pose), so adding it moves nothing; the numbers "
     "and limits above are not taken with it. It HOLDS rather than drives "
     "(docs/assemblies/solver.md#holding-mates): it places a side only "
     "when nothing else does, and with both sides placed it is a check, "
     "`holding` or `held_apart` (its faces apart, both sides named: not an "
     "error, answered in `held_apart`). A weld or a braze makes the pair a "
     "weldment in `bom`, and check_attachment credits every joint whose "
     "faces touch. "
     "PATTERN MATES (docs/assemblies/README.md#pattern-mates): `patterns` "
     "[{a: {occurrence, pattern: HolePattern id|name, inner_path?}, b: "
     "{...}}, ...] in place of a and b places a part BY ITS HOLES: one "
     "fastened, flipped mate per pair, the two joint frames face to face, "
     "one undo step and one solve; `offset` (mm, a gasket or shim) is the "
     "one number taken. Refused before anything is made: two layouts that "
     "differ (another count, or a hole more than 0.05 mm from its partner, "
     "naming the hole and the distance, and saying so when one side is a "
     "stale copy) -- linked or not: a copy pairs by hole id, other patterns "
     "by nearest; a part located by ONE hole in all (with the pattern mates "
     "it has); Bolted mates already holding the two parts where the "
     "patterns would not put them, naming them and the distance, unless "
     "replace_fastener_mates: true, which removes them in the same step "
     "(consistent ones stay); rotation_deg, dx, dy, limits, derive, joint, "
     "flipped. The answer adds `patterns` [{id, holes, error?}] and "
     "`replaced`. A pattern mate PLACES; it does not hold "
     "(check_attachment credits the screws). The solve compares the "
     "layouts again: one that no longer lines up carries `holes do not "
     "line up: hole 3 is 1.20 mm off` (the placement stands).",
     "type?:@mate_types, a?:object|any[], b?:object|any[], "
     "name?:string, flipped?:bool, rotation_deg?:number, "
     "offset?:number, dx?:number, dy?:number, ball_rotation?:number[4], "
     "derive?:'twist'|'pose', rotation_range_deg?:number[2]|null, "
     "offset_range_mm?:number[2]|null, dx_range_mm?:number[2]|null, "
     "dy_range_mm?:number[2]|null, cone_deg?:number|null, "
     "rotation_deg_expr?:string, offset_expr?:string, dx_expr?:string, "
     "dy_expr?:string, rotation_range_deg_expr?:string[2], "
     "offset_range_mm_expr?:string[2], dx_range_mm_expr?:string[2], "
     "dy_range_mm_expr?:string[2], cone_deg_expr?:string, "
     "joint?:object, all?:bool, per_body?:bool, dry_run?:bool, "
     "patterns?:object[], replace_fastener_mates?:bool, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<MateAdded>()},
    {"set_mate",
     "Edit a mate's parameters, and the way to POSE a mechanism: turn a "
     "revolute or cylindrical mate with `rotation_deg` (degrees), slide it "
     "with `offset` (mm), and the "
     "solver holds what you set instead of treating it as one more unknown. "
     "The same `rotation_deg` on a FASTENED mate is its authored twist about "
     "the connector axis (the GUI's Rotate), not a pose. "
     "To sweep a range rather than jump to one pose use a motion study: it "
     "walks its samples in order, so each solve starts from the last and a "
     "closed loop stays on the branch it is already on. "
     "With {path: [occurrence]} `id` is a mate INSIDE that flexible "
     "sub-assembly placement (its own id there): only "
     "rotation_deg or offset — THIS placement's pose of it, kept on the "
     "occurrence; refused where the placement's configuration holds it. "
     "LIMITS (docs/assemblies/README.md#mate-limits) as add_mate takes them "
     "(rotation_range_deg, offset_range_mm, dx_range_mm, dy_range_mm as "
     "[min, max], cone_deg; null clears one). A value outside its range is "
     "REFUSED naming the range, never clamped; so is a range that excludes "
     "where the mate stands unless the same call moves it inside, and an "
     "edit whose relations would drive another mate past its limit. In a "
     "closed loop a follower that reaches its limit is held there and the "
     "answer's `limits_held` [{mate, name, value, held, limit_deg|limit_mm, "
     "at_deg|at_mm}] names it, its mate carrying the error. "
     "EXPRESSIONS (docs/assemblies/README.md#numbers-that-are-expressions): "
     "`<key>_expr` beside each number binds it to the project's variables "
     "-- rotation_deg_expr (degrees), offset_expr, dx_expr, dy_expr, "
     "rotation_range_deg_expr etc. as [min, max] texts (\"\" for an end "
     "the range's number gives), cone_deg_expr -- evaluated now, refused "
     "naming a variable the project lacks; a number alone unbinds. "
     "With a path, rotation_deg_expr and offset_expr bind this "
     "placement's pose of the inner mate. "
     "`joint` {kind, weld?} makes the mate a joint or changes its joint "
     "(a weld's form and size included: weld null unstates it), and null "
     "makes it a plain mate again "
     "(docs/assemblies/README.md#joints-and-attachment); a fastened mate's "
     "pose is read again off where the parts stand, so nothing moves. Made "
     "a joint, its sides must be faces within 0.1 mm. "
     "`a`, `b` (connector objects as `add_mate` takes them: {occurrence, "
     "inner_path?, origin|frame|face|at_mm|pattern, toward?, snap_edge?, "
     "snap_edge2?}; `at_mm` in assembly mm) "
     "replace one or both connectors in place keeping the mate's `id`, so "
     "relations, motion studies and configurations naming it stay wired, in "
     "one undo step with any parameter edits; an unresolvable connector or "
     "incompatible joint/pattern is refused before anything changes, naming "
     "the "
     "connectors and bodies the occurrence's part actually has. Answers the "
     "mate as list_mates lists it (`rotation` in radians beside rotation_deg, "
     "`offset` in mm).",
     "id:int>=0, path?:int[]|null, a?:object, b?:object, name?:string, "
     "flipped?:bool, rotation_deg?:number, offset?:number, dx?:number, "
     "dy?:number, ball_rotation?:number[4], "
     "rotation_range_deg?:number[2]|null, "
     "offset_range_mm?:number[2]|null, dx_range_mm?:number[2]|null, "
     "dy_range_mm?:number[2]|null, cone_deg?:number|null, "
     "rotation_deg_expr?:string, offset_expr?:string, dx_expr?:string, "
     "dy_expr?:string, rotation_range_deg_expr?:string[2], "
     "offset_range_mm_expr?:string[2], dx_range_mm_expr?:string[2], "
     "dy_range_mm_expr?:string[2], cone_deg_expr?:string, "
     "joint?:object|null, expect_revision?:revision",
     remote::NoFlags, remote::Returns<MateSet>()},
    {"remove_mate", "Remove a mate by id.",
     "id:int>=0, expect_revision?:revision", remote::NoFlags,
     remote::Returns<ProjectEdit>()},
    {"list_mates",
     "List mates with `status` (satisfied | error | suppressed, and for a "
     "JOINT mate holding | held_apart) and the "
     "error text when there is one; it does not solve, so a redundant "
     "mate reads satisfied (solve_assembly names those). A joint mate "
     "carries `joint` {kind, weld?} "
     "(docs/assemblies/README.md#joints-and-attachment). `type` is the mate's "
     "KIND — fastened, "
     "revolute, slider, cylindrical, planar or ball, the word add_mate "
     "takes. Each carries `rotation` in radians and "
     "`rotation_deg` beside it. A mate that closes a loop which did not "
     "close carries `residual_mm`, its own closure error from the last "
     "solve. A limited mate carries `limits` {rotation_range_deg?, "
     "offset_range_mm?, dx_range_mm?, dy_range_mm?, cone_deg?} "
     "(docs/assemblies/README.md#mate-limits). A number bound to the "
     "variables carries its text beside it: rotation_deg_expr, offset_expr, "
     "dx_expr, dy_expr, and in `limits` rotation_range_deg_expr etc. A "
     "PATTERN MATE (docs/assemblies/README.md#pattern-mates) has `pattern` "
     "(the HolePattern id) on each connector's anchor, `holes` (how many it "
     "pairs) and, when its layouts do not line up, `misaligned_mm` (the "
     "worst hole's distance). A fastener mate fit_fastener made carries "
     "`bolted: true` (docs/assemblies/README.md#fasteners), whatever it is "
     "named. With {path: [placement]} it lists a flexible placement's "
     "sub-assembly mates as that placement runs them: its configuration, "
     "its poses (offset in mm, ball_rotation [x,y,z,w]), its last "
     "solve's errors "
     "(docs/assemblies/README.md#errors-inside-a-flexible-placement).",
     "path?:int[]|null", remote::ReadOnly, remote::Returns<MateList>()},
    {"list_patterns",
     "Every hole pattern the active assembly places "
     "(docs/assemblies/README.md#pattern-mates): `path` and `occurrence` "
     "(+ inner_path) of the part it is on, `part`/`part_name`, `feature` "
     "and `name`, `holes` [{id, position (mm, in the assembly's frame), "
     "fastener (a placed screw's axis runs through it)}], `axis` (the joint "
     "frame's Z there, out of the part), `thread`, a copy's `source` "
     "{part, part_name, pattern, name}, its `copies` in the project's "
     "parts, the pattern `mate` on it, and `error` when it did not "
     "regenerate. `occurrences` [id|name] lists only the patterns under "
     "those top-level occurrences.",
     "occurrences?:any[]", remote::ReadOnly, remote::Returns<PatternList>()},
    {"add_relation",
     "Couple two mates' degrees of freedom {type: "
     "gear|chain|rack|screw|linear|cam|freewheel|click|worm|intermittent|"
     "contact, "
     "a: mate id, b: "
     "mate id}: "
     "dof_b = ratio * dof_a + phase. The ratio is DERIVED from the kind's "
     "own numbers when given (screw may instead reference thread_part and "
     "thread_feature: a table thread's pitch or a custom thread's own, "
     "negative for a left hand) — gear: {teeth_a, teeth_b} (ratio = "
     "-teeth_a/teeth_b, so meshing gears counter-rotate; with {internal: "
     "true} +teeth_a/teeth_b, a gear meshing inside a ring; teeth and a "
     "ratio together are refused); CHAIN: the same "
     "but the ratio KEEPS its sign, because a chain or belt turns both "
     "sprockets the same way; rack: {pitch_radius} mm (a's rotation drives "
     "b's slide); screw: {pitch} mm per turn on ONE cylindrical mate (pass "
     "the same id as a and b); LINEAR couples a turn or a slide to a turn or "
     "a slide, each side's DOF its mate's (a revolute turns, a slider "
     "slides, a cylindrical names {dof_a | dof_b: rotation|offset}): like "
     "to like takes a bare {ratio}, unitless (deg per deg, mm per mm) — "
     "two wishbones' revolutes 1:1 in heave, -1:1 in roll; a turn to a "
     "slide takes {ratio_mm_per_deg} and a slide to a turn "
     "{ratio_deg_per_mm}, a bare ratio refused there "
     "(docs/assemblies/relations.md#linear); WORM: {starts, teeth, "
     "hand: right|left}, a the worm's mate and b the wheel's, on crossed "
     "axes — the ratio is starts/teeth and its SIGN is read from the hand "
     "and the side the worm sits on (a ratio is refused; `warnings` names "
     "axes more than 5 degrees off square; "
     "docs/assemblies/relations.md#worm). CAM is the exception "
     "— a's rotation drives b's slide OR turn through a LIFT TABLE, not a "
     "ratio: {lift: [[angle_deg, lift], ...]} spanning one turn, the lift in "
     "mm for a sliding follower and in DEGREES for a turning one; the angles "
     "are 0 <= angle_deg < 360 and the table WRAPS, the last point joining "
     "the first, so it stops short of 360 (a point at 360 is the one at 0, "
     "and is refused); or {rise "
     "(mm) | rise_deg, duration_deg?, start_deg?} for a cosine lobe built "
     "for you, or {profile: {part: slot id, feature: id}}: the motion a "
     "CamProfile feature was cut for, read on every solve "
     "(docs/modeling/cam-profiles.md#the-cam-relation-reads-it). "
     "The follower is the DOF mate b has: a slider slides, a "
     "revolute turns, and a cylindrical b takes {dof_b: offset|rotation} "
     "(offset when omitted). FREEWHEEL is a one-way clutch, rotation to "
     "rotation: {ratio, drives: positive|negative} — b follows a while a "
     "drives it in that direction and slips when a goes back; b driven on "
     "ahead leaves a still, and b pushed back drags a — unless a can be "
     "reached from b through the other relations, where dragging would feed "
     "itself and the clutch HOLDS and reports instead. Its history is "
     "`lead` (b's unit, radians), how far b has run ahead of a's drive "
     "line: it starts as the gap between the two parts as they stand (a "
     "clutch engages where it is made, so adding one moves nothing) unless "
     "{lead} says otherwise, and is saved with the document and undone "
     "with the pose; a freewheel "
     "inside a mate loop is reported, not held "
     "(docs/assemblies/relations.md#freewheel). "
     "With {teeth} it re-engages only where teeth meet, so the input travels "
     "up to a pitch before driving again, and {ride_mate, ride_dof, ride_mm "
     "| ride_deg} is what riding over them LIFTS: nothing seated in a "
     "notch, the whole of it off one (solid dogs cannot stand part way over "
     "each other), ADDED to whatever else drives that DOF "
     "(generators/watch/README.md#keyless-works-and-winding). CLICK is a "
     "pawl — ONE mate's "
     "rotation (pass the same id as a and b) free the way it {drives} and "
     "held at its mark the other way, where the relation that pushed it "
     "reports; what rides over the teeth it holds is a cam, which follows "
     "their shape. INTERMITTENT is a carry: a's rotation steps b ONCE per "
     "period of a, during a window, and holds it still the rest of the "
     "period — b = phase + step * (n + s), n the whole periods since "
     "start_deg and s the window's progress, 0 to 1 "
     "(docs/assemblies/relations.md#intermittent). {start_deg (required: "
     "the angle of a where each window opens), motion?: uniform (default; s "
     "linear, a gear-driven step) | table | geneva}. Uniform takes {step_deg "
     "(a turning b) | step_mm (a sliding b), signed, duration_deg (the "
     "window), period_deg? (default 360)}; TABLE takes the same and {table: "
     "[[driver, step], ...]}, both FRACTIONS of the window and of the step "
     "(unitless), s linear between the points: from [0, 0] to [1, 1], the "
     "driver's rising and the step's never falling, else refused naming the "
     "point — a follower that keeps to its driver's face, as an escape "
     "wheel to a pallet's impulse face; GENEVA takes {slots} (3 or more) and "
     "derives the rest from it — step -360/slots (an external Geneva "
     "counter-rotates), window 180 - 360/slots, once a turn — with s the "
     "exact Geneva law, the pin entering and leaving the slot radially; "
     "giving a step, window or period beside slots is refused. A "
     "cylindrical b names dof_b. phase (b's unit) defaults to where b "
     "stands, so adding a carry moves nothing. A cam and an intermittent "
     "relation are not invertible (many angles give one lift; a locked "
     "wheel says nothing of where its driver is), so they "
     "drive forward only: b driven on its own leaves a where it is and the "
     "relation reports not satisfied — a lock, holding. `ratio` may be given "
     "directly for any other kind; "
     "refused when neither is. {phase?} in b's unit (rad or mm) is what makes "
     "teeth mesh. Dragging or set_mate on EITHER mate turns the other; inside "
     "a mate loop the relation is a solver row and lowers the DOF count. "
     "Refused for a mate that lacks the degree of freedom (a fastened mate "
     "has no rotational DOF — its `rotation` is authored, not free), and "
     "for a rack whose slider runs ALONG the pinion's "
     "axis instead of across it; `warnings` names gear axles more than 5 "
     "degrees off parallel (docs/assemblies/relations.md). "
     "a_path / b_path ([occurrence id] of a FLEXIBLE sub-assembly placement) "
     "make that side a mate INSIDE it, by the sub-assembly's own mate id — "
     "an engine's chain driving its pump's camshaft; refused for a "
     "freewheel or a click, whose history would be per placement, and for "
     "a contact relation, whose cam and follower are this assembly's. "
     "CONTACT drives b from the SHAPES of the cam and the follower, not a "
     "table (docs/assemblies/relations.md#contact): a is the cam's turn (a "
     "revolute or cylindrical mate) or slide (a slider; another contact's "
     "follower or limits bound it), b the follower's slide (a slider) or "
     "turn (a revolute or cylindrical); at every angle of a, b stands where "
     "the follower first touches the cam, approached from clear. {cam?, "
     "follower?: occurrence ids} default to the side of a, and of b, not "
     "rigid with the other mate's base, and are needed when a mate moves "
     "several occurrences; {cam_body?, follower_body?: feature ids} pick "
     "the body when a part has several; {toward?: positive|negative} is "
     "the way b's value moves to reach the cam, derived from gravity when "
     "omitted (refused where gravity cannot say, a horizontal slide); "
     "{roller?: mate id} names the pin a round roller turns on, which then "
     "touches and turns, rolling without slip. A follower sliding along the "
     "cam's axis rides a BARREL cam; one standing free between two walls "
     "when added is captive in that GROOVE (a barrel's, a face cam's) and "
     "keeps the pose as `groove`. "
     "Refused: a ratio, phase, lift or rise; a follower off the cam's plane "
     "(a conical cam is not built); bases that move "
     "relative to each other; a follower that never touches or does not "
     "overlap the cam along its axis; one that would drive its own cam. "
     "OVER SEVERAL MATES "
     "(docs/assemblies/relations.md#relations-over-several-mates) the "
     "relation is sum(coefficient * dof) = constant, "
     "its members named by role instead of a and b (each a mate id, or "
     "{mate, path} inside a flexible placement): LINEAR_N {terms: [{mate, "
     "dof?, coefficient}, ...]} (two or more; dof required of a cylindrical "
     "mate); EPICYCLIC {sun, ring, carrier, teeth_sun, teeth_ring, planets?: "
     "[{mate, teeth, constant?}]} — Willis, teeth_sun*sun + teeth_ring*ring "
     "- (teeth_sun+teeth_ring)*carrier = constant, all three revolute "
     "rotations measured in one frame; STEPPED planets "
     "(docs/assemblies/relations.md#stepped-planets) — two gears on one "
     "planet shaft, one meshing the sun and one the ring — take "
     "{teeth_planet_sun, teeth_planet_ring} (both, the gears' real counts) "
     "and Willis counts the ring as teeth_ring*teeth_planet_sun/"
     "teeth_planet_ring; each planet adds a PLANET relation "
     "for its own turn on the carrier (planet + (teeth_sun/teeth)*(sun - "
     "carrier) = constant; a stepped planet's teeth are teeth_planet_sun, "
     "so its own `teeth` may be left out), returned in `planets`; PLANET "
     "{planet, sun, "
     "carrier, teeth_planet, teeth_sun} is that one alone. `constant` "
     "(radians) defaults to where the members stand, so adding one moves "
     "nothing; ratio and phase are refused. In a mate tree the last "
     "unsettled member is solved for; when two are left a member is HELD "
     "where it stands, the first in term order (the ring before the carrier "
     "when the sun is driven), and the relation's `held` says which. "
     "TWO INPUTS (docs/assemblies/relations.md#relations-with-two-inputs) "
     "drive b forward only from inputs [x, y], each {mate, dof?}: SUM "
     "b = (x ratio)*x + (y ratio)*y + phase, each input with its ratio | "
     "ratio_mm_per_deg | ratio_deg_per_mm as a linear's, phase (b's unit) "
     "defaulting to where they stand; TABLE_2D b = T(x, y), each input "
     "with grid_deg | grid_mm (its unit, rising; periodic: true for one "
     "turn that wraps) and values_deg | values_mm (b's unit) one row per x "
     "point, one entry per y point, cubic between. Refused: the same DOF "
     "twice, the wrong unit key, a table of the wrong shape, an inner "
     "mate, a loop of drives (named); an input outside a table is the "
     "relation's error.",
     "thread_part?:int, thread_feature?:int, a?:int, "
     "a_path?:int[]|null, b?:int, b_path?:int[]|null, cam?:int, "
     "cam_body?:int, carrier?:int, constant?:number, dof_a?:string, "
     "dof_b?:string, drives?:string, follower?:int, follower_body?:int, "
     "toward?:string, roller?:int, duration_deg?:number, hand?:string, "
     "internal?:bool, lead?:number, lift?:any[], motion?:string, "
     "name?:string, period_deg?:number, planet?:int, planets?:object[], "
     "profile?:object, ride_deg?:number, ride_dof?:string, "
     "ride_mate?:int, ride_mm?:number, ring?:int, slots?:int, "
     "step_deg?:number, step_mm?:number, sun?:int, table?:any[], "
     "teeth?:int, teeth_planet?:number, teeth_planet_ring?:number, "
     "teeth_planet_sun?:number, teeth_ring?:number, teeth_sun?:number, "
     "terms?:object[], ratio_deg_per_mm?:number, "
     "ratio_mm_per_deg?:number, phase?:number, pitch?:number, "
     "pitch_radius?:number, ratio?:number, rise?:number, "
     "rise_deg?:number, start_deg?:number, starts?:int, "
     "teeth_a?:number, teeth_b?:number, type:string, "
     "inputs?:object[], values_deg?:any[], values_mm?:any[], "
     "ratio_expr?:string, phase_expr?:string, constant_expr?:string, "
     "start_deg_expr?:string, step_deg_expr?:string, "
     "step_mm_expr?:string, duration_deg_expr?:string, "
     "period_deg_expr?:string, lift_expr?:any[], "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<RelationEdited>()},
    {"set_relation",
     "Edit a relation's {ratio?, phase?, name?} by {id}; a freewheel's "
     "{lead?} too (b's unit, radians), which moves b onto a's drive line "
     "at that lead — re-engaging it by hand. A gear or chain made from "
     "teeth takes {teeth_a?, teeth_b?} (and a gear {internal?}) instead of "
     "a ratio; an epicyclic {teeth_sun?, teeth_ring?, teeth_planet_sun?, "
     "teeth_planet_ring?} (both of the last to step simple planets), a "
     "planet "
     "{teeth_planet?, teeth_sun?}, and every relation over several mates "
     "{constant?} (radians) instead of a phase. An intermittent relation "
     "takes {start_deg?} (its window's timing) and {phase?}, and refuses a "
     "ratio. A contact relation takes {toward?, cam_body?, follower_body?} "
     "and refuses a ratio or a phase. A sum takes {phase?, name?} and a "
     "table_2d {name?} only. A linear between a turn and a slide "
     "takes its ratio as ratio_mm_per_deg or ratio_deg_per_mm, as made, and "
     "refuses a bare one. ratio_expr, phase_expr (degrees for "
     "a turning b), constant_expr (degrees) and start_deg_expr bind those "
     "to the project's variables "
     "(docs/assemblies/README.md#numbers-that-are-expressions); a number "
     "alone unbinds. Answers the relation as list_relations lists it (a "
     "cam's `lift` [[angle_deg, lift]] with the lift in mm), without its "
     "contact table.",
     "cam_body?:int, constant?:number, follower_body?:int, id:int, "
     "internal?:bool, lead?:number, name?:string, phase?:number, "
     "ratio?:number, ratio_deg_per_mm?:number, "
     "ratio_mm_per_deg?:number, start_deg?:number, teeth_a?:number, "
     "teeth_b?:number, teeth_planet?:number, teeth_planet_ring?:number, "
     "teeth_planet_sun?:number, teeth_ring?:number, teeth_sun?:number, "
     "toward?:string, ratio_expr?:string, phase_expr?:string, "
     "constant_expr?:string, start_deg_expr?:string, "
     "expect_revision?:revision",
     remote::NoFlags, remote::Returns<RelationEdited>()},
    {"remove_relation", "Remove a relation by id.",
     "id:int, expect_revision?:revision", remote::NoFlags,
     remote::Returns<ProjectEdit>()},
    {"list_relations",
     "List relations with status/errors. A relation over several mates "
     "(linear_n, epicyclic, planet) lists `terms` and `constant` in place "
     "of mate_a/mate_b/ratio/phase, and `held` names a member the last "
     "solve held where it stood because nothing drove it; a stepped "
     "epicyclic lists teeth_planet_sun and teeth_planet_ring, and a linear "
     "between a turn and a slide its ratio_mm_per_deg or ratio_deg_per_mm "
     "beside `ratio` (mm per radian or radians per mm). An intermittent "
     "relation lists its step (b's unit, degrees for a turn), period_deg, "
     "start_deg, duration_deg, motion and, for a Geneva, slots, for a table "
     "its table (fractions of the window and the step). A freewheel "
     "with teeth lists its `teeth`. A contact relation lists `toward`, the "
     "occurrences and bodies it was given (`cam`, `follower`, `cam_body`, "
     "`follower_body`, `roller`, `roller_phase_deg`), and `contact`: the "
     "table its geometry filled "
     "{points, tolerance_mm (the contact tolerance), bound_mm | bound_deg "
     "(the interpolation's worst error found, in b's unit), drops: "
     "[{at_deg, height_mm | height_deg}], bridges_deg: [[from, to]] (a's "
     "ranges where the follower touches at two points, bridging a "
     "hollow), roller_radius_mm and roll_per_turn_deg (the pin's turn per "
     "turn of the cam) with a roller; a's unit is mm (`_mm`) for a "
     "sliding cam, and driver_range_deg | _mm [lo, hi] is the travel a "
     "bounded table covers; play_mm | _deg [least, most] in a groove, "
     "barrel_radius_mm on a barrel}; `groove` {a_deg|a_mm, b_mm|b_deg}. A "
     "sum or a table_2d lists its terms [x, y, driven] and, as made, "
     "`inputs`, mate_b, dof_b, a sum's phase and a table's values_deg | "
     "values_mm. With {path: [placement]}: a flexible placement's "
     "sub-assembly relations, each `error` its last solve's there (a "
     "cam's lift as add_relation takes it, degrees against mm or "
     "degrees).",
     "path?:int[]|null", remote::ReadOnly, remote::Returns<RelationList>()},
    {"select_mate", "Select a mate in the UI.", "id?:int", remote::NoFlags,
     remote::Returns<SelectedAnswer>()},
    {"solve_assembly",
     "Run the mate solver. Returns every mate with a `status` (satisfied | "
     "redundant | error, and for a JOINT mate holding | held_apart: "
     "docs/assemblies/solver.md#holding-mates) and its error text when "
     "there is one -- a joint held apart names both sides and is listed in "
     "`held_apart_mates`, not counted in errored_mates; how many "
     "occurrences the mates DETERMINE (`placed_by_mates`) against how many "
     "hold the transform they were given (`placed_by_transform` — legitimate "
     "for a nut or a camera, and the number to read before trusting `dof`); "
     "and, for an assembly with mate loops, `dof` = the freedom left IN THE "
     "LOOPED COMPONENTS only, whether every loop closed and by how much it "
     "missed, and which mates were redundant but consistent (three bolts "
     "through a flange: satisfied, saying nothing new — not an error). "
     "ALWAYS present: errored_mates, placed, occurrences, placed_by_mates, "
     "placed_by_transform, mates[]. `errored_attachments` and "
     "`attachment_errors` only when a rider's seat no longer resolves (it "
     "stays where it was; the error says which face). ONLY when the "
     "assembly has mate loops: "
     "loop_mates, dof, loops_closed, residual_mm, redundant_mates — a tree "
     "assembly has no loop to report on, so read them with a default. A "
     "mate whose loop did not close carries its OWN `residual_mm`. When a "
     "loop did not close, `suspects` names the mates whose axis, tilted by "
     "`tilt_deg` at `connector` (a|b; absent when either side does), would "
     "close it: `closes` lists the loop's failing mates, and `sole` is false "
     "when several suspects close the same loop equally well and none is "
     "claimed. Empty when the fault is not a single tilted axis. "
     "`flexible` (only when a sub-assembly is placed flexibly) reports each "
     "such placement per path: {occurrence, name, configuration_id, "
     "placed_by_mates, placed_by_transform, mates[]{path, id, name, status, "
     "error?, residual_mm?, rotation_deg?, offset?}} or its `error` when it "
     "could not move. `errors` [{kind: mate|relation|placement, id, name, "
     "error, path?}] names what errored_mates counts, beside it in every "
     "answer that carries it: an inner one by `path` and its "
     "sub-assembly id. `errored_routes` [{id, name, error}] when the "
     "assembly has routes: those this solve left errored; `failing_routes` "
     "[{id, name, failing: check names}] those whose solve fails a check "
     "(route_report has the rows; docs/assemblies/routing.md#errors).",
     "", remote::NoFlags, remote::Returns<SolveAssemblyAnswer>()},
    {"add_fastener",
     "Place a standard fastener in the active assembly (docs/parts/README.md). "
     "Every dimension but the length is READ from the vendored table for that "
     "standard, so an unstocked size is refused naming the nearest that are. "
     "One generated part per distinct spec, named as its BOM designation "
     "(\"ISO 4762 M6x20\") and reused by every occurrence of it, so `bom` "
     "aggregates without knowing about fasteners. Refused on a part tab: a "
     "screw body there would be machined by CAM and counted as the part's own "
     "mass. Optional {position, orientation} place it; `fit_fastener` derives "
     "all of that from a picked hole and is what you usually want. Standards: "
     "iso4762, iso14579, iso4017, iso4014 (partly threaded: a plain shank "
     "under the head, the thread over the last b), iso7380 (screws — "
     "`length` required), "
     "asme_b18_3 (inch socket head cap screw, ASME B18.3: `size` a UNC "
     "designation, \"#4-40\" to \"3/4-10\"), "
     "iso4032, iso7040, iso7042 (nuts: plain, nylon-insert lock, all-metal "
     "lock), asme_b18_2_2 (inch hex nut, \"1/4-20\" to \"1-8\"), "
     "asme_b18_16_6 (inch nylon-insert lock nut, \"#2-56\" to \"1-8\"), "
     "iso7089 "
     "(washer — no `length`). `length` is the shank "
     "length in MILLIMETRES (the 20 of \"M6x20\"; an inch screw's 3/4 in. "
     "is 19.05), `size` is the thread "
     "designation (\"M6\", \"1/4-20\") rather than a measure, and "
     "`position` is model mm. `name` names the occurrence (\"LCA front "
     "bolt\"; the BOM row stays the designation); without it the "
     "occurrence is the designation, like every other of its size. "
     "`property_class` (8.8, 10.9, 12.9, A2-70, A4-80) is the screw's "
     "property "
     "class, part of its spec and designation "
     "(docs/parts/README.md#what-a-bolt-carries); refused on a nut, a "
     "washer, an inch screw and a size its standard does not cover.",
     "drive?:string, length?:number, name?:string, "
     "orientation?:number[4], position?:number[3], "
     "property_class?:string, size:string, standard?:string, "
     "expect_revision?:revision",
     remote::NotInBatch, remote::Returns<PartPlaced>(), 1, "standard_parts"},
    {"fit_fastener",
     "Derive a fastener from a picked hole RIM and place it "
     "(docs/parts/README.md). `rim` is a circular EDGE — the one the head sits "
     "against; a cylindrical face has an axis but no direction and cannot say "
     "which end it goes in from. An ARC of a rim the faces round it have split "
     "is accepted: every edge of the body on that circle is gathered, and arcs "
     "that do not close it are refused (\"this rim is N arcs covering M°\"). "
     "`rim` is {feature_id, element, occurrence?, inner_path?} "
     "— the occurrence is needed whenever more than one placement answers to "
     "that element, which is every part placed twice AND every part built the "
     "same way as another (mirror sides of a cart carry the same feature ids "
     "and the same mapped names). Leaving it out THERE is refused, naming "
     "them, rather than resolved to the first. `inner_path` (the occurrence "
     "ids below it) picks the leaf inside a placed sub-assembly. "
     "The SIZE comes from the hole's own diameter "
     "(the clearance table read backwards) and the LENGTH from the stack the "
     "axis passes through, snapped to a length that size is made in. Reading "
     "a diameter backwards is AMBIGUOUS for 35 of the table's 112 sizes "
     "(ISO 273) — 24 mm is both an M20 Loose and an M22 Normal clearance — "
     "and those are "
     "refused naming every candidate rather than answered with whichever the "
     "table lists first; pass `size` (\"M10\") to say which, or drill the "
     "hole with a Hole feature, which records the fit it was made for. A "
     "`size` given is CHECKED against the hole, not believed. Returns "
     "{size, clearance, grip_mm, length_mm, blind, summary} — the summary "
     "decomposes the stack (\"Plate 12.0, gap 3.0, Bracket 26.5\"), because a "
     "gap is either an unmodelled gasket or two parts that were meant to "
     "touch, and saying so is what makes the second visible. "
     "{dry_run: true} derives without placing. The JOINT, not just the screw: "
     "{nut: \"iso4032\", washer_under_head: true, washer_under_nut: true} "
     "place those too and the LENGTH accounts for them (and for two pitches "
     "past a lock nut: docs/parts/README.md#thread-past-a-lock-nut) — a screw "
     "sized for "
     "the plates and then fitted with washers is too short and looks right. "
     "A nut is refused on a blind hole. `standard` picks the screw: iso4762 "
     "(hex socket cap), iso14579 (torx socket cap), iso7380 (button), "
     "iso4017 (hex head), iso4014 (hex head bolt, partly threaded), "
     "asme_b18_3 (inch socket cap: the hole is read against ASME B18.2.8's "
     "inch clearances, to half a thousandth of an inch, and its nut is "
     "asme_b18_2_2 (plain) or asme_b18_16_6 (nylon-insert lock); there is no "
     "inch washer); the "
     "drive follows the standard, so leave it empty. A metric screw in an "
     "inch hole is refused saying which inch size the hole is for. "
     "The optional SECOND pick, `far_end` ({feature_id, element, "
     "occurrence?}), says where the joint ENDS when the axis carries on past "
     "it — a bolt through a housing flange whose line continues into a boss "
     "behind it would otherwise be sized to span the lot. It truncates rather "
     "than replaces: everything between the two picks is still traversed, so "
     "the washers and the nut are still found. It takes an occurrence for the "
     "same reason the rim does, and refuses the same way without one. "
     "Or {at_mm: [x,y,z]}, a point on the axis (assembly frame) where the "
     "last layer ends, or in the gap past it: what `through` with holes "
     "\"drill\" takes when that layer has no hole yet. One inside a layer is "
     "refused naming the point where the layer ends, and a layer refused past "
     "the first names the `far_end` that would stop before it. "
     "Placing also MATES the parts the bolt clamps (returned as `mates`), so "
     "dragging one carries the rest instead of tearing the joint in half. One "
     "per INTERFACE it spans — a bolt through three parts makes two, chained, "
     "so the one in the middle is held too — and one per BOLT: each bolt of "
     "a pattern mates at its own hole, so deleting one leaves the parts held "
     "by the others. The extra mates across an interface already joined are "
     "consistent, and solve_assembly lists them in `redundant_mates` rather "
     "than as errors. Each piece RIDES the part it bears on and follows "
     "its HOLE (the face and bore it is seated on, by name) when the hole "
     "moves inside that part; a piece that could not be tied to a hole is "
     "listed in "
     "`warnings`. `name` names the screw's occurrence, and its nut and "
     "washers \"<name> nut\" and \"<name> washer\" (the BOM rows stay "
     "the designations). Each fastener mate carries `bolted` in list_mates. "
     "An interface whose two parts a PATTERN MATE joins, with a hole of its "
     "patterns on the axis, gets NO fastener mate: the pattern mate locates "
     "the joint and is named as `located_by`, and the screw is hardware "
     "only. In place of `rim`, `pattern` {occurrence (id or name), "
     "inner_path?, feature_id (the HolePattern; list_patterns lists them)} "
     "FILLS EVERY HOLE of a hole pattern "
     "(docs/assemblies/README.md#fasteners-in-a-pattern): the head goes on "
     "that part, each hole's rim the mouth of the Hole drilled on the "
     "pattern on the side away from its joint frame, the size the pattern's "
     "`thread` (a different `size` is refused). Every hole is derived dry "
     "first and one refusal refuses the call naming the hole, nothing "
     "placed; refused too for a pattern with no Hole on it in that part, "
     "for a hole a placed screw already runs through, and with `far_end`. "
     "Placed as one undo step, it answers `pattern` (its path), `fits` "
     "[{hole, ...the rim path's keys}] and `located_by`; `name` names hole "
     "k's screw \"<name> k\". "
     "In place of `rim`/`pattern`, `through` {occurrence (id or name), "
     "inner_path?, at_mm: [x,y,z] (millimetres in the assembly frame), "
     "direction?: [dx,dy,dz]} bolts through a stack at a point (`size` "
     "required; `direction` defaults to the face's inward normal). "
     "`holes` (\"require\" default | \"drill\") reuses existing aligned "
     "holes (a bore no wider than the screw is refused) or match-drills each "
     "undrilled layer with a Hole feature at `fit` (only with \"drill\"; "
     "\"close\" | \"normal\" default | \"loose\", or \"tapped\" on the "
     "last layer without a nut), bounded to each layer's entry/exit faces "
     "(sheet-metal bends, standard/route/bought parts, and layers carrying a "
     "pattern mate across that interface are refused; a part placed twice is "
     "drilled once and lists other placements in `shared_by`). Returns "
     "`layers` [{part, occurrence, thickness_mm, status, diameter_mm?, fit?, "
     "tapped?, passes?, hole_feature?, shared_by?, reason?}]; `dry_run` "
     "returns every layer including refusals without mutating any part. "
     "The holes it drills and the hardware it places are ONE undo step, and "
     "a call that fails part way leaves no hole and no part behind. "
     "In place of `rim`/`pattern`/`through`, `along` {occurrence (id or name), "
     "inner_path?, edge | face ({feature_id, element}), pitch_mm? | count?, "
     "edge_distance_mm?, end_distance_mm?} (all distances in mm; edge/end "
     "default to 2*d or centre of narrow overlap) with `holes` REQUIRED "
     "(\"drill\": the row is drilled through every part any site crosses; "
     "\"require\": each site uses the holes already there, a site without "
     "them is skipped) places a row of bolts "
     "along a panel edge or flange centerline where at least two parts cross "
     "and the hole+washer footprint clears edges and openings (others listed "
     "under `skipped` [{at_mm, reason}]), turning kept sites into a "
     "HolePattern on the owner part, copied into other layers, and filled "
     "via `pattern` (`holes_cut`, `fits`, `skipped`, `pattern_id`), all as "
     "one undo step; a row that fails as it is placed leaves nothing. "
     "`property_class` gives the screw its property class (8.8, 10.9, 12.9 of "
     "ISO "
     "898-1; A2-70, A4-80 of ISO 3506-1), part of its designation "
     "(\"ISO 4762 M8x30 - 8.8\"): what check_fasteners {loads} reads its "
     "strength from (docs/parts/README.md#what-a-bolt-carries). Refused "
     "before anything is placed when the class is unknown or its standard "
     "does not cover the derived size.",
     "along?:object, drive?:string, dry_run?:bool, far_end?:object, "
     "fit?:string, holes?:string, name?:string, nut?:string, "
     "pattern?:object, property_class?:string, rim?:object, "
     "size?:string, standard?:string, through?:object, washer?:string, "
     "washer_under_head?:bool, washer_under_nut?:bool, "
     "expect_revision?:revision",
     remote::NotInBatch, remote::Returns<FastenerFitted>(), 1,
     "standard_parts"},
    {"bom",
     "Bill of materials (aggregated part counts, masses): one row per (part, "
     "configuration, material) placed, carrying `configuration` (its name; "
     "\"\" = the part's active one) and `configuration_id`, `unit_volume` "
     "(mm^3, one of it) and `unit_mass_g` / `total_mass_g` (null when a "
     "body has no density). A row generated "
     "from a standard carries {standard, designation} — the two fields a "
     "purchase order needs — and a modelled part leaves them empty, so a "
     "filter on either splits bought from made. A printed part's row "
     "carries `printed` {unit_mass_g, total_mass_g} (what it weighs as it "
     "prints) or {why}, null when not printed, and `plates` [{plate, "
     "pieces}]: the printed parts holding Derived copies of it. "
     "`total.made_mass_g` weighs the whole as made: printed rows printed, "
     "the rest solid. A row whose mass rests on a body's mass override "
     "(set_mass_override) lists those bodies in `overridden`. A body a "
     "simulation's shells give a LAMINATE (a sandwich skin modelled as a "
     "thick solid) is weighed as laid up -- its faces' area times the "
     "layup's mass per area, the rest of the body solid -- and the row "
     "says so in `laid_up` {bodies, simulation} "
     "(docs/simulation/README.md#laid-up-mass). A part placed "
     "as modelled and mirrored is two rows, `hand` as_modelled / mirrored, "
     "each the other's `pair` (its row index; absent when the part is "
     "placed in one hand), the mirrored one named by the part's hand_names "
     "or \"<part> (mirrored)\" "
     "(docs/assemblies/README.md#mirrored-occurrences). Placements an "
     "assembly cut cuts are a row of their own, \"<part> (cut in "
     "assembly)\", `cut_in_assembly` naming the cuts. Each row says where "
     "it comes from: `source` bought | made | unsourced (set_part_source; a "
     "standard part is bought under its designation), `vendor`, "
     "`part_number`, `process` and `output`, what makes a made part as "
     "found in the project (a CAM job, a drawing, a flat pattern, the cut "
     "list, a print process), \"\" when nothing does; `by_source` counts "
     "the rows (docs/assemblies/README.md#part-sources). check_sources "
     "checks them. `weldments` (present when there are any) lists each "
     "piece weld and braze joints make of several parts, as {parts: "
     "[paths]} (docs/assemblies/README.md#joints-and-attachment). An "
     "occurrence placed out of the BOM (set_occurrence_in_bom) is not in "
     "it, nor in its total (docs/assemblies/README.md#not-in-the-bom). A "
     "route's part carries `length_mm`, its run's length (a hose's or hard "
     "line's cut length; a loom's branches together), and a project with "
     "looms answers `wires` [{type, gauge_mm2, od_mm, colour, part_number, "
     "wires, length_mm, mass_g, routes}]: each wire type, colour and part "
     "number's cut lengths summed, the spool usage "
     "(docs/assemblies/routing.md#the-bom).",
     "", remote::ReadOnly, remote::Returns<BomAnswer>(), 1, "bom"},
    {"check_fasteners",
     "Every placed fastener re-derived against the stack it is IN, and what "
     "is wrong with it (docs/parts/README.md). A length derived from other "
     "documents' geometry cannot be a live binding (A2), so a stack that "
     "changed under a screw has to be REPORTED — this is that report: too "
     "short (and short of two pitches past a lock nut, whose locking element "
     "holds there: docs/parts/README.md#thread-past-a-lock-nut), longer than "
     "its stack needs (a shorter stocked length spans "
     "it), bottoming out in a blind hole, spanning nothing at all, or no "
     "longer in its hole (the hole it follows was deleted or renamed). "
     "Nothing is stored to make it work: a placed fastener's position and "
     "orientation are its rim and its axis, so it also checks one nobody "
     "derived. Returns `examined` and `skipped` beside `ok`/`findings`: empty "
     "findings over ZERO screws and over forty-two used to read alike, and a "
     "screw whose standard this build cannot size is not judged rather than "
     "passed. The receipt is unverifiable when nothing was examined and never "
     "verified while any screw was skipped. Each finding says its `kind`: "
     "not_in_hole, spans_nothing, nut_buried, too_short, too_long, "
     "bottoms_out, thread_short, and two that judge the HOLES it runs "
     "through (docs/parts/README.md#checking-placed-fasteners): `no_hole`, "
     "the shank passing through a layer's material where it has no hole "
     "(`layer`, `overlap_mm` of material), and `misaligned`, a hole on the "
     "axis (a Hole's bore, or any round hole's wall) whose own axis is off "
     "the screw's by more than the radial clearance it leaves round that "
     "size (`layer`, `distance_mm`). "
     "Under a load (docs/parts/README.md#what-a-bolt-carries): `loads` "
     "[{screws | group: [occurrences], axial_n?, shear_n?}] (N; a group "
     "shares by count), or {study, case?}: a solved linear static "
     "assembly study's bonded interfaces, shared by the elastic "
     "bolt-group rule (a screw the study preloads reads its own tension "
     "`bolt_n` and clamp `clamp_n` from it, "
     "docs/simulation/README.md#bolt-preload); `slip_friction` (unitless) "
     "for slip. Each loaded "
     "screw answers in `bolts` its derived joint, preload and `rows` "
     "{check, verdict pass|fail|unchecked, value, limit, unit, bound, "
     "rule, why}: tension, separation, shear, combined, slip, bearing, "
     "edge_distance, stripping. What it cannot read (no property class, "
     "no material, no friction) is unchecked; `ok` is false while a row "
     "fails or is unchecked. `occurrences` [top-level ids or names] "
     "judges only the screws under them (a mirrored unit on its own). "
     "`stacks` true also answers `fasteners`, every examined screw as it "
     "stands (docs/parts/README.md#what-each-screw-stands-in): {occurrence, "
     "path, part, standard, size, property_class?, material, length_mm, "
     "pitch_mm, layers [{part, hardware?, enter_mm, exit_mm}] (every placed "
     "part its shank crosses within its length, in order from the bearing "
     "face; a washer's or nut's designation in `hardware`), nut?, "
     "past_nut_mm? (the screw's length standing past its nut's far face), "
     "origin, axis, box_min, box_max (the screw with its washers and nut, "
     "model mm)}: what a rule about which screws hold what reads.",
     "loads?:object|object[], slip_friction?:number, occurrences?:any[], "
     "stacks?:bool",
     remote::ReadOnly, remote::Returns<FastenerCheckAnswer>(), 1,
     "standard_parts"},
    {"set_fastener_preload",
     "States how a placed screw is tightened. "
     "{occurrence, preload_n? (N) | torque_n_m? (N m) with friction? "
     "(unitless; VDI 2230 gives the preload)}, or {clear: true} for the "
     "default 0.75 of the proof load, as one undo step "
     "(docs/parts/README.md#what-a-bolt-carries). Refused on anything but "
     "a screw, both a preload and a torque, or a torque without its "
     "friction.",
     "clear?:bool, friction?:number, occurrence:int|string, "
     "preload_n?:number, torque_n_m?:number, expect_revision?:revision",
     remote::NoFlags, remote::Returns<FastenerTightened>(), 1,
     "standard_parts"},
    {"check_attachment",
     "What HOLDS each part to the ground "
     "(docs/assemblies/README.md#joints-and-attachment). A mate places a "
     "part and does not hold it, and touching is not holding: the check "
     "builds a graph over every visible leaf part with an edge for each "
     "joint mate whose faces touch (add_mate {joint}), each screw through what "
     "its "
     "shank passes through or into from under its head to its length (nut "
     "and washers included), each bearing, rod end or swivel ball "
     "touching what it is seated in, and each revolute, slider, "
     "cylindrical or ball mate with such a seat part on one side -- and "
     "lists every part with no path to the ground. `ground` names it: a "
     "list of top-level occurrence ids or paths of names (\"Frame/Main "
     "hoop\"; a sub-assembly's path takes everything in it). Without it "
     "the ground is the parts fixed at every level, and the check is "
     "REFUSED when those are not one held piece -- fixed anchors the "
     "solve, it does not say what holds what. `occurrences` (the same "
     "kinds of reference) limits which parts must reach the ground, AND "
     "the work: the graph is built out from those parts only until each "
     "reaches the ground (or its piece is whole), so `refused` and "
     "`credited` are what was met on the way (`limited: true`). A joint "
     "face later modified (a hole drilled through it) is followed to the "
     "face it became. The check runs as an `attachment` background job "
     "(cancel_background_job), the call answering when it lands; bodies "
     "and answers are kept between checks, so one after a small edit "
     "measures what the edit moved. "
     "Returns {ok, ground: [paths], checked, held, floating: [{line, "
     "parts: [{path, occurrence, line, mates, touching, nearest, "
     "nearest_mm}]}] (grouped by the piece they form), refused: [{kind, "
     "name, id?, why, gap_mm?}] (a joint whose faces are apart, a screw "
     "that holds one part to nothing, a mate through a seat whose sides "
     "are apart), credited: {kind: count}, hidden, limited, work: "
     "{explored, joints, screws, seat_pairs, mates, exact_pairs, reused} "
     "(what was measured, and how much came from the kept answers)}. The "
     "assembly panel marks the top-level occurrences holding a floating "
     "part.",
     "ground?:any[], occurrences?:any[]", remote::ReadOnly,
     remote::Returns<AttachmentCheck>()},
    {"add_bearing",
     "Place an ISO 15 ball bearing in the active assembly where told "
     "(docs/parts/README.md#bearings). `designation` is what a supplier "
     "calls it — deep-groove \"6200\", \"608\", \"61814\" from series "
     "618, 619, 60, 62 and 63, bores 3 to 100 mm; or angular-contact "
     "\"7208 B\" (40°), \"7008 AC\" (25°), \"71816 C\" (15°) from series "
     "718, 70 and 72, bores 10 to 100, the angle required. d, D, B and the "
     "chamfer are READ from the standard's table, and anything else is "
     "refused naming what is carried (a shield/seal suffix like 6200-2Z, or "
     "a supplier's 7208 BEP, is refused naming the bare one). An "
     "angular-contact bearing's side A is its back face (the outer ring's "
     "high shoulder): it carries the shaft's thrust toward side A. "
     "One generated part per designation (\"ISO 15 6200\"), so `bom` "
     "aggregates. Refused on a part tab. {position (model mm), orientation "
     "[x,y,z,w]} place it: the bearing's axis is its local +Z, side A on "
     "z = 0. `fit_bearing` derives all of that from a picked seat and is "
     "what you usually want. `name` names the occurrence (the BOM row stays "
     "the designation).",
     "designation:string, name?:string, orientation?:number[4], "
     "position?:number[3], expect_revision?:revision",
     remote::NotInBatch, remote::Returns<PartPlaced>(), 1, "standard_parts"},
    {"list_bearings",
     "The ISO 15 table this build carries, before anything is placed "
     "(docs/parts/README.md#bearings): {series?, min_bore_mm?} answers the "
     "rows of that series (every series when omitted) whose bore is at "
     "least min_bore_mm, SMALLEST BORE FIRST, each {designation, series, "
     "d_mm, D_mm, B_mm, r_min_mm, contact_deg (0 for deep-groove)}. So a "
     "generator sizing a shaft from its "
     "load asks for the first row over the diameter it needs and models "
     "the journal and the housing bore from that row's d, D and B, instead "
     "of typing a table out of a catalogue. An unknown series is refused "
     "naming the carried ones; a bore past the largest carried is refused "
     "saying how far the table reaches. Each row also carries the "
     "supplier's abutment limits check_seat judges a shoulder by (d_a_min_mm, "
     "d_a_max_mm for the shaft shoulder, D_a_max_mm for the housing's, "
     "r_a_max_mm for either fillet; SKF's, null where SKF prints none), so "
     "the shoulders are modelled inside them.",
     "min_bore_mm?:number, series?:string", remote::ReadOnly,
     remote::Returns<BearingList>(), 1, "standard_parts"},
    {"list_spherical_bearings",
     "The radial spherical plain bearings this build carries "
     "(docs/parts/README.md#spherical-plain-bearings-and-rod-ends): ISO "
     "12240-1 dimension series E, steel/steel, typed from SKF's catalogue "
     "(GE 6 E to GE 80 ES). {min_bore_mm?} answers the rows whose bore is "
     "at least that, smallest first, each {designation, d_mm, D_mm, B_mm "
     "(inner ring width), C_mm (outer ring width), dk_mm (sphere), "
     "alpha_deg (tilt angle), r1_min_mm, r2_min_mm, mass_kg (the "
     "catalogue's)}. A bore past the largest is refused saying how far the "
     "table reaches.",
     "min_bore_mm?:number", remote::ReadOnly,
     remote::Returns<SphericalBearingList>(), 1, "standard_parts"},
    {"add_spherical_bearing",
     "Place a radial spherical plain bearing in the active assembly where "
     "told (docs/parts/README.md#spherical-plain-bearings-and-rod-ends). "
     "`designation` as list_spherical_bearings writes it (\"GE 12 E\", "
     "\"GE 20 ES\"); anything else is refused naming what is carried, a "
     "suffix (2RS) naming the bare one. TWO occurrences: the outer ring "
     "(\"ISO 12240-1 GE 12 E\") and its inner ring, the ball (\"... inner "
     "ring\"), which the BOM folds into the bearing's row; and a BALL mate "
     "`Swivel` between them at the sphere's centre, a = the ball, b = the "
     "outer, its cone the catalogue's tilt angle. Mate the ball's bore "
     "(`<id>/bore`) to the pin and the outer ring's outside to its housing. "
     "{position (model mm): the sphere's centre, orientation [x,y,z,w]: the "
     "bore axis is local +Z}. Refused on a part tab. One undo step. `name` "
     "names the outer ring's occurrence and the ball \"<name> inner ring\" "
     "(the BOM row stays the designation).",
     "designation:string, name?:string, orientation?:number[4], "
     "position?:number[3], expect_revision?:revision",
     remote::NotInBatch, remote::Returns<SwivelPlaced>(), 1, "standard_parts"},
    {"list_rod_ends",
     "The rod ends this build carries "
     "(docs/parts/README.md#rod-ends): ISO 12240-4 dimension series K (SKF "
     "SIKAC..M female, SAKAC..M male, d 5 to 30) and series E (SI..E(S) "
     "female, SA..E(S) male, d 6 to 30), each right-hand and left-hand (an "
     "L in the prefix: SILKAC 8 M). {thread?, male?, right_hand?, "
     "min_bore_mm?} narrow it: `thread` as the thread tables read it "
     "(\"M8\", \"M20x1.5\"; an unknown thread is refused). Each row "
     "{designation, series, male, right_hand, thread, d_mm, B_mm, dk_mm, "
     "C1_mm (housing width), d2_mm (eye), h_mm (eye centre to the shank's "
     "end), thread_length_mm (l1 male, l3 female), alpha_deg, mass_kg}, "
     "smallest bore first.",
     "male?:bool, min_bore_mm?:number, right_hand?:bool, thread?:string",
     remote::ReadOnly, remote::Returns<RodEndList>(), 1, "standard_parts"},
    {"add_rod_end",
     "Place a rod end in the active assembly where told "
     "(docs/parts/README.md#rod-ends). `designation` as list_rod_ends "
     "writes it (\"SIKAC 8 M\", \"SALKAC 10 M\", \"SI 12 E\"); anything "
     "else is refused naming what is carried. TWO occurrences, the housing "
     "(\"ISO 12240-4 SIKAC 8 M\") and its ball (\"... inner ring\", folded "
     "into the housing's BOM row), and a BALL mate `Swivel` between them "
     "(a = the ball, b = the housing) whose cone is the catalogue's tilt "
     "angle. The shank's thread is a thread region of its hand: it engages "
     "a tapped hole or stud of the same thread and hand, and clashes with "
     "any other. {position (model mm): the eye's centre, orientation "
     "[x,y,z,w]: the bore axis is local +Z, the shank local +X}. "
     "fit_rod_end screws one into a picked thread instead. `name` names "
     "the housing's occurrence and the ball \"<name> inner ring\" (the BOM "
     "row stays the designation).",
     "designation:string, name?:string, orientation?:number[4], "
     "position?:number[3], expect_revision?:revision",
     remote::NotInBatch, remote::Returns<SwivelPlaced>(), 1, "standard_parts"},
    {"fit_rod_end",
     "Screw a rod end into (or onto) a picked THREADED face "
     "(docs/parts/README.md#rod-ends): `thread` is {feature_id, element, "
     "occurrence?, inner_path?} naming a face that carries a thread "
     "engagement region — a tapped Hole's bore or a Thread feature with "
     "engagement. An internal thread takes a MALE rod end, an external one "
     "a FEMALE, of the same thread AND hand; `designation` of another size, "
     "gender or hand is REFUSED naming the ones that fit, and several that "
     "fit with no `designation` or `series` (K or E) is refused naming "
     "them. The thread's open end says which way it goes in (a thread open "
     "at both ends is refused: use add_rod_end); the shank goes in by the "
     "shorter of the two threads (`engagement_mm`), and a fastened mate "
     "`Thread` holds it there as placed. Placing is add_rod_end's: housing, "
     "ball and `Swivel`. {dry_run: true} derives without placing. `name` "
     "names the housing and its ball as add_rod_end's does.",
     "designation?:string, dry_run?:bool, name?:string, series?:string, "
     "thread:object, expect_revision?:revision",
     remote::NotInBatch, remote::Returns<RodEndFitAnswer>(), 1,
     "standard_parts"},
    {"add_hose_clamp",
     "Place a DIN 3017-1 form A worm-drive hose clamp in the active "
     "assembly where told (docs/parts/README.md#hose-clamps): `size` its "
     "range x band ('20-32x9', list_hose_clamps), `clamp_d_mm` the "
     "diameter it is closed on, within its range. One generated part per "
     "size and diameter, in Standard parts; the BOM counts it bought "
     "(standard din3017-1, designation 'A 20-32x9'). Its axis is local +Z, "
     "the band centred on z = 0. fit_hose_clamp sizes and places one on a "
     "hose's end; this places one where told.",
     "clamp_d_mm:number, name?:string, orientation?:number[4], "
     "position?:number[3], size:string, expect_revision?:revision",
     remote::NotInBatch, remote::Returns<PartPlaced>(), 1, "standard_parts"},
    {"fit_hose_clamp",
     "Clamp a HOSE route's end (docs/parts/README.md#hose-clamps): `node` "
     "(id or name, an end stop) or `end` ('start' | 'end' of a chain). The "
     "hose's outside diameter picks the DIN 3017-1 range with the smallest "
     "upper end that holds it, of `band_mm` (9 or 13) or the narrowest band "
     "carried; the clamp is closed on that diameter and centred on the "
     "run's axis one band width in from the port. Refused, placing nothing: "
     "not a hose, not an end stop, a diameter no range holds (naming the "
     "nearest), an end already clamped, a stub shorter than the band. One "
     "undo step; `dry_run` says what it would place. route_report's `clamp` "
     "rows then judge it.",
     "band_mm?:number, dry_run?:bool, end?:string, name?:string, "
     "node?:int|string, route:int|string, expect_revision?:revision",
     remote::NotInBatch, remote::Returns<HoseClampFitAnswer>(), 1, "routing"},
    {"list_hose_clamps",
     "The DIN 3017-1 form A hose clamp table "
     "(docs/parts/README.md#hose-clamps): each size's range, band (width "
     "and the standard's thickness range), housing, hex and torques. "
     "`fits_od_mm` narrows to the ranges holding that diameter, `band_mm` "
     "to one band.",
     "band_mm?:number, fits_od_mm?:number",
     remote::Deferrable | remote::ReadOnly, remote::Returns<HoseClampList>(), 1,
     "standard_parts"},
    {"add_retaining_ring",
     "Place a DIN 471 (external, for a shaft) or DIN 472 (internal, for a "
     "bore) retaining ring in the active assembly where told "
     "(docs/parts/README.md#retaining-rings). `standard` is din471 or "
     "din472; `size` the nominal shaft or bore diameter in mm (25) — 3 to 56 "
     "for din471, 8 to 72 for din472. Thickness, free diameter and section "
     "are READ from the table (Seeger-Orbis's DIN 471/472 data charts); a "
     "size it does not carry is refused naming the nearest and the list. "
     "One generated part per spec (\"DIN 471 25x1.2\"), so `bom` "
     "aggregates (standard din471, designation 25x1.2). Refused on a part "
     "tab. {position (model mm), orientation [x,y,z,w]} place it: its axis "
     "is local +Z, side A (`ring_side_a`) on z = 0. It is drawn at its FREE "
     "diameter, so in its groove it overlaps the floor by (d2 - d3)/2. Its "
     "groove is a RetainingRingGroove feature on the part (add_feature). "
     "fit_retaining_ring puts one INTO its groove; this places one where "
     "told. `name` names the occurrence (the BOM row stays the "
     "designation).",
     "name?:string, orientation?:number[4], position?:number[3], "
     "size:number, standard:string, expect_revision?:revision",
     remote::NotInBatch, remote::Returns<PartPlaced>(), 1, "standard_parts"},
    {"fit_retaining_ring",
     "Put the retaining ring a GROOVE takes into it "
     "(docs/parts/README.md#a-ring-in-its-groove). `groove` is {feature_id, "
     "element, occurrence?, inner_path?} naming any face of a "
     "RetainingRingGroove feature (its groove_floor or a groove_flank) on a "
     "placed part. The ring's standard and size are the groove's (DIN 471 in "
     "a shaft, 472 in a bore); it is added as a bought part, ATTACHED to that "
     "placement and SEATED on the groove's faces by name -- its ring_side_a "
     "on groove_flank_a, coaxial with groove_floor -- so it follows the "
     "groove when the part changes (and `attach_error` says so if the groove "
     "is lost). The free ring overlaps the groove's floor by (d2 - d3)/2: that "
     "grip is relieved by interference, contact_report and motion studies, "
     "and only for a ring of the groove's own standard and size sitting "
     "coaxially inside its width (`ring_grip_pairs`, `ring_grip_volume_mm3` on "
     "a "
     "named pair). check_seat counts a ring seated beside a bearing ring as "
     "locating it. Refused: a face no groove made, a groove on several "
     "placements without `occurrence`, a groove that already holds a ring. "
     "`dry_run` works it out without placing. `name` names the occurrence "
     "(the BOM row stays the designation).",
     "dry_run?:bool, groove:object, name?:string, "
     "expect_revision?:revision",
     remote::NotInBatch, remote::Returns<RetainingRingFitAnswer>(), 1,
     "standard_parts"},
    {"list_retaining_rings",
     "The DIN 471 / DIN 472 table this build carries "
     "(docs/parts/README.md#retaining-rings): {standard, min_size_mm?} "
     "answers its rows whose nominal size is at least min_size_mm, smallest "
     "first, each {size_mm (the shaft or bore diameter), designation, s_mm "
     "(thickness), d3_mm (free diameter: a 471 ring's inside, a 472 ring's "
     "outside), a_mm (lug height max), b_mm (section), d5_mm (lug hole "
     "min), groove {d2_mm (diameter), m_mm (width min), t_mm (depth), n_mm "
     "(edge distance min)}}, and the `source` the table was typed from. So a "
     "generator models a journal long enough for its groove and land (B + "
     "m + n past a shoulder) before cutting it. An unknown standard is "
     "refused naming din471 and din472.",
     "min_size_mm?:number, standard:string", remote::ReadOnly,
     remote::Returns<RetainingRingList>(), 1, "standard_parts"},
    {"fit_bearing",
     "Put a bearing on a picked SEAT and mate it there "
     "(docs/parts/README.md#bearings). `seat` is {feature_id, element, "
     "occurrence?, inner_path?} naming a CYLINDRICAL face — a shaft journal "
     "(the bearing's bore goes on it) or a housing bore (its outside goes in "
     "it) — or the circular RIM where that face meets its shoulder. The "
     "bearing's diameter is the seat's: a Ø10 journal takes 61800, 61900, "
     "6000, 6200, 6300 and the angular-contact 71800, 7000 and 7200 at C, "
     "AC and B, so `designation` (\"6200\", \"7200 B\") or `series` "
     "(\"62\") says which, and several candidates with neither is REFUSED "
     "naming "
     "them. Its side sits against the shoulder (past any fillet); a face "
     "with a shoulder at both ends or neither is refused asking for the rim. "
     "Placing adds a FASTENED mate `Bearing seat` between the ring and the "
     "seat as placed, so nothing moves and `check_fits` reads the fit off "
     "it. Once placed, the OTHER ring is read the way check_seat reads it "
     "- through the seat it sits on, on the bearing's axis, though no mate "
     "names it - and returned as `other_ring` {ring, seat?, "
     "diameter_check?, error?} (check_seat's seat and check rows: the "
     "seat's `fillet_radius`, `shoulder_diameter` and `modelled_diameter` "
     "in mm; null on a dry run). `mate_other: true` also mates that ring to "
     "that "
     "seat, REVOLUTE (off by default: in a mechanism the shaft usually "
     "turns in the housing by a joint of its own, and a second through the "
     "bearing closes a redundant loop; ask for it where the bearing is the "
     "joint); with no seat found, other_mate is 0 and the summary says so. "
     "{dry_run: true} derives "
     "without placing. `name` names the bearing's occurrence (the BOM row "
     "stays the designation).",
     "designation?:string, dry_run?:bool, mate_other?:bool, "
     "name?:string, seat:object, series?:string, "
     "expect_revision?:revision",
     remote::NotInBatch, remote::Returns<BearingFitAnswer>(), 1,
     "standard_parts"},
    {"check_seat",
     "Check a PLACED bearing's seats against the bearing "
     "(docs/parts/README.md#bearings): its d, D, B and r_s min come from the "
     "part, and the observations are MEASURED off the seats its bore and "
     "outside sit on: the seat a mate names, or, for a ring no mate "
     "reaches, the coaxial cylinder of the right sense under the ring "
     "(`found: coaxial`), since a one-solid bearing in a mechanism is mated "
     "to one seat only — the journal/bore diameter (must be the ring's "
     "basic size), whether the ring sits on its shoulder, the fillet into "
     "the shoulder (`fillet_radius`) and the shoulder's diameter "
     "(`shoulder_diameter`), with the seats' own `shaft_diameter`, "
     "`housing_diameter` and `modelled_diameter`. All in mm. The shoulder "
     "and "
     "fillet are judged against the SUPPLIER'S abutment limits, carried for "
     "every bearing SKF lists (SKF Rolling bearings, PUB BU/P1 17000 EN, "
     "2018, table 1.1; docs/parts/README.md#abutment-limits): a shaft "
     "shoulder below d_a min FAILS (the ring is unsupported), above d_a max "
     "FAILS (it reaches the shield), a housing shoulder's bore above D_a max "
     "FAILS, a fillet above r_a max FAILS, each naming its `limit`; a limit "
     "SKF does not print (d_a max for a size it lists no capped variant of; "
     "every limit for a size it does not make, judged then only against the "
     "ring's chamfer) is unverified with the reason, and the row used comes "
     "back as `abutment` (null for a size SKF does not list). An installed "
     "catalog {catalog, revision, hash, "
     "designation?} is checked against the same measurements on top "
     "(designation defaults to the bearing's). Each check is pass, fail or "
     "unverified with a reason; a ring with no seat found is unverified, "
     "never a pass.",
     "catalog?:string, designation?:string, hash?:string, "
     "occurrence:int, revision?:string",
     remote::ReadOnly, remote::Returns<SeatCheck>(), 1, "standard_parts"},
    {"set_hand_names",
     "What a part's two hands are called where they are listed apart -- the "
     "BOM, balloons, a drawing's opposite-hand note {part: name|id, "
     "as_modelled?: string, mirrored?: string} (\"upright LH\" / \"upright "
     "RH\"). An omitted key keeps its value; \"\" clears it, and a "
     "mirrored row without a name reads \"<part> (mirrored)\" "
     "(docs/assemblies/README.md#mirrored-occurrences).",
     "part:string|int, as_modelled?:string, mirrored?:string", remote::NoFlags,
     remote::Returns<HandNamesAnswer>(), 1, "bom"},
    {"export_bom",
     "Export the BOM as CSV {path}: the bom rows, with a `configuration` "
     "column after `part` and `hand` (as_modelled | mirrored) after it; "
     "`source`, `vendor`, `part_number`, `process` and `output` after "
     "`designation`; for "
     "a printed part `printed_unit_mass_g` and "
     "`printed_total_mass_g` (what it weighs as it prints) and `plates` "
     "(the printed parts holding Derived copies of it: \"plate 1 x16\"). "
     "The total row's printed column is the whole as made: printed rows "
     "printed, the rest solid.",
     "path:string", remote::NotInBatch, remote::Returns<BomExported>(), 1,
     "bom"},
    {"edit_in_context",
     "Enter in-context editing of a part within the assembly.",
     "occurrence:int", remote::NotInBatch, remote::Returns<InContextAnswer>()},
    {"add_exploded_view", "Add an exploded view.",
     "name?:string, expect_revision?:revision", remote::NoFlags,
     remote::Returns<ExplodedViewAdded>()},
    {"remove_exploded_view", "Remove an exploded view.",
     "id:int, expect_revision?:revision", remote::NoFlags,
     remote::Returns<ProjectEdit>()},
    {"list_exploded_views", "List exploded views.", "", remote::ReadOnly,
     remote::Returns<ExplodedViewList>()},
    {"set_explode_step",
     "Add/edit an explode step (occurrence + offset). `offset` is a [x, y, z] "
     "displacement in MILLIMETRES, applied for display only — it never moves "
     "the occurrence the mates solved. With `path` [placement] the step "
     "names a part INSIDE that flexible placement (occurrence = the "
     "sub-assembly's id, as list_occurrences on its tab or solve_assembly's "
     "flexible rows give it), which then moves on its own on top of the "
     "unit's step; refused for a rigid placement, whose parts explode as one "
     "block. offset_expr ([x, y, z] texts, \"\" for a number of offset) "
     "binds the step to the project's variables.",
     "occurrence:int, offset?:number[3], offset_expr?:string[], "
     "path?:int[], view:int, expect_revision?:revision",
     remote::NoFlags, remote::Returns<ExplodedViewEdited>()},
    {"auto_explode",
     "Generate explode steps automatically (creates and "
     "activates a view when none is given). Answers the view, each step's "
     "`offset` [x, y, z] in mm, and its id as `view`.",
     "view?:int, expect_revision?:revision", remote::NoFlags,
     remote::Returns<AutoExplodeAnswer>()},
    {"set_explode",
     "Set the live explode factor (0..1); auto-activates the only view, "
     "errors if ambiguous. view: 0 deactivates.",
     "factor?:number, view?:int", remote::NoFlags,
     remote::Returns<ExplodeDisplayAnswer>()},
    {"add_mass_item",
     "Add mass with no body to the active assembly "
     "(docs/assemblies/README.md#mass-items): {name, mass_g, basis?: "
     "measured | datasheet | estimate, note?, and where it is, one of: at: "
     "{position_mm: [x, y, z]} a point of the assembly, or at: {occurrence: "
     "a part's occurrence id or id chain \"2/17\", position_mm?: a point of "
     "its part, frame?: a Frame of the part (id or name; position_mm then "
     "along its axes from its origin)} riding on it, or spread_over: "
     "[occurrences] each one's mass scaled by one factor; inertia_g_mm2?: "
     "3x3 about its point, in the frame it is given in (none: a point "
     "mass)}. mass_properties on the assembly weighs it in the total, its "
     "`by_source` under its basis, and lists it in `items`. Refused before "
     "anything changes: both places or neither, a missing position, an "
     "occurrence that is gone or is not a part's, a Frame the part does not "
     "have, an empty spread_over, a mass that is not positive, an unknown "
     "basis, an inertia that is not a symmetric 3x3. One undo step.",
     "name:string, mass_g:number>0, basis?:string, note?:string, "
     "at?:object, spread_over?:any[], inertia_g_mm2?:any[]",
     remote::NoFlags, remote::Returns<MassItemAnswer>(), 1, "bom"},
    {"set_mass_item",
     "Change a mass item of the active assembly: {id, and any of "
     "add_mass_item's fields}; the fields given replace those, `at` and "
     "`spread_over` each other; inertia_g_mm2: null makes it a point again. "
     "Refused as add_mass_item's, and an id that is not a mass item. One "
     "undo step.",
     "id:int>=0, name?:string, mass_g?:number>0, basis?:string, "
     "note?:string, at?:object, spread_over?:any[], "
     "inertia_g_mm2?:any[]|null",
     remote::NoFlags, remote::Returns<MassItemAnswer>(), 1, "bom"},
    {"delete_mass_item",
     "Delete a mass item of the active assembly: {id}. One undo step.",
     "id:int>=0", remote::NoFlags, remote::Returns<MassItemDeleted>(), 1,
     "bom"},
    {"list_mass_items",
     "The active assembly's mass items as add_mass_item states them, each "
     "with `world_mm`, where it is now (the solved placement of what it "
     "rides on), or `why` it cannot be placed. A sub-assembly's own items "
     "are its own (open it), and are weighed through each placement of it.",
     "", remote::ReadOnly, remote::Returns<MassItemsList>(), 1, "bom"},
    {"set_mass_groups",
     "State the groups the active assembly's mass is read in "
     "(docs/assemblies/README.md#mass-groups): {groups: [{id?, name, members: "
     "[an occurrence id or id chain \"2/17\" (a sub-assembly takes every "
     "leaf under it) | {item: a mass item id}]}]}. Replaces them all; an "
     "empty list removes them. A group keeps its id by naming it (or its "
     "name); a new one takes one, which a mass requirement's `group` "
     "names. A leaf is in the group naming the occurrence nearest it up "
     "the tree, so the groups and `ungrouped` (what none holds) sum to the "
     "total: mass_properties on "
     "the assembly answers `groups` and `ungrouped`, each {name, mass_g, "
     "center_of_mass_mm, inertia_g_mm2, by_source, bought_g, made_g, "
     "unsourced_g (the leaves by part source; an item is none), leaves, "
     "items, unknown?}. A mass item riding on an "
     "occurrence, or a sub-assembly's, is in that occurrence's group unless "
     "a group names it. Refused before anything changes: a group with no "
     "name, two with one, the name 'ungrouped', a group holding nothing, a "
     "member that is gone, an id that is not a group's, an occurrence or "
     "an item held twice. One undo step.",
     "groups:object[]", remote::NoFlags, remote::Returns<MassGroupsAnswer>(), 1,
     "bom"},
    {"get_mass_groups",
     "The active assembly's mass groups as set_mass_groups states them, "
     "each member with its name.",
     "", remote::ReadOnly, remote::Returns<MassGroupsAnswer>(), 1, "bom"},
    {"set_assembly_sequence",
     "State the order the active assembly goes together in, and how "
     "(docs/assemblies/README.md#assembly-sequences): {steps: [{occurrence: "
     "a top-level occurrence id or name -- or occurrences: two or more, a "
     "GROUP that moves as one along one path, checked against what was "
     "placed before it and not against itself, its default path its "
     "members' common seat axis (refused when their axes are not "
     "parallel) -- or pose: [{mate, rotation_deg | offset_mm}], a step "
     "that places nothing: the assembly is solved with those mate values "
     "(a revolute's or cylindrical's angle, a slider's or cylindrical's "
     "travel) held, every part moves to it, and later steps are checked "
     "there (a pose that does not solve is refused naming the mate); "
     "direction?: [x, y, z] the way it "
     "moves going home, in the assembly's frame (default: the axis of its "
     "own cylinder that its mate seats, both ways tried); origin_mm?: a "
     "point on the path's line (default: that cylinder's axis, or the "
     "part's centre with a direction); mate?: the mate (id or name) whose "
     "seat gives the default path (default: the one mate joining it to an "
     "occurrence placed before it); distance_mm?: from its seat to where it "
     "starts (default: clear of everything placed before it); turn_deg?: "
     "turned about the path over that distance, a bayonet; thread?: it "
     "goes on by its thread, judged by the thread pair's own fit; note?: "
     "what the step is}], allowance_mm?: how much nearer faces come as "
     "made, as check_insertion's}. Replaces the sequence; an empty `steps` "
     "removes it. An unknown step key, an occurrence named twice or not in "
     "the assembly, a mate that does not join its step's occurrence, a "
     "direction with no length, a negative distance, a pose of a mate "
     "without that freedom, a pose outside the mate's limit "
     "(docs/assemblies/README.md#mate-limits) or a pose step with a path "
     "is refused before "
     "anything changes. One undo step. check_assembly_sequence checks it; "
     "the requirement kind `assembly_sequence` states it checked. "
     "allowance_mm_expr, and in a step distance_mm_expr, turn_deg_expr and "
     "a pose value's rotation_deg_expr / offset_mm_expr, bind those to the "
     "project's variables "
     "(docs/assemblies/README.md#numbers-that-are-expressions).",
     "steps:object[], allowance_mm?:number, allowance_mm_expr?:string",
     remote::NoFlags, remote::Returns<AssemblySequenceAnswer>()},
    {"get_assembly_sequence",
     "The active assembly's sequence, as set_assembly_sequence states it, "
     "each step with its occurrence's name (a group's `names`, a pose's "
     "`mate_name`s, and its mate's); a number bound to the variables "
     "carries its `<key>_expr` beside it.",
     "", remote::ReadOnly, remote::Returns<AssemblySequenceAnswer>()},
};
std::span<const MethodDoc> AssemblyMethodDocs() { return AssemblyMethods; }

namespace {

// A placed part's EXACT world box, each body's tight box off its surfaces
// (docs/assemblies/README.md#listing-occurrences). OCC's conservative
// box (Measure::WorldBounds) grows by tolerances and bounds a B-spline face
// by its control points: 0.023 mm a side on a lofted horn, and about 0.47 mm
// on the mirrored occurrences of a car, where the checks need both hands to
// agree. `source` is the part as modelled; `placed` the bodies the placement
// shows -- its opposite hand (Document::Mirrored) when `mirrored`, body for
// body -- and `rigid` the placement, a rotation and a translation. When the
// rotation only permutes and flips axes (a mirror copy placed square, most
// placements), the part's own memoized tight box, reflected about its XZ
// plane on the opposite hand and turned, IS the placed box: exactly,
// nothing evaluated. Any other turn bounds the placed bodies where they
// stand (a location, its tight box remembered by identity and location).
bool ExactPlacedBounds(const std::vector<Body>& source,
                       const std::vector<Body>& placed, bool mirrored,
                       const glm::dmat4& rigid, glm::dvec3& lo,
                       glm::dvec3& hi) {
  const glm::dmat3 basis(rigid);
  bool square = source.size() == placed.size();
  for (int c = 0; c < 3 && square; c++)
    for (int r = 0; r < 3 && square; r++) {
      const double v = std::abs(basis[c][r]);
      square = v < 1e-12 || std::abs(v - 1.0) < 1e-12;
    }
  bool any = false;
  const auto add = [&](const glm::dvec3& a, const glm::dvec3& b) {
    lo = any ? glm::min(lo, a) : a;
    hi = any ? glm::max(hi, b) : b;
    any = true;
  };
  for (size_t i = 0; i < placed.size(); i++) {
    if (placed[i].IsMesh()) {
      // A mesh's vertices are its geometry: their box is the exact one.
      for (const glm::dvec3& p : placed[i].mesh->positions) {
        const glm::dvec3 w(rigid * glm::dvec4(p, 1.0));
        add(w, w);
      }
      continue;
    }
    if (!placed[i].shape.IsValid())
      continue;
    glm::dvec3 a(0.0), b(0.0);
    if (!square) {
      placed[i].shape.Transformed(rigid).GetBoundingBox(a, b, /*tight=*/true);
      add(a, b);
      continue;
    }
    source[i].shape.GetBoundingBox(a, b, /*tight=*/true);
    if (mirrored)
      std::tie(a.y, b.y) = std::pair(-b.y, -a.y);
    glm::dvec3 wa(0.0), wb(0.0);
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++) {
        // The one part axis that lands on world axis r: its two ends.
        const double e = std::round(basis[c][r]);
        if (e == 0.0)
          continue;
        wa[r] = std::min(e * a[c], e * b[c]) + rigid[3][r];
        wb[r] = std::max(e * a[c], e * b[c]) + rigid[3][r];
      }
    add(wa, wb);
  }
  return any;
}

// An occurrence as list_occurrences lists it: the file's keys
// (DocumentIO::OccurrenceToJson).
OccurrenceRow OccurrenceRowOf(const Occurrence& o) {
  OccurrenceRow j;
  j.type = "Occurrence";
  j.id = o.id;
  j.name = o.name;
  j.part_id = o.partId;
  j.ref_kind = o.refKind == OccurrenceRef::Assembly ? "assembly" : "part";
  j.part_version = o.partVersion;
  j.transform.position = Xyz(o.position);
  j.transform.orientation = {o.orientation.x, o.orientation.y, o.orientation.z,
                             o.orientation.w};
  if (AnyBound(o.positionExpr))
    j.transform.position_expr = o.positionExpr;
  if (o.mirror)
    j.transform.mirror = true;
  j.visible = o.visible;
  j.fixed = o.fixed;
  if (!o.inBom)
    j.in_bom = false;
  if (o.attachedTo != 0) {
    j.attached_to = o.attachedTo;
    j.attach_offset = Xyz(o.attachOffset);
    j.attach_rotation =
        std::array<double, 4>{o.attachRotation.x, o.attachRotation.y,
                              o.attachRotation.z, o.attachRotation.w};
    if (o.attachSeat.IsSet()) {
      OccurrenceSeat& seat = j.attach_seat.emplace();
      seat.face =
          AsmElementRef{o.attachSeat.face.featureId, o.attachSeat.face.name};
      seat.axis =
          AsmElementRef{o.attachSeat.axis.featureId, o.attachSeat.axis.name};
      if (!o.attachSeat.innerPath.empty())
        seat.inner_path = o.attachSeat.innerPath;
    } else if (!o.attachSeat.innerPath.empty()) {
      j.attach_inner_path = o.attachSeat.innerPath;
    }
  }
  j.configuration_id = o.configurationId;
  if (!o.material.empty())
    j.material = o.material;
  if (o.flexible) {
    j.flexible = true;
    std::vector<OccurrenceInnerPose>& poses = j.inner_poses.emplace();
    for (const InnerPose& p : o.innerPoses)
      poses.push_back(OccurrenceInnerPose{p.occurrence,
                                          Xyz(p.position),
                                          {p.orientation.x, p.orientation.y,
                                           p.orientation.z, p.orientation.w}});
    std::vector<OccurrenceInnerMateDof>& dofs = j.inner_mate_dofs.emplace();
    for (const InnerMateDof& d : o.innerMateDofs) {
      OccurrenceInnerMateDof& dj = dofs.emplace_back();
      dj.mate = d.mate;
      dj.rotation = d.rotation.value;
      if (!d.rotation.expr.empty())
        dj.rotation_expr = d.rotation.expr;
      dj.offset = d.offset.value;
      if (!d.offset.expr.empty())
        dj.offset_expr = d.offset.expr;
      if (d.dx != 0.0 || d.dy != 0.0) {
        dj.dx = d.dx;
        dj.dy = d.dy;
      }
      if (d.ballRotation != glm::dquat(1.0, 0.0, 0.0, 0.0))
        dj.ball_rotation =
            std::array<double, 4>{d.ballRotation.x, d.ballRotation.y,
                                  d.ballRotation.z, d.ballRotation.w};
    }
  }
  return j;
}

// An occurrence edit's answer: the occurrence as the file writes it, but a
// flexible one's pose of every inner occurrence, which list_occurrences
// answers.
OccurrenceEdited OccurrenceEditedOf(const Occurrence& o) {
  OccurrenceEdited out;
  static_cast<OccurrenceRow&>(out) = OccurrenceRowOf(o);
  out.inner_poses.reset();
  return out;
}

// An exploded view as the file writes it (DocumentIO::ExplodedViewToJson).
ExplodedViewRow ExplodedViewRowOf(const ExplodedView& v) {
  ExplodedViewRow row;
  row.type = "ExplodedView";
  row.id = v.id;
  row.name = v.name;
  for (const ExplodeStep& st : v.steps) {
    ExplodeStepRow& step = row.steps.emplace_back();
    step.occurrence = st.occurrenceId;
    step.offset = Xyz(st.offset);
    if (AnyBound(st.offsetExpr))
      step.offset_expr = st.offsetExpr;
    if (!st.path.empty())
      step.path = st.path;
  }
  return row;
}

AssemblySequenceAnswer AssemblySequenceOf(const AssemblyDocument& a) {
  const AssemblySequence& seq = a.GetSequence();
  const auto nameOf = [&](uint64_t id) {
    const Occurrence* o = a.FindById(id);
    return o ? o->name : std::string{};
  };
  const auto mateName = [&](uint64_t id) -> std::optional<std::string> {
    if (const Mate* m = a.FindMateById(id))
      return m->name;
    return std::nullopt;
  };
  const auto text = [](const std::string& e) -> std::optional<std::string> {
    if (e.empty())
      return std::nullopt;
    return e;
  };
  AssemblySequenceAnswer out;
  for (const SequenceStep& st : seq.steps) {
    AsmSequenceStep& j = out.steps.emplace_back();
    if (st.IsPose()) {
      std::vector<AsmSequencePose>& pose = j.pose.emplace();
      for (const SequencePose& p : st.pose) {
        AsmSequencePose& pj = pose.emplace_back();
        pj.mate = p.mateId;
        pj.mate_name = mateName(p.mateId);
        if (p.dof == MateDof::Rotation) {
          pj.rotation_deg = p.value.value;
          pj.rotation_deg_expr = text(p.value.expr);
        } else {
          pj.offset_mm = p.value.value;
          pj.offset_mm_expr = text(p.value.expr);
        }
      }
    } else if (st.occurrences.size() == 1) {
      j.occurrence = st.occurrences[0];
      j.name = nameOf(st.occurrences[0]);
    } else {
      j.occurrences = st.occurrences;
      std::vector<std::string>& names = j.names.emplace();
      for (uint64_t id : st.occurrences)
        names.push_back(nameOf(id));
    }
    if (st.direction)
      j.direction = Xyz(*st.direction);
    if (st.origin)
      j.origin_mm = Xyz(*st.origin);
    if (st.mateId != 0) {
      j.mate = st.mateId;
      j.mate_name = mateName(st.mateId);
    }
    if (st.distanceMm >= 0.0 || st.distanceMm.Bound()) {
      j.distance_mm = st.distanceMm.value;
      j.distance_mm_expr = text(st.distanceMm.expr);
    }
    if (st.turnDeg != 0.0 || st.turnDeg.Bound()) {
      j.turn_deg = st.turnDeg.value;
      j.turn_deg_expr = text(st.turnDeg.expr);
    }
    if (st.thread)
      j.thread = true;
    if (!st.note.empty())
      j.note = st.note;
  }
  out.allowance_mm = seq.allowanceMm.value;
  if (seq.allowanceMm.Bound())
    out.allowance_mm_expr = seq.allowanceMm.expr;
  return out;
}

const Mate* MateByRef(const AssemblyDocument& a, const json& mv) {
  if (mv.is_number_unsigned())
    return a.FindMateById(mv.get<uint64_t>());
  if (mv.is_string())
    return UniqueNamed(
        a.GetMates(), mv.get<std::string>(), "mate",
        [](const Mate& x) -> const std::string& { return x.name; },
        [](const Mate& x) { return x.id; });
  return nullptr;
}

// Every step read and checked before anything changes.
AssemblySequence ReadSequence(const AssemblyDocument& a, const RpcParams& p) {
  AssemblySequence seq;
  if (p.contains("allowance_mm")) {
    const json& v = p.at("allowance_mm");
    if (!v.is_number() || !(v.get<double>() >= 0.0))
      throw std::runtime_error("allowance_mm is a number, at least 0, not " +
                               v.dump());
    seq.allowanceMm = v.get<double>();
  }
  const json& steps = p.at("steps");
  if (!steps.is_array())
    throw std::runtime_error("steps is an array of {occurrence, ...}");
  std::set<uint64_t> seen;
  for (size_t i = 0; i < steps.size(); i++) {
    const json& sj = steps[i];
    const std::string at = "step " + std::to_string(i + 1);
    if (!sj.is_object())
      throw std::runtime_error(at + " is an object {occurrence, ...}");
    static const char* kKeys[] = {
        "occurrence", "occurrences", "pose",     "direction", "origin_mm",
        "mate",       "distance_mm", "turn_deg", "thread",    "note"};
    for (auto it = sj.begin(); it != sj.end(); ++it)
      if (std::none_of(std::begin(kKeys), std::end(kKeys),
                       [&](const char* k) { return it.key() == k; }))
        throw std::runtime_error(
            at + ": unknown key '" + it.key() +
            "' (accepted: occurrence, occurrences, pose, direction, "
            "origin_mm, mate, distance_mm, turn_deg, thread, note)");
    const int what = int(sj.contains("occurrence")) +
                     int(sj.contains("occurrences")) + int(sj.contains("pose"));
    if (what != 1)
      throw std::runtime_error(
          at + (what == 0 ? " needs" : " states one of") +
          " `occurrence` (what it places), `occurrences` (a group placed "
          "as one) or `pose` (mate values set between steps)");
    SequenceStep st;
    if (sj.contains("note")) {
      if (!sj.at("note").is_string())
        throw std::runtime_error(at + ": note is a string");
      st.note = sj.at("note").get<std::string>();
    }
    if (sj.contains("pose")) {
      for (const char* k : {"direction", "origin_mm", "mate", "distance_mm",
                            "turn_deg", "thread"})
        if (sj.contains(k))
          throw std::runtime_error(at +
                                   ": a pose step places nothing, so it "
                                   "has no `" +
                                   std::string(k) +
                                   "` (accepted with pose: note)");
      const json& pv = sj.at("pose");
      if (!pv.is_array() || pv.empty())
        throw std::runtime_error(at + ": pose is a non-empty array of {mate, "
                                      "rotation_deg | offset_mm}");
      std::set<std::pair<uint64_t, int>> posed;
      for (const json& e : pv) {
        if (!e.is_object() || !e.contains("mate"))
          throw std::runtime_error(at +
                                   ": a pose value is {mate, "
                                   "rotation_deg | offset_mm}, not " +
                                   e.dump());
        for (auto it = e.begin(); it != e.end(); ++it)
          if (it.key() != "mate" && it.key() != "rotation_deg" &&
              it.key() != "offset_mm")
            throw std::runtime_error(at + ": unknown pose key '" + it.key() +
                                     "' (accepted: mate, rotation_deg, "
                                     "offset_mm)");
        const Mate* mate = MateByRef(a, e.at("mate"));
        if (mate == nullptr)
          throw std::runtime_error(at + ": no mate " + e.at("mate").dump() +
                                   " (an id or name, see list_mates)");
        const bool rot = e.contains("rotation_deg"),
                   off = e.contains("offset_mm");
        if (rot == off)
          throw std::runtime_error(
              at + ": mate '" + mate->name +
              "': a pose value sets one of rotation_deg or offset_mm");
        SequencePose sp;
        sp.mateId = mate->id;
        sp.dof = rot ? MateDof::Rotation : MateDof::Offset;
        const json& v = e.at(rot ? "rotation_deg" : "offset_mm");
        if (!v.is_number() || !std::isfinite(v.get<double>()))
          throw std::runtime_error(at + ": mate '" + mate->name + "': " +
                                   (rot ? "rotation_deg" : "offset_mm") +
                                   " is a number, not " + v.dump());
        sp.value = v.get<double>();
        if (!assembly::MateHasDof(mate->type, sp.dof))
          throw std::runtime_error(
              at + ": mate '" + mate->name + "' has no " +
              (rot ? "rotation" : "offset") +
              " to pose (a revolute's or a cylindrical's rotation_deg, a "
              "slider's or a cylindrical's offset_mm)");
        // A pose past a limit is one the mechanism cannot reach
        // (docs/assemblies/README.md#mate-limits): refused here, so the
        // check and the film never pose it.
        if (std::string why = assembly::RangeRefusal(
                *mate, sp.dof, rot ? angles::ToRadians(sp.value) : sp.value);
            !why.empty())
          throw std::runtime_error(at + ": " + why);
        if (!posed.insert({mate->id, int(sp.dof)}).second)
          throw std::runtime_error(at + ": mate '" + mate->name +
                                   "' is posed twice");
        st.pose.push_back(sp);
      }
      seq.steps.push_back(std::move(st));
      continue;
    }
    // What it places: one occurrence, or a group.
    const auto occurrenceOf = [&](const json& ov) {
      const Occurrence* o = nullptr;
      if (ov.is_number_unsigned())
        o = a.FindById(ov.get<uint64_t>());
      else if (ov.is_string())
        o = UniqueNamed(
            a.GetOccurrences(), ov.get<std::string>(), at + " occurrence",
            [](const Occurrence& x) -> const std::string& { return x.name; },
            [](const Occurrence& x) { return x.id; });
      if (o == nullptr)
        throw std::runtime_error(at + ": no top-level occurrence " + ov.dump() +
                                 " (an id or name, see list_occurrences)");
      if (!seen.insert(o->id).second)
        throw std::runtime_error(at + ": '" + o->name +
                                 "' is placed by an earlier step already");
      st.occurrences.push_back(o->id);
      return o;
    };
    if (sj.contains("occurrence")) {
      occurrenceOf(sj.at("occurrence"));
    } else {
      const json& g = sj.at("occurrences");
      if (!g.is_array() || g.size() < 2)
        throw std::runtime_error(at +
                                 ": occurrences is a group of two or "
                                 "more (one goes in `occurrence`), not " +
                                 g.dump());
      for (const json& ov : g)
        occurrenceOf(ov);
    }
    const auto vec = [&](const char* key) {
      const json& v = sj.at(key);
      if (!v.is_array() || v.size() != 3 ||
          !std::all_of(v.begin(), v.end(),
                       [](const json& e) { return e.is_number(); }))
        throw std::runtime_error(at + ": " + key + " is [x, y, z], not " +
                                 v.dump());
      return glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    };
    if (sj.contains("direction")) {
      const glm::dvec3 d = vec("direction");
      if (!(glm::length(d) > 1e-9))
        throw std::runtime_error(at + ": direction has no length");
      st.direction = glm::normalize(d);
    }
    if (sj.contains("origin_mm"))
      st.origin = vec("origin_mm");
    if (sj.contains("mate")) {
      const Mate* mate = MateByRef(a, sj.at("mate"));
      if (mate == nullptr)
        throw std::runtime_error(at + ": no mate " + sj.at("mate").dump() +
                                 " (an id or name, see list_mates)");
      if (std::none_of(
              st.occurrences.begin(), st.occurrences.end(), [&](uint64_t id) {
                return mate->a.occurrenceId == id || mate->b.occurrenceId == id;
              }))
        throw std::runtime_error(at + ": mate '" + mate->name +
                                 "' does not join what the step places");
      st.mateId = mate->id;
    }
    if (sj.contains("distance_mm")) {
      const json& v = sj.at("distance_mm");
      if (!v.is_number() || !(v.get<double>() >= 0.0))
        throw std::runtime_error(at +
                                 ": distance_mm is a number, at least "
                                 "0, not " +
                                 v.dump());
      st.distanceMm = v.get<double>();
    }
    if (sj.contains("turn_deg")) {
      const json& v = sj.at("turn_deg");
      if (!v.is_number() || !std::isfinite(v.get<double>()))
        throw std::runtime_error(at + ": turn_deg is a number, not " +
                                 v.dump());
      st.turnDeg = v.get<double>();
    }
    if (sj.contains("thread")) {
      if (!sj.at("thread").is_boolean())
        throw std::runtime_error(at + ": thread is true or false, not " +
                                 sj.at("thread").dump());
      st.thread = sj.at("thread").get<bool>();
    }
    seq.steps.push_back(std::move(st));
  }
  return seq;
}

} // namespace

namespace {

// A configuration of what an occurrence places -- a part's or a
// sub-assembly's -- by name or id; null, 0 or "" is that document's active
// one. Refused naming the ones it has.
// What a placement is made of (v135): a material slug, or "" / null for its
// part's own. Refused for a sub-assembly (its parts are what is made of
// something) and for a slug this build does not know.
std::string OccurrenceMaterial(const Occurrence& occ, const json& m) {
  const std::string slug = m.is_null() ? std::string() : m.get<std::string>();
  if (slug.empty())
    return slug;
  if (occ.refKind == OccurrenceRef::Assembly)
    throw std::runtime_error("'" + occ.name +
                             "' places a sub-assembly: set the material on "
                             "the parts inside it");
  CADMaterials::MaterialType unused;
  if (!CADMaterials::MaterialLibrary::TryMaterialTypeFromString(slug, unused))
    throw std::runtime_error("unknown material '" + slug + "' (known: " +
                             CADMaterials::MaterialLibrary::SlugList() + ")");
  return slug;
}

// `configuration` not given: the placed document's active one.
const json kNoConfiguration;

uint64_t PlacedConfiguration(ui::AppState& state, OccurrenceRef kind,
                             uint64_t docId, const std::string& label,
                             const json& c) {
  if (c.is_null())
    return 0;
  std::vector<Configuration> cfgs;
  if (kind == OccurrenceRef::Assembly) {
    if (const AssemblyDocument* sub = ui::AssemblyDocById(state, docId))
      cfgs = sub->GetConfigurations();
  } else if (const Document* part = ui::PartDocById(state, docId)) {
    cfgs = part->GetConfigurations();
  }
  std::string known;
  if (c.is_string())
    if (const Configuration* cfg = UniqueNamed(
            cfgs, c.get<std::string>(), "configuration of '" + label + "'",
            [](const Configuration& x) -> const std::string& { return x.name; },
            [](const Configuration& x) { return x.id; }))
      return cfg->id;
  for (const Configuration& cfg : cfgs) {
    known += (known.empty() ? "" : ", ") + cfg.name;
    if (c.is_number() && cfg.id == c.get<uint64_t>())
      return cfg.id;
  }
  if ((c.is_number() && c.get<uint64_t>() == 0) ||
      (c.is_string() && c.get<std::string>().empty()))
    return 0;
  throw std::runtime_error("no configuration " + c.dump() + " in '" + label +
                           "'. Known: " + (known.empty() ? "(none)" : known));
}

// V5: {rotate: {axis: [x,y,z], angle_deg}} as a friendlier alternative to a
// raw quaternion in occurrence transforms — the hand-derived-quaternion
// error class from the dock round. Converted here so the document loader
// (and the file format) still see orientation only.
json NormalizeTransform(json t) {
  if (!t.is_object() || !t.contains("rotate"))
    return t;
  if (t.contains("orientation"))
    throw std::runtime_error(
        "pass either transform.orientation or transform.rotate, not both");
  const json& r = t.at("rotate");
  const glm::dvec3 axis = remote::Vec3Param(r.at("axis"), "rotate.axis");
  if (glm::length(axis) < 1e-9f)
    throw std::runtime_error("rotate.axis must be non-zero");
  const double rad = glm::radians(r.at("angle_deg").get<double>());
  const glm::dquat q = glm::angleAxis(rad, glm::normalize(axis));
  t["orientation"] = {q.x, q.y, q.z, q.w};
  t.erase("rotate");
  return t;
}

// set_display_pose (docs/assemblies/README.md#display-poses): the entries
// read and checked here, the rest -- every path, mate and range -- by
// ui::SetDisplayPose before anything is shown.
namespace {
std::vector<uint64_t> IdPath(const json& entry, const char* what) {
  if (!entry.contains("path"))
    return {};
  const json& p = entry.at("path");
  if (!p.is_array())
    throw std::runtime_error(std::string(what) +
                             ".path is a list of occurrence ids");
  std::vector<uint64_t> out;
  for (const json& v : p) {
    if (!v.is_number_unsigned())
      throw std::runtime_error(std::string(what) +
                               ".path is a list of occurrence ids; got " +
                               p.dump());
    out.push_back(v.get<uint64_t>());
  }
  return out;
}
void OnlyKeys(const json& entry, std::initializer_list<const char*> keys,
              const char* what) {
  if (!entry.is_object())
    throw std::runtime_error(std::string(what) + " entries are objects");
  for (const auto& [k, v] : entry.items()) {
    bool known = false;
    std::string list;
    for (const char* key : keys) {
      known = known || k == key;
      list += (list.empty() ? "" : ", ") + std::string(key);
    }
    if (!known)
      throw std::runtime_error(std::string(what) + " entry key '" + k +
                               "' is not one; it takes " + list);
  }
}
const json& ListParam(const RpcParams& p, const char* key) {
  static const json empty = json::array();
  if (!p.contains(key))
    return empty;
  if (!p.at(key).is_array())
    throw std::runtime_error(std::string(key) + " is a list");
  return p.at(key);
}
} // namespace

namespace {
DisplayPoseShown DisplayPoseShownOf(const ui::AppState& state,
                                    const ui::DisplayPoseOutcome& done);
}

// Every entry read and checked, nothing shown.
static ui::DisplayPoseRequest ReadDisplayPose(const RpcParams& p) {
  ui::DisplayPoseRequest req;
  for (const json& e : ListParam(p, "occurrences")) {
    OnlyKeys(e, {"path", "occurrence", "transform"}, "occurrences");
    ui::DisplayPoseRequest::Place pl;
    pl.path = IdPath(e, "occurrences");
    if (e.contains("occurrence")) {
      if (!pl.path.empty())
        throw std::runtime_error(
            "an occurrences entry takes `path` or `occurrence`, not both");
      pl.path = {e.at("occurrence").get<uint64_t>()};
    }
    if (!e.contains("transform") || !e.at("transform").is_object())
      throw std::runtime_error("each occurrences entry needs a transform "
                               "{position, orientation | rotate}");
    const json t = NormalizeTransform(e.at("transform"));
    for (const auto& [k, v] : t.items())
      if (k != "position" && k != "orientation")
        throw std::runtime_error("transform key '" + k +
                                 "' is not one here; it takes position, "
                                 "orientation or rotate");
    if (t.contains("position"))
      pl.position = remote::Vec3Param(t.at("position"), "transform.position");
    if (t.contains("orientation"))
      pl.orientation =
          remote::QuatParam(t.at("orientation"), "transform.orientation");
    req.places.push_back(std::move(pl));
  }
  for (const json& e : ListParam(p, "mates")) {
    OnlyKeys(e, {"path", "mate", "rotation_deg", "offset_mm"}, "mates");
    ui::DisplayPoseRequest::MateValue mv;
    mv.path = IdPath(e, "mates");
    if (!e.contains("mate") || !e.at("mate").is_number_unsigned())
      throw std::runtime_error("each mates entry names its `mate` by id");
    mv.mate = e.at("mate").get<uint64_t>();
    const bool turn = e.contains("rotation_deg"),
               slide = e.contains("offset_mm");
    if (turn == slide)
      throw std::runtime_error("mate " + std::to_string(mv.mate) +
                               ": give rotation_deg or offset_mm, one per "
                               "entry (a second entry for the other)");
    const json& v = e.at(turn ? "rotation_deg" : "offset_mm");
    if (!v.is_number() || !std::isfinite(v.get<double>()))
      throw std::runtime_error(
          std::string(turn ? "rotation_deg" : "offset_mm") +
          " is a number; got " + v.dump());
    mv.dof = turn ? MateDof::Rotation : MateDof::Offset;
    mv.value = turn ? angles::ToRadians(v.get<double>()) : v.get<double>();
    req.mates.push_back(std::move(mv));
  }
  for (const json& e : ListParam(p, "spins")) {
    OnlyKeys(e, {"path", "angle_deg", "axis", "about"}, "spins");
    ui::DisplayPoseRequest::Spin sp;
    sp.path = IdPath(e, "spins");
    if (!e.contains("angle_deg") || !e.at("angle_deg").is_number())
      throw std::runtime_error("each spins entry needs angle_deg");
    sp.angleRad = angles::ToRadians(e.at("angle_deg").get<double>());
    const std::string axis = e.contains("axis") && e.at("axis").is_string()
                                 ? e.at("axis").get<std::string>()
                                 : std::string("?");
    if (axis != "x" && axis != "y" && axis != "z")
      throw std::runtime_error(
          "a spin's axis is x, y or z of the part's own "
          "frame; got " +
          (e.contains("axis") ? e.at("axis").dump() : std::string("none")));
    sp.axis = axis[0] - 'x';
    if (e.contains("about")) {
      json about = json::object();
      about["path"] = e.at("about");
      sp.about = IdPath(about, "spins.about");
    }
    req.spins.push_back(std::move(sp));
  }
  if (p.contains("routes")) {
    const json& v = p.at("routes");
    const std::string how = v.is_string() ? v.get<std::string>() : v.dump();
    if (how == "kept")
      req.routes = ui::PoseRoutes::Kept;
    else if (how == "carried")
      req.routes = ui::PoseRoutes::Carried;
    else if (how == "solving")
      req.routes = ui::PoseRoutes::Solving;
    else if (how == "solved")
      req.routes = ui::PoseRoutes::Solved;
    else
      throw std::runtime_error("routes '" + how +
                               "' is not one; it takes kept, carried, "
                               "solving or solved");
  }
  if (req.places.empty() && req.mates.empty() && req.spins.empty())
    throw std::runtime_error("set_display_pose: give occurrences, mates or "
                             "spins to show, or clear: true");
  return req;
}

DisplayPoseShown SetDisplayPoseRpc(ui::AppState& state, const RpcParams& p) {
  if (!state.assembly)
    throw std::runtime_error(
        "the active document is not an assembly — switch tabs with "
        "set_active_part (see list_parts)");
  if (p.contains("clear")) {
    if (!p.at("clear").is_boolean() || !p.at("clear").get<bool>())
      throw std::runtime_error("clear is true, alone; to show a pose give "
                               "occurrences, mates or spins");
    if (p.contains("occurrences") || p.contains("mates") ||
        p.contains("spins") || p.contains("routes"))
      throw std::runtime_error("clear: true takes nothing beside it");
    ui::ClearDisplayPose(state);
    return DisplayPoseShown{false, 0, {}, {}, {}, 0.0};
  }
  const ui::DisplayPoseRequest req = ReadDisplayPose(p);
  const ui::DisplayPoseOutcome done = ui::SetDisplayPose(state, req);
  // Asked to wait for the runs, and not parked (inside a batch): here.
  if (req.routes == ui::PoseRoutes::Solved)
    while (ui::DisplayPoseRoutesSolving(state)) {
      (void)ui::LandDisplayPoseRoutes(state);
      if (ui::DisplayPoseRoutesSolving(state))
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  return DisplayPoseShownOf(state, done);
}

namespace {
// The answer: what was solved, and the routes as they are drawn NOW (a
// solve that landed since says "solved").
DisplayPoseShown DisplayPoseShownOf(const ui::AppState& state,
                                    const ui::DisplayPoseOutcome& done) {
  DisplayPoseShown out{true, done.leaves, {}, {}, {}, done.seconds};
  for (const auto& sp : done.springs) {
    DisplayPoseSpring row{sp.path,      sp.id,    sp.name,     std::nullopt,
                          std::nullopt, sp.drawn, std::nullopt};
    if (std::isfinite(sp.lengthMm))
      row.length_mm = sp.lengthMm;
    if (std::isfinite(sp.builtLengthMm))
      row.built_length_mm = sp.builtLengthMm;
    if (!sp.error.empty())
      row.error = sp.error;
    out.springs.push_back(std::move(row));
  }
  for (const auto& s : done.solved) {
    DisplayPoseSolvedRow row{s.path, s.name, s.erroredMates, std::nullopt,
                             std::nullopt};
    if (!s.errors.empty())
      row.errors = s.errors;
    if (s.reused)
      row.reused = true;
    out.solved.push_back(std::move(row));
  }
  for (const auto& r : ui::DisplayPoseRouteRows(state)) {
    DisplayPoseStaleRoute row{r.path,  r.id,      r.name,      r.movedMm,
                              r.drawn, r.solving, std::nullopt};
    if (std::isfinite(r.endGapMm))
      row.end_gap_mm = r.endGapMm;
    out.stale_routes.push_back(std::move(row));
  }
  return out;
}

// set_display_pose {routes: "solved"}: the pose shown at once, the answer
// once every route solve asked for it has landed -- refused when another
// pose replaced it meanwhile (its solves are dropped).
class DisplayPoseRoutesWait : public Parking {
public:
  DisplayPoseRoutesWait(ui::DisplayPoseOutcome done)
      : m_done(std::move(done)) {}
  Next Poll(ui::AppState& state, const RpcParams& params,
            nlohmann::json& answer) override {
    (void)params;
    if (!state.displayPose || !state.displayPoseRoutes ||
        state.displayPoseRoutes->serial != m_done.serial)
      throw std::runtime_error(
          "set_display_pose: the pose was replaced or cleared before its "
          "routes were solved (another call, an edit or a tab switch); its "
          "solves were dropped");
    (void)ui::LandDisplayPoseRoutes(state);
    if (ui::DisplayPoseRoutesSolving(state))
      return Next::Wait;
    answer = Answer(DisplayPoseShownOf(state, m_done));
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "the routes the display pose moved, solved at the pose";
  }

private:
  ui::DisplayPoseOutcome m_done;
};
} // namespace

// A mate's rotational DOF is stored, and carried across this boundary, in
// RADIANS -- `phase` on a relation is radians for the same reason, and a
// rack's ratio is mm per radian, so degrees here would make `dof_b = ratio *
// dof_a + phase` incoherent.
//
// The bug was never the unit. It was that `rotation` NAMED no unit, in a
// file whose other angles all do: `transform.rotate.angle_deg`,
// `duration_deg` and `start_deg` on a cam relation, a motion study's
// degrees-in-degrees-out. So `set_mate(rotation=60)` looked like 60 degrees
// and pinned the mate to 60 radians -- 3437.7 degrees, 197.7 folded -- and
// stepping a linkage 10, 20, 30, 40, 50, 60 really asked for 213, 66, 279,
// 132, 345, 198. That reads exactly like a loop solver jumping between
// branches, and was diagnosed as one twice.
//
// So `rotation_deg` joins the family that says what it means. Converting
// `rotation` itself to degrees was tried first and reverted: it left
// relations speaking radians and mates speaking degrees, which is a worse
// trap than the one being fixed. So a mate TAKES only `rotation_deg` — the
// unitless key that bit is gone from the input — and every response still
// carries both, `rotation` documented as radians beside it.

// Radians from `rotation_deg`, or `current` when it was not given. Takes the
// value rather than the params so the key name stays visible at the call
// site: `rpc_params_gate` reads the handler for the keys it touches.
double MateRotationRadians(bool hasDeg, double deg, double current) {
  return hasDeg ? angles::ToRadians(deg) : current;
}

// Mate limits on the wire (docs/assemblies/README.md#mate-limits): in the
// units a caller writes, each key naming its own -- the file keeps radians
// and mm, as it keeps the mate's values.
// A mate's limits on the wire: degrees and mm, as the keys say; empty when
// it has none.
std::optional<MateLimits> MateLimitsOf(const Mate& m) {
  MateLimits l;
  bool any = false;
  const auto range = [&](std::optional<std::array<double, 2>>& at,
                         std::optional<std::array<std::string, 2>>& texts,
                         const std::optional<MateRange>& r, bool deg) {
    if (!r)
      return;
    any = true;
    at = deg ? std::array<double, 2>{angles::ToDegrees(r->min.value),
                                     angles::ToDegrees(r->max.value)}
             : std::array<double, 2>{r->min.value, r->max.value};
    if (!r->min.expr.empty() || !r->max.expr.empty())
      texts = std::array<std::string, 2>{r->min.expr, r->max.expr};
  };
  range(l.rotation_range_deg, l.rotation_range_deg_expr, m.rotationRange, true);
  range(l.offset_range_mm, l.offset_range_mm_expr, m.offsetRange, false);
  range(l.dx_range_mm, l.dx_range_mm_expr, m.dxRange, false);
  range(l.dy_range_mm, l.dy_range_mm_expr, m.dyRange, false);
  if (m.coneRad) {
    any = true;
    l.cone_deg = m.coneRad->Degrees();
    if (!m.coneRad->expr.empty())
      l.cone_deg_expr = m.coneRad->expr;
  }
  if (!any)
    return std::nullopt;
  return l;
}

// The numbers add_mate and set_mate take that may be expressions
// (docs/scripting/rpc.md#numbers-that-take-an-expression), in the units
// their keys name: a rotation's text is in degrees, as `rotation_deg` is.
const std::vector<std::string> kMateExprKeys = {"rotation_deg",
                                                "offset",
                                                "dx",
                                                "dy",
                                                "rotation_range_deg",
                                                "offset_range_mm",
                                                "dx_range_mm",
                                                "dy_range_mm",
                                                "cone_deg"};

// The call's texts onto the mate it built: a key given as a number alone
// unbinds what it sets.
void BindMate(const ExprArgs& ex, Mate& m) {
  ex.Bind("rotation_deg", m.rotation.expr);
  ex.Bind("offset", m.offset.expr);
  ex.Bind("dx", m.dx.expr);
  ex.Bind("dy", m.dy.expr);
  const auto range = [&](const char* key, std::optional<MateRange>& r) {
    if (r) {
      ex.Bind(key, r->min.expr, 0);
      ex.Bind(key, r->max.expr, 1);
    }
  };
  range("rotation_range_deg", m.rotationRange);
  range("offset_range_mm", m.offsetRange);
  range("dx_range_mm", m.dxRange);
  range("dy_range_mm", m.dyRange);
  if (m.coneRad)
    ex.Bind("cone_deg", m.coneRad->expr);
}

// The range parameters set_mate and add_mate take, written into `m`:
// [min, max] sets a range, null clears it. Returns which values the call
// named, so the caller checks those (and only those) against where the mate
// stands. Refuses a malformed value; what the type frees, and min <= max,
// are MateRangeProblem's, after the units are converted.
std::vector<RangedValue> ApplyRangeParams(const RpcParams& p, Mate& m) {
  std::vector<RangedValue> named;
  const auto range = [&](const char* key, std::optional<MateRange>& out,
                         RangedValue v, bool deg) {
    if (!p.contains(key))
      return;
    named.push_back(v);
    const json& r = p.at(key);
    if (r.is_null()) {
      out.reset();
      return;
    }
    if (!r.is_array() || r.size() != 2 || !r[0].is_number() ||
        !r[1].is_number() || !std::isfinite(r[0].get<double>()) ||
        !std::isfinite(r[1].get<double>()))
      throw std::runtime_error(std::string(key) + " is [min, max] (" +
                               (deg ? "degrees" : "mm") +
                               ") or null to clear it, not " + r.dump());
    const double lo = r[0].get<double>(), hi = r[1].get<double>();
    out = deg ? MateRange{angles::ToRadians(lo), angles::ToRadians(hi)}
              : MateRange{lo, hi};
  };
  range("rotation_range_deg", m.rotationRange, RangedValue::Rotation, true);
  range("offset_range_mm", m.offsetRange, RangedValue::Offset, false);
  range("dx_range_mm", m.dxRange, RangedValue::Dx, false);
  range("dy_range_mm", m.dyRange, RangedValue::Dy, false);
  if (p.contains("cone_deg")) {
    named.push_back(RangedValue::Cone);
    const json& c = p.at("cone_deg");
    if (c.is_null())
      m.coneRad.reset();
    else if (!c.is_number() || !std::isfinite(c.get<double>()))
      throw std::runtime_error(
          "cone_deg is the cone's half-angle in degrees, or null to clear "
          "it, not " +
          c.dump());
    else
      m.coneRad = ExprAngle::FromDegrees(c.get<double>());
  }
  return named;
}

// Refuses `m` as edited when a range cannot stand, or a value the call named
// (a range or the value itself) stands outside its range. A range that
// excludes where the mate stands is refused naming where it stands, unless
// the same call also moves it inside.
void CheckMateRanges(const Mate& m, const std::vector<RangedValue>& named) {
  if (std::string why = assembly::MateRangeProblem(m); !why.empty())
    throw std::runtime_error(why);
  for (RangedValue v : named)
    if (std::string why =
            assembly::RangeRefusal(m, v, assembly::RangedValueOf(m, v));
        !why.empty())
      throw std::runtime_error(
          why + " — set a value inside the range in the same call, or a "
                "range that holds the value");
}

// Whether any mate of `doc` carries a limit: what a relation could drive
// past, so only then is the edit tried on a copy first.
bool AnyMateLimits(const AssemblyDocument& doc) {
  for (const Mate& m : doc.GetMates())
    if (m.rotationRange || m.offsetRange || m.dxRange || m.dyRange || m.coneRad)
      return true;
  return false;
}

// What a relation does with `edited` in place of its mate, tried on a copy:
// refused when it drives any mate past a limit (a mate tree has no solve to
// stop it there, so the edit is what gets refused).
void CheckRelationsInRange(const AssemblyDocument& doc, const Mate& edited,
                           const assembly::PartResolver& parts,
                           uint64_t driverId) {
  if (!AnyMateLimits(doc) || doc.GetRelations().empty())
    return;
  AssemblyDocument trial = doc;
  Mate* m = trial.FindMateById(edited.id);
  if (m == nullptr)
    return;
  *m = edited;
  (void)assembly::PropagateRelations(trial, driverId, parts);
  if (std::string why = assembly::AssemblyOutsideRange(trial); !why.empty())
    throw std::runtime_error(why + " — a relation drives it there from mate " +
                             std::to_string(edited.id));
}

// The limits a solve held a loop against, or found a value past: what a
// call that moved the mechanism says in its own answer.
std::vector<LimitHeld> LimitsOf(const assembly::SolveReport& rep) {
  std::vector<LimitHeld> out;
  for (const assembly::SolveReport::Limit& l : rep.limits) {
    const bool deg =
        l.value == RangedValue::Rotation || l.value == RangedValue::Cone;
    LimitHeld& row = out.emplace_back();
    row.mate = l.mate;
    row.name = l.name;
    row.value = assembly::RangedValueName(l.value);
    row.held = l.loop;
    if (!l.path.empty())
      row.path = l.path;
    if (deg) {
      row.limit_deg = angles::ToDegrees(l.bound);
      row.at_deg = angles::ToDegrees(l.at);
    } else {
      row.limit_mm = l.bound;
      row.at_mm = l.at;
    }
  }
  return out;
}

// A mate's status in words, from its last solve: a joint mate's verdict
// (docs/assemblies/solver.md#holding-mates) -- holding, or held apart --
// before an error's, a redundant one's when the solve named it.
const char* MateStatus(const Mate& m, const std::set<uint64_t>& redundant) {
  if (m.hold == HoldState::HeldApart)
    return "held_apart";
  if (!m.error.empty())
    return "error";
  if (m.hold == HoldState::Holding || m.hold == HoldState::Placed)
    return "holding";
  return redundant.count(m.id) ? "redundant" : "satisfied";
}

std::optional<std::string> ExprTextOf(const std::string& e) {
  if (e.empty())
    return std::nullopt;
  return e;
}

std::array<double, 4> QuatXyzw(const glm::dquat& q) {
  return {q.x, q.y, q.z, q.w};
}

// A named face or edge of a connector's anchor, with the print taken of it
// when the print is of that name (DocumentIO's PutPrint).
MateAnchorRef AnchorRefOf(const ElementRef& e,
                          const std::optional<sketch::ElementPrint>& print,
                          bool face) {
  MateAnchorRef r;
  r.feature_id = e.featureId;
  r.element = e.name;
  if (print && print->element == e.name) {
    AsmElementPrint& f = r.fingerprint.emplace();
    f.element = print->element;
    f.shape = print->shape;
    (face ? f.area_mm2 : f.length_mm) = print->size;
    f.centroid_mm = Xyz(print->centroid);
  }
  return r;
}

// A mate's side, as the file writes it (DocumentIO's ConnectorToJson).
MateConnector ConnectorOf(const Connector& c) {
  MateConnector j;
  j.occurrence = c.occurrenceId;
  if (!c.innerPath.empty())
    j.inner_path = c.innerPath;
  if (c.anchor.patternId != 0) {
    j.anchor.pattern = c.anchor.patternId;
  } else if (c.anchor.frameId != 0) {
    j.anchor.frame = c.anchor.frameId;
  } else if (c.anchor.origin) {
    j.anchor.origin = true;
  } else {
    j.anchor.face = AnchorRefOf(c.anchor.face, c.anchor.facePrint, true);
    if (c.anchor.snapEdge.IsSet())
      j.anchor.snap_edge =
          AnchorRefOf(c.anchor.snapEdge, c.anchor.snapPrint, false);
    if (c.anchor.snapEdge2.IsSet())
      j.anchor.snap_edge2 =
          AnchorRefOf(c.anchor.snapEdge2, c.anchor.snap2Print, false);
  }
  return j;
}

// A mate as the calls that make or edit one answer it, without a status.
MateFields MateFieldsOf(const Mate& m) {
  MateFields j;
  j.id = m.id;
  j.name = m.name;
  // On the wire `type` is the mate KIND — the word add_mate(type=…) takes.
  // The file keeps `mate_type` beside a constant "Mate", and a list whose
  // every row said type "Mate" read as if the kind had been lost.
  j.type = DocumentIO::MateToJson(m).at("mate_type").get<std::string>();
  j.a = ConnectorOf(m.a);
  j.b = ConnectorOf(m.b);
  j.flipped = m.flipped;
  j.rotation = m.rotation.value;
  j.rotation_deg = m.rotation.Degrees();
  // The text is in degrees: it stands beside rotation_deg, not the radians.
  j.rotation_deg_expr = ExprTextOf(m.rotation.expr);
  j.offset = m.offset.value;
  j.offset_expr = ExprTextOf(m.offset.expr);
  if (m.dx != 0.0 || m.dx.Bound()) {
    j.dx = m.dx.value;
    j.dx_expr = ExprTextOf(m.dx.expr);
  }
  if (m.dy != 0.0 || m.dy.Bound()) {
    j.dy = m.dy.value;
    j.dy_expr = ExprTextOf(m.dy.expr);
  }
  if (m.ballRotation != glm::dquat(1.0, 0.0, 0.0, 0.0))
    j.ball_rotation = QuatXyzw(m.ballRotation);
  j.limits = MateLimitsOf(m);
  if (m.joint) {
    MateJointRow& jr = j.joint.emplace();
    jr.kind = DocumentIO::JointKindToString(m.joint->kind);
    if (m.joint->weld) {
      const WeldSpec& w = *m.joint->weld;
      MateWeld& wr = jr.weld.emplace();
      const json form = DocumentIO::WeldSpecToJson(w);
      if (form.contains("form"))
        wr.form = form.at("form").get<std::string>();
      wr.a_mm = w.aMm;
      wr.length_mm = w.lengthMm;
      if (w.bothSides)
        wr.both_sides = true;
    }
  }
  return j;
}

// A mate as list_mates lists it, its status from no solve (list_mates'
// word; a caller that solved says its own).
MateRow MateRowOf(const Mate& m) {
  MateRow j;
  static_cast<MateFields&>(j) = MateFieldsOf(m);
  j.status = MateStatus(m, {});
  return j;
}

// set_mate's answer from the mate it edited: every key of the mate, none
// of list_mates' own (held, suppressed, residual_mm, status).
MateSet MateSetOf(const Mate& m) {
  const MateFields f = MateFieldsOf(m);
  MateSet j;
  j.a = f.a;
  j.b = f.b;
  j.flipped = f.flipped;
  j.id = f.id;
  j.name = f.name;
  j.offset = f.offset;
  j.rotation = f.rotation;
  j.rotation_deg = f.rotation_deg;
  j.type = f.type;
  j.dx = f.dx;
  j.dy = f.dy;
  j.ball_rotation = f.ball_rotation;
  j.limits = f.limits;
  j.rotation_deg_expr = f.rotation_deg_expr;
  j.offset_expr = f.offset_expr;
  j.dx_expr = f.dx_expr;
  j.dy_expr = f.dy_expr;
  j.joint = f.joint;
  return j;
}

// The numbers add_relation and set_relation take that may be expressions.
// `phase` and `constant` are in b's unit as numbers -- radians for a turn
// -- and, as every angle expression is, in DEGREES as texts: the relation
// is evaluated again once its kind and b's DOF are known
// (EvaluateRelationExprs), which puts each in the unit it is held in.
const std::vector<std::string> kRelationExprKeys = {
    "ratio",        "phase",
    "constant",     "start_deg",
    "step_deg",     "step_mm",
    "duration_deg", "period_deg",
    "lift",         "terms/*/coefficient"};

// The call's texts onto the relation it built or edited, then evaluated in
// the units the relation holds them in. Refused naming the key when one
// does not evaluate.
void BindRelation(const ExprArgs& ex, Relation& r, const SymbolTable& symbols) {
  if (r.HasTerms()) {
    ex.Bind("constant", r.phase.expr);
    for (size_t i = 0; i < r.terms.size(); i++)
      ex.Bind("terms/" + std::to_string(i) + "/coefficient",
              r.terms[i].coefficient.expr);
  } else {
    ex.Bind("ratio", r.ratio.expr);
    ex.Bind("phase", r.phase.expr);
  }
  // A ratio made from teeth, a thread or a worm's hand is theirs.
  if (r.teethA > 0 || r.threadPart != 0 || r.kind == RelationKind::Worm)
    r.ratio.expr.clear();
  Relation::Intermittent& im = r.intermittent;
  ex.Bind("start_deg", im.startDeg.expr);
  ex.Bind(r.dofB == MateDof::Rotation ? "step_deg" : "step_mm", im.step.expr);
  ex.Bind("duration_deg", im.durationDeg.expr);
  ex.Bind("period_deg", im.periodDeg.expr);
  if (ex.Given("lift")) {
    r.liftExpr.assign(r.lift.size(), {});
    for (size_t k = 0; k < r.lift.size(); k++) {
      ex.Bind("lift", r.liftExpr[k][0], static_cast<int>(k), 0);
      ex.Bind("lift", r.liftExpr[k][1], static_cast<int>(k), 1);
    }
  }
  if (std::string why = assembly::EvaluateRelationExprs(r, symbols);
      !why.empty())
    throw std::runtime_error(why);
}

// Error-audit round: "no such occurrence" names what DOES exist (id + name)
// so the correction needs no list_occurrences round-trip.
std::string OccurrenceCandidates(const AssemblyDocument& asmDoc) {
  std::vector<std::string> known;
  for (const Occurrence& o : asmDoc.GetOccurrences())
    known.push_back(std::to_string(o.id) + " (" + o.name + ")");
  return KnownList(known);
}
} // namespace

// A mate named {path, mate} from a request: `path` is the key holding the
// path ([occurrence id] of a flexible placement), `id` the mate. Refused
// naming what is wrong with the path, or the mates that are there.
const Mate* MateFromRequest(ui::AppState& state, const RpcParams& p,
                            const char* pathKey, uint64_t id,
                            std::vector<uint64_t>& path) {
  path.clear();
  if (p.contains(pathKey) && !p.at(pathKey).is_null())
    path = p.at(pathKey).get<std::vector<uint64_t>>();
  std::string why;
  const Mate* mate = assembly::MateAtPath(*state.assembly, path, id,
                                          ui::AssemblyResolverFor(state), &why);
  if (mate == nullptr)
    throw std::runtime_error(path.empty() ? why
                                          : std::string(pathKey) + ": " + why);
  return mate;
}

// A member of a relation over several mates, as add_relation takes it: a
// mate id, or {mate, path?} for one inside a flexible placement, plus, for a
// linear_n term, {dof?, coefficient}. A cylindrical mate has both DOFs, so
// its term must say which; any other mate has one and `dof` may be left out.
RelationTerm TermFromRequest(ui::AppState& state, const json& j,
                             const std::string& role, bool linear) {
  RelationTerm t;
  if (j.is_number_unsigned() || j.is_number_integer()) {
    t.mate = j.get<uint64_t>();
  } else if (j.is_object() && j.contains("mate")) {
    t.mate = j.at("mate").get<uint64_t>();
    if (j.contains("path") && !j.at("path").is_null())
      t.path = j.at("path").get<std::vector<uint64_t>>();
  } else {
    throw std::runtime_error(role + " is a mate id, or {mate, path} for a "
                                    "mate inside a flexible placement");
  }
  if (j.is_object())
    for (auto it = j.begin(); it != j.end(); ++it) {
      const std::string& key = it.key();
      if (key != "mate" && key != "path" &&
          !(linear && (key == "dof" || key == "coefficient")) &&
          !(!linear && key == "teeth"))
        throw std::runtime_error(role + " has no '" + key + "' — " +
                                 (linear ? "a term is {mate, path?, dof?, "
                                           "coefficient}"
                                         : "a member is a mate id or {mate, "
                                           "path?}"));
    }
  std::string why;
  const Mate* m = assembly::MateAtPath(*state.assembly, t.path, t.mate,
                                       ui::AssemblyResolverFor(state), &why);
  if (m == nullptr)
    throw std::runtime_error(role + ": " + why);
  const bool turns = assembly::MateHasDof(m->type, MateDof::Rotation);
  const bool slides = assembly::MateHasDof(m->type, MateDof::Offset);
  if (linear && j.is_object() && j.contains("dof"))
    t.dof = DocumentIO::MateDofFromString(j.at("dof").get<std::string>());
  else if (linear && turns && slides)
    throw std::runtime_error(
        role + ": mate " + std::to_string(t.mate) +
        " is cylindrical and both turns and slides — give dof: rotation or "
        "offset");
  else
    t.dof = linear && slides && !turns ? MateDof::Offset : MateDof::Rotation;
  if (linear) {
    if (!j.is_object() || !j.contains("coefficient"))
      throw std::runtime_error(role + " needs its coefficient: the relation "
                                      "is sum(coefficient * dof) = constant");
    t.coefficient = j.at("coefficient").get<double>();
  }
  return t;
}

// A relation with two inputs, as add_relation takes it
// (docs/assemblies/relations.md#relations-with-two-inputs): `inputs` [x, y],
// each {mate, dof?} with a sum's ratio or a table's grid in its unit, and
// the driven mate `b` (`dof_b` for a cylindrical one). Everything is checked
// here, before anything changes.
Relation TwoInputsFromRequest(ui::AppState& state, const RpcParams& p,
                              RelationKind kind) {
  const bool sum = kind == RelationKind::Sum;
  const std::string kindWord = sum ? "sum" : "table_2d";
  for (const char* k : {"a", "a_path", "b_path", "ratio", "constant", "terms",
                        "dof_a", "ratio_mm_per_deg", "ratio_deg_per_mm"})
    if (p.contains(k))
      throw std::runtime_error(
          std::string("a ") + kindWord + " relation takes no " + k +
          ": its inputs are `inputs` [{mate, dof?, " +
          (sum ? "ratio | ratio_mm_per_deg | ratio_deg_per_mm"
               : "grid_deg | grid_mm, periodic?") +
          "}, {...}] and its driven mate `b`");
  for (const char* k :
       sum ? std::initializer_list<const char*>{"values_deg", "values_mm"}
           : std::initializer_list<const char*>{"phase"})
    if (p.contains(k))
      throw std::runtime_error(std::string(k) + " is a " +
                               (sum ? "table_2d" : "sum") + "'s, not a " +
                               kindWord + "'s" +
                               (sum ? "" : ": the table's values are b's own"));
  // A mate and the DOF it gives: dof as named, else the one the mate has.
  const auto mateDof = [&](uint64_t id, const json* dofJ,
                           const std::string& role) {
    const Mate* m = state.assembly->FindMateById(id);
    if (m == nullptr)
      throw std::runtime_error(role + ": no mate " + std::to_string(id) +
                               " in this assembly (list_mates)");
    if (dofJ != nullptr)
      return DocumentIO::MateDofFromString(dofJ->get<std::string>());
    const bool turns = assembly::MateHasDof(m->type, MateDof::Rotation);
    const bool slides = assembly::MateHasDof(m->type, MateDof::Offset);
    if (turns && slides)
      throw std::runtime_error(
          role + ": mate " + std::to_string(id) +
          " is cylindrical and both turns and slides — name which (dof: "
          "rotation or offset)");
    if (!turns && !slides)
      throw std::runtime_error(
          role + ": mate " + std::to_string(id) +
          " neither turns nor slides — an input or a driven mate is a "
          "revolute, slider or cylindrical mate");
    return slides ? MateDof::Offset : MateDof::Rotation;
  };
  if (!p.contains("inputs") || !p.at("inputs").is_array() ||
      p.at("inputs").size() != 2)
    throw std::runtime_error(
        "a " + kindWord + " relation has two inputs: `inputs` [x, y], each " +
        (sum ? "{mate, dof?, ratio | ratio_mm_per_deg | ratio_deg_per_mm}"
             : "{mate, dof?, grid_deg | grid_mm, periodic?}"));
  if (!p.contains("b"))
    throw std::runtime_error("a " + kindWord +
                             " relation drives mate `b` (dof_b for a "
                             "cylindrical one)");
  Relation r;
  r.kind = kind;
  r.ratio = 1.0;
  RelationTerm driven;
  driven.mate = p.at("b").get<uint64_t>();
  driven.dof =
      mateDof(driven.mate, p.contains("dof_b") ? &p.at("dof_b") : nullptr, "b");
  driven.coefficient = sum ? -1.0 : 1.0;
  const bool outTurns = driven.dof == MateDof::Rotation;
  for (size_t k = 0; k < 2; k++) {
    const json& in = p.at("inputs").at(k);
    const std::string role = std::string("input ") + (k == 0 ? "x" : "y");
    if (!in.is_object() || !in.contains("mate"))
      throw std::runtime_error(role + " is {mate, dof?, " +
                               (sum ? "ratio | ratio_mm_per_deg | "
                                      "ratio_deg_per_mm}"
                                    : "grid_deg | grid_mm, periodic?}"));
    for (auto it = in.begin(); it != in.end(); ++it) {
      const std::string& key = it.key();
      const bool ok =
          key == "mate" || key == "dof" ||
          (sum ? key == "ratio" || key == "ratio_mm_per_deg" ||
                     key == "ratio_deg_per_mm"
               : key == "grid_deg" || key == "grid_mm" || key == "periodic");
      if (!ok)
        throw std::runtime_error(
            role + " has no '" + key + "'" +
            (key == "path"
                 ? ": a mate inside a flexible placement is not built for a "
                   "relation with two inputs"
                 : std::string(" — it is {mate, dof?, ") +
                       (sum ? "ratio | ratio_mm_per_deg | ratio_deg_per_mm}"
                            : "grid_deg | grid_mm, periodic?}")));
    }
    RelationTerm t;
    t.mate = in.at("mate").get<uint64_t>();
    t.dof = mateDof(t.mate, in.contains("dof") ? &in.at("dof") : nullptr, role);
    const bool turns = t.dof == MateDof::Rotation;
    if (sum) {
      // Like a linear's: a bare ratio like to like, a unit across.
      const char* want = turns == outTurns ? "ratio"
                         : turns           ? "ratio_mm_per_deg"
                                           : "ratio_deg_per_mm";
      for (const char* key : {"ratio", "ratio_mm_per_deg", "ratio_deg_per_mm"})
        if (in.contains(key) && std::string(key) != want)
          throw std::runtime_error(role + " " + (turns ? "turns" : "slides") +
                                   " and b " + (outTurns ? "turns" : "slides") +
                                   ", so its ratio is " + want + ", not " +
                                   key);
      if (!in.contains(want))
        throw std::runtime_error(role + " needs its " + want +
                                 ": the relation is driven = ratio_x * x + "
                                 "ratio_y * y + phase");
      const double v = in.at(want).get<double>();
      t.coefficient = turns == outTurns ? v
                      : turns           ? v / angles::ToRadians(1.0)
                                        : angles::ToRadians(v);
    } else {
      const char* want = turns ? "grid_deg" : "grid_mm";
      const char* other = turns ? "grid_mm" : "grid_deg";
      if (in.contains(other))
        throw std::runtime_error(role + " " + (turns ? "turns" : "slides") +
                                 ", so its grid is " + want + ", not " + other);
      if (!in.contains(want) || !in.at(want).is_array())
        throw std::runtime_error(role + " needs its " + want +
                                 ": the points the table's rows (x) or "
                                 "columns (y) stand at, rising");
      std::vector<double>& g = k == 0 ? r.table2d.x : r.table2d.y;
      for (const json& v : in.at(want)) {
        if (!v.is_number())
          throw std::runtime_error(role + "'s " + want + " holds numbers");
        g.push_back(v.get<double>());
      }
      if (in.contains("periodic")) {
        if (!in.at("periodic").is_boolean())
          throw std::runtime_error(role + "'s periodic is true or false");
        const bool periodic = in.at("periodic").get<bool>();
        if (periodic && !turns)
          throw std::runtime_error(role +
                                   " slides, and a periodic grid spans one "
                                   "turn: periodic is a turning input's");
        (k == 0 ? r.table2d.periodicX : r.table2d.periodicY) = periodic;
      }
      t.coefficient = 1.0; // unused: the table is the relation
    }
    r.terms.push_back(std::move(t));
  }
  r.terms.push_back(driven);
  if (!sum) {
    const char* want = outTurns ? "values_deg" : "values_mm";
    const char* other = outTurns ? "values_mm" : "values_deg";
    if (p.contains(other))
      throw std::runtime_error(
          std::string("b ") + (outTurns ? "turns" : "slides") +
          ", so the table's values are " + want + ", not " + other);
    if (!p.contains(want) || !p.at(want).is_array())
      throw std::runtime_error(std::string("a table_2d needs ") + want +
                               ": one row per x grid point, one entry per "
                               "y point, in b's unit");
    const json& rows = p.at(want);
    const size_t nx = r.table2d.x.size(), ny = r.table2d.y.size();
    if (rows.size() != nx)
      throw std::runtime_error(std::string(want) + " has " +
                               std::to_string(rows.size()) +
                               " rows, and input x's grid has " +
                               std::to_string(nx) + " points: one row each");
    for (size_t i = 0; i < rows.size(); i++) {
      const json& row = rows.at(i);
      if (!row.is_array() || row.size() != ny)
        throw std::runtime_error(
            std::string(want) + " row " + std::to_string(i + 1) + " has " +
            (row.is_array() ? std::to_string(row.size()) : "no") +
            " entries, and input y's grid has " + std::to_string(ny) +
            " points: one entry each");
      for (const json& v : row) {
        if (!v.is_number())
          throw std::runtime_error(std::string(want) + " holds numbers");
        r.table2d.values.push_back(v.get<double>());
      }
    }
  } else {
    // driven = cx x + cy y + phase is sum(c dof) = -phase, the driven
    // term's coefficient -1. Where they stand when not given: adding one
    // moves nothing.
    r.phase = p.contains("phase") ? -p.at("phase").get<double>()
                                  : ui::ConstantAsItStands(state, r);
  }
  r.name = p.value("name", std::string{});
  if (std::string why = assembly::RelationProblem(
          *state.assembly, r, ui::AssemblyResolverFor(state));
      !why.empty())
    throw std::runtime_error(why);
  if (std::string why = assembly::DriveCycle(*state.assembly, r); !why.empty())
    throw std::runtime_error(why);
  return r;
}

// A tooth count: a whole positive number.
// A linear between a turn and a slide (docs/assemblies/relations.md#linear)
// states its ratio with its unit; the solve holds it in mm per radian or
// radians per mm, b's unit per a's.
const char* LinearRatioKey(const Relation& r) {
  return r.dofA == MateDof::Rotation ? "ratio_mm_per_deg" : "ratio_deg_per_mm";
}
double LinearRatioFromUnit(const Relation& r, double v) {
  return r.dofA == MateDof::Rotation ? v / angles::ToRadians(1.0)
                                     : angles::ToRadians(v);
}

int TeethFromRequest(const json& j, const std::string& key) {
  const double z = j.get<double>();
  if (!(z > 0.0) || z != std::floor(z) || z > 1e6)
    throw std::runtime_error(key + " is a tooth count, a whole number above "
                                   "zero");
  return static_cast<int>(z);
}

// The mates inside every flexible placement, by path, as solve_assembly
// reports them (v129): how many of its occurrences move and how many fold
// into it, and every one of its mates with a status.
std::vector<FlexibleRow> FlexibleRowsOf(ui::AppState& state,
                                        const assembly::SolveReport& rep) {
  std::vector<FlexibleRow> rows;
  for (const Occurrence& F : state.assembly->GetOccurrences()) {
    if (!F.flexible)
      continue;
    const AssemblyDocument* sub = ui::AssemblyDocById(state, F.partId);
    FlexibleRow& row = rows.emplace_back();
    row.occurrence = F.id;
    row.name = F.name;
    row.configuration_id = F.configurationId;
    std::string unitError;
    for (const assembly::SolveReport::InnerMate& im : rep.innerMates)
      if (im.occurrence == F.id && im.mate == 0)
        unitError = im.error;
    if (!unitError.empty() || sub == nullptr) {
      row.error =
          unitError.empty() ? "its sub-assembly is not loaded" : unitError;
      continue;
    }
    // Per path, as the top level reports its own: what the mates determine
    // (moving) against what stays where the sub-assembly put it.
    for (const auto& [root, k] : rep.lifted)
      if (root == F.id) {
        if (!row.lifted)
          row.lifted.emplace();
        row.lifted->push_back(k);
      }
    row.placed_by_mates = F.innerPoses.size();
    row.placed_by_transform =
        sub->GetOccurrences().size() - F.innerPoses.size();
    std::vector<FlexibleMateRow>& mates = row.mates.emplace();
    for (const Mate& m : sub->GetMates()) {
      if (sub->MateSuppressedIn(F.configurationId, m.id))
        continue;
      FlexibleMateRow& mj = mates.emplace_back();
      mj.path = {F.id};
      mj.id = m.id;
      mj.name = m.name;
      mj.status = "satisfied";
      for (const assembly::SolveReport::InnerMate& im : rep.innerMates)
        if (im.occurrence == F.id && im.mate == m.id) {
          mj.status = !im.error.empty() ? "error" : "redundant";
          if (!im.error.empty())
            mj.error = im.error;
          if (im.residualMm > 0.0)
            mj.residual_mm = im.residualMm;
        }
      if (const InnerMateDof* d = F.FindInnerMateDof(m.id)) {
        if (assembly::MateHasDof(m.type, MateDof::Rotation))
          mj.rotation_deg = angles::ToDegrees(d->rotation);
        if (assembly::MateHasDof(m.type, MateDof::Offset))
          mj.offset = d->offset.value;
      }
    }
  }
  return rows;
}

// The row of one flexible placement, for the occurrence edits that answer
// it in their `solve`: its mates that are not satisfied, and a count of
// those that are.
std::optional<FlexibleRow> FlexibleRowOf(ui::AppState& state,
                                         const assembly::SolveReport& rep,
                                         uint64_t occurrence) {
  std::optional<FlexibleRow> found;
  for (FlexibleRow& row : FlexibleRowsOf(state, rep))
    if (row.occurrence == occurrence)
      found = std::move(row);
  if (found && found->mates) {
    const size_t all = found->mates->size();
    std::erase_if(*found->mates, [](const FlexibleMateRow& m) {
      return m.status == "satisfied";
    });
    found->satisfied_mates = all - found->mates->size();
  }
  return found;
}

std::vector<SolveErrorRow>
SolveErrorRowsOf(const std::vector<assembly::SolveError>& errors) {
  std::vector<SolveErrorRow> out;
  for (const assembly::SolveError& e : errors) {
    SolveErrorRow& row = out.emplace_back();
    row.kind = e.kind == InnerError::Kind::Mate       ? "mate"
               : e.kind == InnerError::Kind::Relation ? "relation"
                                                      : "placement";
    row.id = e.id;
    row.name = e.name;
    row.error = e.error;
    if (!e.path.empty())
      row.path = e.path;
  }
  return out;
}

nlohmann::json SolveErrorsJson(const ui::AppState& state) {
  if (!state.assembly)
    return nullptr;
  const std::vector<assembly::SolveError> errors =
      assembly::SolveErrorsOf(*state.assembly);
  if (errors.empty())
    return nullptr;
  nlohmann::json out = nlohmann::json::array();
  for (const SolveErrorRow& row : SolveErrorRowsOf(errors))
    out.push_back(Answer(row));
  return out;
}

namespace {

// The `name` a call placing a standard part may give the occurrence it
// places: read and checked before anything is placed, so a refused name
// changes nothing. nullopt when none was given (the designation stays the
// name).
std::optional<std::string> PlacedName(const RpcParams& p) {
  if (!p.contains("name"))
    return std::nullopt;
  const json& n = p.at("name");
  if (!n.is_string() || n.get<std::string>().empty())
    throw std::runtime_error(
        "name is the occurrence's name, a non-empty string, not " + n.dump());
  return n.get<std::string>();
}

// A screw's `property_class` (docs/parts/README.md#what-a-bolt-carries), read
// and checked against the class table before anything is placed: an unknown one
// is refused naming those there are. Whether its standard covers the size
// is the placement's to refuse, once the size is known. Empty: none.
std::string ClassParam(const RpcParams& p) {
  if (!p.contains("property_class"))
    return {};
  const json& c = p.at("property_class");
  if (!c.is_string() || !parts::IsKnownClass(c.get<std::string>()))
    throw std::runtime_error("property_class " + c.dump() +
                             " is not a property class this build knows; "
                             "it knows " +
                             parts::KnownClasses());
  return c.get<std::string>();
}

// set_fastener_preload's tightening, read and checked as the file's is
// (DocumentIO::TighteningFromJson); none for `clear`.
std::optional<BoltTightening> TighteningParam(const RpcParams& p) {
  const bool clear = p.value("clear", false);
  json stated = json::object();
  for (const char* key : {"preload_n", "torque_n_m", "friction"})
    if (p.contains(key))
      stated[key] = p.at(key);
  if (clear && !stated.empty())
    throw std::runtime_error(
        "set_fastener_preload: `clear` removes the tightening, and states "
        "none -- not beside " +
        stated.dump());
  if (clear)
    return std::nullopt;
  if (stated.empty())
    throw std::runtime_error(
        "set_fastener_preload states preload_n, or torque_n_m with "
        "friction; or clear: true to remove what is stated");
  return DocumentIO::TighteningFromJson(stated, "set_fastener_preload");
}

// check_fasteners' `loads` (docs/parts/README.md#what-a-bolt-carries):
// [{screws | group: [ids or names], axial_n?, shear_n?}], every key and
// every screw checked before anything is judged.
ui::BoltLoadsRequest BoltLoadsParam(ui::AppState& state, const json& loads) {
  ui::BoltLoadsRequest req;
  if (loads.is_object()) {
    // From a solved assembly study (docs/parts/README.md#loads-from-a-study).
    for (auto it = loads.begin(); it != loads.end(); ++it)
      if (it.key() != "study" && it.key() != "case")
        throw std::runtime_error("loads from a study are {study, case?}; "
                                 "there is no key '" +
                                 it.key() + "'");
    if (!loads.contains("study") || !loads.at("study").is_number_unsigned())
      throw std::runtime_error("loads from a study name it: {study: its id, "
                               "case?: a load case's name or index}");
    ui::StudyBoltLoads sl;
    sl.study = loads.at("study").get<uint64_t>();
    if (loads.contains("case")) {
      const json& c = loads.at("case");
      if (c.is_string())
        sl.loadCase = c.get<std::string>();
      else if (c.is_number_unsigned())
        sl.caseIndex = c.get<size_t>();
      else
        throw std::runtime_error("a load case is its name or its index, not " +
                                 c.dump());
    }
    req.study = sl;
    return req;
  }
  if (!loads.is_array() || loads.empty())
    throw std::runtime_error(
        "loads is a non-empty list of {screws | group, axial_n?, shear_n?}");
  for (const json& e : loads) {
    if (!e.is_object())
      throw std::runtime_error("a load is {screws | group, axial_n?, "
                               "shear_n?}, not " +
                               e.dump());
    for (auto it = e.begin(); it != e.end(); ++it)
      if (it.key() != "screws" && it.key() != "group" &&
          it.key() != "axial_n" && it.key() != "shear_n")
        throw std::runtime_error("a load has no key '" + it.key() +
                                 "' (accepted: screws, group, axial_n, "
                                 "shear_n)");
    if (e.contains("screws") == e.contains("group"))
      throw std::runtime_error(
          "a load names its screws as `screws` (each carries it) or as "
          "`group` (shared by count), one of the two: " +
          e.dump());
    ui::StatedBoltLoad load;
    load.group = e.contains("group");
    const json& list = e.at(load.group ? "group" : "screws");
    if (!list.is_array() || list.empty())
      throw std::runtime_error(std::string(load.group ? "group" : "screws") +
                               " is a non-empty list of screw occurrences");
    for (const json& oj : list) {
      const Occurrence* o = nullptr;
      if (oj.is_number_unsigned())
        o = state.assembly->FindById(oj.get<uint64_t>());
      else if (oj.is_string())
        o = UniqueNamed(
            state.assembly->GetOccurrences(), oj.get<std::string>(),
            "occurrence",
            [](const Occurrence& x) -> const std::string& { return x.name; },
            [](const Occurrence& x) { return x.id; });
      if (o == nullptr)
        throw std::runtime_error("a load's screw " + oj.dump() +
                                 " names nothing in this assembly. "
                                 "Occurrences: " +
                                 OccurrenceCandidates(*state.assembly));
      load.screws.push_back(o->id);
    }
    for (const char* key : {"axial_n", "shear_n"}) {
      if (!e.contains(key))
        continue;
      const json& v = e.at(key);
      if (!v.is_number() || v.get<double>() < 0.0)
        throw std::runtime_error(
            std::string(key) + " is a force of 0 or more, N, not " + v.dump());
      (std::string(key) == "axial_n" ? load.axialN : load.shearN) =
          v.get<double>();
    }
    if (!e.contains("axial_n") && !e.contains("shear_n"))
      throw std::runtime_error("a load states axial_n, shear_n or both: " +
                               e.dump());
    req.stated.push_back(std::move(load));
  }
  return req;
}

std::vector<BoltAnswer> BoltAnswers(const ui::BoltLoadReport& rep) {
  std::vector<BoltAnswer> out;
  for (const ui::BoltCheck& b : rep.bolts) {
    BoltAnswer a;
    a.occurrence = b.occurrence;
    a.part = b.part;
    if (!b.propertyClass.empty())
      a.property_class = b.propertyClass;
    a.size = b.size;
    if (!b.why.empty())
      a.why = b.why;
    a.layers = b.layers;
    a.interfaces = b.interfaces;
    a.axial_n = b.axialN;
    a.plane_shear_n = b.planeShearN;
    a.preload_n = b.result.preloadN;
    a.preload_basis = b.result.preloadBasis;
    a.torque_n_m = b.result.torqueNm;
    a.proof_load_n = b.result.proofLoadN;
    a.joint_constant = b.result.jointConstant;
    if (b.result.grip > 0.0)
      a.grip_mm = b.result.grip;
    a.bolt_n = b.boltN;
    a.clamp_n = b.clampN;
    a.study_joint_constant = b.result.studyJointConstant;
    for (const parts::BoltRow& r : b.result.rows) {
      BoltRowAnswer row;
      row.check = r.check;
      row.verdict = r.verdict;
      row.value = r.value;
      row.limit = r.limit;
      if (!r.unit.empty())
        row.unit = r.unit;
      if (!r.bound.empty())
        row.bound = r.bound;
      row.rule = r.rule;
      if (!r.why.empty())
        row.why = r.why;
      if (!r.layer.empty())
        row.layer = r.layer;
      if (r.plane >= 0)
        row.plane = r.plane;
      if (!r.section.empty())
        row.section = r.section;
      a.rows.push_back(std::move(row));
    }
    out.push_back(std::move(a));
  }
  return out;
}

// Names an occurrence just placed (inside the call's own undo step).
void NamePlaced(ui::AppState& state, uint64_t id, const std::string& name) {
  if (id == 0)
    return;
  if (Occurrence* o = state.assembly->FindById(id))
    o->name = name;
}

// A fastener's companion, named for what it is to the joint: "<name> nut",
// "<name> washer", from the standard its part was made to.
std::string CompanionName(const std::string& name,
                          const std::string& designation) {
  for (const parts::Profile& prof : parts::AllProfiles())
    if (designation.rfind(prof.designation + " ", 0) == 0) {
      if (prof.kind == parts::Kind::Nut)
        return name + " nut";
      if (prof.kind == parts::Kind::Washer)
        return name + " washer";
    }
  return name + " " + designation;
}

} // namespace

namespace {
// What a contact relation's geometry filled (list_relations): in b's unit,
// degrees for a turning follower.
ContactTableRow ContactTableOf(const contact::Model& m) {
  const contact::Table& t = m.table;
  const double unit = m.turn ? angles::kDegPerRad : 1.0;
  ContactTableRow out;
  out.points = t.nodes.size();
  out.tolerance_mm = m.tolerance;
  (m.turn ? out.bound_deg : out.bound_mm) = t.bound * unit;
  const bool slide = m.slideA; // the driver's unit: mm, else degrees
  const double du = slide ? 1.0 : angles::kDegPerRad;
  for (const contact::Table::DropAt& d : t.drops) {
    ContactDrop& row = out.drops.emplace_back();
    (slide ? row.at_mm : row.at_deg) = d.a * du;
    (slide ? row.to_mm : row.to_deg) = d.aEnd * du;
    (m.turn ? row.height_deg : row.height_mm) = (d.from - d.to) * unit;
  }
  for (const auto& [a0, a1] : t.bridges)
    (slide ? out.bridges_mm : out.bridges_deg).push_back({a0 * du, a1 * du});
  if (!t.domain.periodic)
    (slide ? out.driver_range_mm : out.driver_range_deg) =
        std::array<double, 2>{t.domain.lo * du, t.domain.hi * du};
  if (m.grooved)
    (m.turn ? out.play_deg : out.play_mm) =
        std::array<double, 2>{m.playMin * unit, m.playMax * unit};
  if (m.barrel)
    out.barrel_radius_mm = m.z;
  if (m.roll) {
    out.roller_radius_mm = m.roll->radius;
    out.roll_per_turn_deg = angles::ToDegrees(m.roll->sense * m.roll->perTurn);
  }
  return out;
}

// A sum's or a table's inputs as add_relation takes them, beside its terms
// (docs/assemblies/relations.md#relations-with-two-inputs).
void TwoInputsRowOf(const Relation& r, RelationRow& j) {
  const RelationTerm& d = r.terms[2];
  const bool outTurns = d.dof == MateDof::Rotation;
  j.mate_b = d.mate;
  j.dof_b = DocumentIO::MateDofToString(d.dof);
  std::vector<RelationInputRow>& inputs = j.inputs.emplace();
  for (size_t k = 0; k < 2; k++) {
    const RelationTerm& t = r.terms[k];
    RelationInputRow& in = inputs.emplace_back();
    in.mate = t.mate;
    in.dof = DocumentIO::MateDofToString(t.dof);
    const bool turns = t.dof == MateDof::Rotation;
    if (r.kind == RelationKind::Sum) {
      const double c = t.coefficient;
      if (turns == outTurns)
        in.ratio = c;
      else if (turns)
        in.ratio_mm_per_deg = c * angles::ToRadians(1.0);
      else
        in.ratio_deg_per_mm = c / angles::ToRadians(1.0);
    } else {
      const std::vector<double>& g = k == 0 ? r.table2d.x : r.table2d.y;
      (turns ? in.grid_deg : in.grid_mm) = g;
      in.periodic = k == 0 ? r.table2d.periodicX : r.table2d.periodicY;
    }
  }
  if (r.kind == RelationKind::Sum) {
    // driven = cx x + cy y + phase, held as sum(c dof) = -phase.
    j.phase = -r.phase.value;
  } else {
    std::vector<std::vector<double>> rows;
    const size_t ny = r.table2d.y.size();
    for (size_t i = 0; i < r.table2d.x.size(); i++)
      rows.emplace_back(r.table2d.values.begin() + long(i * ny),
                        r.table2d.values.begin() + long((i + 1) * ny));
    (outTurns ? j.values_deg : j.values_mm) = std::move(rows);
  }
}

// The flexible placement a list's `path` names, and its sub-assembly
// (docs/assemblies/README.md#errors-inside-a-flexible-placement); nullopt
// for no path, refused naming why for one that names no flexible placement.
struct ListPath {
  const Occurrence* placement = nullptr;
  const AssemblyDocument* sub = nullptr;
};
std::optional<ListPath> ListPathOf(ui::AppState& state, const RpcParams& p) {
  if (!p.contains("path") || p.at("path").is_null())
    return std::nullopt;
  const json& pj = p.at("path");
  if (!pj.is_array() || pj.size() != 1 || !pj.at(0).is_number_unsigned())
    throw std::runtime_error(
        "path is one flexible placement, [occurrence id]: only one level of "
        "sub-assembly is flexible, not " +
        pj.dump());
  const uint64_t id = pj.at(0).get<uint64_t>();
  const Occurrence* F = state.assembly->FindById(id);
  if (F == nullptr)
    throw std::runtime_error("the path names occurrence " + std::to_string(id) +
                             ", which is not in this assembly. Occurrences: " +
                             OccurrenceCandidates(*state.assembly));
  if (!F->flexible)
    throw std::runtime_error(
        "'" + F->name +
        "' is not flexible, so nothing inside it is solved here; its own "
        "tab lists its sub-assembly's");
  const AssemblyDocument* sub = ui::AssemblyDocById(state, F->partId);
  if (sub == nullptr)
    throw std::runtime_error("the sub-assembly '" + F->name +
                             "' places is not loaded");
  return ListPath{F, sub};
}

// What the last solve left in error inside the placement, for one of its
// mates or relations; empty when none.
std::string InnerErrorOf(const Occurrence& F, InnerError::Kind kind,
                         uint64_t id) {
  for (const InnerError& e : F.innerErrors)
    if (e.kind == kind && e.id == id)
      return e.error;
  return {};
}

// A relation as list_relations lists it: the file's keys
// (DocumentIO::RelationToJson), the ratio in the unit it was stated in, and
// what the last solve said of it.
RelationRow RelationRowOf(const Relation& r) {
  RelationRow j;
  j.type = "Relation";
  j.id = r.id;
  j.name = r.name;
  j.kind = DocumentIO::RelationKindToString(r.kind);
  if (r.HasTerms()) {
    std::vector<RelationTermRow>& terms = j.terms.emplace();
    for (const RelationTerm& t : r.terms) {
      RelationTermRow& tj = terms.emplace_back();
      tj.mate = t.mate;
      tj.dof = DocumentIO::MateDofToString(t.dof);
      tj.coefficient = t.coefficient.value;
      tj.coefficient_expr = ExprTextOf(t.coefficient.expr);
      if (!t.path.empty())
        tj.path = t.path;
      if (t.teeth > 0)
        tj.teeth = t.teeth;
    }
    j.constant = r.phase.value;
    j.constant_expr = ExprTextOf(r.phase.expr);
    if (r.planetTeethSun > 0 && r.planetTeethRing > 0) {
      j.teeth_planet_sun = r.planetTeethSun;
      j.teeth_planet_ring = r.planetTeethRing;
    }
    if (r.TwoInputs() && r.terms.size() == 3)
      TwoInputsRowOf(r, j);
  } else {
    j.mate_a = r.mateA;
    j.mate_b = r.mateB;
    if (!r.mateAPath.empty())
      j.mate_a_path = r.mateAPath;
    if (!r.mateBPath.empty())
      j.mate_b_path = r.mateBPath;
    j.dof_a = DocumentIO::MateDofToString(r.dofA);
    j.dof_b = DocumentIO::MateDofToString(r.dofB);
    j.ratio = r.ratio.value;
    j.ratio_expr = ExprTextOf(r.ratio.expr);
    if (r.teethA > 0 && r.teethB > 0) {
      j.teeth_a = r.teethA;
      j.teeth_b = r.teethB;
    }
    if (r.internal)
      j.internal = true;
    if (r.threadPart || r.threadFeature) {
      j.thread_part = r.threadPart;
      j.thread_feature = r.threadFeature;
    }
    j.phase = r.phase.value;
    j.phase_expr = ExprTextOf(r.phase.expr);
    if (!r.lift.empty()) {
      std::vector<std::array<double, 2>>& lift = j.lift.emplace();
      for (const auto& [angle, mm] : r.lift)
        lift.push_back({angle, mm});
      bool bound = false;
      for (const auto& e : r.liftExpr)
        bound = bound || !e[0].empty() || !e[1].empty();
      if (bound && r.liftExpr.size() == r.lift.size())
        j.lift_expr = r.liftExpr;
    }
    if (r.kind == RelationKind::Intermittent) {
      const Relation::Intermittent& im = r.intermittent;
      j.step = im.step.value;
      j.step_expr = ExprTextOf(im.step.expr);
      j.period_deg = im.periodDeg.value;
      j.period_deg_expr = ExprTextOf(im.periodDeg.expr);
      j.start_deg = im.startDeg.value;
      j.start_deg_expr = ExprTextOf(im.startDeg.expr);
      j.duration_deg = im.durationDeg.value;
      j.duration_deg_expr = ExprTextOf(im.durationDeg.expr);
      j.motion = im.slots > 0        ? "geneva"
                 : !im.table.empty() ? "table"
                                     : "uniform";
      if (im.slots > 0)
        j.slots = im.slots;
      if (!im.table.empty()) {
        std::vector<std::array<double, 2>>& t = j.table.emplace();
        for (const auto& [f, st] : im.table)
          t.push_back({f, st});
      }
    }
    if (r.profilePart != 0 || r.profileFeature != 0)
      j.profile = RelationProfile{r.profilePart, r.profileFeature};
    if (r.kind == RelationKind::Contact) {
      if (r.camOccurrence != 0)
        j.cam = r.camOccurrence;
      if (r.followerOccurrence != 0)
        j.follower = r.followerOccurrence;
      if (r.camBody != 0)
        j.cam_body = r.camBody;
      if (r.followerBody != 0)
        j.follower_body = r.followerBody;
      j.toward = r.toward < 0 ? "negative" : "positive";
      if (r.rollerMate != 0) {
        j.roller = r.rollerMate;
        j.roller_phase_deg = angles::ToDegrees(r.rollerPhase);
      }
      if (r.grooved) {
        ContactGroove& g = j.groove.emplace();
        (r.dofA == MateDof::Offset ? g.a_mm : g.a_deg) =
            r.dofA == MateDof::Offset ? r.grooveA
                                      : angles::ToDegrees(r.grooveA);
        (r.dofB == MateDof::Offset ? g.b_mm : g.b_deg) =
            r.dofB == MateDof::Offset ? r.grooveB
                                      : angles::ToDegrees(r.grooveB);
      }
    }
    if (r.kind == RelationKind::Freewheel || r.kind == RelationKind::Click) {
      j.drives = DocumentIO::FreewheelDrivesToString(r.drives);
      j.lead = r.lead;
    }
    if (r.teeth > 0) {
      j.teeth = r.teeth;
      if (r.rideMate != 0)
        j.ride = RelationRide{r.rideAmount, r.rideMate,
                              DocumentIO::MateDofToString(r.rideDof)};
    }
    // The reply's ratio in the unit it was stated in, beside the solve's.
    if (r.kind == RelationKind::Linear && r.dofA != r.dofB) {
      if (r.dofA == MateDof::Rotation)
        j.ratio_mm_per_deg = r.ratio * angles::ToRadians(1.0);
      else
        j.ratio_deg_per_mm = r.ratio / angles::ToRadians(1.0);
    }
  }
  if (!r.error.empty())
    j.error = r.error;
  if (!r.held.empty()) // a member nothing drove, held where it stood
    j.held = r.held;
  if (r.kind == RelationKind::Contact && r.contactModel)
    j.contact = ContactTableOf(*r.contactModel);
  return j;
}

// add_relation's and set_relation's answer: the relation as list_relations
// lists it, without the contact table it fills.
RelationEdited RelationEditedOf(const Relation& r) {
  RelationEdited out;
  static_cast<RelationRow&>(out) = RelationRowOf(r);
  out.contact.reset();
  return out;
}
} // namespace

namespace {
// A literal of an assembly as check_literals and extract_variables answer
// it: its owner where a part's says the feature.
remote::LiteralRow AssemblyLiteralRow(const literals::LiteralFinding& f) {
  remote::LiteralRow row;
  row.feature = f.feature;
  row.feature_id = 0;
  row.field = f.field.path;
  row.label = f.field.label;
  row.quantity = literals::QuantityName(f.field.quantity);
  row.value = f.field.value;
  row.variables = f.variables;
  return row;
}

// The assembly check_literals / extract_variables means: `part` naming one,
// or the active tab when `part` is not given. Null for a part.
AssemblyDocument* LiteralsAssembly(ui::AppState& state, const RpcParams& p,
                                   std::string* name) {
  size_t slot = static_cast<size_t>(state.activePart);
  if (p.contains("part"))
    slot = ResolveSlotIndex(state, p.at("part"));
  if (slot >= state.parts.size() ||
      state.parts[slot].kind != ui::DocKind::Assembly)
    return nullptr;
  *name = state.parts[slot].name;
  return ui::SlotAssembly(state, slot);
}
} // namespace

namespace {
// Joints and the attachment check (docs/assemblies/README.md
// #joints-and-attachment).
glm::dvec3 ParseVec3(const json& v, const std::string& label,
                     bool nonZero = false) {
  if (!v.is_array() || v.size() != 3)
    throw std::runtime_error(label + " must be [x, y, z]");
  glm::dvec3 out;
  for (int i = 0; i < 3; i++) {
    if (!v[i].is_number())
      throw std::runtime_error(label + " must hold numbers [x, y, z]");
    out[i] = v[i].get<double>();
    if (!std::isfinite(out[i]))
      throw std::runtime_error(label + " holds a number that is not finite");
  }
  if (nonZero && glm::length(out) < 1e-9)
    throw std::runtime_error(label + " must be a non-zero [dx, dy, dz] "
                                     "direction");
  return out;
}

struct ParsedJointSide {
  Connector conn;
  std::optional<glm::dvec3> atMm;
  std::optional<glm::dvec3> toward;
};

ParsedJointSide JointSideFrom(ui::AppState& state, const json& c,
                              const char* key) {
  const std::string side = std::string("add_mate `") + key + "` (a joint's)";
  if (!c.is_object())
    throw std::runtime_error(
        side + " is {occurrence: id|name, face?: {feature_id, element}, "
               "at_mm?: [x, y, z], toward?: [dx, dy, dz], inner_path?}");
  for (auto it = c.begin(); it != c.end(); ++it)
    if (it.key() != "occurrence" && it.key() != "face" &&
        it.key() != "inner_path" && it.key() != "at_mm" && it.key() != "toward")
      throw std::runtime_error(side + ": unknown key '" + it.key() +
                               "' (accepted: occurrence, face, at_mm, toward, "
                               "inner_path)");
  if (!c.contains("occurrence"))
    throw std::runtime_error(side + " needs `occurrence` (id or name — see "
                                    "list_occurrences)");
  const AssemblyDocument& a = *state.assembly;
  const Occurrence* o = nullptr;
  if (c.at("occurrence").is_number_unsigned())
    o = a.FindById(c.at("occurrence").get<uint64_t>());
  else if (c.at("occurrence").is_string())
    o = UniqueNamed(
        a.GetOccurrences(), c.at("occurrence").get<std::string>(), "occurrence",
        [](const Occurrence& x) -> const std::string& { return x.name; },
        [](const Occurrence& x) { return x.id; });
  if (o == nullptr)
    throw std::runtime_error(side + ": occurrence " +
                             c.at("occurrence").dump() +
                             " names nothing in this assembly. Occurrences: " +
                             OccurrenceCandidates(a));
  if (c.contains("face") && c.contains("at_mm"))
    throw std::runtime_error(side + ": pass `face` or `at_mm`, not both");
  if (c.contains("toward") && !c.contains("at_mm"))
    throw std::runtime_error(side + ": `toward` requires `at_mm`");
  // No face: the faces are found where the two parts touch.
  if (c.contains("face") &&
      (!c.at("face").is_object() || !c.at("face").contains("feature_id") ||
       !c.at("face").contains("element")))
    throw std::runtime_error(
        side + " `face` is {feature_id, element}: a joint joins two faces "
               "(list_elements names them; created_by in get_state is the "
               "feature id). Leave it out to join the parts where they touch");
  ParsedJointSide out;
  out.conn.occurrenceId = o->id;
  if (c.contains("face"))
    out.conn.anchor.face =
        ElementRef{c.at("face").at("feature_id").get<uint64_t>(),
                   c.at("face").at("element").get<std::string>()};
  if (c.contains("at_mm"))
    out.atMm = ParseVec3(c.at("at_mm"), side + " `at_mm`");
  if (c.contains("toward"))
    out.toward = ParseVec3(c.at("toward"), side + " `toward`", true);
  if (c.contains("inner_path"))
    out.conn.innerPath = c.at("inner_path").get<std::vector<uint64_t>>();
  if (o->refKind == OccurrenceRef::Assembly && out.conn.innerPath.empty())
    throw std::runtime_error(
        side + ": '" + o->name +
        "' is a sub-assembly, which has no faces of its own: add inner_path "
        "(the occurrence ids inside it down to the part whose face you "
        "mean)");
  return out;
}

std::vector<attach::LeafRef> LeafRefsForKey(const json& v, const char* caller,
                                            const char* key) {
  std::vector<attach::LeafRef> out;
  if (!v.is_array() || v.empty())
    throw std::runtime_error(std::string(caller) + " `" + key +
                             "` is a non-empty list of occurrence ids or "
                             "paths of names (\"Frame/Main hoop\")");
  for (const json& e : v) {
    attach::LeafRef r;
    if (e.is_number_unsigned() && e.get<uint64_t>() > 0)
      r.occurrence = e.get<uint64_t>();
    else if (e.is_string() && !e.get<std::string>().empty())
      r.path = e.get<std::string>();
    else
      throw std::runtime_error(std::string(caller) + " `" + key +
                               "`: an occurrence id or a path of names, not " +
                               e.dump());
    out.push_back(std::move(r));
  }
  return out;
}

std::vector<attach::LeafRef> LeafRefs(const RpcParams& p, const char* key) {
  if (!p.contains(key))
    return {};
  return LeafRefsForKey(p.at(key), "check_attachment", key);
}

} // namespace

namespace {
// A count by kind into the field of that name; a kind the struct does not
// name is a programming error, refused rather than dropped from the answer.
void CountMateKind(AttachmentMates& m, const std::string& kind, int n) {
  std::optional<int>* at = kind == "fastened"      ? &m.fastened
                           : kind == "revolute"    ? &m.revolute
                           : kind == "slider"      ? &m.slider
                           : kind == "cylindrical" ? &m.cylindrical
                           : kind == "planar"      ? &m.planar
                           : kind == "ball"        ? &m.ball
                                                   : nullptr;
  if (at == nullptr)
    throw std::logic_error("check_attachment: a mate of kind '" + kind +
                           "' has no field in AttachmentMates");
  *at = at->value_or(0) + n;
}

void CountCredited(AttachmentCredited& c, const std::string& kind) {
  std::optional<int>* at = kind == "weld"       ? &c.weld
                           : kind == "braze"    ? &c.braze
                           : kind == "bond"     ? &c.bond
                           : kind == "press"    ? &c.press
                           : kind == "clamp"    ? &c.clamp
                           : kind == "clip"     ? &c.clip
                           : kind == "fastener" ? &c.fastener
                           : kind == "seat"     ? &c.seat
                           : kind == "mate"     ? &c.mate
                           : kind == "route"    ? &c.route
                           : kind == "spring"   ? &c.spring
                                                : nullptr;
  if (at == nullptr)
    throw std::logic_error("check_attachment: a hold of kind '" + kind +
                           "' has no field in AttachmentCredited");
  *at = at->value_or(0) + 1;
}

AttachmentCheck AttachmentOf(const attach::Report& rep) {
  AttachmentCheck out;
  for (size_t g : rep.ground)
    out.ground.push_back(rep.paths[g]);
  size_t floatingCount = 0;
  for (size_t k = 0; k < rep.floating.size(); k++) {
    AttachmentPiece& piece = out.floating.emplace_back();
    piece.line = rep.pieceLines[k];
    for (size_t i : rep.floating[k]) {
      const attach::Has& h = rep.has.at(i);
      AttachmentPart& row = piece.parts.emplace_back();
      row.path = rep.paths[i];
      row.occurrence = rep.roots[i];
      row.line = h.line;
      for (const auto& [kind, n] : h.mates)
        CountMateKind(row.mates, kind, n);
      for (size_t j : h.touching)
        row.touching.push_back(rep.paths[j]);
      if (h.nearest) {
        row.nearest = rep.paths[*h.nearest];
        row.nearest_mm = h.nearestMm;
      }
      floatingCount++;
    }
  }
  for (const attach::Refusal& r : rep.refused) {
    AttachmentRefusal& row = out.refused.emplace_back();
    row.kind = r.kind;
    row.name = r.name;
    row.why = r.why;
    if (r.id != 0)
      row.id = r.id;
    row.gap_mm = r.gapMm;
  }
  for (const attach::Edge& e : rep.edges)
    CountCredited(out.credited, e.kind);
  const attach::Work& w = rep.work;
  out.ok = rep.Ok();
  out.checked = rep.checked;
  out.held = rep.checked - floatingCount;
  out.hidden = rep.hidden;
  out.limited = rep.limited;
  out.work = AttachmentWork{w.explored, w.joints,     w.screws, w.seatPairs,
                            w.mates,    w.exactPairs, w.reused};
  return out;
}
} // namespace

json AttachmentJson(const attach::Report& rep) {
  return Answer(AttachmentOf(rep));
}

namespace {

AsmElementRef FaceRefOf(const ElementRef& f) {
  return AsmElementRef{f.featureId, f.name};
}

// The mates the last solve left errored, and the joints it found held
// apart: what a mutating call answers about the assembly it changed.
void SolveNews(const AssemblyDocument& a, int errored, MateAdded& out) {
  out.errored_mates = errored;
  if (errored > 0) {
    std::vector<MateProblem>& list = out.errored.emplace();
    for (const Mate& mm : a.GetMates())
      if (MateErrored(mm))
        list.push_back(MateProblem{mm.id, mm.name, mm.error});
  }
  std::vector<MateProblem> apart;
  for (const Mate& mm : a.GetMates())
    if (mm.hold == HoldState::HeldApart)
      apart.push_back(MateProblem{mm.id, mm.name, mm.error});
  if (!apart.empty())
    out.held_apart = std::move(apart);
}

// The answer for a mate just added: the mate, without a status.
MateAdded MateAddedOf(const Mate& m) {
  const MateFields f = MateFieldsOf(m);
  MateAdded out;
  out.a = f.a;
  out.b = f.b;
  out.flipped = f.flipped;
  out.id = f.id;
  out.name = f.name;
  out.offset = f.offset;
  out.rotation = f.rotation;
  out.rotation_deg = f.rotation_deg;
  out.type = f.type;
  out.held = f.held;
  out.error = f.error;
  out.residual_mm = f.residual_mm;
  out.dx = f.dx;
  out.dy = f.dy;
  out.ball_rotation = f.ball_rotation;
  out.suppressed = f.suppressed;
  out.limits = f.limits;
  out.rotation_deg_expr = f.rotation_deg_expr;
  out.offset_expr = f.offset_expr;
  out.dx_expr = f.dx_expr;
  out.dy_expr = f.dy_expr;
  out.joint = f.joint;
  out.holes = f.holes;
  out.misaligned_mm = f.misaligned_mm;
  out.bolted = f.bolted;
  return out;
}

struct ParsedJointSet {
  Mate templateMate;
  std::vector<attach::LeafRef> a, b;
  bool all = false;
  bool perBody = false;
  bool dryRun = false;
};

void CheckJointIncompatibleParams(const RpcParams& p) {
  for (const char* key : {"rotation_deg",
                          "offset",
                          "dx",
                          "dy",
                          "ball_rotation",
                          "flipped",
                          "rotation_range_deg",
                          "offset_range_mm",
                          "dx_range_mm",
                          "dy_range_mm",
                          "cone_deg",
                          "rotation_deg_expr",
                          "offset_expr",
                          "dx_expr",
                          "dy_expr",
                          "rotation_range_deg_expr",
                          "offset_range_mm_expr",
                          "dx_range_mm_expr",
                          "dy_range_mm_expr",
                          "cone_deg_expr"})
    if (p.contains(key))
      throw std::runtime_error(
          std::string("add_mate {joint}: `") + key +
          "` is not taken with a joint -- its pose is read off where the "
          "parts stand (derive: pose), so adding it moves nothing");
  if (p.contains("derive") &&
      !(p.at("derive").is_string() && p.at("derive") == "pose"))
    throw std::runtime_error("add_mate {joint}: a joint's pose is read off "
                             "where the parts stand (derive: 'pose', the "
                             "default); got derive " +
                             p.at("derive").dump());
  if (p.contains("all") && !p.at("all").is_boolean())
    throw std::runtime_error("add_mate `all` is true or false");
  if (p.contains("per_body") && !p.at("per_body").is_boolean())
    throw std::runtime_error("add_mate `per_body` is true or false");
  if (p.contains("dry_run") && !p.at("dry_run").is_boolean())
    throw std::runtime_error("add_mate `dry_run` is true or false");
  if (p.contains("name") && !p.at("name").is_string())
    throw std::runtime_error("add_mate `name` is a string");
}

Mate JointTemplateFrom(const RpcParams& p) {
  Mate asked;
  asked.joint = DocumentIO::MateJointFromJson(p.at("joint"));
  asked.type =
      DocumentIO::MateTypeNamed(p.value("type", std::string("fastened")));
  asked.name = p.value("name", std::string{});
  if (asked.name.empty()) {
    asked.name = DocumentIO::JointKindToString(asked.joint->kind);
    asked.name[0] = static_cast<char>(std::toupper(asked.name[0]));
  }
  if (asked.type != MateType::Fastened &&
      (asked.joint->kind == JointKind::Weld ||
       asked.joint->kind == JointKind::Braze ||
       asked.joint->kind == JointKind::Bond))
    throw std::runtime_error(
        std::string("a ") + DocumentIO::JointKindToString(asked.joint->kind) +
        " does not move: its mate is fastened (a press fit or a clip may "
        "turn or slide)");
  return asked;
}

ParsedJointSet ParseJointSet(const RpcParams& p) {
  CheckJointIncompatibleParams(p);
  if (p.contains("b") && !p.at("b").is_array())
    throw std::runtime_error(
        "add_mate {joint} with a list on `a`: `b` must also be a list of "
        "occurrence ids or paths of names (or omit `b` to join `a` with "
        "itself)");
  ParsedJointSet out;
  out.templateMate = JointTemplateFrom(p);
  out.a = LeafRefsForKey(p.at("a"), "add_mate {joint}", "a");
  if (p.contains("b"))
    out.b = LeafRefsForKey(p.at("b"), "add_mate {joint}", "b");
  out.all = p.value("all", false);
  out.perBody = p.value("per_body", false);
  out.dryRun = p.value("dry_run", false);
  return out;
}

MateAdded BuildJointSetAnswer(ui::AppState& state, const attach::JoinPlan& plan,
                              const std::map<uint64_t, std::string>* asmNames,
                              const Mate& templateMate, bool all, bool dryRun,
                              bool bOmitted) {
  if (!dryRun) {
    if (const std::string sameWhy =
            ui::SamePlacementSetRefusal(state, plan.samePlacement, asmNames);
        !sameWhy.empty())
      throw std::runtime_error("add_mate {joint}: " + sameWhy);
    if (bOmitted && plan.work.pairs == 0 && plan.samePlacement.empty())
      throw std::runtime_error(
          "add_mate {joint}: joining a set with itself needs at least two "
          "parts (or pass `b`)");
  }
  std::vector<uint64_t> ids;
  if (!dryRun && (!plan.mates.empty() || (all && !plan.alike.empty()))) {
    std::string why;
    ids = ui::AddJointsFromPlan(state, templateMate, plan, all, &why);
    if (ids.empty() && !why.empty())
      throw std::runtime_error("add_mate {joint}: " + why);
  }
  MateAdded out;
  out.kind = DocumentIO::JointKindToString(templateMate.joint->kind);
  if (dryRun)
    out.dry_run = true;
  std::vector<JointSetMate>& matesOut = out.mates.emplace();
  size_t idAt = 0;
  for (const attach::JoinPlanMate& jm : plan.mates) {
    JointSetMate row;
    if (!dryRun && idAt < ids.size())
      row.id = ids[idAt++];
    row.a = jm.pathA;
    row.b = jm.pathB;
    row.face_a = FaceRefOf(jm.pair.a);
    row.face_b = FaceRefOf(jm.pair.b);
    row.gap_mm = jm.pair.gapMm;
    row.contact_mm2 = jm.pair.contactMm2;
    matesOut.push_back(std::move(row));
  }
  if (all) {
    for (const attach::JoinPlanAlike& al : plan.alike) {
      for (const attach::Touching::Pair& pr : al.pairs) {
        JointSetMate row;
        if (!dryRun && idAt < ids.size())
          row.id = ids[idAt++];
        row.a = al.pathA;
        row.b = al.pathB;
        row.face_a = FaceRefOf(pr.a);
        row.face_b = FaceRefOf(pr.b);
        row.gap_mm = pr.gapMm;
        row.contact_mm2 = pr.contactMm2;
        matesOut.push_back(std::move(row));
      }
    }
  }
  std::vector<JointSetApart>& apartOut = out.apart.emplace();
  for (const attach::JoinPlanApart& ap : plan.apart) {
    JointSetApart row;
    row.path = ap.path;
    row.body = ap.body;
    row.body_feature_id = ap.bodyFeatureId;
    row.nearest = ap.nearestPath;
    row.gap_mm = ap.gapMm;
    apartOut.push_back(std::move(row));
  }
  std::vector<JointSetAlike>& alikeOut = out.alike.emplace();
  if (!all) {
    for (const attach::JoinPlanAlike& al : plan.alike) {
      JointSetAlike row;
      row.a = al.pathA;
      row.b = al.pathB;
      for (const attach::Touching::Pair& pr : al.pairs)
        row.pairs.push_back(JointSetAlikePair{FaceRefOf(pr.a), FaceRefOf(pr.b),
                                              pr.gapMm, pr.contactMm2});
      alikeOut.push_back(std::move(row));
    }
  }
  if (dryRun && !plan.samePlacement.empty()) {
    std::vector<JointSetSamePlacement>& sameOut = out.same_placement.emplace();
    const auto docName = [&](const attach::JoinPlanSamePlacement& sp) {
      if (asmNames != nullptr)
        if (const auto it = asmNames->find(sp.documentId);
            it != asmNames->end())
          return it->second;
      for (const ui::PartSlot& slot : state.parts)
        if (slot.id == sp.documentId && !slot.name.empty())
          return slot.name;
      return !sp.placementName.empty() ? sp.placementName
                                       : std::to_string(sp.documentId);
    };
    for (const attach::JoinPlanSamePlacement& sp : plan.samePlacement)
      sameOut.push_back(JointSetSamePlacement{sp.pathA, sp.pathB, docName(sp)});
  }
  out.work = JointSetWork{plan.work.pairs,       plan.work.afterBoxes,
                          plan.work.afterWithin, plan.work.touchingPairs,
                          plan.work.exactPairs,  plan.work.reused};
  if (!ids.empty() && state.assembly != nullptr) {
    const AssemblyDocument& a = *state.assembly;
    int errored = 0;
    for (const Mate& mm : a.GetMates())
      errored += MateErrored(mm) ? 1 : 0;
    SolveNews(a, errored, out);
  }
  return out;
}

MateAdded AddJointSetRpc(ui::AppState& state, const RpcParams& p) {
  const ParsedJointSet req = ParseJointSet(p);
  const attach::JoinPlan plan =
      attach::PlanJoinSets(*state.assembly, ui::FlattenActiveAssembly(state),
                           req.a, req.b, req.all, req.perBody);
  return BuildJointSetAnswer(state, plan, nullptr, req.templateMate, req.all,
                             req.dryRun, req.b.empty());
}

// add_mate {joint} (docs/assemblies/README.md#joints-and-attachment): a face
// on each side, or none to join where the parts touch; the pose read off
// where they stand. Everything is checked before the first mate is added.
MateAdded AddJointMateRpc(ui::AppState& state, const RpcParams& p) {
  if (!p.contains("a"))
    throw std::runtime_error(
        "add_mate {joint} needs `a` (a connector or a list of occurrence "
        "paths)");
  if (p.at("a").is_array())
    return AddJointSetRpc(state, p);
  CheckJointIncompatibleParams(p);
  if (p.contains("per_body") || p.contains("dry_run"))
    throw std::runtime_error(
        "add_mate `per_body` and `dry_run` go with joining sets (`a` as a "
        "list of occurrence paths)");
  if (!p.contains("b"))
    throw std::runtime_error("add_mate {joint} needs `a` and `b`");
  Mate asked = JointTemplateFrom(p);
  const ParsedJointSide sa = JointSideFrom(state, p.at("a"), "a");
  const ParsedJointSide sb = JointSideFrom(state, p.at("b"), "b");
  asked.a = sa.conn;
  asked.b = sb.conn;
  if (const std::string why = ui::SamePlacementRefusal(state, asked.a, asked.b);
      !why.empty())
    throw std::runtime_error("add_mate: " + why);
  ui::ResolveJointPointConnectors(state, asked, sa.atMm, sa.toward, sb.atMm,
                                  sb.toward, "add_mate {joint}");
  const bool all = p.value("all", false);
  std::vector<Mate> mates;
  std::vector<double> gaps;
  std::optional<attach::Touching::Pair> found;
  if (!asked.a.anchor.face.IsSet() || !asked.b.anchor.face.IsSet()) {
    const ui::TouchingPlan plan = ui::PlanJointWhereTouching(state, asked, all);
    if (plan.chosen.empty())
      throw std::runtime_error(
          "add_mate {joint}: " + plan.why +
          (plan.alike ? ". Name the face on one side (a: {occurrence, "
                        "face}), or pass all: true to join each pair"
                      : ""));
    for (const attach::Touching::Pair& pr : plan.chosen) {
      Mate m = asked;
      m.a.anchor.face = pr.a;
      m.b.anchor.face = pr.b;
      mates.push_back(std::move(m));
      gaps.push_back(pr.gapMm);
    }
    found = plan.chosen.front();
  } else {
    if (all)
      throw std::runtime_error("add_mate `all` joins every pair of faces "
                               "where the parts touch; with a face named on "
                               "each side there is one pair. Leave a face "
                               "out, or `all`");
    const attach::FaceGap g =
        attach::JointGap(asked, ui::FlattenActiveAssembly(state));
    if (!g.mm)
      throw std::runtime_error("add_mate {joint}: " + g.why);
    if (*g.mm > attach::kJointTouchMm)
      throw std::runtime_error(
          "add_mate {joint}: the two faces are " +
          std::format("{:.3f}", *g.mm) +
          " mm apart; a joint joins faces that touch (within " +
          std::format("{:.2f}", attach::kJointTouchMm) +
          " mm). Place the part on the face first, or name the face it is "
          "on");
    mates.push_back(asked);
    gaps.push_back(*g.mm);
  }
  for (const Mate& m : mates)
    DocumentIO::CheckJointMate(m);
  std::string why;
  const std::vector<uint64_t> ids = ui::AddJointMates(state, mates, &why);
  if (ids.empty())
    throw std::runtime_error("add_mate {joint}: " + why);
  const AssemblyDocument& a = *state.assembly;
  MateAdded out = MateAddedOf(*a.FindMateById(ids.front()));
  out.kind = DocumentIO::JointKindToString(asked.joint->kind);
  out.gap_mm = gaps.front();
  if (found)
    out.faces =
        JointFaces{FaceRefOf(found->a), FaceRefOf(found->b), found->contactMm2};
  if (all) {
    std::vector<JointMateMade>& joints = out.joints.emplace();
    for (size_t k = 0; k < ids.size(); k++)
      joints.push_back(JointMateMade{ids[k], gaps[k],
                                     FaceRefOf(mates[k].a.anchor.face),
                                     FaceRefOf(mates[k].b.anchor.face)});
  }
  int errored = 0;
  for (const Mate& mm : a.GetMates())
    errored += MateErrored(mm) ? 1 : 0;
  SolveNews(a, errored, out);
  if (const Mate* mm = a.FindMateById(ids.front()); mm && !mm->error.empty())
    out.error = mm->error;
  return out;
}

// A pattern mate's own keys (docs/assemblies/README.md#pattern-mates): the
// holes it pairs, and the worst one's distance when they do not line up.
template <class Out>
void PatternFieldsOf(ui::AppState& state, const Mate& m, Out& out) {
  if (m.bolted) // a fastener mate (docs/assemblies/README.md#fasteners)
    out.bolted = true;
  if (!assembly::IsPatternMate(m) || !state.assembly)
    return;
  if (const auto side = assembly::ResolveConnectorPattern(
          m.a, *state.assembly, ui::PartResolverFor(state),
          ui::AssemblyResolverFor(state)))
    out.holes = static_cast<int>(side->pattern->Holes().size());
  if (m.misalignedMm > 0.0)
    out.misaligned_mm = m.misalignedMm;
}

// Walk `o` down `innerPath` inside sub-assemblies to the leaf occurrence,
// refusing names that do not resolve or go deeper than a sub-assembly does.
const Occurrence& WalkInnerPath(ui::AppState& state, const Occurrence& o,
                                const std::vector<uint64_t>& innerPath,
                                const std::string& side) {
  const Occurrence* leaf = &o;
  if (!innerPath.empty()) {
    const AssemblyDocument* sub = ui::AssemblyDocById(state, o.partId);
    for (const uint64_t id : innerPath) {
      if (sub == nullptr)
        throw std::runtime_error(side + ": inner_path goes deeper than the "
                                        "sub-assembly does");
      leaf = sub->FindById(id);
      if (leaf == nullptr)
        throw std::runtime_error(side + ": inner_path names occurrence " +
                                 std::to_string(id) +
                                 ", which is not inside '" + o.name + "'");
      sub = leaf->refKind == OccurrenceRef::Assembly
                ? ui::AssemblyDocById(state, leaf->partId)
                : nullptr;
    }
  }
  return *leaf;
}

// The part a connector's leaf places: the occurrence's, or the one its
// inner path walks down to. Refused naming what is wrong with the path.
const Document* LeafPartOf(ui::AppState& state, const Occurrence& o,
                           const std::vector<uint64_t>& innerPath,
                           const std::string& side,
                           const char* kind = "hole patterns") {
  const Occurrence& leaf = WalkInnerPath(state, o, innerPath, side);
  if (leaf.refKind == OccurrenceRef::Assembly) {
    if (!innerPath.empty())
      throw std::runtime_error(
          side + ": inner_path ends at the sub-assembly '" + leaf.name +
          "', which has no " + kind + " of its own");
    throw std::runtime_error(side + ": '" + o.name +
                             "' is a sub-assembly, which has no " + kind +
                             " of its own: add inner_path down to the part "
                             "you mean");
  }
  const Document* part =
      ui::PartResolverFor(state)(leaf.partId, leaf.configurationId);
  if (part == nullptr)
    throw std::runtime_error(side + ": the part of '" + o.name +
                             "' is not loaded");
  return part;
}

// Compact summary of what a part offers to anchor a mate onto, so a refused
// set_mate connector error names what IS on the part.
std::string DescribeAvailableConnectors(const Document& part) {
  std::string anchors;
  std::string patterns;
  for (const auto& f : part.GetFeatures()) {
    if (datumframe::IsAnchor(*f)) {
      if (!anchors.empty())
        anchors += ", ";
      anchors += std::to_string(f->GetId()) + " (" + f->GetName() + ", " +
                 datumframe::KindLabel(*f) + ")";
    } else if (const auto* hp =
                   dynamic_cast<const HolePatternFeature*>(f.get())) {
      if (!patterns.empty())
        patterns += ", ";
      patterns += std::to_string(hp->GetId()) + " (" + hp->GetName() + ")";
    }
  }
  std::string bodies;
  int bodyCount = 0;
  for (const Body& b : part.GetBodies()) {
    if (++bodyCount > 4) {
      bodies += ", ...";
      break;
    }
    if (!bodies.empty())
      bodies += "; ";
    std::string faces;
    int faceShown = 0;
    for (const auto& [idx, name] : b.elementMap.names) {
      (void)idx;
      if (faceShown++ >= 5)
        break;
      if (!faces.empty())
        faces += ", ";
      faces += name;
    }
    if (static_cast<int>(b.elementMap.names.size()) > 5)
      faces += ", ...";
    std::string edges;
    int edgeShown = 0;
    for (const auto& [idx, name] : b.elementMap.edgeNames) {
      (void)idx;
      if (edgeShown++ >= 4)
        break;
      if (!edges.empty())
        edges += ", ";
      edges += name;
    }
    if (static_cast<int>(b.elementMap.edgeNames.size()) > 4)
      edges += ", ...";
    bodies +=
        "feature_id " + std::to_string(b.createdBy) + " (" + b.name + ", " +
        std::to_string(b.elementMap.names.size()) + " faces" +
        (faces.empty() ? "" : ": " + faces) +
        (edges.empty() ? ""
                       : "; " + std::to_string(b.elementMap.edgeNames.size()) +
                             " edges: " + edges) +
        ")";
  }
  std::string out =
      "frames/datums: " + (anchors.empty() ? std::string("none") : anchors);
  if (!patterns.empty())
    out += "; patterns: " + patterns;
  out += "; bodies: " + (bodies.empty() ? std::string("none") : bodies) +
         "; origin: true";
  return out;
}

// Parse and resolve a `set_mate` connector (`a` or `b`) before mutating the
// assembly, refusing unresolvable references with what the part actually has.
// `at_mm` (with optional `toward`) is parsed here and resolved right after both
// sides are known so a joint mate can use the other side for edge tie-breaks.
struct ParsedSetConnector {
  Connector conn;
  std::optional<glm::dvec3> atMm;
  std::optional<glm::dvec3> toward;
};

ParsedSetConnector ResolveConnectorForSetMate(ui::AppState& state,
                                              const json& c, const char* side,
                                              bool jointMate) {
  const std::string prefix = std::string("set_mate `") + side + "`";
  if (!c.is_object())
    throw std::runtime_error(
        prefix +
        ": connector must be {occurrence, origin|frame|face|at_mm|pattern}");
  readctx::RefuseUnknownKeys(c,
                             {"occurrence", "inner_path", "origin", "frame",
                              "face", "at_mm", "toward", "snap_edge",
                              "snap_edge2", "pattern"},
                             prefix + " connector");
  if (!c.contains("occurrence"))
    throw std::runtime_error(prefix +
                             ": connector needs 'occurrence' (id or name — see "
                             "list_occurrences)");
  const AssemblyDocument& asmDoc = *state.assembly;
  const Occurrence* o = nullptr;
  if (c.at("occurrence").is_number_unsigned())
    o = asmDoc.FindById(c.at("occurrence").get<uint64_t>());
  else if (c.at("occurrence").is_string())
    o = UniqueNamed(
        asmDoc.GetOccurrences(), c.at("occurrence").get<std::string>(),
        "occurrence",
        [](const Occurrence& x) -> const std::string& { return x.name; },
        [](const Occurrence& x) { return x.id; });
  if (o == nullptr)
    throw std::runtime_error(prefix + ": connector 'occurrence' " +
                             c.at("occurrence").dump() +
                             " names nothing in this assembly. Occurrences: " +
                             OccurrenceCandidates(asmDoc));
  if (ui::IsSpringPart(state, o->partId))
    throw std::runtime_error(
        prefix + ": '" + o->name + "' is " +
        // the live part: the spring writes it, not a configuration
        ui::SpringOwnerLabel(state, *ui::PartDocById(state, o->partId)) +
        "'s part, placed by its two ends: it takes no mate. Mate the parts "
        "it joins, or move an end with set_spring");
  if (ui::IsRoutePart(state, o->partId))
    throw std::runtime_error(
        prefix + ": '" + o->name + "' is " +
        // the live part: its owner stamp is every configuration's
        ui::RouteOwnerLabel(state, *ui::PartDocById(state, o->partId)) +
        "'s part: a run is placed by the parts it passes, so it takes no "
        "mate. Mate those parts, or move a stop with set_route");
  ParsedSetConnector parsed;
  Connector& out = parsed.conn;
  out.occurrenceId = o->id;
  if (c.contains("inner_path") && !c.at("inner_path").is_null()) {
    if (!c.at("inner_path").is_array())
      throw std::runtime_error(prefix +
                               ": inner_path is a list of occurrence ids");
    for (const json& idj : c.at("inner_path")) {
      if (!idj.is_number_unsigned())
        throw std::runtime_error(prefix +
                                 ": inner_path is a list of occurrence ids");
      out.innerPath.push_back(idj.get<uint64_t>());
    }
  }
  if (c.contains("origin") && !c.at("origin").is_boolean())
    throw std::runtime_error(prefix + ": 'origin' must be true or false");
  const bool wantOrigin = c.value("origin", false);
  const bool hasFrame = c.contains("frame");
  const bool hasFace = c.contains("face");
  const bool hasAt = c.contains("at_mm");
  const bool hasPattern = c.contains("pattern");
  if (c.contains("toward") && !hasAt)
    throw std::runtime_error(prefix + ": 'toward' requires 'at_mm'");
  if ((c.contains("snap_edge") || c.contains("snap_edge2")) && !hasFace)
    throw std::runtime_error(prefix + ": snap_edge / snap_edge2 goes with "
                                      "'face'");
  const int kinds = (wantOrigin ? 1 : 0) + (hasFrame ? 1 : 0) +
                    (hasFace ? 1 : 0) + (hasAt ? 1 : 0) + (hasPattern ? 1 : 0);
  auto availableHint = [&]() -> std::string {
    const Occurrence& leaf = WalkInnerPath(state, *o, out.innerPath, prefix);
    if (leaf.refKind == OccurrenceRef::Assembly)
      return " ('" + leaf.name +
             "' is a sub-assembly: add inner_path to a part, or origin: true)";
    const Document* part =
        ui::PartResolverFor(state)(leaf.partId, leaf.configurationId);
    if (part == nullptr)
      return "";
    return "; available connectors on '" + o->name +
           "': " + DescribeAvailableConnectors(*part);
  };
  if (kinds != 1)
    throw std::runtime_error(
        prefix +
        ": connector needs one of 'frame: <id|name>', "
        "'origin: true', 'face: {feature_id, element}', 'at_mm: [x, y, z]', "
        "or 'pattern: <id|name>'" +
        availableHint());
  if (wantOrigin) {
    (void)WalkInnerPath(state, *o, out.innerPath, prefix);
    out.anchor.origin = true;
    return parsed;
  }
  if (hasAt) {
    (void)LeafPartOf(state, *o, out.innerPath, prefix, "faces");
    parsed.atMm = ParseVec3(c.at("at_mm"), prefix + " `at_mm`");
    if (c.contains("toward"))
      parsed.toward = ParseVec3(c.at("toward"), prefix + " `toward`", true);
    return parsed;
  }
  if (hasPattern) {
    const Document* part =
        LeafPartOf(state, *o, out.innerPath, prefix, "hole patterns");
    const json& pv = c.at("pattern");
    std::string there;
    const HolePatternFeature* hit = nullptr;
    int named = 0;
    for (const auto& f : part->GetFeatures()) {
      const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get());
      if (hp == nullptr)
        continue;
      there += (there.empty() ? "" : ", ") + std::to_string(hp->GetId()) +
               " (" + hp->GetName() + ")";
      if ((pv.is_number_unsigned() && pv.get<uint64_t>() == hp->GetId()) ||
          (pv.is_string() && pv.get<std::string>() == hp->GetName())) {
        hit = hp;
        named++;
      }
    }
    if (named > 1)
      throw std::runtime_error(
          prefix + ": " + pv.dump() +
          " names several hole patterns of its part; give the id: " + there);
    if (hit == nullptr)
      throw std::runtime_error(
          prefix + ": no hole pattern " + pv.dump() + " on '" + o->name +
          "'; available connectors: " + DescribeAvailableConnectors(*part));
    out.anchor.patternId = hit->GetId();
    std::string why;
    if (!assembly::ResolveConnectorPattern(
            out, asmDoc, ui::PartResolverFor(state),
            ui::AssemblyResolverFor(state), &why))
      throw std::runtime_error(prefix + ": " + why +
                               "; available connectors on '" + o->name +
                               "': " + DescribeAvailableConnectors(*part));
    return parsed;
  }
  const Document* part = LeafPartOf(state, *o, out.innerPath, prefix,
                                    hasFrame ? "frames" : "faces");
  if (hasFrame) {
    const json& fv = c.at("frame");
    if (!fv.is_number_unsigned() && !fv.is_string() && !fv.is_object())
      throw std::runtime_error(
          prefix +
          ": 'frame' is a Frame/DatumPlane/DatumAxis id or name, or "
          "{instance, name} (a Frame a Template instance publishes); "
          "available connectors on '" +
          o->name + "': " + DescribeAvailableConnectors(*part));
    std::string frames;
    const Feature* hit =
        datumframe::Find(*part, fv, frames, /*published=*/true);
    if (hit == nullptr)
      throw std::runtime_error(
          prefix + ": no Frame, DatumPlane or DatumAxis " + fv.dump() +
          " on '" + o->name +
          "'; available connectors: " + DescribeAvailableConnectors(*part));
    out.anchor.frameId = hit->GetId();
    std::string why;
    if (!assembly::ConnectorLocalFrame(out, asmDoc, ui::PartResolverFor(state),
                                       &why, ui::AssemblyResolverFor(state),
                                       false, nullptr, jointMate))
      throw std::runtime_error(prefix + ": " + why +
                               "; available connectors on '" + o->name +
                               "': " + DescribeAvailableConnectors(*part));
    return parsed;
  }
  auto parseRef = [&](const json& ej, const char* role) -> ElementRef {
    if (!ej.is_object() || !ej.contains("feature_id") ||
        !ej.contains("element") || !ej.at("feature_id").is_number_unsigned() ||
        ej.at("feature_id").get<uint64_t>() == 0 ||
        !ej.at("element").is_string() ||
        ej.at("element").get<std::string>().empty())
      throw std::runtime_error(
          prefix + ": '" + role +
          "' is {feature_id, element} (created_by in get_state and "
          "list_elements' element); available connectors on '" +
          o->name + "': " + DescribeAvailableConnectors(*part));
    readctx::RefuseUnknownKeys(ej, {"feature_id", "element", "fingerprint"},
                               prefix + " " + role);
    return {ej.at("feature_id").get<uint64_t>(),
            ej.at("element").get<std::string>()};
  };
  out.anchor.face = parseRef(c.at("face"), "face");
  if (c.contains("snap_edge"))
    out.anchor.snapEdge = parseRef(c.at("snap_edge"), "snap_edge");
  if (c.contains("snap_edge2")) {
    if (!out.anchor.snapEdge.IsSet())
      throw std::runtime_error(prefix + ": 'snap_edge2' requires 'snap_edge'");
    out.anchor.snapEdge2 = parseRef(c.at("snap_edge2"), "snap_edge2");
  }
  std::string why;
  if (!assembly::ConnectorLocalFrame(out, asmDoc, ui::PartResolverFor(state),
                                     &why, ui::AssemblyResolverFor(state),
                                     false, nullptr, jointMate))
    throw std::runtime_error(prefix + ": " + why +
                             "; available connectors on '" + o->name +
                             "': " + DescribeAvailableConnectors(*part));
  const Body* onBody = nullptr;
  for (const Body& b : part->GetBodies())
    if (b.createdBy == out.anchor.face.featureId) {
      onBody = &b;
      break;
    }
  if (onBody != nullptr) {
    if (out.anchor.snapEdge.IsSet() &&
        out.anchor.snapEdge.featureId != onBody->createdBy)
      throw std::runtime_error(prefix + ": snap_edge feature_id " +
                               std::to_string(out.anchor.snapEdge.featureId) +
                               " does not match the face body's feature_id " +
                               std::to_string(onBody->createdBy) +
                               "; available connectors on '" + o->name +
                               "': " + DescribeAvailableConnectors(*part));
    if (out.anchor.snapEdge2.IsSet() &&
        (out.anchor.snapEdge2.featureId != onBody->createdBy ||
         !onBody->elementMap.ResolveEdge(out.anchor.snapEdge2.name)))
      throw std::runtime_error(
          prefix + ": snap_edge2 '" + out.anchor.snapEdge2.name +
          "' (feature_id " + std::to_string(out.anchor.snapEdge2.featureId) +
          ") does not resolve on '" + o->name +
          "'; available connectors: " + DescribeAvailableConnectors(*part));
  }
  return parsed;
}

// One side of a pair of add_mate {patterns}: {occurrence: id|name,
// inner_path?, pattern: id|name}, its pattern resolved to an id here.
Connector PatternSideFrom(ui::AppState& state, const json& c,
                          const std::string& side) {
  if (!c.is_object())
    throw std::runtime_error(side + " is {occurrence: id|name, pattern: "
                                    "id|name, inner_path?}");
  for (auto it = c.begin(); it != c.end(); ++it)
    if (it.key() != "occurrence" && it.key() != "pattern" &&
        it.key() != "inner_path")
      throw std::runtime_error(side + ": unknown key '" + it.key() +
                               "' (accepted: occurrence, pattern, "
                               "inner_path)");
  if (!c.contains("occurrence") || !c.contains("pattern"))
    throw std::runtime_error(side + " needs `occurrence` (id or name -- see "
                                    "list_occurrences) and `pattern` (a "
                                    "HolePattern's id or name -- see "
                                    "list_patterns)");
  const AssemblyDocument& a = *state.assembly;
  const Occurrence* o = nullptr;
  if (c.at("occurrence").is_number_unsigned())
    o = a.FindById(c.at("occurrence").get<uint64_t>());
  else if (c.at("occurrence").is_string())
    o = UniqueNamed(
        a.GetOccurrences(), c.at("occurrence").get<std::string>(), "occurrence",
        [](const Occurrence& x) -> const std::string& { return x.name; },
        [](const Occurrence& x) { return x.id; });
  if (o == nullptr)
    throw std::runtime_error(side + ": occurrence " +
                             c.at("occurrence").dump() +
                             " names nothing in this assembly. Occurrences: " +
                             OccurrenceCandidates(a));
  Connector out;
  out.occurrenceId = o->id;
  if (c.contains("inner_path")) {
    if (!c.at("inner_path").is_array())
      throw std::runtime_error(side + ": inner_path is a list of occurrence "
                                      "ids");
    out.innerPath = c.at("inner_path").get<std::vector<uint64_t>>();
  }
  const Document* part = LeafPartOf(state, *o, out.innerPath, side);
  const json& pv = c.at("pattern");
  std::string there;
  const HolePatternFeature* hit = nullptr;
  int named = 0;
  for (const auto& f : part->GetFeatures()) {
    const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get());
    if (hp == nullptr)
      continue;
    there += (there.empty() ? "" : ", ") + std::to_string(hp->GetId()) + " (" +
             hp->GetName() + ")";
    if ((pv.is_number_unsigned() && pv.get<uint64_t>() == hp->GetId()) ||
        (pv.is_string() && pv.get<std::string>() == hp->GetName())) {
      hit = hp;
      named++;
    }
  }
  if (named > 1)
    throw std::runtime_error(side + ": " + pv.dump() +
                             " names several hole patterns of its part; give "
                             "the id: " +
                             there);
  if (hit == nullptr)
    throw std::runtime_error(
        side + ": no hole pattern " + pv.dump() + " on the part of '" +
        o->name + "'; there: " + (there.empty() ? std::string("none") : there));
  out.anchor.patternId = hit->GetId();
  return out;
}

// add_mate {patterns} (docs/assemblies/README.md#pattern-mates): one
// fastened, flipped mate of the two joint frames per pair, every refusal
// made before the first.
MateAdded AddPatternMateRpc(ui::AppState& state, const RpcParams& p) {
  for (const char* key : {"a",
                          "b",
                          "rotation_deg",
                          "dx",
                          "dy",
                          "ball_rotation",
                          "flipped",
                          "derive",
                          "joint",
                          "all",
                          "per_body",
                          "dry_run",
                          "rotation_range_deg",
                          "offset_range_mm",
                          "dx_range_mm",
                          "dy_range_mm",
                          "cone_deg",
                          "rotation_deg_expr",
                          "dx_expr",
                          "dy_expr",
                          "rotation_range_deg_expr",
                          "offset_range_mm_expr",
                          "dx_range_mm_expr",
                          "dy_range_mm_expr",
                          "cone_deg_expr"})
    if (p.contains(key))
      throw std::runtime_error(
          std::string("add_mate {patterns}: `") + key +
          "` is not taken with patterns -- a pattern mate is fastened and "
          "flipped, its two joint frames face to face with every hole on "
          "its hole; `offset` (a gasket or shim) is the one number it takes");
  if (p.contains("type") &&
      !(p.at("type").is_string() && p.at("type") == "fastened"))
    throw std::runtime_error("add_mate {patterns}: a pattern mate is "
                             "fastened; got type " +
                             p.at("type").dump());
  if (p.contains("name") && !p.at("name").is_string())
    throw std::runtime_error("add_mate `name` is a string");
  if (p.contains("replace_fastener_mates") &&
      !p.at("replace_fastener_mates").is_boolean())
    throw std::runtime_error("add_mate `replace_fastener_mates` is true or "
                             "false");
  const json& list = p.at("patterns");
  if (!list.is_array() || list.empty())
    throw std::runtime_error("add_mate `patterns` is a non-empty list of "
                             "pairs {a: {occurrence, pattern, inner_path?}, "
                             "b: {...}}");
  std::vector<ui::PatternPair> pairs;
  for (size_t k = 0; k < list.size(); k++) {
    const json& pr = list[k];
    const std::string at = "patterns[" + std::to_string(k) + "]";
    if (!pr.is_object() || !pr.contains("a") || !pr.contains("b"))
      throw std::runtime_error(at + " is {a: {occurrence, pattern, "
                                    "inner_path?}, b: {...}}");
    for (auto it = pr.begin(); it != pr.end(); ++it)
      if (it.key() != "a" && it.key() != "b")
        throw std::runtime_error(at + ": unknown key '" + it.key() +
                                 "' (accepted: a, b)");
    pairs.push_back({PatternSideFrom(state, pr.at("a"), at + ".a"),
                     PatternSideFrom(state, pr.at("b"), at + ".b")});
  }
  const ExprArgs ex(p, {"offset"}, state.projectSymbols);
  const double offset = ex.Params().value("offset", 0.0);
  const std::string offsetExpr = ex.Text("offset");
  const bool replace = p.value("replace_fastener_mates", false);
  const ui::PatternMatePlan plan =
      ui::PlanPatternMates(state, pairs, replace, offset);
  if (!plan.ok)
    throw std::runtime_error("add_mate {patterns}: " + plan.why);
  const std::vector<uint64_t> ids =
      ui::AddPatternMates(state, pairs, plan, p.value("name", std::string{}),
                          offset, offsetExpr, replace);
  if (ids.empty())
    throw std::runtime_error("add_mate {patterns}: nothing was added");
  const AssemblyDocument& a = *state.assembly;
  const Mate& first = *a.FindMateById(ids.front());
  MateAdded out = MateAddedOf(first);
  PatternFieldsOf(state, first, out);
  std::vector<PatternMateMade>& made = out.patterns.emplace();
  for (size_t k = 0; k < ids.size(); k++) {
    const Mate* mm = a.FindMateById(ids[k]);
    PatternMateMade row{ids[k], plan.holes[k], std::nullopt};
    if (mm != nullptr && !mm->error.empty())
      row.error = mm->error;
    made.push_back(std::move(row));
  }
  if (replace && !plan.conflicting.empty())
    out.replaced = plan.conflicting;
  int errored = 0;
  for (const Mate& mm : a.GetMates())
    errored += MateErrored(mm) ? 1 : 0;
  SolveNews(a, errored, out);
  if (!first.error.empty())
    out.error = first.error;
  return out;
}

// list_patterns (docs/assemblies/README.md#pattern-mates): every hole
// pattern the active assembly places, in its frame.
PatternList PatternListOf(ui::AppState& state, const RpcParams& p) {
  std::vector<uint64_t> only;
  if (p.contains("occurrences")) {
    const json& v = p.at("occurrences");
    if (!v.is_array())
      throw std::runtime_error("list_patterns `occurrences` is a list of "
                               "top-level occurrence ids or names");
    for (const json& e : v) {
      const Occurrence* o = nullptr;
      if (e.is_number_unsigned())
        o = state.assembly->FindById(e.get<uint64_t>());
      else if (e.is_string())
        o = UniqueNamed(
            state.assembly->GetOccurrences(), e.get<std::string>(),
            "occurrence",
            [](const Occurrence& x) -> const std::string& { return x.name; },
            [](const Occurrence& x) { return x.id; });
      if (o == nullptr)
        throw std::runtime_error("list_patterns: occurrence " + e.dump() +
                                 " names nothing in this assembly. "
                                 "Occurrences: " +
                                 OccurrenceCandidates(*state.assembly));
      only.push_back(o->id);
    }
  }
  const std::vector<ui::PlacedPattern> placed = ui::PlacedPatterns(state, only);
  // The screws placed, as lines: a hole has a fastener when one's axis runs
  // through its centre along the pattern's axis.
  const std::vector<ui::ScrewLine> screws = ui::PlacedScrewLines(state);
  const auto filled = [&](const glm::dvec3& at, const glm::dvec3& axis) {
    return ui::ScrewThrough(screws, at, axis) != nullptr;
  };
  PatternList out;
  for (const ui::PlacedPattern& pp : placed) {
    PlacedPatternRow row;
    row.path = pp.path;
    row.occurrence = pp.occurrence;
    if (!pp.innerPath.empty())
      row.inner_path = pp.innerPath;
    row.part = pp.partId;
    row.part_name = pp.partName;
    row.feature = pp.pattern->GetId();
    row.name = pp.pattern->GetName();
    for (const ui::PlacedPattern::Hole& h : pp.holes)
      row.holes.push_back(
          PlacedPatternHole{h.id, Xyz(h.world), filled(h.world, pp.axis)});
    row.axis = Xyz(pp.axis);
    if (!pp.pattern->thread.empty())
      row.thread = pp.pattern->thread;
    if (!pp.error.empty())
      row.error = pp.error;
    if (pp.pattern->copy && pp.pattern->sourcePart != 0) {
      PatternRef src;
      src.part = pp.pattern->sourcePart;
      src.part_name = pp.pattern->sourceName;
      src.pattern = pp.pattern->sourcePattern;
      if (const Document* sd = ui::PartDocById(state, src.part))
        if (const Feature* sf = sd->FindFeatureById(src.pattern))
          src.name = sf->GetName();
      row.source = std::move(src);
    }
    // Its copies, in every part of the project.
    std::vector<PatternRef> copies;
    for (const ui::PartSlot& slot : state.parts) {
      if (slot.kind != ui::DocKind::Part)
        continue;
      const Document* d = ui::PartDocById(state, slot.id);
      if (d == nullptr)
        continue;
      for (const auto& f : d->GetFeatures())
        if (const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get());
            hp != nullptr && hp->copy && hp->sourcePart == pp.partId &&
            hp->sourcePattern == pp.pattern->GetId())
          copies.push_back({slot.id, slot.name, hp->GetId(), hp->GetName()});
    }
    if (!copies.empty())
      row.copies = std::move(copies);
    for (const Mate& m : state.assembly->GetMates())
      if (assembly::IsPatternMate(m))
        for (const Connector* c : {&m.a, &m.b})
          if (c->occurrenceId == pp.occurrence &&
              c->innerPath == pp.innerPath &&
              c->anchor.patternId == pp.pattern->GetId())
            row.mate = m.id;
    out.patterns.push_back(std::move(row));
  }
  return out;
}

} // namespace

namespace {
// A check_attachment parked on its `attachment` job: answered when it lands.
class AttachmentWait : public Parking {
public:
  struct Run {
    bool done = false;
    json answer;
    std::string error;
  };
  explicit AttachmentWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams&, json& answer) override {
    if (!m_run->done)
      return Next::Wait;
    if (m_run->error == "cancelled")
      throw std::runtime_error(
          "check_attachment was cancelled (cancel_background_job): nothing "
          "was checked, and the marks the last check left stay");
    if (!m_run->error.empty())
      throw std::runtime_error(m_run->error);
    answer = std::move(m_run->answer);
    return Next::Answer;
  }

private:
  std::shared_ptr<Run> m_run;
};

// A join-sets call parked on its `join` job: answered when it lands.
class JoinSetsWait : public Parking {
public:
  struct Run {
    bool done = false;
    json answer;
    std::string error;
  };
  explicit JoinSetsWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams&, json& answer) override {
    if (!m_run->done)
      return Next::Wait;
    if (m_run->error == "cancelled")
      throw std::runtime_error(
          "add_mate {joint} was cancelled (cancel_background_job): nothing "
          "was joined");
    if (!m_run->error.empty())
      throw std::runtime_error(m_run->error);
    answer = std::move(m_run->answer);
    return Next::Answer;
  }

private:
  std::shared_ptr<Run> m_run;
};
} // namespace

namespace {
remote::SeatCheck SeatCheckOf(const json& checkSeat) {
  return ReadBackStrict<remote::SeatCheck>(checkSeat, "check_seat");
}
} // namespace

json readback::SeatCheck(const json& checkSeat) {
  return Answer(SeatCheckOf(checkSeat));
}

json readback::BearingOtherRing(const json& otherRing) {
  return Answer(ReadBackStrict<remote::BearingOtherRing>(
      otherRing, "fit_bearing other_ring"));
}

std::unique_ptr<Parking>
TryParkJoinSets(ui::AppState& state, const std::string& m, const RpcParams& p) {
  if (m != "add_mate" || !state.assembly || !p.contains("joint") ||
      p.at("joint").is_null() || p.contains("patterns") || !p.contains("a") ||
      !p.at("a").is_array())
    return nullptr;
  try {
    const ParsedJointSet req = ParseJointSet(p);
    if (!p.UnknownKeys().empty())
      return nullptr;
    ui::JoinSetsRun run =
        ui::PrepareActiveJoinSets(state, req.a, req.b, req.all, req.perBody);
    auto wait = std::make_shared<JoinSetsWait::Run>();
    ui::StartJoinSetsJob(
        state, std::move(run),
        [wait, tmpl = req.templateMate, all = req.all, dryRun = req.dryRun,
         bOmitted =
             req.b.empty()](ui::AppState& s, const attach::JoinPlan* plan,
                            const std::map<uint64_t, std::string>& asmNames,
                            const std::string& error) {
          if (plan == nullptr) {
            wait->error = error;
          } else {
            try {
              wait->answer = Answer(BuildJointSetAnswer(
                  s, *plan, &asmNames, tmpl, all, dryRun, bOmitted));
            } catch (const std::exception& e) {
              wait->error = e.what();
            }
          }
          wait->done = true;
        });
    return std::make_unique<JoinSetsWait>(std::move(wait));
  } catch (...) {
    return nullptr;
  }
}

// A display pose whose routes are to be solved: shown now, answered once
// they land (docs/assemblies/README.md#routes-at-a-display-pose).
static std::unique_ptr<Parking> TryParkDisplayPose(ui::AppState& state,
                                                   const std::string& m,
                                                   const RpcParams& p) {
  if (m != "set_display_pose" || !state.assembly || p.contains("clear") ||
      !p.contains("routes") || p.at("routes") != "solved")
    return nullptr;
  try {
    const ui::DisplayPoseRequest req = ReadDisplayPose(p);
    if (!p.UnknownKeys().empty())
      return nullptr; // refused by the server, against what was read
    return std::make_unique<DisplayPoseRoutesWait>(
        ui::SetDisplayPose(state, req));
  } catch (...) {
    return nullptr; // the handler refuses it, in its own words
  }
}

std::unique_ptr<Parking> ParkAssemblyRequest(ui::AppState& state,
                                             const std::string& m,
                                             const RpcParams& p) {
  if (std::unique_ptr<Parking> wait = TryParkJoinSets(state, m, p))
    return wait;
  if (std::unique_ptr<Parking> wait = TryParkDisplayPose(state, m, p))
    return wait;
  if (m != "check_attachment" || !state.assembly)
    return nullptr;
  try {
    // Read and prepared on the frame -- the references resolved, the
    // bodies copied -- so a refused check starts no job.
    const std::vector<attach::LeafRef> ground = LeafRefs(p, "ground");
    const std::vector<attach::LeafRef> only = LeafRefs(p, "occurrences");
    if (!p.UnknownKeys().empty())
      return nullptr; // refused by the server, against what was read
    ui::AttachmentRun run = ui::PrepareActiveAttachment(state, ground, only);
    auto wait = std::make_shared<AttachmentWait::Run>();
    ui::StartAttachmentJob(state, std::move(run),
                           [wait](ui::AppState&, const attach::Report* rep,
                                  const std::string& error) {
                             if (rep != nullptr)
                               wait->answer = Answer(AttachmentOf(*rep));
                             else
                               wait->error = error;
                             wait->done = true;
                           });
    return std::make_unique<AttachmentWait>(std::move(wait));
  } catch (...) {
    return nullptr; // the handler refuses it, in its own words
  }
}

namespace {

// --- mass items (docs/assemblies/README.md#mass-items) ---------------------

std::array<double, 3> Xyz3(const glm::dvec3& v) { return {v.x, v.y, v.z}; }

std::string ChainString(const std::vector<uint64_t>& chain) {
  std::string t;
  for (const uint64_t id : chain)
    t += (t.empty() ? "" : "/") + std::to_string(id);
  return t;
}

// The part document a chain names in `a`, or a refusal naming why not.
const Document* ItemPartAt(ui::AppState& state, const AssemblyDocument& a,
                           const std::vector<uint64_t>& chain,
                           const std::string& what) {
  std::string why;
  const Occurrence* occ = ui::OccurrenceAtChain(state, a, chain, &why);
  if (occ == nullptr)
    throw std::runtime_error(what + ": " + why);
  if (occ->refKind != OccurrenceRef::Part)
    throw std::runtime_error(what + ": occurrence " + ChainString(chain) +
                             " ('" + occ->name +
                             "') is a sub-assembly; an item rides on a part");
  const Document* part =
      ui::PartResolverFor(state)(occ->partId, occ->configurationId);
  if (part == nullptr)
    throw std::runtime_error(what + ": occurrence " + ChainString(chain) +
                             " ('" + occ->name + "') has no part loaded");
  return part;
}

glm::dvec3 ReadPosition(const nlohmann::json& v, const std::string& what) {
  if (!v.is_array() || v.size() != 3 ||
      !std::all_of(v.begin(), v.end(),
                   [](const nlohmann::json& e) { return e.is_number(); }))
    throw std::runtime_error(what + " is three numbers [x, y, z] in mm");
  return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

// Reads `p`'s fields onto `item`: every one given replaces the item's.
// Checks every reference before the caller changes anything.
void ReadMassItem(ui::AppState& state, const AssemblyDocument& a,
                  const RpcParams& p, MassItem& item) {
  // The name and the mass are the caller's to read: add_mass_item requires
  // them, set_mass_item does not.
  if (p.contains("basis") &&
      !MassBasisFromString(p.at("basis").get<std::string>(), item.basis))
    throw std::runtime_error("unknown basis '" +
                             p.at("basis").get<std::string>() +
                             "' (accepted: " + MassBasisList() + ")");
  if (p.contains("note"))
    item.note = p.at("note").get<std::string>();
  if (p.contains("at") && p.contains("spread_over"))
    throw std::runtime_error("an item is `at` a point or `spread_over` "
                             "occurrences, not both");
  if (p.contains("at")) {
    const nlohmann::json& at = p.at("at");
    if (!at.is_object())
      throw std::runtime_error("`at` is {position_mm} or {occurrence, "
                               "position_mm?, frame?}");
    for (auto it = at.begin(); it != at.end(); ++it)
      if (it.key() != "position_mm" && it.key() != "occurrence" &&
          it.key() != "frame")
        throw std::runtime_error("unknown `at` key '" + it.key() +
                                 "' (accepted: position_mm, occurrence, "
                                 "frame)");
    item.spreadOver.clear();
    item.occurrence.clear();
    item.frameId = 0;
    item.positionMm = glm::dvec3(0.0);
    if (at.contains("occurrence")) {
      item.place = MassItem::Place::On;
      item.occurrence =
          req::OccurrenceChain(at.at("occurrence"), "at.occurrence");
      const Document* part =
          ItemPartAt(state, a, item.occurrence, "at.occurrence");
      if (at.contains("frame")) {
        const nlohmann::json& f = at.at("frame");
        // By id, by a name one Frame has, or {instance, name}: a name two
        // share is refused, not read as the last of them
        // (docs/modeling/README.md#frames-and-datums-by-name).
        std::string listing;
        const FrameFeature* frame = nullptr;
        try {
          frame = dynamic_cast<const FrameFeature*>(
              datumframe::Find(*part, f, listing, /*published=*/true));
        } catch (const std::exception& e) {
          throw std::runtime_error("at.frame: " + std::string(e.what()));
        }
        std::string names;
        for (const Feature* ff : datumframe::Frames(*part))
          names += (names.empty() ? "" : ", ") +
                   datumframe::DisplayName(*part, ff->GetId());
        if (frame == nullptr)
          throw std::runtime_error(
              "at.frame: the part has no Frame " + f.dump() +
              (names.empty() ? std::string(" (it has none)")
                             : " (it has: " + names + ")"));
        item.frameId = frame->GetId();
      } else if (!at.contains("position_mm")) {
        throw std::runtime_error(
            "at.position_mm: where on the part (in its own frame), or "
            "at.frame; a position is never assumed");
      }
    } else {
      if (at.contains("frame"))
        throw std::runtime_error("at.frame is a Frame of a part: name the "
                                 "occurrence too");
      if (!at.contains("position_mm"))
        throw std::runtime_error("at.position_mm: where in the assembly; a "
                                 "position is never assumed");
      item.place = MassItem::Place::At;
    }
    if (at.contains("position_mm"))
      item.positionMm = ReadPosition(at.at("position_mm"), "at.position_mm");
  }
  if (p.contains("spread_over")) {
    const nlohmann::json& list = p.at("spread_over");
    if (!list.is_array() || list.empty())
      throw std::runtime_error("spread_over names at least one occurrence");
    item.place = MassItem::Place::Spread;
    item.occurrence.clear();
    item.frameId = 0;
    item.positionMm = glm::dvec3(0.0);
    item.spreadOver.clear();
    for (const nlohmann::json& v : list) {
      std::vector<uint64_t> chain = req::OccurrenceChain(v, "spread_over");
      std::string why;
      if (ui::OccurrenceAtChain(state, a, chain, &why) == nullptr)
        throw std::runtime_error("spread_over: " + why);
      if (std::find(item.spreadOver.begin(), item.spreadOver.end(), chain) !=
          item.spreadOver.end())
        throw std::runtime_error("spread_over names occurrence " +
                                 ChainString(chain) + " twice");
      item.spreadOver.push_back(std::move(chain));
    }
  }
  if (p.contains("inertia_g_mm2")) {
    const nlohmann::json& m = p.at("inertia_g_mm2");
    if (m.is_null()) {
      item.inertiaGmm2.reset();
    } else {
      if (!m.is_array() || m.size() != 3)
        throw std::runtime_error("inertia_g_mm2 is a 3x3 array (g mm^2)");
      glm::dmat3 I(0.0);
      for (int r = 0; r < 3; r++) {
        if (!m[r].is_array() || m[r].size() != 3)
          throw std::runtime_error("inertia_g_mm2 is a 3x3 array (g mm^2)");
        for (int c = 0; c < 3; c++)
          I[c][r] = m[r][c].get<double>();
      }
      item.inertiaGmm2 = I;
    }
  }
  if (const std::string why = MassItemRefusal(item); !why.empty())
    throw std::runtime_error(why);
}

MassItemDef MassItemDefOf(ui::AppState& state, const AssemblyDocument& a,
                          const MassItem& item) {
  MassItemDef d;
  d.id = item.id;
  d.name = item.name;
  d.mass_g = item.massG;
  d.basis = MassBasisName(item.basis);
  if (!item.note.empty())
    d.note = item.note;
  d.place = item.place == MassItem::Place::At   ? "at"
            : item.place == MassItem::Place::On ? "on"
                                                : "spread";
  if (item.place != MassItem::Place::Spread)
    d.position_mm = Xyz3(item.positionMm);
  if (item.place == MassItem::Place::On)
    d.occurrence = ChainString(item.occurrence);
  if (item.frameId != 0)
    d.frame = item.frameId;
  if (item.place == MassItem::Place::Spread) {
    std::vector<std::string> over;
    for (const auto& c : item.spreadOver)
      over.push_back(ChainString(c));
    d.spread_over = over;
  }
  if (item.inertiaGmm2) {
    std::array<std::array<double, 3>, 3> rows{};
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        rows[r][c] = (*item.inertiaGmm2)[c][r];
    d.inertia_g_mm2 = rows;
  }
  // Where it is now: the assembly's own placement of it.
  if (item.place == MassItem::Place::At) {
    d.world_mm = Xyz3(item.positionMm);
    return d;
  }
  const auto flat = assembly::Flatten(a, ui::PartResolverFor(state),
                                      ui::AssemblyResolverFor(state));
  if (!flat) {
    d.why = flat.error();
    return d;
  }
  if (item.place == MassItem::Place::Spread) {
    // The centre of what it is spread over, weighed.
    assembly::MassOptions none;
    none.items = false;
    const assembly::AssemblyMass am = assembly::MassProperties(
        a, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
        ui::LaidUpResolverFor(state), none);
    double g = 0.0;
    glm::dvec3 moment(0.0);
    for (const assembly::OccurrenceMass& om : am.occurrences)
      for (const auto& c : item.spreadOver)
        if (om.chain.size() >= c.size() &&
            std::equal(c.begin(), c.end(), om.chain.begin()) && om.massKnown) {
          g += om.massG;
          moment += om.massG * om.centerOfMass;
          break;
        }
    if (g > 0.0)
      d.world_mm = Xyz3(moment / g);
    else
      d.why = "what it is spread over weighs nothing here (hidden, or of "
              "unknown mass)";
    return d;
  }
  std::string why;
  if (const auto w = assembly::MassItemWorld(item, *flat, &why))
    d.world_mm = Xyz3(*w);
  else
    d.why = why;
  return d;
}

MassGroupsAnswer MassGroupsOf(ui::AppState& state, const AssemblyDocument& a) {
  MassGroupsAnswer out;
  for (const MassGroup& g : a.GetMassGroups()) {
    MassGroupDef& def = out.groups.emplace_back();
    def.id = g.id;
    def.name = g.name;
    for (const MassGroupMember& m : g.members) {
      MassGroupMemberDef& md = def.members.emplace_back();
      if (m.item != 0) {
        md.item = m.item;
        const MassItem* item = a.FindMassItemById(m.item);
        md.name = item ? item->name : "(gone)";
        continue;
      }
      md.occurrence = ChainString(m.occurrence);
      const Occurrence* occ =
          ui::OccurrenceAtChain(state, a, m.occurrence, nullptr);
      md.name = occ ? occ->name : "(gone)";
    }
  }
  return out;
}

AssemblyDocument& ActiveAssemblyFor(ui::AppState& state, const std::string& m) {
  if (!state.assembly)
    throw std::runtime_error(m + ": the active document is not an assembly "
                                 "-- switch tabs with set_active_part (see "
                                 "list_parts)");
  return *state.assembly;
}

} // namespace

std::optional<json> HandleAssemblyRpc(ui::AppState& state, const std::string& m,
                                      const RpcParams& p) {
  if (m == "set_display_pose") {
    // rpc-params: clear, mates, occurrences, spins
    return remote::Answer(SetDisplayPoseRpc(state, p));
  }
  // An assembly's literals, a part's being RemoteModeling's
  // (docs/variables/README.md#literals-that-should-be-expressions).
  std::string literalsName;
  if (m == "check_literals")
    if (AssemblyDocument* a = LiteralsAssembly(state, p, &literalsName)) {
      size_t checked = 0;
      remote::CheckLiteralsAnswer out;
      out.part = literalsName;
      for (const literals::LiteralFinding& f :
           ui::LintAssembly(state, *a, &checked))
        out.literals.push_back(AssemblyLiteralRow(f));
      out.checked.fields = checked;
      out.checked.placements = 0;
      return remote::Answer(out);
    }
  // A job's and a drawing's the same way, against the project's variables
  // (docs/cam/README.md#numbers-that-are-expressions).
  if (m == "check_literals") {
    size_t slot = static_cast<size_t>(state.activePart);
    if (p.contains("part"))
      slot = ResolveSlotIndex(state, p.at("part"));
    cam::JobDocument* job =
        slot < state.parts.size() && state.parts[slot].kind == ui::DocKind::Job
            ? ui::SlotJob(state, slot)
            : nullptr;
    DrawingDocument* dwg =
        slot < state.parts.size() &&
                state.parts[slot].kind == ui::DocKind::Drawing
            ? ui::SlotDrawing(state, slot)
            : nullptr;
    if (job != nullptr || dwg != nullptr) {
      size_t checked = 0;
      remote::CheckLiteralsAnswer out;
      out.part = state.parts[slot].name;
      for (const literals::LiteralFinding& f :
           job != nullptr ? ui::LintJob(state, *job, &checked)
                          : ui::LintDrawing(state, *dwg, &checked))
        out.literals.push_back(AssemblyLiteralRow(f));
      out.checked.fields = checked;
      out.checked.placements = 0;
      return remote::Answer(out);
    }
  }
  if (m == "extract_variables" && state.assembly && state.activePart >= 0 &&
      state.parts[static_cast<size_t>(state.activePart)].kind ==
          ui::DocKind::Assembly) {
    // rpc-params: apply, feature_ids, fields, merge_equal, prefix, reuse
    // rpc-params: scope
    if (p.contains("feature_ids"))
      throw std::runtime_error("extract_variables: an assembly has no "
                               "features; name its numbers by `fields` "
                               "(as check_literals gives them)");
    if (p.value("scope", std::string("project")) != "project")
      throw std::runtime_error("extract_variables: an assembly reads the "
                               "project's variables and has none of its "
                               "own, so scope is 'project'");
    literals::ExtractOptions options;
    if (p.contains("fields")) {
      const json& fields = p.at("fields");
      if (!fields.is_array())
        throw std::runtime_error("fields is an array of field paths "
                                 "(\"mates/0/offset\")");
      for (const json& f : fields)
        options.paths.push_back(f.get<std::string>());
    }
    options.prefix = p.value("prefix", std::string{});
    options.mergeEqual = p.value("merge_equal", false);
    options.reuse = p.value("reuse", false);
    const literals::ExtractPlan plan =
        ui::PlanExtractAssembly(state, *state.assembly, std::move(options));
    remote::ExtractVariablesAnswer out;
    out.applied = false;
    out.scope = "project";
    for (const literals::Proposal& pr : plan.proposals) {
      remote::ExtractedVariable var;
      var.name = pr.name;
      var.expression = pr.expression;
      var.value = pr.value;
      var.quantity = literals::QuantityName(pr.quantity);
      var.existing = pr.existing;
      for (const literals::Use& u : pr.uses) {
        remote::ExtractedUse use;
        use.feature_id = 0;
        use.feature = u.feature;
        use.field = u.field.path;
        use.label = u.field.label;
        use.expression = u.expression;
        var.uses.push_back(std::move(use));
      }
      out.variables.push_back(std::move(var));
    }
    // An assembly's left-alone literal always carries its value.
    for (const literals::LeftAlone& l : plan.leftAlone) {
      remote::LeftAloneRow row;
      row.feature_id = 0;
      row.feature = l.feature;
      row.field = l.path;
      row.label = l.label;
      row.reason = l.reason;
      row.value = l.value;
      out.left_alone.push_back(std::move(row));
    }
    if (!p.value("apply", false))
      return remote::Answer(out);
    if (const std::string why =
            ui::ApplyExtractAssembly(state, *state.assembly, plan);
        !why.empty())
      throw std::runtime_error("extract_variables: " + why);
    out.applied = !plan.proposals.empty();
    return remote::Answer(out);
  }
  if ((m == "check_literals" || m == "extract_variables") &&
      state.document == nullptr)
    throw std::runtime_error(m + " works on a part or an assembly: switch to "
                                 "one (set_active_part), or name one with "
                                 "`part`");
  if (m == "set_mass_groups") {
    AssemblyDocument& a = ActiveAssemblyFor(state, m);
    const json& list = p.at("groups");
    if (!list.is_array())
      throw std::runtime_error("groups is a list of {name, members}");
    std::vector<MassGroup> groups;
    for (const json& gj : list) {
      if (!gj.is_object())
        throw std::runtime_error("a mass group is {name, members}");
      for (auto it = gj.begin(); it != gj.end(); ++it)
        if (it.key() != "id" && it.key() != "name" && it.key() != "members")
          throw std::runtime_error("unknown mass group key '" + it.key() +
                                   "' (accepted: id, name, members)");
      MassGroup& g = groups.emplace_back();
      g.name = gj.value("name", std::string());
      // A group keeps its id by naming it (what a requirement reads); a
      // new one takes one, and so does one named like a group it replaces.
      if (gj.contains("id")) {
        g.id = gj.at("id").get<uint64_t>();
        if (a.FindMassGroupById(g.id) == nullptr)
          throw std::runtime_error("mass group id " + std::to_string(g.id) +
                                   " is not one of this assembly's "
                                   "(get_mass_groups)");
      } else {
        for (const MassGroup& old : a.GetMassGroups())
          if (old.name == g.name)
            g.id = old.id;
      }
      if (!gj.contains("members") || !gj.at("members").is_array())
        throw std::runtime_error("mass group '" + g.name +
                                 "': members is a list");
      for (const json& mj : gj.at("members")) {
        MassGroupMember mem;
        if (mj.is_object()) {
          for (auto it = mj.begin(); it != mj.end(); ++it)
            if (it.key() != "item")
              throw std::runtime_error("unknown mass group member key '" +
                                       it.key() + "' (accepted: item)");
          mem.item = mj.at("item").get<uint64_t>();
          if (a.FindMassItemById(mem.item) == nullptr)
            throw std::runtime_error(
                "mass group '" + g.name + "': " + std::to_string(mem.item) +
                " is not a mass item of this assembly (list_mass_items)");
        } else {
          mem.occurrence = req::OccurrenceChain(mj, "a mass group member");
          std::string why;
          if (ui::OccurrenceAtChain(state, a, mem.occurrence, &why) == nullptr)
            throw std::runtime_error("mass group '" + g.name + "': " + why);
        }
        g.members.push_back(std::move(mem));
      }
    }
    if (const std::string why = MassGroupsRefusal(groups); !why.empty())
      throw std::runtime_error(why);
    if (groups != a.GetMassGroups()) {
      ui::SnapshotAssembly(state);
      for (MassGroup& g : groups)
        if (g.id == 0)
          g.id = a.AllocateId();
      a.SetMassGroups(std::move(groups));
    }
    return remote::Answer(MassGroupsOf(state, a));
  }
  if (m == "get_mass_groups") {
    AssemblyDocument& a = ActiveAssemblyFor(state, m);
    return remote::Answer(MassGroupsOf(state, a));
  }
  if (m == "add_mass_item") {
    AssemblyDocument& a = ActiveAssemblyFor(state, m);
    MassItem item;
    item.name = p.at("name").get<std::string>();
    item.massG = p.at("mass_g").get<double>();
    if (!p.contains("at") && !p.contains("spread_over"))
      throw std::runtime_error(
          "add_mass_item: where it is -- at {position_mm} or {occurrence, "
          "position_mm?, frame?}, or spread_over [occurrences]; a mass "
          "with no place cannot move a centre, so none is assumed");
    ReadMassItem(state, a, p, item);
    ui::SnapshotAssembly(state);
    const uint64_t id = a.AddMassItem(std::move(item));
    return remote::Answer(
        MassItemAnswer{MassItemDefOf(state, a, *a.FindMassItemById(id))});
  }
  if (m == "set_mass_item") {
    AssemblyDocument& a = ActiveAssemblyFor(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    const MassItem* was = a.FindMassItemById(id);
    if (was == nullptr)
      throw std::runtime_error("set_mass_item: " + std::to_string(id) +
                               " is not a mass item of this assembly "
                               "(list_mass_items)");
    MassItem item = *was;
    if (p.contains("name"))
      item.name = p.at("name").get<std::string>();
    if (p.contains("mass_g"))
      item.massG = p.at("mass_g").get<double>();
    ReadMassItem(state, a, p, item);
    if (item == *was)
      return remote::Answer(MassItemAnswer{MassItemDefOf(state, a, *was)});
    ui::SnapshotAssembly(state);
    *a.FindMassItemById(id) = std::move(item);
    a.BumpVersion();
    return remote::Answer(
        MassItemAnswer{MassItemDefOf(state, a, *a.FindMassItemById(id))});
  }
  if (m == "delete_mass_item") {
    AssemblyDocument& a = ActiveAssemblyFor(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    if (a.FindMassItemById(id) == nullptr)
      throw std::runtime_error("delete_mass_item: " + std::to_string(id) +
                               " is not a mass item of this assembly "
                               "(list_mass_items)");
    for (const MassGroup& g : a.GetMassGroups())
      for (const MassGroupMember& mem : g.members)
        if (mem.item == id)
          throw std::runtime_error("delete_mass_item: mass group '" + g.name +
                                   "' holds it; take it out first "
                                   "(set_mass_groups)");
    ui::SnapshotAssembly(state);
    a.RemoveMassItem(id);
    return remote::Answer(MassItemDeleted{id});
  }
  if (m == "list_mass_items") {
    AssemblyDocument& a = ActiveAssemblyFor(state, m);
    MassItemsList out;
    for (const MassItem& item : a.GetMassItems())
      out.items.push_back(MassItemDefOf(state, a, item));
    return remote::Answer(out);
  }
  if (m == "set_assembly_sequence") {
    // rpc-params: allowance_mm_expr
    // (and inside steps: distance_mm_expr, turn_deg_expr, and a pose
    // value's rotation_deg_expr or offset_mm_expr)
    const ExprArgs ex(p,
                      {"allowance_mm", "steps/*/distance_mm",
                       "steps/*/turn_deg", "steps/*/pose/*/rotation_deg",
                       "steps/*/pose/*/offset_mm"},
                      state.projectSymbols);
    const RpcParams& p = ex.Params();
    // rpc-params: steps, allowance_mm
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    AssemblySequence seq = ReadSequence(*state.assembly, p);
    ex.Bind("allowance_mm", seq.allowanceMm.expr);
    for (size_t i = 0; i < seq.steps.size(); i++) {
      SequenceStep& st = seq.steps[i];
      const std::string at = "steps/" + std::to_string(i) + "/";
      ex.Bind(at + "distance_mm", st.distanceMm.expr);
      ex.Bind(at + "turn_deg", st.turnDeg.expr);
      for (size_t k = 0; k < st.pose.size(); k++)
        ex.Bind(at + "pose/" + std::to_string(k) +
                    (st.pose[k].dof == MateDof::Rotation ? "/rotation_deg"
                                                         : "/offset_mm"),
                st.pose[k].value.expr);
    }
    ui::SnapshotAssembly(state);
    state.assembly->SetSequence(std::move(seq));
    state.assembly->BumpVersion();
    return remote::Answer(AssemblySequenceOf(*state.assembly));
  }
  if (m == "get_assembly_sequence") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    return remote::Answer(AssemblySequenceOf(*state.assembly));
  }
  if (m == "fit_fastener") {
    const auto placedName = PlacedName(p);
    // One of: rim, pattern, through, or along -- exactly one.
    const bool byRim = p.contains("rim");
    const bool byPattern = p.contains("pattern");
    const bool byThrough = p.contains("through");
    const bool byAlong = p.contains("along");
    const int modeCount = (byRim ? 1 : 0) + (byPattern ? 1 : 0) +
                          (byThrough ? 1 : 0) + (byAlong ? 1 : 0);
    if (modeCount != 1)
      throw std::runtime_error(
          modeCount > 1
              ? "fit_fastener takes exactly one of `rim`, `pattern`, "
                "`through`, or `along`"
              : "fit_fastener needs `rim` {feature_id, element, "
                "occurrence?}, `pattern` {occurrence, inner_path?, "
                "feature_id}, `through` {occurrence, at_mm, direction?}, or "
                "`along` {occurrence, edge | face, pitch_mm | count}");
    if ((byRim || byPattern) && (p.contains("holes") || p.contains("fit")))
      throw std::runtime_error(
          "`holes` and `fit` apply to `through` and `along`, not `rim` or "
          "`pattern`");
    ui::FastenerRequest request;
    request.standard = p.value("standard", std::string("iso4762"));
    request.drive = p.value("drive", std::string{});
    request.propertyClass = ClassParam(p);
    request.washer = p.value("washer", std::string("iso7089"));
    request.size = p.value("size", std::string{});
    request.nut = p.value("nut", std::string{});
    request.washerUnderHead = p.value("washer_under_head", false);
    request.washerUnderNut = p.value("washer_under_nut", false);
    if (p.contains("far_end")) {
      const auto& e = p.at("far_end");
      if (!e.is_object())
        throw std::runtime_error("fit_fastener `far_end` is {feature_id, "
                                 "element, occurrence?} or {at_mm}, not " +
                                 e.dump());
      if (e.contains("at_mm")) {
        for (auto it = e.begin(); it != e.end(); ++it)
          if (it.key() != "at_mm")
            throw std::runtime_error(
                "fit_fastener `far_end` is a rim {feature_id, element, "
                "occurrence?} or a point {at_mm}, not both: it has `" +
                it.key() + "` beside `at_mm`");
        request.farAtMm = remote::Vec3Param(e.at("at_mm"), "far_end.at_mm");
      } else {
        if (!e.contains("feature_id") || !e.contains("element"))
          throw std::runtime_error(
              "fit_fastener `far_end` needs `feature_id` and `element` (a "
              "hole's rim), or `at_mm` (a point on the axis, for a layer with "
              "no hole yet)");
        request.farEnd.element.featureId = e.at("feature_id").get<uint64_t>();
        request.farEnd.element.name = e.at("element").get<std::string>();
        request.farEnd.occurrence = e.value("occurrence", uint64_t{0});
        if (e.contains("inner_path"))
          request.farEnd.innerPath =
              e.at("inner_path").get<std::vector<uint64_t>>();
      }
    }
    request.dryRun = p.value("dry_run", false);
    const auto resolveOcc = [&](const json& oj) -> uint64_t {
      const Occurrence* o = nullptr;
      if (oj.is_number_unsigned())
        o = state.assembly->FindById(oj.get<uint64_t>());
      else if (oj.is_string())
        o = UniqueNamed(
            state.assembly->GetOccurrences(), oj.get<std::string>(),
            "occurrence",
            [](const Occurrence& x) -> const std::string& { return x.name; },
            [](const Occurrence& x) { return x.id; });
      if (o == nullptr)
        throw std::runtime_error("fit_fastener: occurrence " + oj.dump() +
                                 " names nothing in this assembly. "
                                 "Occurrences: " +
                                 OccurrenceCandidates(*state.assembly));
      return o->id;
    };
    const auto jointOf = [](const ui::FastenerFit& fit) {
      FastenerJoint j;
      j.occurrence = fit.occurrence;
      j.size = fit.size;
      j.clearance = fit.clearance;
      j.grip_mm = fit.grip;
      j.length_mm = fit.length;
      j.blind = fit.blind;
      j.summary = fit.summary;
      j.placed = fit.placed;
      j.parts = fit.parts;
      j.mates = fit.mates;
      j.warnings = fit.warnings;
      if (fit.locatedBy != 0)
        j.located_by = fit.locatedBy;
      return j;
    };
    const auto nameJoint = [&](const ui::FastenerFit& fit,
                               const std::string& name) {
      for (size_t i = 0; i < fit.placed.size(); i++)
        NamePlaced(state, fit.placed[i],
                   i == 0 ? name
                          : CompanionName(name, i < fit.parts.size()
                                                    ? fit.parts[i]
                                                    : std::string{}));
    };
    if (byThrough) {
      const json& tj = p.at("through");
      if (!tj.is_object())
        throw std::runtime_error("fit_fastener `through` is {occurrence, "
                                 "inner_path?, at_mm, direction?}, not " +
                                 tj.dump());
      for (auto it = tj.begin(); it != tj.end(); ++it)
        if (it.key() != "occurrence" && it.key() != "inner_path" &&
            it.key() != "at_mm" && it.key() != "direction")
          throw std::runtime_error("fit_fastener `through` has no key '" +
                                   it.key() +
                                   "': it takes occurrence, inner_path, at_mm "
                                   "and direction");
      if (!state.assembly)
        throw std::runtime_error(
            "a fastener goes in an ASSEMBLY -- switch tabs with "
            "set_active_part (see list_parts)");
      if (!tj.contains("occurrence") || !tj.contains("at_mm"))
        throw std::runtime_error(
            "fit_fastener `through` needs `occurrence` and `at_mm`");
      ui::ThroughPick tp;
      tp.occurrence = resolveOcc(tj.at("occurrence"));
      if (tj.contains("inner_path"))
        tp.innerPath = tj.at("inner_path").get<std::vector<uint64_t>>();
      tp.atMm = remote::Vec3Param(tj.at("at_mm"), "through.at_mm");
      if (tj.contains("direction"))
        tp.direction =
            remote::Vec3Param(tj.at("direction"), "through.direction");
      if (p.contains("holes")) {
        if (!p.at("holes").is_string())
          throw std::runtime_error("fit_fastener `holes` must be a string "
                                   "(\"require\" or \"drill\")");
        tp.holes = p.at("holes").get<std::string>();
      }
      if (p.contains("fit")) {
        if (!p.at("fit").is_string())
          throw std::runtime_error("fit_fastener `fit` must be a string "
                                   "(\"close\", \"normal\", or \"loose\")");
        tp.fit = p.at("fit").get<std::string>();
      }
      const ui::FastenerFit fit = ui::FitFastenerThrough(state, tp, request);
      if (!fit.ok && !request.dryRun)
        throw std::runtime_error(fit.why);
      if (!fit.ok && request.dryRun && fit.layers.empty())
        throw std::runtime_error(fit.why);
      if (placedName && !fit.placed.empty())
        nameJoint(fit, *placedName);
      FastenerFitted out;
      if (fit.occurrence != 0)
        out.occurrence = fit.occurrence;
      if (!fit.size.empty())
        out.size = fit.size;
      if (!fit.clearance.empty())
        out.clearance = fit.clearance;
      if (fit.grip > 0.0)
        out.grip_mm = fit.grip;
      if (fit.length > 0.0)
        out.length_mm = fit.length;
      out.blind = fit.blind;
      if (!fit.summary.empty())
        out.summary = fit.summary;
      if (!fit.placed.empty())
        out.placed = fit.placed;
      if (!fit.parts.empty())
        out.parts = fit.parts;
      if (!fit.mates.empty())
        out.mates = fit.mates;
      if (!fit.warnings.empty())
        out.warnings = fit.warnings;
      if (fit.locatedBy != 0)
        out.located_by = fit.locatedBy;
      std::vector<FastenerThroughLayer> layers;
      for (const auto& l : fit.layers) {
        FastenerThroughLayer row;
        row.part = l.part;
        row.occurrence = l.occurrence;
        row.thickness_mm = l.thicknessMm;
        row.status = l.status;
        if (l.diameterMm > 0.0)
          row.diameter_mm = l.diameterMm;
        if (!l.fit.empty())
          row.fit = l.fit;
        if (l.status == "drill" || l.tapped)
          row.tapped = l.tapped;
        if (l.passes > 1)
          row.passes = l.passes;
        if (!l.holeFeature.empty())
          row.hole_feature = l.holeFeature;
        if (!l.sharedBy.empty())
          row.shared_by = l.sharedBy;
        if (!l.reason.empty())
          row.reason = l.reason;
        layers.push_back(std::move(row));
      }
      out.layers = std::move(layers);
      if (!fit.sharedBy.empty())
        out.shared_by = fit.sharedBy;
      if (!fit.refusal.empty())
        out.refusal = fit.refusal;
      return remote::Answer(out);
    }
    if (byAlong) {
      if (p.contains("far_end"))
        throw std::runtime_error(
            "fit_fastener `along` places a row across many axes and does not "
            "take `far_end`");
      const json& aj = p.at("along");
      if (!aj.is_object())
        throw std::runtime_error("fit_fastener `along` is {occurrence, "
                                 "edge | face, pitch_mm | count, ...}, not " +
                                 aj.dump());
      for (auto it = aj.begin(); it != aj.end(); ++it)
        if (it.key() != "occurrence" && it.key() != "inner_path" &&
            it.key() != "edge" && it.key() != "face" &&
            it.key() != "pitch_mm" && it.key() != "count" &&
            it.key() != "edge_distance_mm" && it.key() != "end_distance_mm")
          throw std::runtime_error(
              "fit_fastener `along` has no key '" + it.key() +
              "': it takes occurrence, inner_path, edge, face, pitch_mm, "
              "count, edge_distance_mm and end_distance_mm");
      if (!state.assembly)
        throw std::runtime_error(
            "a fastener goes in an ASSEMBLY -- switch tabs with "
            "set_active_part (see list_parts)");
      if (!aj.contains("occurrence"))
        throw std::runtime_error("fit_fastener `along` needs `occurrence`");
      ui::AlongPick ap;
      ap.occurrence = resolveOcc(aj.at("occurrence"));
      if (aj.contains("inner_path"))
        ap.innerPath = aj.at("inner_path").get<std::vector<uint64_t>>();
      if (aj.contains("edge")) {
        std::tie(ap.edge.featureId, ap.edge.name) =
            remote::ElementParam(aj.at("edge"), "along.edge");
      }
      if (aj.contains("face")) {
        std::tie(ap.face.featureId, ap.face.name) =
            remote::ElementParam(aj.at("face"), "along.face");
      }
      if (aj.contains("pitch_mm"))
        ap.pitchMm = aj.at("pitch_mm").get<double>();
      if (aj.contains("count"))
        ap.count = remote::IntParam(aj.at("count"), "along.count");
      if (aj.contains("edge_distance_mm"))
        ap.edgeDistanceMm = aj.at("edge_distance_mm").get<double>();
      if (aj.contains("end_distance_mm"))
        ap.endDistanceMm = aj.at("end_distance_mm").get<double>();
      if (p.contains("holes")) {
        if (!p.at("holes").is_string())
          throw std::runtime_error("fit_fastener `holes` must be a string "
                                   "(\"drill\" or \"require\")");
        ap.holes = p.at("holes").get<std::string>();
      }
      if (p.contains("fit")) {
        if (!p.at("fit").is_string())
          throw std::runtime_error("fit_fastener `fit` must be a string "
                                   "(\"close\", \"normal\", or \"loose\")");
        ap.fit = p.at("fit").get<std::string>();
      }
      const ui::AlongFastenerFit af = ui::FitFastenersAlong(state, ap, request);
      if (!af.ok)
        throw std::runtime_error(af.why);
      FastenerFitted out;
      if (!af.pattern.empty())
        out.pattern = af.pattern;
      if (af.patternId != 0)
        out.pattern_id = af.patternId;
      if (!af.holesCut.empty())
        out.holes_cut = af.holesCut;
      std::vector<FastenerJoint> rows;
      for (size_t k = 0; k < af.fits.size(); k++) {
        if (placedName && !af.fits[k].placed.empty())
          nameJoint(af.fits[k], *placedName + " " + std::to_string(k + 1));
        FastenerJoint j = jointOf(af.fits[k]);
        j.hole = static_cast<uint32_t>(k);
        rows.push_back(std::move(j));
      }
      out.fits = std::move(rows);
      std::vector<FastenerSkippedSite> skippedRows;
      for (const auto& sk : af.skipped)
        skippedRows.push_back({{sk.atMm.x, sk.atMm.y, sk.atMm.z}, sk.reason});
      out.skipped = std::move(skippedRows);
      if (!af.sharedBy.empty())
        out.shared_by = af.sharedBy;
      if (af.locatedBy != 0)
        out.located_by = af.locatedBy;
      return remote::Answer(out);
    }
    if (byPattern) {
      const json& pj = p.at("pattern");
      if (!pj.is_object())
        throw std::runtime_error("fit_fastener `pattern` is {occurrence, "
                                 "inner_path?, feature_id}, not " +
                                 pj.dump());
      for (auto it = pj.begin(); it != pj.end(); ++it)
        if (it.key() != "occurrence" && it.key() != "inner_path" &&
            it.key() != "feature_id")
          throw std::runtime_error("fit_fastener `pattern` has no key '" +
                                   it.key() +
                                   "': it takes occurrence, inner_path and "
                                   "feature_id");
      if (!state.assembly)
        throw std::runtime_error(
            "a fastener goes in an ASSEMBLY -- switch tabs with "
            "set_active_part (see list_parts)");
      if (!pj.contains("occurrence") || !pj.contains("feature_id") ||
          !pj.at("feature_id").is_number_unsigned())
        throw std::runtime_error(
            "fit_fastener `pattern` needs `occurrence` (the placement the "
            "pattern is on, an id or a name) and `feature_id` (the "
            "HolePattern's id in its part; list_patterns lists both)");
      ui::PatternPick pick;
      pick.occurrence = resolveOcc(pj.at("occurrence"));
      if (pj.contains("inner_path"))
        pick.innerPath = pj.at("inner_path").get<std::vector<uint64_t>>();
      pick.featureId = pj.at("feature_id").get<uint64_t>();
      const ui::PatternFastenerFit pf =
          ui::FitFastenersToPattern(state, pick, request);
      if (!pf.ok)
        throw std::runtime_error(pf.why);
      FastenerFitted out;
      out.pattern = pf.label;
      std::vector<FastenerJoint> rows;
      for (size_t k = 0; k < pf.fits.size(); k++) {
        if (placedName && !pf.fits[k].placed.empty())
          nameJoint(pf.fits[k],
                    *placedName + " " + std::to_string(pf.holes[k]));
        FastenerJoint j = jointOf(pf.fits[k]);
        j.hole = pf.holes[k];
        rows.push_back(std::move(j));
      }
      out.fits = std::move(rows);
      if (pf.locatedBy != 0)
        out.located_by = pf.locatedBy;
      return remote::Answer(out);
    }
    ui::RimPick rim;
    const auto& r = p.at("rim");
    std::tie(rim.element.featureId, rim.element.name) =
        remote::ElementParam(r, "rim");
    // Optional, and only optional because a part placed ONCE has nothing to
    // disambiguate. Placed twice, the same element name is on both, and
    // leaving it out is refused rather than resolved to whichever comes
    // first (docs/parts/README.md).
    rim.occurrence = r.value("occurrence", uint64_t{0});
    if (r.contains("inner_path")) // a leaf inside a sub-assembly
      rim.innerPath = r.at("inner_path").get<std::vector<uint64_t>>();
    const ui::FastenerFit fit = ui::FitFastenerToHole(state, rim, request);
    if (!fit.ok)
      throw std::runtime_error(fit.why);
    if (placedName)
      nameJoint(fit, *placedName);
    const FastenerJoint j = jointOf(fit);
    FastenerFitted out;
    out.occurrence = j.occurrence;
    out.size = j.size;
    out.clearance = j.clearance;
    out.grip_mm = j.grip_mm;
    out.length_mm = j.length_mm;
    out.blind = j.blind;
    out.summary = j.summary;
    out.placed = j.placed;
    out.parts = j.parts;
    // The joint, not the hardware: the mates that now hold the clamped parts
    // to each other, one per interface the bolt spans. EMPTY when they were
    // already held -- by a pattern mate (`located_by`), or nothing to hold.
    out.mates = j.mates;
    out.warnings = j.warnings;
    out.located_by = j.located_by;
    return remote::Answer(out);
  }
  if (m == "add_fastener") {
    const auto placedName = PlacedName(p);
    glm::dvec3 position(0.0);
    if (p.contains("position"))
      position = remote::Vec3Param(p.at("position"), "position");
    glm::dquat orientation(1.0, 0.0, 0.0, 0.0);
    if (p.contains("orientation"))
      orientation = remote::QuatParam(p.at("orientation"), "orientation");
    const std::string cls = ClassParam(p);
    std::string error;
    const uint64_t id =
        ui::AddFastener(state, p.value("standard", std::string("iso4762")),
                        p.at("size").get<std::string>(), p.value("length", 0.0),
                        p.value("drive", std::string{}), position, orientation,
                        &error, 0, nullptr, cls);
    if (id == 0)
      throw std::runtime_error(error);
    std::string placed;
    if (placedName)
      NamePlaced(state, id, *placedName);
    for (const Occurrence& o : state.assembly->GetOccurrences())
      if (o.id == id)
        placed = o.name;
    PartPlaced out;
    out.occurrence = id;
    out.part = placed;
    return remote::Answer(out);
  }
  if (m == "add_bearing") {
    const auto placedName = PlacedName(p);
    glm::dvec3 position(0.0);
    if (p.contains("position"))
      position = remote::Vec3Param(p.at("position"), "position");
    glm::dquat orientation(1.0, 0.0, 0.0, 0.0);
    if (p.contains("orientation"))
      orientation = remote::QuatParam(p.at("orientation"), "orientation");
    std::string error;
    const uint64_t id =
        ui::AddBearing(state, p.at("designation").get<std::string>(), position,
                       orientation, &error);
    if (id == 0)
      throw std::runtime_error(error);
    if (placedName)
      NamePlaced(state, id, *placedName);
    const Occurrence* placed = state.assembly->FindById(id);
    return remote::Answer(
        PartPlaced{{}, id, placed != nullptr ? placed->name : std::string{}});
  }
  if (m == "list_bearings") {
    std::string why;
    const auto rows = parts::BearingsFrom(p.value("series", std::string{}),
                                          p.value("min_bore_mm", 0.0), &why);
    if (rows.empty())
      throw std::runtime_error(why);
    BearingList out;
    for (const parts::BearingRow* r : rows) {
      BearingListRow& row = out.bearings.emplace_back();
      row.designation = r->designation;
      row.series = r->series;
      row.d_mm = r->d;
      row.D_mm = r->D;
      row.B_mm = r->B;
      row.r_min_mm = r->rMin;
      row.contact_deg = r->contactDeg;
      // The supplier's abutment limits, so a generator models its shoulders
      // inside them; null where the catalogue prints none
      // (docs/parts/README.md#abutment-limits).
      const parts::BearingAbutment* a = parts::AbutmentOf(r->designation);
      const auto has = [&](double v) -> std::optional<double> {
        if (a != nullptr && parts::BearingAbutment::Has(v))
          return v;
        return std::nullopt;
      };
      row.d_a_min_mm = has(a != nullptr ? a->daMin : 0.0);
      row.d_a_max_mm = has(a != nullptr ? a->daMax : 0.0);
      row.D_a_max_mm = has(a != nullptr ? a->DaMax : 0.0);
      row.r_a_max_mm = has(a != nullptr ? a->raMax : 0.0);
    }
    return remote::Answer(out);
  }
  if (m == "list_spherical_bearings") {
    const double minBore = p.value("min_bore_mm", 0.0);
    SphericalBearingList out;
    for (const parts::SphericalBearingRow& r : parts::AllSphericalBearings())
      if (r.d >= minBore - 1e-9) {
        SphericalBearingListRow& row = out.bearings.emplace_back();
        row.designation = r.designation;
        row.d_mm = r.d;
        row.D_mm = r.D;
        row.B_mm = r.B;
        row.C_mm = r.C;
        row.dk_mm = r.dk;
        row.alpha_deg = r.alphaDeg;
        row.r1_min_mm = r.r1Min;
        row.r2_min_mm = r.r2Min;
        row.mass_kg = r.massKg;
      }
    if (out.bearings.empty())
      throw std::runtime_error(
          "no spherical plain bearing has a " + std::to_string(minBore) +
          " mm bore or larger: the largest carried is " +
          parts::AllSphericalBearings().back().designation);
    out.source = parts::SphericalSource();
    return remote::Answer(out);
  }
  if (m == "list_rod_ends") {
    std::optional<threads::Standard> thread;
    if (p.contains("thread")) {
      std::string why;
      const std::string t = p.at("thread").get<std::string>();
      const auto resolved = threads::Resolve(t, &why);
      if (!resolved)
        throw std::runtime_error(
            "unknown thread \"" + t + "\"" +
            (why.empty() ? std::string(" — give a metric thread (M8, M20x1.5)")
                         : ": " + why));
      thread = resolved->standard;
    }
    const double minBore = p.value("min_bore_mm", 0.0);
    std::vector<const parts::RodEndRow*> rows;
    for (const parts::RodEndRow& r : parts::AllRodEnds()) {
      if (r.d < minBore - 1e-9)
        continue;
      if (p.contains("male") && r.male != p.at("male").get<bool>())
        continue;
      if (p.contains("right_hand") &&
          r.rightHand != p.at("right_hand").get<bool>())
        continue;
      if (thread) {
        const auto t = threads::Resolve(r.thread, nullptr);
        if (!t || std::abs(t->standard.majorDia - thread->majorDia) > 1e-9 ||
            std::abs(t->standard.pitch - thread->pitch) > 1e-9)
          continue;
      }
      rows.push_back(&r);
    }
    if (rows.empty())
      throw std::runtime_error("no rod end this build carries answers that — "
                               "it carries " +
                               parts::KnownRodEnds());
    std::stable_sort(rows.begin(), rows.end(),
                     [](const parts::RodEndRow* a, const parts::RodEndRow* b) {
                       return a->d < b->d;
                     });
    RodEndList out;
    for (const parts::RodEndRow* r : rows) {
      RodEndListRow& row = out.rod_ends.emplace_back();
      row.designation = r->designation;
      row.series = r->series;
      row.male = r->male;
      row.right_hand = r->rightHand;
      row.thread = r->thread;
      row.d_mm = r->d;
      row.B_mm = r->B;
      row.dk_mm = r->dk;
      row.C1_mm = r->C1;
      row.d2_mm = r->d2;
      row.h_mm = r->h;
      row.thread_length_mm = r->threadLen;
      row.alpha_deg = r->alphaDeg;
      row.mass_kg = r->massKg;
    }
    out.source = parts::SphericalSource();
    return remote::Answer(out);
  }
  if (m == "add_spherical_bearing" || m == "add_rod_end") {
    const auto placedName = PlacedName(p);
    glm::dvec3 position(0.0);
    if (p.contains("position"))
      position = remote::Vec3Param(p.at("position"), "position");
    glm::dquat orientation(1.0, 0.0, 0.0, 0.0);
    if (p.contains("orientation"))
      orientation = remote::QuatParam(p.at("orientation"), "orientation");
    std::string error;
    const std::string designation = p.at("designation").get<std::string>();
    const ui::SwivelPlacement placed =
        m == "add_rod_end"
            ? ui::AddRodEnd(state, designation, position, orientation, &error)
            : ui::AddSphericalBearing(state, designation, position, orientation,
                                      &error);
    if (placed.outer == 0)
      throw std::runtime_error(error);
    if (placedName) {
      NamePlaced(state, placed.outer, *placedName);
      NamePlaced(state, placed.inner, *placedName + " inner ring");
    }
    SwivelPlaced out;
    out.inner = placed.inner;
    out.mate = placed.mate;
    out.occurrence = placed.outer;
    out.part = placed.part;
    return remote::Answer(out);
  }
  if (m == "fit_rod_end") {
    const auto placedName = PlacedName(p);
    ui::RimPick thread;
    const auto& r = p.at("thread");
    std::tie(thread.element.featureId, thread.element.name) =
        remote::ElementParam(r, "thread");
    thread.occurrence = r.value("occurrence", uint64_t{0});
    if (r.contains("inner_path"))
      thread.innerPath = r.at("inner_path").get<std::vector<uint64_t>>();
    ui::RodEndRequest request;
    request.designation = p.value("designation", std::string{});
    request.series = p.value("series", std::string{});
    request.dryRun = p.value("dry_run", false);
    const ui::RodEndFit fit = ui::FitRodEnd(state, thread, request);
    if (!fit.ok)
      throw std::runtime_error(fit.why);
    if (placedName) {
      NamePlaced(state, fit.placed.outer, *placedName);
      NamePlaced(state, fit.placed.inner, *placedName + " inner ring");
    }
    RodEndFitAnswer out;
    out.designation = fit.designation;
    out.candidates = fit.candidates;
    out.thread = fit.thread;
    out.male = fit.male;
    out.right_hand = fit.rightHand;
    out.engagement_mm = fit.engagementMm;
    out.summary = fit.summary;
    out.occurrence = fit.placed.outer;
    out.inner = fit.placed.inner;
    out.mate = fit.placed.mate;
    out.thread_mate = fit.threadMate;
    return remote::Answer(out);
  }
  if (m == "add_hose_clamp") {
    const auto placedName = PlacedName(p);
    const std::string size = p.at("size").get<std::string>();
    const double d = p.at("clamp_d_mm").get<double>();
    glm::dvec3 position(0.0);
    if (p.contains("position"))
      position = remote::Vec3Param(p.at("position"), "position");
    glm::dquat orientation(1.0, 0.0, 0.0, 0.0);
    if (p.contains("orientation"))
      orientation = remote::QuatParam(p.at("orientation"), "orientation");
    std::string error;
    const uint64_t id = ui::AddHoseClamp(state, size, d, position, orientation,
                                         placedName.value_or(""), &error);
    if (id == 0)
      throw std::runtime_error("add_hose_clamp: " + error);
    const Occurrence* placed = state.assembly->FindById(id);
    PartPlaced out;
    out.occurrence = id;
    out.part = placed != nullptr ? placed->name : std::string{};
    return remote::Answer(out);
  }
  if (m == "fit_hose_clamp") {
    if (!state.assembly)
      throw std::runtime_error("fit_hose_clamp: the active document is not an "
                               "assembly (set_active_part)");
    const auto placedName = PlacedName(p);
    const json& rj = p.at("route");
    const Route* r = nullptr;
    for (const Route& x : state.assembly->GetRoutes())
      if ((rj.is_number_unsigned() && x.id == rj.get<uint64_t>()) ||
          (rj.is_string() && x.name == rj.get<std::string>()))
        r = &x;
    if (r == nullptr) {
      std::string names;
      for (const Route& x : state.assembly->GetRoutes())
        names += (names.empty() ? "" : ", ") + x.name + " (" +
                 std::to_string(x.id) + ")";
      throw std::runtime_error(
          "fit_hose_clamp: no route " + rj.dump() +
          " here; routes: " + (names.empty() ? "none" : names));
    }
    if (p.contains("node") == p.contains("end"))
      throw std::runtime_error("fit_hose_clamp: give `node` (an end stop, "
                               "id or name) or `end` ('start' | 'end'), one");
    uint64_t node = 0;
    if (p.contains("end")) {
      const std::string e = p.at("end").get<std::string>();
      if (e != "start" && e != "end")
        throw std::runtime_error("fit_hose_clamp: end '" + e +
                                 "' is not 'start' or 'end'");
      if (!r->segments.empty())
        throw std::runtime_error("fit_hose_clamp: '" + r->name +
                                 "' is a tree: name the end by `node`");
      node = e == "start" ? r->nodes.front().id : r->nodes.back().id;
    } else {
      const json& nj = p.at("node");
      for (const RouteNode& n : r->nodes)
        if ((nj.is_number_unsigned() && n.id == nj.get<uint64_t>()) ||
            (nj.is_string() && n.name == nj.get<std::string>()))
          node = n.id;
      if (node == 0)
        throw std::runtime_error("fit_hose_clamp: route '" + r->name +
                                 "' has no node " + nj.dump());
    }
    std::optional<double> band;
    if (p.contains("band_mm"))
      band = p.at("band_mm").get<double>();
    const bool dry = p.value("dry_run", false);
    const uint64_t routeId = r->id;
    const ui::HoseClampFit fit = ui::FitHoseClamp(state, routeId, node, band,
                                                  dry, placedName.value_or(""));
    if (!fit.ok)
      throw std::runtime_error("fit_hose_clamp: " + fit.why);
    HoseClampFitAnswer out;
    out.designation = fit.designation;
    out.size = fit.size;
    out.od_mm = fit.odMm;
    out.route = routeId;
    out.node = fit.node;
    out.position = {fit.position.x, fit.position.y, fit.position.z};
    out.axis = {fit.axis.x, fit.axis.y, fit.axis.z};
    out.orientation = {fit.orientation.x, fit.orientation.y, fit.orientation.z,
                       fit.orientation.w};
    out.dry_run = dry;
    if (fit.occurrence != 0) {
      out.occurrence = fit.occurrence;
      if (const Occurrence* o = state.assembly->FindById(fit.occurrence))
        out.part = o->name;
    }
    return remote::Answer(out);
  }
  if (m == "list_hose_clamps") {
    std::string why;
    const std::vector<parts::HoseClampRow>* rows = parts::HoseClamps(&why);
    if (rows == nullptr)
      throw std::runtime_error("list_hose_clamps: " + why);
    std::optional<double> fits, band;
    if (p.contains("fits_od_mm"))
      fits = p.at("fits_od_mm").get<double>();
    if (p.contains("band_mm"))
      band = p.at("band_mm").get<double>();
    HoseClampList out;
    out.source = "DIN 3017-1:1998-05, Tabellen 3 to 5 "
                 "(assets/parts/din3017_1.csv)";
    for (const parts::HoseClampRow& r : *rows) {
      if (fits && (*fits < r.dMin - 1e-9 || *fits > r.dMax + 1e-9))
        continue;
      if (band && std::abs(*band - r.b1) > 1e-9)
        continue;
      HoseClampListRow& row = out.clamps.emplace_back();
      row.size = r.size;
      row.designation = parts::HoseClampDesignation(r);
      row.d_min_mm = r.dMin;
      row.d_max_mm = r.dMax;
      row.band_mm = r.b1;
      row.band_thickness_mm = {r.s1Min, r.s1Max};
      row.housing_width_mm = r.b2;
      row.housing_height_mm = r.h1;
      row.hex_mm = r.s2;
      row.torque_n_m = r.adNm;
      row.proof_torque_n_m = r.pdNm;
    }
    return remote::Answer(out);
  }
  if (m == "add_retaining_ring") {
    const auto placedName = PlacedName(p);
    glm::dvec3 position(0.0);
    if (p.contains("position"))
      position = remote::Vec3Param(p.at("position"), "position");
    glm::dquat orientation(1.0, 0.0, 0.0, 0.0);
    if (p.contains("orientation"))
      orientation = remote::QuatParam(p.at("orientation"), "orientation");
    std::string error;
    const uint64_t id = ui::AddRetainingRing(
        state, p.at("standard").get<std::string>(), p.at("size").get<double>(),
        position, orientation, &error);
    if (id == 0)
      throw std::runtime_error(error);
    if (placedName)
      NamePlaced(state, id, *placedName);
    const Occurrence* placed = state.assembly->FindById(id);
    PartPlaced out;
    out.occurrence = id;
    out.part = placed != nullptr ? placed->name : std::string{};
    return remote::Answer(out);
  }
  if (m == "list_retaining_rings") {
    const std::string name = p.at("standard").get<std::string>();
    parts::RetainingRingStandard which{};
    if (!parts::RetainingRingStandardFromString(name, which))
      throw std::runtime_error(
          "unknown retaining ring standard \"" + name +
          "\" — accepted: " + parts::KnownRetainingRingStandards());
    const double minSize = p.value("min_size_mm", 0.0);
    RetainingRingList out;
    for (const parts::RetainingRingRow& r : parts::RetainingRings(which)) {
      if (r.d1 < minSize - 1e-9)
        continue;
      RetainingRingListRow& row = out.rings.emplace_back();
      row.size_mm = r.d1;
      row.designation = parts::RetainingRingDesignation(which, r);
      row.s_mm = r.s;
      row.d3_mm = r.d3;
      row.a_mm = r.a;
      row.b_mm = r.b;
      row.d5_mm = r.d5;
      row.groove = RetainingRingGroove{r.d2, r.m, r.t, r.n};
    }
    if (out.rings.empty())
      throw std::runtime_error(
          "no " + name + " ring is " + std::to_string(minSize) +
          " mm or larger: it carries " + parts::KnownRetainingRingSizes(which));
    out.standard = name;
    out.source = parts::RetainingRingSource(which);
    return remote::Answer(out);
  }
  if (m == "fit_retaining_ring") {
    const auto placedName = PlacedName(p);
    ui::RimPick groove;
    const auto& r = p.at("groove");
    std::tie(groove.element.featureId, groove.element.name) =
        remote::ElementParam(r, "groove");
    groove.occurrence = r.value("occurrence", uint64_t{0});
    if (r.contains("inner_path"))
      groove.innerPath = r.at("inner_path").get<std::vector<uint64_t>>();
    const ui::RetainingRingFit fit =
        ui::FitRetainingRing(state, groove, p.value("dry_run", false));
    if (!fit.ok)
      throw std::runtime_error(fit.why);
    if (placedName)
      NamePlaced(state, fit.occurrence, *placedName);
    const Occurrence* placed = fit.occurrence != 0
                                   ? state.assembly->FindById(fit.occurrence)
                                   : nullptr;
    RetainingRingFitAnswer out;
    out.occurrence = fit.occurrence;
    out.part = placed != nullptr ? placed->name : fit.designation;
    out.standard = fit.standard;
    out.size_mm = fit.size;
    out.designation = fit.designation;
    out.parent = fit.parent;
    out.groove_feature = fit.groove;
    out.position = Xyz(fit.position);
    out.orientation = QuatXyzw(fit.orientation);
    out.summary = fit.summary;
    return remote::Answer(out);
  }
  if (m == "fit_bearing") {
    const auto placedName = PlacedName(p);
    ui::RimPick seat;
    const auto& r = p.at("seat");
    std::tie(seat.element.featureId, seat.element.name) =
        remote::ElementParam(r, "seat");
    seat.occurrence = r.value("occurrence", uint64_t{0});
    if (r.contains("inner_path"))
      seat.innerPath = r.at("inner_path").get<std::vector<uint64_t>>();
    ui::BearingRequest request;
    request.designation = p.value("designation", std::string{});
    request.series = p.value("series", std::string{});
    request.dryRun = p.value("dry_run", false);
    request.mateOther = p.value("mate_other", false);
    const ui::BearingFit fit = ui::FitBearing(state, seat, request);
    if (!fit.ok)
      throw std::runtime_error(fit.why);
    if (placedName)
      NamePlaced(state, fit.occurrence, *placedName);
    BearingFitAnswer out;
    out.designation = fit.designation;
    out.candidates = fit.candidates;
    out.shaft = fit.shaft;
    out.seat_diameter_mm = fit.seatDiameter;
    out.shoulder = fit.shoulder;
    out.overhang_mm = fit.overhang;
    out.summary = fit.summary;
    out.occurrence = fit.occurrence;
    out.mate = fit.mate;
    if (!fit.otherRing.is_null())
      out.other_ring = ReadBackStrict<remote::BearingOtherRing>(
          fit.otherRing, "fit_bearing other_ring");
    out.other_mate = fit.otherMate;
    return remote::Answer(out);
  }
  if (m == "check_seat") {
    const nlohmann::json* entry = nullptr;
    // A catalog handle is {catalog, revision, hash}; revision is required
    // only beside a catalog.
    // rpc-params: revision
    if (p.contains("catalog")) {
      entry = &catalog::Find(state.catalogs, p.at("catalog").get<std::string>(),
                             p.at("revision").get<std::string>());
      if (!p.contains("hash"))
        throw std::runtime_error(
            "hash is required to check against a catalog revision");
      if (p.at("hash") != entry->at("hash"))
        throw std::runtime_error(
            "catalog handle is stale: content hash differs");
    }
    return remote::Answer(SeatCheckOf(
        ui::CheckSeat(state, p.at("occurrence").get<uint64_t>(), entry,
                      p.value("designation", std::string{}))));
  }
  if (m == "add_occurrence") {
    // Places a part OR another assembly (A5) in the active assembly. `part`
    // is its NAME, resolved to a stable slot id; optional `transform` =
    // {position:[x,y,z], orientation:[x,y,z,w] OR rotate:{axis, angle_deg}}.
    // `transform.position_expr` binds the coordinates (ExprArgs).
    const ExprArgs ex(p, {"transform/position"}, state.projectSymbols);
    const RpcParams& p = ex.Params();
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // A mirror copy of a placed occurrence: its part, configuration and
    // material, the other hand, placed by the plane
    // (docs/assemblies/README.md#mirrored-occurrences).
    if (p.contains("mirror_of")) {
      const json& mo = p.at("mirror_of");
      if (!mo.is_object() || !mo.contains("occurrence") ||
          !mo.contains("plane"))
        throw std::runtime_error(
            "mirror_of is {occurrence, plane}: the occurrence to copy and the "
            "plane to reflect it about");
      for (const char* clash :
           {"part", "transform", "configuration", "material", "flexible"})
        if (p.contains(clash))
          throw std::runtime_error(
              std::string("mirror_of takes the part, its configuration, "
                          "material and placement from the source; drop `") +
              clash + "`");
      for (const auto& [key, value] : mo.items())
        if (key != "occurrence" && key != "plane")
          throw std::runtime_error("mirror_of: unknown key '" + key +
                                   "' (it takes occurrence, plane)");
      const uint64_t srcId = mo.at("occurrence").get<uint64_t>();
      if (state.assembly->FindById(srcId) == nullptr)
        throw std::runtime_error(
            "mirror_of: no occurrence with id " + std::to_string(srcId) +
            ". Occurrences: " + OccurrenceCandidates(*state.assembly));
      glm::dvec3 origin(0.0), normal(0.0);
      const json& pl = mo.at("plane");
      if (pl.is_string()) {
        const std::string name = pl.get<std::string>();
        if (name == "XY")
          normal = {0, 0, 1};
        else if (name == "XZ")
          normal = {0, 1, 0};
        else if (name == "YZ")
          normal = {1, 0, 0};
        else
          throw std::runtime_error("mirror_of.plane: unknown plane '" + name +
                                   "' (accepted: \"XY\", \"XZ\", \"YZ\", "
                                   "or {origin_mm, normal})");
      } else if (pl.is_object()) {
        for (const auto& [key, value] : pl.items())
          if (key != "origin_mm" && key != "normal")
            throw std::runtime_error("mirror_of.plane: unknown key '" + key +
                                     "' (it takes origin_mm, normal)");
        if (!pl.contains("normal"))
          throw std::runtime_error("mirror_of.plane needs `normal`");
        normal = remote::Vec3Param(pl.at("normal"), "mirror_of.plane.normal");
        if (pl.contains("origin_mm"))
          origin = remote::Vec3Param(pl.at("origin_mm"),
                                     "mirror_of.plane.origin_mm");
      } else {
        throw std::runtime_error(
            "mirror_of.plane is \"XY\", \"XZ\", \"YZ\" or {origin_mm, "
            "normal}");
      }
      const bool visible = p.value("visible", true);
      const bool fixed = p.value("fixed", false);
      std::string why;
      const uint64_t id = ui::AddMirrorCopy(
          state, srcId, origin, normal, p.value("name", std::string()), &why);
      if (id == 0)
        throw std::runtime_error("cannot mirror: " + why);
      Occurrence* placed = state.assembly->FindById(id);
      placed->visible = visible;
      placed->fixed = fixed;
      OccurrenceAdded out;
      out.id = id;
      out.part_id = placed->partId;
      out.ref_kind =
          placed->refKind == OccurrenceRef::Assembly ? "assembly" : "part";
      out.mirror = placed->mirror;
      // The file's transform (DocumentIO::OccurrenceToJson).
      out.transform = OccurrenceRowOf(*placed).transform;
      return remote::Answer(out);
    }
    if (!p.contains("part"))
      throw std::runtime_error(
          "add_occurrence: which part? Pass `part` (a name or slot id; see "
          "list_parts), or `mirror_of` to copy a placed one mirrored");
    // A5: `part` names a part OR another assembly. Parts are tried first (the
    // overwhelmingly common case and the pre-A5 meaning); an assembly of the
    // same name would need renaming, which is a better problem than silently
    // resolving to the wrong kind.
    // A NAME or a stable slot id: list_parts and list_occurrences both hand
    // out ids (`part_id`), and passing one back used to leak a json type
    // error instead of working.
    uint64_t refId = 0;
    OccurrenceRef refKind = OccurrenceRef::Part;
    std::string refName;
    if (p.at("part").is_number()) {
      const uint64_t asId = p.at("part").get<uint64_t>();
      refName = std::to_string(asId);
      for (const ui::PartSlot& slot : state.parts) {
        if (slot.id != asId)
          continue;
        if (slot.kind != ui::DocKind::Part &&
            slot.kind != ui::DocKind::Assembly)
          break;
        refId = slot.id;
        refKind = slot.kind == ui::DocKind::Assembly ? OccurrenceRef::Assembly
                                                     : OccurrenceRef::Part;
        refName = slot.name;
        break;
      }
    } else {
      refName = p.at("part").get<std::string>();
      refId = ui::PartIdByName(state, refName);
      if (refId == 0) {
        for (const ui::PartSlot& slot : state.parts) {
          if (slot.kind == ui::DocKind::Assembly && slot.name == refName) {
            refId = slot.id;
            refKind = OccurrenceRef::Assembly;
            break;
          }
        }
      }
    }
    if (refId == 0) {
      // Both vocabularies, because "no part named X" sends someone looking
      // for a typo when what they wanted was an assembly (error-style.md).
      std::string parts, assemblies;
      for (const ui::PartSlot& slot : state.parts) {
        std::string& into =
            slot.kind == ui::DocKind::Assembly ? assemblies : parts;
        if (slot.kind != ui::DocKind::Part &&
            slot.kind != ui::DocKind::Assembly)
          continue;
        into += (into.empty() ? "" : ", ") + slot.name;
      }
      throw std::runtime_error(
          "no part or assembly named '" + refName +
          "'. parts: " + (parts.empty() ? "(none)" : parts) +
          "; assemblies: " + (assemblies.empty() ? "(none)" : assemblies));
    }
    // An assembly cannot contain itself, directly or through any chain — a
    // cycle renders forever, so it is refused here rather than discovered at
    // render time.
    if (refKind == OccurrenceRef::Assembly) {
      uint64_t hostId = 0;
      for (const ui::PartSlot& slot : state.parts)
        if (slot.kind == ui::DocKind::Assembly &&
            ui::AssemblyDocById(state, slot.id) == state.assembly.get())
          hostId = slot.id;
      std::string why;
      if (assembly::WouldCycle(*state.assembly, hostId, refId, refKind,
                               ui::AssemblyResolverFor(state), &why))
        throw std::runtime_error("cannot place '" + refName + "' here: " + why);
    }
    // Build one occurrence-JSON and reuse the loader (id is reassigned on add).
    Occurrence occ = [&] {
      const json identityTransform = {{"position", {0.0, 0.0, 0.0}},
                                      {"orientation", {0.0, 0.0, 0.0, 1.0}}};
      return DocumentIO::OccurrenceFromJson(
          {{"id", 0},
           {"name", p.value("name", refName)},
           {"part_id", refId},
           {"ref_kind",
            refKind == OccurrenceRef::Assembly ? "assembly" : "part"},
           {"part_version", nullptr},
           {"transform",
            NormalizeTransform(p.value("transform", identityTransform))},
           {"visible", p.value("visible", true)},
           {"fixed", p.value("fixed", false)}});
    }();
    // Placed in a configuration of what it places; a part's has to build.
    occ.configurationId =
        PlacedConfiguration(state, refKind, refId, refName,
                            p.value("configuration", kNoConfiguration));
    if (occ.configurationId != 0 && refKind == OccurrenceRef::Part) {
      std::string bad;
      if (ui::ConfiguredPartDocument(state, refId, occ.configurationId, &bad) ==
          nullptr)
        throw std::runtime_error("cannot place '" + refName + "': " + bad);
    }
    if (p.contains("material"))
      occ.material = OccurrenceMaterial(occ, p.at("material"));
    if (p.contains("in_bom")) { // docs/assemblies/README.md#not-in-the-bom
      if (!p.at("in_bom").is_boolean())
        throw std::runtime_error("in_bom must be true or false");
      occ.inBom = p.at("in_bom").get<bool>();
    }
    // v129: placed FLEXIBLE, its sub-assembly's mechanism moves here.
    occ.flexible = p.value("flexible", false);
    if (occ.flexible) {
      const std::string why = ui::FlexibleRefusalHere(state, occ);
      if (!why.empty())
        throw std::runtime_error("cannot place '" + refName +
                                 "' flexible: " + why);
    }
    if (occ.mirror)
      if (const std::string why = ui::MirrorRefusal(state, occ); !why.empty())
        throw std::runtime_error("cannot place mirrored: " + why);
    for (int k = 0; k < 3; k++)
      ex.Bind("transform/position", occ.positionExpr[k], k);
    ui::SnapshotAssembly(state);
    const uint64_t id = state.assembly->AddOccurrence(occ);
    OccurrenceAdded out;
    out.id = id;
    out.part_id = refId;
    out.ref_kind = refKind == OccurrenceRef::Assembly ? "assembly" : "part";
    if (occ.flexible) {
      out.flexible = true;
      out.errored_mates = ui::SolveActiveAssembly(state);
    }
    return remote::Answer(out);
  }
  if (m == "remove_occurrence") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    ui::SnapshotAssembly(state);
    if (!p.contains("id") && !p.contains("occurrence"))
      throw std::runtime_error(
          "which occurrence? Pass `occurrence` (or `id`). Occurrences: " +
          OccurrenceCandidates(*state.assembly));
    const uint64_t gone = p.contains("id") ? p.at("id").get<uint64_t>()
                                           : p.at("occurrence").get<uint64_t>();
    // A spring's part goes with its spring
    // (docs/assemblies/README.md#springs).
    if (const Spring* sp = ui::SpringOfOccurrence(state, gone))
      throw std::runtime_error(
          "occurrence " + std::to_string(gone) + " is spring '" + sp->name +
          "''s part: remove_spring {spring: " + std::to_string(sp->id) +
          "} removes the spring and its part");
    // A route's part goes with its route (docs/assemblies/routing.md).
    for (const Route& r : state.assembly->GetRoutes())
      if (r.occurrenceId == gone)
        throw std::runtime_error(
            "occurrence " + std::to_string(gone) + " is route '" + r.name +
            "''s part: remove_route {route: " + std::to_string(r.id) +
            "} removes the route and its part");
    if (!state.assembly->RemoveOccurrence(gone)) {
      state.assemblyHistory.undo
          .pop_back(); // nothing changed; drop the snapshot
      throw std::runtime_error(
          "no occurrence with id " + std::to_string(gone) +
          ". Occurrences: " + OccurrenceCandidates(*state.assembly));
    }
    return remote::Answer(ProjectEdit{});
  }
  if (m == "list_occurrences") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // A5: what is INSIDE a placed sub-assembly, so an agent can see the tree
    // without switching tabs. Paths are display/diagnostic strings — RPCs
    // still address top-level occurrences, which is why `leaves` is a plain
    // list and not a set of handles.
    std::map<uint64_t, std::vector<std::string>> leavesByRoot;
    // ...and their bounds, because a placed SUB-ASSEMBLY has no part document
    // to measure: asking for its extent by way of `partId` returns nothing,
    // which is worse than refusing — the caller reads a missing key as "no
    // geometry" rather than "not implemented for this kind".
    //
    // Only when `bounds` asks (below): the listing bounded every leaf of
    // every sub-assembly on every call and read the boxes only then. The
    // Formula Student car's stage lists its occurrences 428 times, for the
    // ids and the names, and spent 17 s bounding 1500 leaves each time
    // (docs/assemblies/README.md#listing-occurrences).
    const bool wantBounds = p.value("bounds", false);
    std::map<uint64_t, std::pair<glm::dvec3, glm::dvec3>> boundsByRoot;
    for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state))
      if (inst.visible) {
        leavesByRoot[inst.rootOccurrenceId].push_back(inst.path);
        glm::dvec3 lmn(0.0), lmx(0.0);
        const Document* modelled =
            wantBounds && inst.part != nullptr
                ? (inst.mirrored ? ui::PartResolverFor(state)(
                                       inst.partId, inst.configurationId)
                                 : inst.part)
                : nullptr;
        if (modelled != nullptr &&
            ExactPlacedBounds(modelled->GetBodies(), inst.part->GetBodies(),
                              inst.mirrored, inst.world, lmn, lmx)) {
          const auto it = boundsByRoot.find(inst.rootOccurrenceId);
          if (it == boundsByRoot.end())
            boundsByRoot[inst.rootOccurrenceId] = {lmn, lmx};
          else {
            it->second.first = glm::min(it->second.first, lmn);
            it->second.second = glm::max(it->second.second, lmx);
          }
        }
      }
    // WHERE each one actually is, on request. `get_state` gives a body's
    // bbox in its PART's space, and there was nothing that gave an
    // occurrence's extent where it sits — so the carburettor round rolled
    // its own by transforming the eight corners of the local box, which is
    // a box around a rotated box and not the part: it claimed the throttle
    // lever spanned z 8..40 when the real part came near neither end, and
    // two diagnoses were made from it. Opt-in because it is a bbox per
    // occurrence and a 197-body import is a listing people do casually.
    OccurrenceList out;
    // What a guarded assembly write names as expect_revision
    // (docs/scripting/rpc.md#the-revision-guard).
    out.revision = ReadBackStrict<remote::StateRevision>(
        remote::RevisionJson(state.parts[state.activePart].id,
                             state.assembly->InstanceId(),
                             state.assembly->Revision()),
        "list_occurrences revision");
    for (const Occurrence& o : state.assembly->GetOccurrences()) {
      OccurrenceRow& oj = out.occurrences.emplace_back(OccurrenceRowOf(o));
      if (const Spring* sp = ui::SpringOfOccurrence(state, o.id))
        oj.spring = sp->id;
      if (!o.attachError.empty())
        oj.attach_error = o.attachError;
      if (!o.attachWarning.empty())
        oj.attach_warning = o.attachWarning;
      if (wantBounds) {
        glm::dvec3 bmn(0.0), bmx(0.0);
        bool have = false;
        if (o.refKind == OccurrenceRef::Assembly) {
          const auto it = boundsByRoot.find(o.id);
          if (it != boundsByRoot.end()) {
            bmn = it->second.first;
            bmx = it->second.second;
            have = true;
          }
        } else if (const Document* pd = ui::OccurrencePartDoc(state, o)) {
          const Document* modelled =
              o.mirror ? ui::PartResolverFor(state)(o.partId, o.configurationId)
                       : pd;
          have = modelled != nullptr &&
                 ExactPlacedBounds(modelled->GetBodies(), pd->GetBodies(),
                                   o.mirror, ui::OccurrenceMatrix(o), bmn, bmx);
        }
        if (have) {
          oj.bbox_min = Xyz(bmn);
          oj.bbox_max = Xyz(bmx);
        }
      }
      if (o.refKind == OccurrenceRef::Assembly) {
        const auto it = leavesByRoot.find(o.id);
        oj.leaf_count =
            it == leavesByRoot.end() ? 0 : static_cast<int>(it->second.size());
        if (it != leavesByRoot.end())
          oj.leaves = it->second;
      }
    }
    return remote::Answer(out);
  }
  // One occurrence riding on another (ui::AttachOccurrence, the context
  // menu's Detach too): every argument read before anything changes.
  if (m == "attach_occurrence") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const uint64_t occId = p.at("occurrence").get<uint64_t>();
    const json& to = p.at("to");
    uint64_t parentId = 0;
    if (!to.is_null()) {
      if (to.get<int64_t>() <= 0)
        throw std::runtime_error(
            "`to` is an occurrence id, or null to detach. Occurrences: " +
            OccurrenceCandidates(*state.assembly));
      parentId = to.get<uint64_t>();
    }
    std::optional<AttachSeat> seat;
    bool hole = false;
    if (p.contains("seat")) {
      const json& sj = p.at("seat");
      if (parentId == 0)
        throw std::runtime_error(
            "a seat is on what it rides on: give `to` with `seat`");
      if (sj.is_string()) {
        if (sj.get<std::string>() != "hole")
          throw std::runtime_error("seat is {face, axis} or \"hole\"");
        hole = true;
      } else {
        for (const auto& [k, v] : sj.items())
          if (k != "face" && k != "axis" && k != "inner_path")
            throw std::runtime_error("seat takes face, axis and inner_path, "
                                     "not `" +
                                     k + "`");
        const auto ref = [&](const char* key) {
          if (!sj.contains(key) || !sj.at(key).is_object() ||
              !sj.at(key).contains("feature_id") ||
              !sj.at(key).contains("element") ||
              !sj.at(key).at("feature_id").is_number_unsigned() ||
              !sj.at(key).at("element").is_string())
            throw std::runtime_error(
                std::string("seat.") + key +
                " is {feature_id, element}: a face of the part `to` places "
                "(list_elements); `face` the plane it bears on, `axis` the "
                "cylinder or cone centring it");
          return ElementRef{sj.at(key).at("feature_id").get<uint64_t>(),
                            sj.at(key).at("element").get<std::string>()};
        };
        AttachSeat& st = seat.emplace();
        st.face = ref("face");
        st.axis = ref("axis");
        if (sj.contains("inner_path")) {
          if (!sj.at("inner_path").is_array())
            throw std::runtime_error(
                "seat.inner_path is a list of occurrence ids");
          for (const json& e : sj.at("inner_path")) {
            if (!e.is_number_unsigned())
              throw std::runtime_error(
                  "seat.inner_path is a list of occurrence ids");
            st.innerPath.push_back(e.get<uint64_t>());
          }
        }
      }
    }
    std::string why;
    if (!ui::AttachOccurrence(state, occId, parentId, seat ? &*seat : nullptr,
                              hole, &why)) {
      if (why.starts_with("no occurrence"))
        why += ". Occurrences: " + OccurrenceCandidates(*state.assembly);
      throw std::runtime_error(why);
    }
    return remote::Answer(OccurrenceEditedOf(*state.assembly->FindById(occId)));
  }
  // Occurrence property edits. All snapshot for undo, then bump the assembly
  // version so the renderer resyncs. `id` names the occurrence.
  if (m == "set_occurrence_transform" || m == "set_occurrence_visible" ||
      m == "set_occurrence_fixed" || m == "rename_occurrence" ||
      m == "set_occurrence_configuration" || m == "set_occurrence_flexible" ||
      m == "set_occurrence_material" || m == "set_occurrence_in_bom") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const ExprArgs ex(p, {"transform/position"}, state.projectSymbols);
    const RpcParams& p = ex.Params();
    // `occurrence` as well as `id`: every neighbouring RPC names this
    // argument `occurrence`, and these five named it `id` alone.
    if (!p.contains("id") && !p.contains("occurrence"))
      throw std::runtime_error(
          "which occurrence? Pass `occurrence` (or `id`). Occurrences: " +
          OccurrenceCandidates(*state.assembly));
    const uint64_t occId = p.contains("id")
                               ? p.at("id").get<uint64_t>()
                               : p.at("occurrence").get<uint64_t>();
    Occurrence* occ = state.assembly->FindById(occId);
    if (!occ)
      throw std::runtime_error(
          "no occurrence with id " + std::to_string(occId) +
          ". Occurrences: " + OccurrenceCandidates(*state.assembly));
    // A route's part stands fixed at the origin: its run is in the
    // assembly's frame, placed by the parts it passes.
    if (m == "set_occurrence_transform" || m == "set_occurrence_fixed")
      if (const Spring* sp = ui::SpringOfOccurrence(state, occId))
        throw std::runtime_error(
            "'" + occ->name + "' is spring '" + sp->name +
            "''s part, placed by its two ends: move what it joins, or "
            "set_spring");
    if (m == "set_occurrence_transform" || m == "set_occurrence_fixed")
      for (const Route& r : state.assembly->GetRoutes())
        if (r.occurrenceId == occId)
          throw std::runtime_error(
              "'" + occ->name + "' is route '" + r.name +
              "''s part, placed by its stops and via points: move what it "
              "runs between, or set_route");
    // The two a flexible placement is made of go through the SAME actions as
    // the occurrence panel's checkbox and picker (ui/FlexibleActions.h), each
    // its own undo step and solve.
    // The panel's material picker is this same action (ui/FlexibleActions.h).
    if (m == "set_occurrence_material") {
      const json& mj = p.at("material");
      std::string why;
      if (!ui::SetOccurrenceMaterial(
              state, occId,
              mj.is_null() ? std::string() : mj.get<std::string>(), &why))
        throw std::runtime_error(why);
      return remote::Answer(
          OccurrenceEditedOf(*state.assembly->FindById(occId)));
    }
    // The panel's "In BOM" checkbox is this same action.
    if (m == "set_occurrence_in_bom") {
      std::string why;
      if (!ui::SetOccurrenceInBom(state, occId, p.at("in_bom").get<bool>(),
                                  &why))
        throw std::runtime_error(why);
      return remote::Answer(
          OccurrenceEditedOf(*state.assembly->FindById(occId)));
    }
    if (m == "set_occurrence_flexible" || m == "set_occurrence_configuration") {
      std::string why;
      assembly::SolveReport rep;
      bool solved = false;
      if (m == "set_occurrence_flexible") {
        const bool want = p.at("flexible").get<bool>();
        if (!ui::SetOccurrenceFlexible(state, occId, want, &why, &rep))
          throw std::runtime_error(why);
        solved = true;
      } else if (m == "set_occurrence_configuration") {
        // A5/v56: which configuration of the REFERENCED document this
        // placement uses. Named or by id; 0 / "" goes back to that
        // document's active one.
        const uint64_t cfgId =
            PlacedConfiguration(state, occ->refKind, occ->partId, occ->name,
                                p.value("configuration", kNoConfiguration));
        if (!ui::SetOccurrenceConfiguration(state, occId, cfgId, &why, &rep,
                                            &solved))
          throw std::runtime_error(why);
      }
      occ = state.assembly->FindById(occId);
      OccurrenceEdited out = OccurrenceEditedOf(*occ);
      if (solved) {
        OccurrenceSolve& solve = out.solve.emplace();
        solve.errored_mates = rep.erroredMates;
        if (occ->flexible)
          solve.flexible = FlexibleRowOf(state, rep, occ->id);
      }
      return remote::Answer(out);
    }
    // A refused call changes nothing: the hand is checked before the
    // snapshot.
    std::optional<bool> mirror;
    if (m == "set_occurrence_transform" && p.at("transform").is_object() &&
        p.at("transform").contains("mirror")) {
      const json& mj = p.at("transform").at("mirror");
      if (!mj.is_boolean())
        throw std::runtime_error("transform.mirror must be true or false");
      mirror = mj.get<bool>();
      if (*mirror)
        if (const std::string why = ui::MirrorRefusal(state, *occ);
            !why.empty())
          throw std::runtime_error("cannot place mirrored: " + why);
    }
    ui::SnapshotAssembly(state);
    if (m == "set_occurrence_transform") {
      if (mirror)
        occ->mirror = *mirror;
      // EITHER HALF ALONE. `add_occurrence` treats `orientation` as optional
      // and places a part from `{position}` by itself; this threw the raw
      // nlohmann error `key 'orientation' not found`, which names neither
      // the RPC nor the field that is optional three lines away in the same
      // document. Moving a part along one axis is the common case, and the
      // occurrence's current pose is the only sensible default for the half
      // the caller did not mention.
      const auto t = NormalizeTransform(p.at("transform"));
      if (t.contains("position")) {
        const glm::dvec3 at =
            remote::Vec3Param(t.at("position"), "transform.position");
        std::array<std::string, 3> texts;
        for (int k = 0; k < 3; k++)
          ex.Bind("transform/position", texts[k], k);
        // A position its mates decide is not an input: an expression there
        // would be undone by every solve
        // (docs/assemblies/README.md#numbers-that-are-expressions).
        const bool bound =
            !texts[0].empty() || !texts[1].empty() || !texts[2].empty();
        if (bound && !occ->fixed)
          for (const Mate& mm : state.assembly->GetMates())
            if (mm.a.occurrenceId == occ->id || mm.b.occurrenceId == occ->id) {
              ui::DropAssemblySnapshot(state); // nothing changed
              throw std::runtime_error(
                  "occurrence '" + occ->name + "' is placed by its mates ('" +
                  mm.name +
                  "' among them), so its position is not an input; fix it "
                  "(set_occurrence_fixed) or give the mate the expression");
            }
        occ->position = at;
        occ->positionExpr = texts;
      }
      if (t.contains("orientation")) {
        occ->orientation =
            remote::QuatParam(t.at("orientation"), "transform.orientation");
      }
      if (!t.contains("position") && !t.contains("orientation") && !mirror)
        throw std::runtime_error(
            "set_occurrence_transform: give `position`, `orientation` "
            "([x,y,z,w]), `rotate` ({axis, angle_deg}) or `mirror` — "
            "whichever you omit keeps its current value, but omitting them "
            "all changes nothing");
    } else if (m == "set_occurrence_visible") {
      occ->visible = p.at("visible").get<bool>();
    } else if (m == "set_occurrence_fixed") {
      occ->fixed = p.at("fixed").get<bool>();
    } else if (m == "rename_occurrence") {
      occ->name = p.at("name").get<std::string>();
    }
    state.assembly->BumpVersion();
    // Moving/grounding an occurrence can shift what the mates solve to (a fixed
    // anchor moved, or a mated occurrence was nudged and must be re-placed).
    std::optional<OccurrenceSolve> solve;
    // A placement set by hand stays where it was put in what its mates leave
    // free: a swivel's ball turned about its bore is not turned back by the
    // ball mate's stored rotation
    // (docs/assemblies/README.md#a-placement-keeps-its-free-dofs).
    std::vector<uint64_t> kept;
    if (m == "set_occurrence_transform")
      kept = ui::KeepFreeDofsOfPlacement(state, occId);
    if (m == "set_occurrence_transform" || m == "set_occurrence_fixed") {
      const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(state);
      solve.emplace().errored_mates = rep.erroredMates;
      // A joint the move pulled apart (docs/assemblies/solver.md
      // #holding-mates): said here, not left for a solve to find.
      if (!rep.heldApartMates.empty())
        solve->held_apart = rep.heldApartMates;
      if (m == "set_occurrence_transform")
        solve->kept_in_mates = kept;
      if (occ->flexible)
        solve->flexible = FlexibleRowOf(state, rep, occ->id);
    }
    occ = state.assembly->FindById(occId);
    OccurrenceEdited out = OccurrenceEditedOf(*occ);
    out.solve = std::move(solve);
    return remote::Answer(out);
  }
  // ---- Mates (A3) ---------------------------------------------------------
  // A connector spec is {occurrence, origin:true} or
  // {occurrence, face:{feature_id, element}}; translated to the on-disk anchor
  // shape and parsed by DocumentIO::MateFromJson.
  if (m == "add_mate") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: rotation_deg_expr, offset_expr, dx_expr, dy_expr
    // rpc-params: rotation_range_deg_expr, offset_range_mm_expr
    // rpc-params: dx_range_mm_expr, dy_range_mm_expr, cone_deg_expr
    // rpc-params: joint, all, per_body, dry_run
    // rpc-params: patterns, replace_fastener_mates
    if (p.contains("joint") && !p.at("joint").is_null()) {
      if (p.contains("patterns"))
        throw std::runtime_error("add_mate takes `joint` or `patterns`, not "
                                 "both: a pattern mate places a part by its "
                                 "holes, a joint says what holds it");
      return remote::Answer(AddJointMateRpc(state, p));
    }
    if (p.contains("patterns"))
      return remote::Answer(AddPatternMateRpc(state, p));
    if (p.contains("replace_fastener_mates"))
      throw std::runtime_error("add_mate `replace_fastener_mates` goes with "
                               "`patterns`");
    if (p.contains("per_body") || p.contains("dry_run"))
      throw std::runtime_error(
          "add_mate `per_body` and `dry_run` go with joining sets (`joint` "
          "with `a` as a list of occurrence paths)");
    if (p.contains("a") && p.at("a").is_array())
      throw std::runtime_error(
          "add_mate with a list on `a` requires `joint` (e.g. {kind: "
          "\"weld\"})");
    if (!p.contains("a") || !p.contains("b"))
      throw std::runtime_error(
          "add_mate needs `a` and `b` (a connector on each occurrence), or "
          "`patterns` (pairs of hole patterns), or `joint` with its sides");
    if (p.contains("all"))
      throw std::runtime_error("add_mate `all` joins each touching face pair "
                               "of a JOINT: it goes with `joint`");
    const ExprArgs ex(p, kMateExprKeys, state.projectSymbols);
    const RpcParams& p = ex.Params();
    std::optional<sketch::ElementPrint> printA, printB;
    auto connToJson = [&state](const json& c,
                               std::optional<sketch::ElementPrint>& printOut) {
      json anchor;
      const Occurrence* o = nullptr;
      if (state.assembly != nullptr && c.contains("occurrence")) {
        if (c.at("occurrence").is_number())
          o = state.assembly->FindById(c.at("occurrence").get<uint64_t>());
        else
          o = UniqueNamed(
              state.assembly->GetOccurrences(),
              c.at("occurrence").get<std::string>(), "occurrence",
              [](const Occurrence& x) -> const std::string& { return x.name; },
              [](const Occurrence& x) { return x.id; });
      }
      // A5: a face anchor names a face of a PART. A placed sub-assembly has
      // none of its own, so refuse it HERE rather than storing a mate that
      // can only ever fail to solve (which is what it used to do, reporting
      // "the part document is not loaded" — a missing-file message for a
      // file that is not missing).
      // A route's part is placed by its stops, as a loop's closing mate is
      // an output (docs/assemblies/routing.md#the-route-part).
      if (o != nullptr && ui::IsSpringPart(state, o->partId))
        throw std::runtime_error(
            "'" + o->name + "' is " +
            // the live part: the spring writes it, not a configuration
            ui::SpringOwnerLabel(state, *ui::PartDocById(state, o->partId)) +
            "'s part, placed by its two ends: it takes no mate. Mate the "
            "parts it joins, or move an end with set_spring");
      if (o != nullptr && ui::IsRoutePart(state, o->partId))
        throw std::runtime_error(
            "'" + o->name + "' is " +
            // the live part: its owner stamp is every configuration's
            ui::RouteOwnerLabel(state, *ui::PartDocById(state, o->partId)) +
            "'s part: a run is placed by the parts it passes, so it takes "
            "no mate. Mate those parts, or move a stop with set_route");
      if (c.contains("toward") && !c.contains("at_mm"))
        throw std::runtime_error("connector 'toward' requires 'at_mm'");
      if (!c.value("origin", false) &&
          (c.contains("face") || c.contains("at_mm")) && o != nullptr) {
        // v57: a face anchor on a sub-assembly is fine WITH a path naming the
        // part inside it whose face is meant — "bolt this bracket to the
        // flange of the pump inside the pump unit". Without one there is
        // still nothing to anchor to: a placed assembly has no faces.
        if (o->refKind == OccurrenceRef::Assembly && !c.contains("inner_path"))
          throw std::runtime_error(
              "'" + o->name +
              "' is a sub-assembly, which has no faces of its own: add "
              "inner_path (the occurrence ids inside it, down to the part "
              "whose face you mean — list_occurrences on that tab), mate it "
              "by origin, or open that assembly and mate the part there");
      }
      if (c.contains("pattern"))
        throw std::runtime_error(
            "a connector on a hole pattern is made with add_mate {patterns: "
            "[{a: {occurrence, pattern}, b: {occurrence, pattern}}]}, which "
            "checks that the two layouts line up");
      if (c.contains("at_mm")) {
        if (c.contains("face") || c.contains("frame") ||
            c.value("origin", false) || c.contains("snap_edge") ||
            c.contains("snap_edge2"))
          throw std::runtime_error(
              "connector 'at_mm' goes in place of 'face', 'frame', or "
              "'origin'");
        if (o == nullptr)
          throw std::runtime_error(
              "connector 'at_mm' needs 'occurrence' (id or name — see "
              "list_occurrences)");
        Connector probe;
        probe.occurrenceId = o->id;
        if (c.contains("inner_path"))
          probe.innerPath = c.at("inner_path").get<std::vector<uint64_t>>();
        const glm::dvec3 atMm = ParseVec3(c.at("at_mm"), "connector 'at_mm'");
        std::optional<glm::dvec3> toward;
        if (c.contains("toward"))
          toward = ParseVec3(c.at("toward"), "connector 'toward'", true);
        const ui::FaceAtPointResult res =
            ui::FaceAtPoint(state, probe, atMm, toward);
        if (!res.face.IsSet())
          throw std::runtime_error("add_mate: " + res.why);
        anchor = {
            {"face",
             {{"feature_id", res.face.featureId}, {"element", res.face.name}}}};
        printOut = res.print;
      } else if (c.contains("frame")) {
        // v86: a named Frame of the occurrence's part — the mate as
        // designed. A name is resolved HERE against that part's history so
        // the stored anchor is an id (names are cosmetic and renamable); a
        // name that is not a Frame there is refused naming the frames that
        // are.
        if (o == nullptr)
          throw std::runtime_error(
              "connector 'frame' needs 'occurrence' (id or name — see "
              "list_occurrences)");
        if (o->refKind == OccurrenceRef::Assembly && !c.contains("inner_path"))
          throw std::runtime_error(
              "'" + o->name +
              "' is a sub-assembly, which has no frames of its own: add "
              "inner_path down to the part whose frame you mean, or mate it "
              "by origin");
        uint64_t partId = o->partId;
        if (c.contains("inner_path")) {
          // Walk the path to the part the frame belongs to.
          const AssemblyDocument* sub = ui::AssemblyDocById(state, o->partId);
          const Occurrence* inner = nullptr;
          for (const json& idj : c.at("inner_path")) {
            if (sub == nullptr)
              throw std::runtime_error(
                  "inner_path goes deeper than the sub-assembly does");
            inner = sub->FindById(idj.get<uint64_t>());
            if (inner == nullptr)
              throw std::runtime_error("inner_path names occurrence " +
                                       idj.dump() + ", which is not inside '" +
                                       o->name + "'");
            sub = inner->refKind == OccurrenceRef::Assembly
                      ? ui::AssemblyDocById(state, inner->partId)
                      : nullptr;
          }
          if (inner != nullptr)
            partId = inner->partId;
        }
        const Document* part = ui::PartDocById(state, partId);
        if (part == nullptr)
          throw std::runtime_error("the part of '" + o->name +
                                   "' is not loaded");
        const json& fv = c.at("frame");
        // A Frame, or a DatumPlane / DatumAxis: what a scanned part, which
        // has no faces to mate, is mated by
        // (docs/modeling/README.md#datums-on-a-scan).
        std::string frames;
        const Feature* hit =
            datumframe::Find(*part, fv, frames, /*published=*/true);
        if (hit == nullptr)
          throw std::runtime_error(
              "no Frame, DatumPlane or DatumAxis " + fv.dump() +
              " on the part of '" + o->name + "'; there: " +
              (frames.empty()
                   ? std::string("none (add_feature type Frame, or a "
                                 "DatumPlane / DatumAxis, on that part)")
                   : frames));
        anchor = {{"frame", hit->GetId()}};
      } else if (c.value("origin", false))
        anchor = {{"origin", true}};
      else if (c.contains("face")) {
        // A bare element name here used to leak a json type error
        // ("cannot use at() with string") instead of the contract.
        if (!c.at("face").is_object() || !c.at("face").contains("feature_id") ||
            !c.at("face").contains("element"))
          throw std::runtime_error(
              "connector 'face' is an object {feature_id, element}: the id of "
              "the feature that CREATED the body (created_by in get_state) "
              "and the element name (list_elements)");
        anchor = {{"face",
                   {{"feature_id", c.at("face").at("feature_id")},
                    {"element", c.at("face").at("element")}}}};
        if (c.contains("snap_edge")) // inference snap (hole center) — v26
          anchor["snap_edge"] = {
              {"feature_id", c.at("snap_edge").at("feature_id")},
              {"element", c.at("snap_edge").at("element")}};
      } else
        throw std::runtime_error(
            "connector needs 'frame: <Frame id|name>', 'origin:true' or "
            "'face:{feature_id,element}'");
      // The RESOLVED id, not what the caller wrote. The lookup above
      // already accepts a name — as the doc promises — but passing the raw
      // value on meant a name reached the parser, which wants a number, and
      // came back as "type must be number, but is string" from a call whose
      // own documentation says id|name.
      if (!c.contains("occurrence"))
        throw std::runtime_error(
            "connector needs 'occurrence' (id or name — see list_occurrences)");
      if (o == nullptr)
        throw std::runtime_error(
            "connector 'occurrence' " + c.at("occurrence").dump() +
            " names nothing in this assembly. Occurrences: " +
            (state.assembly ? OccurrenceCandidates(*state.assembly)
                            : std::string("none")));
      json out{{"occurrence", o->id}, {"anchor", anchor}};
      if (c.contains("inner_path"))
        out["inner_path"] = c.at("inner_path");
      return out;
    };
    Mate mate = [&] {
      json mateJson = {
          {"id", 0},
          {"name", p.value("name", std::string{"Mate"})},
          {"mate_type", p.value("type", std::string{"fastened"})},
          {"a", connToJson(p.at("a"), printA)},
          {"b", connToJson(p.at("b"), printB)},
          {"flipped", p.value("flipped", true)},
          {"rotation", MateRotationRadians(p.contains("rotation_deg"),
                                           p.value("rotation_deg", 0.0), 0.0)},
          {"offset", p.value("offset", 0.0)}};
      if (p.contains("dx"))
        mateJson["dx"] = p.at("dx"); // planar
      if (p.contains("dy"))
        mateJson["dy"] = p.at("dy"); // planar
      if (p.contains("ball_rotation"))
        mateJson["ball_rotation"] = p.at("ball_rotation");
      Mate parsed = DocumentIO::MateFromJson(mateJson);
      if (printA)
        parsed.a.anchor.facePrint = printA;
      if (printB)
        parsed.b.anchor.facePrint = printB;
      return parsed;
    }();
    // Limits (docs/assemblies/README.md#mate-limits), checked against the
    // starting values given here before anything is added.
    // rpc-params: rotation_range_deg, offset_range_mm, dx_range_mm
    // rpc-params: dy_range_mm, cone_deg
    CheckMateRanges(mate, ApplyRangeParams(p, mate));
    BindMate(ex, mate);
    // Both occurrences must exist before we solve against them.
    if (!state.assembly->FindById(mate.a.occurrenceId) ||
        !state.assembly->FindById(mate.b.occurrenceId))
      throw std::runtime_error("mate references a missing occurrence");
    if (const std::string why = ui::SamePlacementRefusal(state, mate.a, mate.b);
        !why.empty())
      throw std::runtime_error("add_mate: " + why);
    // `derive` reads the numbers off where the two parts already lie, which
    // only the app can do: it can see both frames, and the caller is
    // otherwise reduced to trying the eight ways round and testing the
    // result (docs/assemblies/README.md#deriving-a-mate-from-the-placement).
    if (p.contains("derive")) {
      if (mate.type != MateType::Fastened)
        throw std::runtime_error(
            "derive is for a FASTENED mate — the others leave the DOF it "
            "would set free for the solver to move");
      const std::string how = p.at("derive").get<std::string>();
      assembly::MateDerive kind{};
      if (how == "twist")
        kind = assembly::MateDerive::Twist;
      else if (how == "pose")
        kind = assembly::MateDerive::Pose;
      else
        throw std::runtime_error(
            "derive is 'twist' (which side and how far round, anchors "
            "coincident) or 'pose' (all five, holding the parts where they "
            "are); got '" +
            how + "'");
      if (!ui::DeriveMateFromPlacement(state, mate, kind))
        throw std::runtime_error(
            kind == assembly::MateDerive::Twist
                ? "derive: twist cannot read this joint off the placement: "
                  "the two anchors are not square to one axis, so no turn "
                  "about the connector axis seats one on the other. "
                  "derive: pose holds them where they are; or place the "
                  "part roughly right first, or mate frames that share an "
                  "axis"
                : "derive cannot read this joint off the placement: a "
                  "connector does not resolve to a frame");
    }
    ui::SnapshotAssembly(state);
    const uint64_t id = state.assembly->AddMate(mate);
    (void)assembly::EvaluateExprs(*state.assembly, state.projectSymbols);
    const int errored = ui::SolveActiveAssembly(state);
    // MateJson, not MateToJson: the same shape `list_mates` reports, which
    // matters now that `derive` decides some of these numbers — the reply is
    // where a caller reads what the app chose, and it should not have to
    // convert radians to know.
    MateAdded out = MateAddedOf(*state.assembly->FindMateById(id));
    // errored_mates is the GLOBAL count after the re-solve (an earlier
    // broken mate keeps it non-zero even when THIS mate is fine) — name the
    // actual offenders so a script never has to guess which one failed.
    SolveNews(*state.assembly, errored, out);
    if (const Mate* mm = state.assembly->FindMateById(id);
        mm && !mm->error.empty())
      out.error = mm->error;
    return remote::Answer(out);
  }
  if (m == "set_mate" && p.contains("path") && !p.at("path").is_null() &&
      !p.at("path").empty()) {
    // v129: POSE a mate inside a flexible placement — this placement's own
    // value, kept on its occurrence; the sub-assembly's document is shared
    // by every placement of it and is not touched.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: rotation_deg_expr, offset_expr
    const ExprArgs ex(p, {"rotation_deg", "offset"}, state.projectSymbols);
    const RpcParams& p = ex.Params();
    std::vector<uint64_t> path;
    const Mate* mate =
        MateFromRequest(state, p, "path", p.at("id").get<uint64_t>(), path);
    for (const char* k :
         {"a", "b", "flipped", "name", "dx", "dy", "ball_rotation",
          "rotation_range_deg", "offset_range_mm", "dx_range_mm", "dy_range_mm",
          "cone_deg", "joint"})
      if (p.contains(k))
        throw std::runtime_error(
            std::string(k) +
            " is the sub-assembly's to edit, on its own tab; "
            "a mate inside a flexible placement takes rotation_deg "
            "or offset here — this placement's pose of it");
    const bool turn = p.contains("rotation_deg");
    const MateDof dof = turn ? MateDof::Rotation : MateDof::Offset;
    if (!turn && !p.contains("offset"))
      throw std::runtime_error("set_mate with a path poses the mate: give "
                               "rotation_deg or offset");
    if (!assembly::MateHasDof(mate->type, dof))
      throw std::runtime_error("mate " + std::to_string(mate->id) + " (" +
                               mate->name + ") has no " +
                               DocumentIO::MateDofToString(dof) + " to set");
    const Occurrence* F = state.assembly->FindById(path.front());
    const AssemblyDocument* sub = ui::AssemblyDocById(state, F->partId);
    if (const Configuration* c = sub->ConfigurationFor(F->configurationId))
      if (const MateOverride* hold = c->OverrideForMate(mate->id))
        if ((turn && hold->rotation) || (!turn && hold->offset))
          throw std::runtime_error(
              "mate " + std::to_string(mate->id) + "'s " +
              (turn ? "rotation" : "offset") + " is held by '" + F->name +
              "''s configuration '" + c->name +
              "' — choose another with set_occurrence_configuration");
    const double current =
        assembly::MateDofAt(*state.assembly, path, mate->id, dof,
                            ui::AssemblyResolverFor(state))
            .value_or(0.0);
    const double value =
        turn ? MateRotationRadians(p.contains("rotation_deg"),
                                   p.value("rotation_deg", 0.0), current)
             : p.at("offset").get<double>();
    // The sub-assembly's own limit holds this placement's pose of it too.
    if (std::string why = assembly::RangeRefusal(*mate, dof, value);
        !why.empty())
      throw std::runtime_error(why);
    ui::SnapshotAssembly(state);
    assembly::SetMateDofAt(*state.assembly, path, mate->id, dof, value,
                           ui::AssemblyResolverFor(state));
    // This placement's pose of it takes the call's text, or loses it to a
    // number given alone.
    for (InnerMateDof& d :
         state.assembly->FindById(path.front())->innerMateDofs)
      if (d.mate == mate->id) {
        ex.Bind("rotation_deg", d.rotation.expr);
        ex.Bind("offset", d.offset.expr);
      }
    const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(
        state, assembly::Driven{mate->id, dof, path});
    MateSet out;
    out.id = mate->id;
    out.path = path;
    out.name = mate->name;
    const Occurrence* after = state.assembly->FindById(path.front());
    if (const InnerMateDof* d = after->FindInnerMateDof(mate->id)) {
      out.rotation = d->rotation.value;
      out.rotation_deg = d->rotation.Degrees();
      out.rotation_deg_expr = ExprTextOf(d->rotation.expr);
      out.offset = d->offset.value;
      out.offset_expr = ExprTextOf(d->offset.expr);
    }
    out.errored_mates = rep.erroredMates;
    if (!rep.limits.empty())
      out.limits_held = LimitsOf(rep);
    for (const assembly::SolveReport::InnerMate& im : rep.innerMates)
      if (im.occurrence == path.front() && im.mate == mate->id &&
          !im.error.empty())
        out.error = im.error;
    return remote::Answer(out);
  }
  if (m == "set_mate") {
    // The branch above takes a non-empty `path`; this one an empty one.
    // rpc-params: path
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: rotation_deg_expr, offset_expr, dx_expr, dy_expr
    // rpc-params: rotation_range_deg_expr, offset_range_mm_expr
    // rpc-params: dx_range_mm_expr, dy_range_mm_expr, cone_deg_expr
    const ExprArgs ex(p, kMateExprKeys, state.projectSymbols);
    const RpcParams& p = ex.Params();
    Mate* mate = state.assembly->FindMateById(p.at("id").get<uint64_t>());
    if (!mate)
      throw std::runtime_error("no such mate");
    // A DOF the active configuration holds is the configuration's to set:
    // writing the mate here would edit the AUTHORED value under the hold —
    // another configuration's mate — and move nothing on screen.
    if (const MateOverride* hold = state.assembly->MateOverrideFor(mate->id)) {
      const bool turn = p.contains("rotation_deg");
      if ((turn && hold->rotation) || (p.contains("offset") && hold->offset)) {
        const Configuration* c = state.assembly->ActiveConfig();
        throw std::runtime_error(
            "mate " + std::to_string(mate->id) + "'s " +
            (turn && hold->rotation ? "rotation" : "offset") +
            " is held by configuration '" + (c ? c->name : "") + "' (id " +
            std::to_string(c ? c->id : 0) +
            ") — change the hold with set_configuration(mate_overrides), or "
            "set_active_configuration(0) to edit the mate itself");
      }
    }
    // Edited on a copy, checked, and only then written: a refused call
    // changes nothing (docs/scripting/rpc.md#a-refused-call-changes-nothing).
    Mate edited = *mate;
    const bool hasA = p.contains("a");
    const bool hasB = p.contains("b");
    const bool willBeJoint = p.contains("joint") ? !p.at("joint").is_null()
                                                 : edited.joint.has_value();
    std::optional<glm::dvec3> atA, towardA, atB, towardB;
    if (hasA) {
      const ParsedSetConnector sa =
          ResolveConnectorForSetMate(state, p.at("a"), "a", willBeJoint);
      edited.a = sa.conn;
      atA = sa.atMm;
      towardA = sa.toward;
    }
    if (hasB) {
      const ParsedSetConnector sb =
          ResolveConnectorForSetMate(state, p.at("b"), "b", willBeJoint);
      edited.b = sb.conn;
      atB = sb.atMm;
      towardB = sb.toward;
    }
    if (hasA || hasB) {
      if (const std::string why =
              ui::SamePlacementRefusal(state, edited.a, edited.b);
          !why.empty())
        throw std::runtime_error("set_mate: " + why);
      if (willBeJoint) {
        ui::ResolveJointPointConnectors(state, edited, atA, towardA, atB,
                                        towardB, "set_mate");
      } else {
        if (atA) {
          const ui::FaceAtPointResult res =
              ui::FaceAtPoint(state, edited.a, *atA, towardA);
          if (!res.face.IsSet())
            throw std::runtime_error("set_mate `a`: " + res.why);
          edited.a.anchor.face = res.face;
          edited.a.anchor.facePrint = res.print;
        }
        if (atB) {
          const ui::FaceAtPointResult res =
              ui::FaceAtPoint(state, edited.b, *atB, towardB);
          if (!res.face.IsSet())
            throw std::runtime_error("set_mate `b`: " + res.why);
          edited.b.anchor.face = res.face;
          edited.b.anchor.facePrint = res.print;
        }
      }
    }
    std::vector<RangedValue> named;
    if (p.contains("rotation_deg")) {
      edited.rotation = MateRotationRadians(true, p.value("rotation_deg", 0.0),
                                            edited.rotation);
      named.push_back(RangedValue::Rotation);
    }
    if (p.contains("offset")) {
      edited.offset = p.at("offset").get<double>();
      named.push_back(RangedValue::Offset);
    }
    if (p.contains("flipped"))
      edited.flipped = p.at("flipped").get<bool>();
    if (p.contains("name"))
      edited.name = p.at("name").get<std::string>();
    if (p.contains("dx")) {
      edited.dx = p.at("dx").get<double>(); // planar
      named.push_back(RangedValue::Dx);
    }
    if (p.contains("dy")) {
      edited.dy = p.at("dy").get<double>(); // planar
      named.push_back(RangedValue::Dy);
    }
    if (p.contains("ball_rotation")) { // ball [x,y,z,w]
      edited.ballRotation =
          remote::QuatParam(p.at("ball_rotation"), "ball_rotation");
      named.push_back(RangedValue::Cone);
    }
    // Limits (docs/assemblies/README.md#mate-limits): a value outside its
    // range is refused naming the range, never clamped.
    // rpc-params: rotation_range_deg, offset_range_mm, dx_range_mm
    // rpc-params: dy_range_mm, cone_deg
    for (RangedValue v : ApplyRangeParams(p, edited))
      named.push_back(v);
    std::erase_if(named, [&](RangedValue v) {
      const auto freed = assembly::RangedValuesFor(edited.type);
      return std::find(freed.begin(), freed.end(), v) == freed.end();
    });
    CheckMateRanges(edited, named);
    BindMate(ex, edited);
    // rpc-params: joint
    // A joint made, changed or cleared
    // (docs/assemblies/README.md#joints-and-attachment). Made, cleared or
    // re-anchored, the connector frames change (a joint's stands on its
    // face's surface), so a fastened mate reads its pose again off where
    // the parts stand unless this call explicitly stated a pose.
    const bool wasJoint = edited.joint.has_value();
    if (p.contains("joint")) {
      if (p.at("joint").is_null())
        edited.joint.reset();
      else
        edited.joint = DocumentIO::MateJointFromJson(p.at("joint"));
    }
    if (edited.a.anchor.patternId != 0 || edited.b.anchor.patternId != 0) {
      if (edited.a.anchor.patternId == 0 || edited.b.anchor.patternId == 0)
        throw std::runtime_error(
            "set_mate: a pattern mate needs a hole-pattern connector on both "
            "sides");
      if (edited.type != MateType::Fastened || !edited.flipped ||
          edited.joint.has_value() || edited.dx != 0.0 || edited.dx.Bound() ||
          edited.dy != 0.0 || edited.dy.Bound() || edited.rotation != 0.0 ||
          edited.rotation.Bound() || edited.rotationRange ||
          edited.offsetRange || edited.dxRange || edited.dyRange ||
          edited.coneRad)
        throw std::runtime_error(
            "set_mate: a pattern mate is fastened and flipped with only "
            "`offset` (no rotation, dx/dy, limits or joint)");
      if (hasA || hasB) {
        std::string why;
        const auto pa = assembly::ResolveConnectorPattern(
            edited.a, *state.assembly, ui::PartResolverFor(state),
            ui::AssemblyResolverFor(state), &why);
        const auto pb = assembly::ResolveConnectorPattern(
            edited.b, *state.assembly, ui::PartResolverFor(state),
            ui::AssemblyResolverFor(state), &why);
        if (!pa || !pb)
          throw std::runtime_error("set_mate: " + why);
        const assembly::PatternComparison cmp =
            assembly::ComparePatterns(*pa, *pb);
        if (!cmp.ok)
          throw std::runtime_error(
              "set_mate: " +
              (cmp.behind.empty() ? cmp.text : cmp.behind + ": " + cmp.text));
      }
    }
    if (edited.joint.has_value()) {
      DocumentIO::CheckJointMate(edited);
      if (!wasJoint || hasA || hasB) {
        const attach::FaceGap g =
            attach::JointGap(edited, ui::FlattenActiveAssembly(state));
        if (!g.mm)
          throw std::runtime_error("set_mate {joint}: " + g.why);
        if (*g.mm > attach::kJointTouchMm)
          throw std::runtime_error(
              "set_mate {joint}: the two faces are " +
              std::format("{:.3f}", *g.mm) +
              " mm apart; a joint joins faces that touch (within " +
              std::format("{:.2f}", attach::kJointTouchMm) + " mm)");
      }
    }
    if ((wasJoint != edited.joint.has_value() ||
         (edited.joint.has_value() && (hasA || hasB))) &&
        edited.type == MateType::Fastened && !p.contains("rotation_deg") &&
        !p.contains("offset") && !p.contains("ball_rotation")) {
      if (!ui::DeriveMateFromPlacement(state, edited,
                                       assembly::MateDerive::Pose))
        throw std::runtime_error("set_mate {joint}: a connector does not "
                                 "resolve to a frame");
    }
    const bool droveDof = p.contains("rotation_deg") || p.contains("offset") ||
                          p.contains("dx") || p.contains("dy") ||
                          p.contains("ball_rotation");
    CheckRelationsInRange(*state.assembly, edited, ui::PartResolverFor(state),
                          droveDof ? edited.id : 0);
    ui::SnapshotAssembly(state);
    *mate = edited;
    // Its problems as they now stand (a text it was given, a range moved).
    (void)assembly::EvaluateExprs(*state.assembly, state.projectSymbols);
    // The mate just edited drives whatever it is related to when one of its
    // DOFs was stated; when only a connector changed, relations propagate
    // forward from their drivers instead.
    (void)assembly::PropagateRelations(*state.assembly, droveDof ? mate->id : 0,
                                       ui::PartResolverFor(state));
    // Hold what was just set: in a closed loop the solver would otherwise
    // treat this DOF as one more unknown and move it.
    const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(
        state, droveDof ? assembly::Driven{mate->id, p.contains("offset")
                                                         ? MateDof::Offset
                                                         : MateDof::Rotation}
                        : assembly::Driven{});
    mate = state.assembly->FindMateById(edited.id);
    MateSet out = MateSetOf(*mate);
    if (!mate->error.empty())
      out.error = mate->error;
    if (mate->hold == HoldState::HeldApart)
      out.status = "held_apart";
    if (rep.erroredMates > 0)
      out.errored_mates = rep.erroredMates;
    // A loop held against a limit says so here, in the call that moved it:
    // which mate, which limit, and where it stands.
    if (!rep.limits.empty())
      out.limits_held = LimitsOf(rep);
    return remote::Answer(out);
  }
  if (m == "remove_mate") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    ui::SnapshotAssembly(state);
    if (!state.assembly->RemoveMate(p.at("id").get<uint64_t>())) {
      state.assemblyHistory.undo.pop_back(); // nothing changed; drop snapshot
      throw std::runtime_error("no such mate");
    }
    ui::SolveActiveAssembly(state); // freed occurrences keep their last pose
    return remote::Answer(ProjectEdit{});
  }
  if (m == "list_patterns") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly -- switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: occurrences
    return remote::Answer(PatternListOf(state, p));
  }
  if (m == "list_mates") {
    // rpc-params: path
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    MateList out;
    // A flexible placement's mates as THAT placement runs them: its
    // configuration, its poses, the errors its last solve left.
    if (const std::optional<ListPath> at = ListPathOf(state, p)) {
      const Occurrence& F = *at->placement;
      const Configuration* cfg = at->sub->ConfigurationFor(F.configurationId);
      for (Mate mate : at->sub->GetMates()) {
        if (const InnerMateDof* d = F.FindInnerMateDof(mate.id)) {
          mate.rotation = d->rotation;
          mate.offset = d->offset;
          mate.dx = d->dx;
          mate.dy = d->dy;
          mate.ballRotation = d->ballRotation;
        }
        mate.error = InnerErrorOf(F, InnerError::Kind::Mate, mate.id);
        mate.residualMm = 0.0;
        MateRow& mj = out.mates.emplace_back(MateRowOf(mate));
        if (!mate.error.empty())
          mj.error = mate.error;
        if (at->sub->MateSuppressedIn(F.configurationId, mate.id)) {
          mj.suppressed = true;
          mj.status = "suppressed";
        }
        if (const MateOverride* hold =
                cfg != nullptr ? cfg->OverrideForMate(mate.id) : nullptr) {
          MateHeld& h = mj.held.emplace();
          if (hold->rotation) {
            h.rotation = hold->rotation->value;
            h.rotation_deg = hold->rotation->Degrees();
          }
          if (hold->offset)
            h.offset = hold->offset->value;
        }
      }
      return remote::Answer(out);
    }
    for (const Mate& mate : state.assembly->GetMates()) {
      // Same word as solve_assembly's. list_mates does not re-solve, so
      // "redundant" is not knowable here: a mate is either carrying an
      // error from the last solve, or it is satisfied.
      MateRow& mj = out.mates.emplace_back(MateRowOf(mate));
      PatternFieldsOf(state, mate, mj);
      if (!mate.error.empty())
        mj.error = mate.error;
      if (mate.residualMm > 0.0) // a loop this mate closes did not close
        mj.residual_mm = mate.residualMm;
      // The active configuration's overlay (v101). rotation/offset above
      // are the AUTHORED values; the part is placed at the held ones, and a
      // caller reading only the former saw a mate and a placement disagree.
      if (state.assembly->MateSuppressed(mate.id)) {
        mj.suppressed = true;
        mj.status = "suppressed";
      }
      if (const MateOverride* hold = state.assembly->MateOverrideFor(mate.id)) {
        MateHeld& h = mj.held.emplace();
        if (hold->rotation) {
          h.rotation = hold->rotation->value;
          h.rotation_deg = hold->rotation->Degrees();
        }
        if (hold->offset)
          h.offset = hold->offset->value;
      }
    }
    return remote::Answer(out);
  }
  if (m == "add_relation") {
    // rpc-params: values_deg, values_mm
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: ratio_expr, phase_expr, constant_expr, start_deg_expr
    // rpc-params: step_deg_expr, step_mm_expr, duration_deg_expr
    // rpc-params: period_deg_expr, lift_expr
    const ExprArgs ex(p, kRelationExprKeys, state.projectSymbols);
    const RpcParams& p = ex.Params();
    Relation r;
    r.kind =
        DocumentIO::RelationKindFromString(p.at("type").get<std::string>());
    if (r.kind != RelationKind::Epicyclic)
      for (const char* k : {"teeth_planet_sun", "teeth_planet_ring"})
        if (p.contains(k))
          throw std::runtime_error(std::string(k) +
                                   " is an epicyclic's (a stepped planet's "
                                   "gear meshing the sun or the ring), not a " +
                                   DocumentIO::RelationKindToString(r.kind) +
                                   "'s");
    if (r.TwoInputs()) {
      Relation made = TwoInputsFromRequest(state, p, r.kind);
      ui::SnapshotAssembly(state);
      const uint64_t id = state.assembly->AddRelation(std::move(made));
      ui::SolveActiveAssembly(state);
      return remote::Answer(
          RelationEditedOf(*state.assembly->FindRelationById(id)));
    }
    if (r.HasTerms()) {
      // Over several mates (v171,
      // docs/assemblies/relations.md#relations-over-several-mates): the
      // members are named by role, not a and b, and the constant is not a
      // phase in one member's unit.
      for (const char* k : {"a", "b", "a_path", "b_path"})
        if (p.contains(k))
          throw std::runtime_error(
              std::string("a ") + DocumentIO::RelationKindToString(r.kind) +
              " relation names its members, not a and b: " +
              (r.kind == RelationKind::LinearN
                   ? "terms [{mate, dof?, coefficient}, ...]"
               : r.kind == RelationKind::Epicyclic
                   ? "sun, ring and carrier"
                   : "planet, sun and carrier"));
      if (p.contains("ratio"))
        throw std::runtime_error(
            std::string("a ") + DocumentIO::RelationKindToString(r.kind) +
            " relation has no ratio: " +
            (r.kind == RelationKind::LinearN
                 ? "each term carries its coefficient"
                 : "its coefficients follow from the tooth counts"));
      if (p.contains("phase"))
        throw std::runtime_error(
            "a relation over several mates takes `constant` (sum of "
            "coefficient * dof), not a phase in one member's unit");
      // rpc-params: sun, ring, carrier, planet
      // rpc-params: teeth_sun, teeth_ring, teeth_planet
      const auto member = [&](const char* key) {
        return TermFromRequest(state, p.at(key), key, false);
      };
      const auto teeth = [&](const char* key) {
        return TeethFromRequest(p.at(key), key);
      };
      std::vector<Relation> made;
      if (r.kind == RelationKind::LinearN) {
        // Required of this kind only, so optional in the row.
        // rpc-params: terms
        const json& terms = p.at("terms");
        if (!terms.is_array())
          throw std::runtime_error(
              "terms is [{mate, path?, dof?, coefficient}, ...]");
        for (size_t i = 0; i < terms.size(); i++)
          r.terms.push_back(TermFromRequest(
              state, terms.at(i), "term " + std::to_string(i + 1), true));
        r.ratio = 1.0;
        made.push_back(std::move(r));
      } else if (r.kind == RelationKind::Epicyclic) {
        // rpc-params: teeth_planet_sun, teeth_planet_ring
        // Stepped planets (docs/assemblies/relations.md#stepped-planets):
        // the planet's gear meshing the sun and the one meshing the ring,
        // given as a pair.
        if (p.contains("teeth_planet_sun") != p.contains("teeth_planet_ring"))
          throw std::runtime_error(
              "a stepped planet has two counts: teeth_planet_sun (its gear "
              "meshing the sun) and teeth_planet_ring (the one meshing the "
              "ring); give both, or neither for a simple planet");
        const bool stepped = p.contains("teeth_planet_sun");
        made.push_back(assembly::MakeEpicyclic(
            member("sun"), member("ring"), member("carrier"),
            teeth("teeth_sun"), teeth("teeth_ring"),
            stepped ? teeth("teeth_planet_sun") : 0,
            stepped ? teeth("teeth_planet_ring") : 0));
        // Each planet's own turn on the carrier, which the Willis
        // equation does not give: a planet relation per planet.
        if (p.contains("planets")) {
          const json& planets = p.at("planets");
          if (!planets.is_array())
            throw std::runtime_error(
                "planets is [{mate, teeth, path?, constant?}, ...]");
          for (size_t i = 0; i < planets.size(); i++) {
            const json& pj = planets.at(i);
            const std::string role = "planet " + std::to_string(i + 1);
            if (!pj.is_object() || (!stepped && !pj.contains("teeth")))
              throw std::runtime_error(role +
                                       " is {mate, teeth, path?, constant?}");
            // A stepped planet turns on its carrier by the gear that meshes
            // the sun: its count is the relation's, and a different one is
            // a second statement of it that disagrees.
            int zp = stepped ? made[0].planetTeethSun : 0;
            if (pj.contains("teeth")) {
              const int given =
                  TeethFromRequest(pj.at("teeth"), role + " teeth");
              if (stepped && given != zp)
                throw std::runtime_error(
                    role + " has " + std::to_string(given) +
                    " teeth, but a stepped planet meshes the sun with "
                    "teeth_planet_sun (" +
                    std::to_string(zp) +
                    "): leave teeth out, it is that count");
              zp = given;
            }
            auto bare = pj;
            bare.erase("teeth");
            bare.erase("constant");
            Relation planet = assembly::MakePlanet(
                TermFromRequest(state, bare, role, false), made[0].terms[0],
                made[0].terms[2], zp, made[0].terms[0].teeth);
            planet.name = p.value("name", std::string{}).empty()
                              ? std::string{}
                              : p.value("name", std::string{}) + " / " + role;
            if (pj.contains("constant"))
              planet.phase = pj.at("constant").get<double>();
            else
              planet.phase = ui::ConstantAsItStands(state, planet);
            made.push_back(std::move(planet));
          }
        }
      } else {
        made.push_back(assembly::MakePlanet(
            member("planet"), member("sun"), member("carrier"),
            teeth("teeth_planet"), teeth("teeth_sun")));
      }
      made[0].name = p.value("name", std::string{});
      made[0].phase = p.contains("constant")
                          ? p.at("constant").get<double>()
                          : ui::ConstantAsItStands(state, made[0]);
      BindRelation(ex, made[0], state.projectSymbols);
      for (const Relation& each : made)
        if (std::string why = assembly::RelationProblem(
                *state.assembly, each, ui::AssemblyResolverFor(state));
            !why.empty())
          throw std::runtime_error(why);
      // One planet mate named twice across the planets is a member used
      // twice too, though no single relation shows it.
      for (size_t i = 1; i < made.size(); i++)
        for (size_t k = 1; k < i; k++)
          if (made[i].terms[2].mate == made[k].terms[2].mate &&
              made[i].terms[2].path == made[k].terms[2].path)
            throw std::runtime_error("mate " +
                                     std::to_string(made[i].terms[2].mate) +
                                     " is planet " + std::to_string(k) +
                                     " and planet " + std::to_string(i) +
                                     " — each planet turns on a mate of its "
                                     "own");
      // Gears share an axis direction: a member more than 5 degrees off the
      // first one's is named, as a gear pair's skew axles are.
      std::vector<std::string> warnings;
      if (r.kind != RelationKind::LinearN) {
        std::optional<glm::dvec3> axis;
        for (const Relation& each : made)
          for (size_t i = 0; i < each.terms.size(); i++) {
            const RelationTerm& t = each.terms[i];
            const Mate* m =
                assembly::MateAtPath(*state.assembly, t.path, t.mate,
                                     ui::AssemblyResolverFor(state));
            const auto f = m ? ui::MateConnectorWorldAt(state, t.path, m->a)
                             : std::nullopt;
            if (!f)
              continue;
            const glm::dvec3 z = glm::normalize(glm::dvec3((*f)[2]));
            if (!axis)
              axis = z;
            else if (std::abs(glm::dot(*axis, z)) < 0.9962)
              warnings.push_back(
                  "the " + assembly::RelationTermRole(each, i) +
                  "'s axis (mate " + std::to_string(t.mate) + ") is " +
                  std::to_string(glm::degrees(
                      std::acos(std::min(1.0, std::abs(glm::dot(*axis, z)))))) +
                  " degrees off the sun's: an epicyclic train turns about "
                  "one axis");
          }
      }
      ui::SnapshotAssembly(state);
      std::vector<uint64_t> ids;
      for (Relation& each : made)
        ids.push_back(state.assembly->AddRelation(std::move(each)));
      ui::SolveActiveAssembly(state);
      RelationEdited out =
          RelationEditedOf(*state.assembly->FindRelationById(ids[0]));
      if (ids.size() > 1) {
        std::vector<RelationRow>& planets = out.planets.emplace();
        for (size_t i = 1; i < ids.size(); i++)
          planets.push_back(
              RelationEditedOf(*state.assembly->FindRelationById(ids[i])));
      }
      if (!warnings.empty())
        out.warnings = warnings;
      return remote::Answer(out);
    }
    // A relation over several mates names them by role above, so a and b
    // are required of the two-mate kinds only.
    // rpc-params: a, b
    r.mateA = p.at("a").get<uint64_t>();
    r.mateB = p.at("b").get<uint64_t>();
    // rpc-params: a_path, b_path
    // v129: either side may be a mate inside a flexible placement, named
    // {a_path | b_path: [occurrence id], a | b: its sub-assembly's mate id}.
    const Mate* a = MateFromRequest(state, p, "a_path", r.mateA, r.mateAPath);
    const Mate* b = MateFromRequest(state, p, "b_path", r.mateB, r.mateBPath);
    for (const std::vector<uint64_t>* path : {&r.mateAPath, &r.mateBPath})
      if (!path->empty() &&
          (DocumentIO::RelationKindFromString(
               p.at("type").get<std::string>()) == RelationKind::Freewheel ||
           DocumentIO::RelationKindFromString(
               p.at("type").get<std::string>()) == RelationKind::Click))
        throw std::runtime_error(
            "a freewheel or a click into a flexible placement is refused: its "
            "history (lead) would be per-placement state — gear, chain, "
            "rack, screw, linear and cam relations can name an inner mate");
    const bool samePath = r.mateAPath == r.mateBPath;
    if (r.kind != RelationKind::Linear)
      for (const char* k : {"dof_a", "ratio_mm_per_deg", "ratio_deg_per_mm"})
        if (p.contains(k))
          throw std::runtime_error(
              std::string(k) + " is a linear relation's, not a " +
              DocumentIO::RelationKindToString(r.kind) +
              "'s: the kind fixes which DOF of a it drives from");
    if (r.kind != RelationKind::Contact)
      for (const char* k :
           {"cam", "follower", "cam_body", "follower_body", "toward", "roller"})
        if (p.contains(k))
          throw std::runtime_error(std::string(k) +
                                   " is a contact relation's (type contact), "
                                   "not a " +
                                   DocumentIO::RelationKindToString(r.kind) +
                                   "'s");
    if (r.kind == RelationKind::Contact &&
        (!r.mateAPath.empty() || !r.mateBPath.empty()))
      throw std::runtime_error(
          "a contact relation couples two mates of this assembly; a_path and "
          "b_path (a mate inside a flexible placement) are refused");
    r.name = p.value("name", std::string{});
    r.phase = p.value("phase", 0.0);
    if (p.contains("drives") && r.kind != RelationKind::Freewheel &&
        r.kind != RelationKind::Click)
      throw std::runtime_error(
          "drives is a freewheel's or a click's direction; a " +
          std::string(DocumentIO::RelationKindToString(r.kind)) +
          " drives both ways");
    r.threadPart = p.value("thread_part", uint64_t{0});
    r.threadFeature = p.value("thread_feature", uint64_t{0});
    if ((r.threadPart || r.threadFeature) && r.kind != RelationKind::Screw)
      throw std::runtime_error(
          "thread references are only valid on screw relations");
    // The kind fixes which DOF of each mate is coupled, and how the ratio is
    // derived from the kind's own numbers.
    switch (r.kind) {
    case RelationKind::Gear:
    case RelationKind::Chain:
      // A chain is a gear whose ratio KEEPS its sign: a chain or a belt
      // turns both sprockets the same way. Expressing one as a gear with a
      // negated tooth count works and makes the sign a thing to remember
      // instead of a thing to say, which is how a reversed conveyor gets
      // modelled. So is an INTERNAL gear (v171): a planet in its ring
      // turns the same way as the ring.
      r.dofA = r.dofB = MateDof::Rotation;
      r.internal = p.value("internal", false);
      if (r.internal && r.kind != RelationKind::Gear)
        throw std::runtime_error(
            "internal is a gear's (one meshing inside a ring); a chain keeps "
            "its sign already");
      if (p.contains("teeth_a") || p.contains("teeth_b")) {
        if (!p.contains("teeth_a") || !p.contains("teeth_b"))
          throw std::runtime_error(
              std::string("a ") + DocumentIO::RelationKindToString(r.kind) +
              " ratio needs both teeth_a and teeth_b (positive)");
        if (p.contains("ratio"))
          throw std::runtime_error(
              std::string("a ") + DocumentIO::RelationKindToString(r.kind) +
              "'s ratio is derived from teeth_a and teeth_b: give the teeth "
              "or a ratio, not both");
        r.teethA = TeethFromRequest(p.at("teeth_a"), "teeth_a");
        r.teethB = TeethFromRequest(p.at("teeth_b"), "teeth_b");
        (void)assembly::DeriveFromTeeth(r);
      } else if (r.internal) {
        throw std::runtime_error(
            "internal derives the ratio from teeth_a and teeth_b (+za/zb); "
            "a bare ratio already carries its sign, so give the teeth");
      }
      break;
    case RelationKind::Rack:
      r.dofA = MateDof::Rotation;
      r.dofB = MateDof::Offset;
      if (p.contains("pitch_radius")) {
        r.ratio = p.at("pitch_radius").get<double>();
        if (r.ratio <= 0.0)
          throw std::runtime_error("pitch_radius must be positive (mm)");
      }
      break;
    case RelationKind::Screw:
      r.dofA = MateDof::Rotation;
      r.dofB = MateDof::Offset;
      if (r.mateA != r.mateB || !samePath)
        throw std::runtime_error(
            "a screw relation is one CYLINDRICAL mate's rotation driving its "
            "own offset: pass the same mate id as a and b");
      if (r.threadPart || r.threadFeature) {
        if (!r.threadPart || !r.threadFeature || p.contains("pitch") ||
            p.contains("ratio"))
          throw std::runtime_error("thread-backed screw needs thread_part and "
                                   "thread_feature, without pitch or ratio");
        r.ratio = 1.0; // derived by the solve
      } else if (p.contains("pitch")) {
        const double pitch = p.at("pitch").get<double>();
        if (pitch <= 0.0)
          throw std::runtime_error("pitch must be positive (mm per turn)");
        r.ratio = pitch / (2.0 * M_PI);
      }
      break;
    case RelationKind::Linear: {
      // rpc-params: dof_a, dof_b, ratio_mm_per_deg, ratio_deg_per_mm
      // Each side's DOF is its mate's: a revolute turns, a slider slides,
      // and a cylindrical, which does both, names the one it couples
      // (docs/assemblies/relations.md#linear).
      const auto side = [&](const Mate* m, const char* key) {
        const bool turns = assembly::MateHasDof(m->type, MateDof::Rotation);
        const bool slides = assembly::MateHasDof(m->type, MateDof::Offset);
        if (p.contains(key))
          return DocumentIO::MateDofFromString(p.at(key).get<std::string>());
        if (turns && slides)
          throw std::runtime_error(
              std::string("mate ") + std::to_string(m->id) +
              " is cylindrical, so it both turns and slides: give " + key +
              ": rotation or offset");
        if (!turns && !slides)
          throw std::runtime_error(
              std::string("mate ") + std::to_string(m->id) + " (" +
              DocumentIO::MateToJson(*m).at("mate_type").get<std::string>() +
              ") has neither a turn nor a slide for a linear relation to "
              "couple — a revolute turns, a slider slides");
        return turns ? MateDof::Rotation : MateDof::Offset;
      };
      r.dofA = side(a, "dof_a");
      r.dofB = side(b, "dof_b");
      const bool mixed = r.dofA != r.dofB;
      const char* unitKey = LinearRatioKey(r);
      for (const char* k : {"ratio_mm_per_deg", "ratio_deg_per_mm"})
        if (p.contains(k) && (!mixed || std::string(unitKey) != k))
          throw std::runtime_error(
              std::string(k) + " is the ratio of a linear from a " +
              (std::string(k) == "ratio_mm_per_deg" ? "turn to a slide"
                                                    : "slide to a turn") +
              "; this one couples a " +
              (r.dofA == MateDof::Rotation ? "turn" : "slide") + " to a " +
              (r.dofB == MateDof::Rotation ? "turn" : "slide") +
              (mixed ? std::string(": give ") + unitKey
                     : std::string(": give a bare ratio (") +
                           (r.dofA == MateDof::Rotation ? "deg per deg"
                                                        : "mm per mm") +
                           ")"));
      if (mixed) {
        if (p.contains("ratio") || p.contains("ratio_expr"))
          throw std::runtime_error(
              std::string("this linear couples a ") +
              (r.dofA == MateDof::Rotation ? "turn to a slide"
                                           : "slide to a turn") +
              ", so a bare ratio has no unit: give " + unitKey +
              " (or couple like with like: two turns or two slides take a "
              "bare ratio)");
        if (!p.contains(unitKey))
          throw std::runtime_error(std::string("a linear from a ") +
                                   (r.dofA == MateDof::Rotation
                                        ? "turn to a slide"
                                        : "slide to a turn") +
                                   " needs " + unitKey);
        const double v = p.at(unitKey).get<double>();
        if (!(v != 0.0) || !std::isfinite(v))
          throw std::runtime_error(std::string(unitKey) +
                                   " cannot be zero: it would couple nothing");
        r.ratio = LinearRatioFromUnit(r, v);
      }
      break;
    }
    case RelationKind::Freewheel:
      // A one-way clutch (docs/assemblies/relations.md#freewheel). Its
      // direction is the whole of it, so it is required: a default would be a
      // plausible wrong answer, and it is exactly the one mistake a freewheel
      // exists for.
      r.dofA = r.dofB = MateDof::Rotation;
      if (!p.contains("drives"))
        throw std::runtime_error(
            "a freewheel needs drives: positive or negative — the direction "
            "b is driven in; it slips the other way");
      r.drives = DocumentIO::FreewheelDrivesFromString(
          p.at("drives").get<std::string>());
      if (!p.contains("ratio"))
        throw std::runtime_error("a freewheel needs its ratio (1 for a clutch "
                                 "between two parts on one arbor)");
      if (p.contains("teeth")) {
        r.teeth = IntParam(p.at("teeth"), "teeth");
        if (r.teeth <= 0)
          throw std::runtime_error(
              "teeth is how many dogs a freewheel re-engages on (positive)");
      }
      if (p.contains("ride_mate") || p.contains("ride_mm") ||
          p.contains("ride_deg") || p.contains("ride_dof")) {
        // What riding over the teeth lifts — a watch's clutch, along its
        // stem, which is the whole reason sawtooth dogs can slip.
        if (r.teeth <= 0)
          throw std::runtime_error("a ride needs teeth: the lift is where "
                                   "the clutch stands between them");
        if (!p.contains("ride_mate"))
          throw std::runtime_error(
              "a ride needs ride_mate: the mate whose degree of freedom "
              "riding over the teeth lifts");
        r.rideMate = p.at("ride_mate").get<uint64_t>();
        r.rideDof = p.contains("ride_dof")
                        ? DocumentIO::MateDofFromString(
                              p.at("ride_dof").get<std::string>())
                        : MateDof::Offset;
        const Mate* rm = state.assembly->FindMateById(r.rideMate);
        if (rm == nullptr)
          throw std::runtime_error("no mate with id " +
                                   std::to_string(r.rideMate) +
                                   " to lift; list_mates shows them");
        if (!assembly::MateHasDof(rm->type, r.rideDof))
          throw std::runtime_error(
              "mate " + std::to_string(r.rideMate) + " has no " +
              DocumentIO::MateDofToString(r.rideDof) + " to lift");
        const bool turns = r.rideDof == MateDof::Rotation;
        if (turns && p.contains("ride_mm"))
          throw std::runtime_error(
              "this ride lifts a ROTATION: give ride_deg, not ride_mm");
        if (!turns && p.contains("ride_deg"))
          throw std::runtime_error(
              "this ride lifts a SLIDE: give ride_mm, not ride_deg");
        r.rideAmount = turns ? angles::ToRadians(p.value("ride_deg", 0.0))
                             : p.value("ride_mm", 0.0);
        if (r.rideAmount == 0.0)
          throw std::runtime_error("a ride needs how far it lifts (ride_mm "
                                   "for a slide, ride_deg for a turn)");
      }
      break;
    case RelationKind::Worm:
      // A worm drives its wheel on crossed axes. The size of the ratio is
      // starts/teeth; its SIGN is the hand and the side the worm sits on,
      // read from the mates' frames below — a gear relation's fixed
      // -za/zb is right for one of the four ways a pair can be assembled.
      r.dofA = r.dofB = MateDof::Rotation;
      if (p.contains("ratio"))
        throw std::runtime_error(
            "a worm's ratio follows from starts, teeth, hand and where the "
            "worm sits; give those, not a ratio");
      if (!p.contains("starts") || !p.contains("teeth") || !p.contains("hand"))
        throw std::runtime_error(
            "a worm relation needs starts (the worm's), teeth (the wheel's) "
            "and hand: right or left — a is the worm's mate, b the wheel's");
      {
        const int z1 = IntParam(p.at("starts"), "starts"),
                  z2 = IntParam(p.at("teeth"), "teeth");
        if (z1 <= 0 || z2 <= 0)
          throw std::runtime_error("starts and teeth are positive counts");
        const std::string hand = p.at("hand").get<std::string>();
        if (hand != "right" && hand != "left")
          throw std::runtime_error("unknown hand '" + hand +
                                   "' (accepted: right, left)");
        r.ratio = static_cast<double>(z1) / z2 * (hand == "right" ? 1.0 : -1.0);
      }
      break;
    case RelationKind::Click:
      // A pawl: one mate's rotation, free one way and held the other.
      r.dofA = r.dofB = MateDof::Rotation;
      if (r.mateA != r.mateB)
        throw std::runtime_error(
            "a click holds ONE mate's rotation: pass the same mate id as a "
            "and b");
      if (!p.contains("drives"))
        throw std::runtime_error(
            "a click needs drives: positive or negative — the way it lets "
            "the mate turn; it holds the other");
      r.drives = DocumentIO::FreewheelDrivesFromString(
          p.at("drives").get<std::string>());
      r.ratio = 1.0;
      break;
    case RelationKind::Cam: {
      // A lift table, not a ratio: the follower's position is a function of
      // the cam's angle. Either the table itself, or the three numbers a
      // cosine lobe is described by.
      //
      // The follower is the DOF mate b HAS: a slider's offset, a revolute's
      // rotation (a rocker, a pallet fork). A cylindrical mate has both, so
      // `dof_b` names it, and omitted it is the offset — what every caller
      // meant before a follower could turn. A mate with neither falls to the
      // lacks-check below, which names both.
      r.dofA = MateDof::Rotation;
      const bool bSlides = assembly::MateHasDof(b->type, MateDof::Offset);
      const bool bTurns = assembly::MateHasDof(b->type, MateDof::Rotation);
      if (p.contains("dof_b"))
        r.dofB =
            DocumentIO::MateDofFromString(p.at("dof_b").get<std::string>());
      else
        r.dofB = bTurns && !bSlides ? MateDof::Rotation : MateDof::Offset;
      if (r.mateA == r.mateB && r.dofB == MateDof::Rotation)
        throw std::runtime_error(
            "a cam on one mate turns into its own slide, not its own turn: "
            "dof_b rotation would couple the rotation to itself");
      // The lift is in the FOLLOWER's unit — mm for a slide, degrees for a
      // turn — and the solve converts a turn's degrees where it reads them.
      const bool turns = r.dofB == MateDof::Rotation;
      if (p.contains("profile")) {
        // The lift read from a CamProfile feature on every solve
        // (docs/modeling/cam-profiles.md#the-cam-relation-reads-it).
        // rpc-params: profile
        for (const char* k : {"lift", "rise", "rise_deg", "duration_deg"})
          if (p.contains(k))
            throw std::runtime_error(
                std::string(k) +
                " and profile are two statements of one "
                "motion: give the profile ({part, feature}) alone");
        const json& pj = p.at("profile");
        if (!pj.is_object() || !pj.contains("part") || !pj.contains("feature"))
          throw std::runtime_error(
              "profile is {part: the part's slot id, feature: the "
              "CamProfile feature's id}");
        for (const auto& [k, v] : pj.items())
          if (k != "part" && k != "feature")
            throw std::runtime_error("profile takes part and feature, not " +
                                     k);
        r.profilePart =
            static_cast<uint64_t>(IntParam(pj.at("part"), "profile.part", 1));
        r.profileFeature = static_cast<uint64_t>(
            IntParam(pj.at("feature"), "profile.feature", 1));
        std::string why;
        const auto motion =
            assembly::CamProfileMotion(r, ui::PartResolverFor(state), &why);
        if (!motion)
          throw std::runtime_error(why);
        r.ratio = 1.0;
        break;
      }
      if (p.contains("lift")) {
        for (const json& pt : p.at("lift")) {
          if (!pt.is_array() || pt.size() != 2)
            throw std::runtime_error(
                "lift is [[angle_deg, lift], ...] — a point is a pair, the "
                "lift in mm for a sliding follower and degrees for a turning "
                "one");
          r.lift.emplace_back(pt.at(0).get<double>(), pt.at(1).get<double>());
        }
      } else if (p.contains("rise") || p.contains("rise_deg") ||
                 p.contains("duration_deg")) {
        // The wrong rise for the follower is refused, never converted: 8
        // given as `rise` to a rocker is 8 mm to the caller and would be 8
        // degrees to the solve.
        if (turns && p.contains("rise"))
          throw std::runtime_error(
              "this cam's follower TURNS: its lobe is rise_deg, not rise "
              "(mm)");
        if (!turns && p.contains("rise_deg"))
          throw std::runtime_error(
              "this cam's follower SLIDES: its lobe is rise (mm), not "
              "rise_deg");
        const double rise = p.value(turns ? "rise_deg" : "rise", 0.0);
        const double duration = p.value("duration_deg", 180.0);
        const double start = p.value("start_deg", 0.0);
        if (rise <= 0.0)
          throw std::runtime_error(turns ? "a cosine lobe needs rise_deg > 0"
                                         : "a cosine lobe needs rise > 0 (mm)");
        if (duration <= 0.0 || duration >= 360.0)
          throw std::runtime_error(
              "duration_deg is the lobe's width, 0 < duration < 360");
        // A full-rise cosine over `duration`, flat elsewhere: the standard
        // harmonic lobe, sampled every 10 degrees of the lobe so the spline
        // through it is the lobe and not a corner-cutting of it.
        // The profile is PERIODIC, so every angle is wrapped into [0, 360):
        // a lobe that opens at 200 degrees and lasts 150 runs past the end
        // of the turn, and generating 455 made the table refuse itself.
        const auto wrap = [](double d) {
          d = std::fmod(d, 360.0);
          return d < 0.0 ? d + 360.0 : d;
        };
        // Both ENDS of the lobe, not just the opening one. `duration` is
        // less than a full turn, so the point at f = 1 is where the lobe
        // CLOSES and is a different angle from where it opens — dropping it
        // (on the reasoning that a periodic table's last point is its first)
        // left a 180-degree lobe with no point at 180. Its closing flank
        // then ran from the 170-degree sample all the way to the dwell in
        // the middle of the base circle, and the follower stood 0.18 mm off
        // its seat at the angle the lobe was specified to close at.
        const int steps = 18;
        for (int i = 0; i <= steps; i++) {
          const double f = static_cast<double>(i) / steps;
          r.lift.emplace_back(wrap(start + f * duration),
                              rise * 0.5 * (1.0 - std::cos(2.0 * M_PI * f)));
        }
        // The dwell: one point in the middle of the closed span, so the
        // spline has something to hold flat between lobes.
        r.lift.emplace_back(wrap(start + duration + (360.0 - duration) * 0.5),
                            0.0);
      } else {
        throw std::runtime_error(
            "a cam needs its profile: lift [[angle_deg, lift], ...], or "
            "rise (mm) or rise_deg + duration_deg (+ start_deg) for a cosine "
            "lobe, or profile {part, feature} (a CamProfile's motion)");
      }
      if (r.lift.size() < 2)
        throw std::runtime_error("a cam's lift table needs at least 2 points");
      std::sort(r.lift.begin(), r.lift.end());
      for (size_t i = 0; i + 1 < r.lift.size(); i++)
        if (r.lift[i + 1].first - r.lift[i].first < 1e-9)
          throw std::runtime_error(
              "two lift points share the angle " +
              std::to_string(r.lift[i].first) +
              " degrees — a profile is a function of the angle");
      if (r.lift.front().first < 0.0 || r.lift.back().first >= 360.0)
        throw std::runtime_error(
            "lift angles are 0 <= angle < 360; the table wraps, so the last "
            "point joins the first");
      r.ratio = 1.0; // unused by a cam, but never zero (the zero check below)
      break;
    }
    case RelationKind::Intermittent: {
      // A carry (docs/assemblies/relations.md#intermittent): b steps once
      // per period of a's turn, during a window, and stands still between.
      // `motion` is the law over the window; a Geneva's step and window
      // follow from its slots, so giving them too is refused.
      // rpc-params: motion, slots, step_deg, step_mm, period_deg, table
      r.dofA = MateDof::Rotation;
      if (p.contains("ratio"))
        throw std::runtime_error(
            "an intermittent relation has no ratio: it steps step_deg (or "
            "step_mm) once a period_deg of a, during duration_deg from "
            "start_deg");
      const bool bSlides = assembly::MateHasDof(b->type, MateDof::Offset);
      const bool bTurns = assembly::MateHasDof(b->type, MateDof::Rotation);
      if (p.contains("dof_b"))
        r.dofB =
            DocumentIO::MateDofFromString(p.at("dof_b").get<std::string>());
      else if (bSlides && bTurns)
        throw std::runtime_error(
            "b is a cylindrical mate, which both turns and slides: say which "
            "the step moves with dof_b (rotation or offset)");
      else
        r.dofB = bTurns ? MateDof::Rotation : MateDof::Offset;
      if (r.mateA == r.mateB && samePath && r.dofB == MateDof::Rotation)
        throw std::runtime_error(
            "an intermittent relation on one mate would step its rotation "
            "from itself");
      const bool turns = r.dofB == MateDof::Rotation;
      Relation::Intermittent& im = r.intermittent;
      const std::string motion = p.value("motion", std::string("uniform"));
      im.slots = DocumentIO::IntermittentSlotsFor(motion, p.value("slots", 0));
      if ((motion == "table") != p.contains("table"))
        throw std::runtime_error(
            motion == "table"
                ? "a table motion needs its table: [[driver, step], ...], "
                  "fractions of the window and of the step, from [0, 0] to "
                  "[1, 1]"
                : "table is a table motion's (motion: table)");
      if (motion == "table")
        im.table = DocumentIO::IntermittentTableFromJson(p.at("table"));
      if (!p.contains("start_deg"))
        throw std::runtime_error(
            "an intermittent relation needs start_deg, the angle of a where "
            "each step's window opens: the timing is the whole of a carry, "
            "and no default would be the right one");
      im.startDeg = p.at("start_deg").get<double>();
      if (im.slots > 0) {
        if (!turns)
          throw std::runtime_error(
              "a Geneva's wheel turns: b must be a revolute (or a "
              "cylindrical with dof_b rotation)");
        for (const char* k :
             {"step_deg", "step_mm", "duration_deg", "period_deg"})
          if (p.contains(k))
            throw std::runtime_error(
                std::string(k) +
                " follows from a Geneva's slots (step -360/slots, window "
                "180 - 360/slots, once a turn): give slots alone");
        im.step = -360.0 / im.slots;
        im.durationDeg = 180.0 - 360.0 / im.slots;
        im.periodDeg = 360.0;
      } else {
        // The step is in the FOLLOWER's unit, and the wrong one is refused,
        // never converted — as a cam's rise is.
        if (turns && p.contains("step_mm"))
          throw std::runtime_error(
              "this step TURNS b: give step_deg, not step_mm");
        if (!turns && p.contains("step_deg"))
          throw std::runtime_error(
              "this step SLIDES b: give step_mm, not step_deg");
        const char* stepKey = turns ? "step_deg" : "step_mm";
        if (!p.contains(stepKey) || !p.contains("duration_deg"))
          throw std::runtime_error(
              std::string("a uniform step needs ") + stepKey +
              " (how far b moves each step, signed) and duration_deg (the "
              "window of a's turn it moves in)");
        im.step = p.at(stepKey).get<double>();
        im.durationDeg = p.at("duration_deg").get<double>();
        im.periodDeg = p.value("period_deg", 360.0);
        if (im.step == 0.0)
          throw std::runtime_error("a step of zero moves nothing");
        if (im.periodDeg <= 0.0)
          throw std::runtime_error(
              "period_deg is how far a turns per step, more than zero");
        if (im.durationDeg <= 0.0 || im.durationDeg > im.periodDeg)
          throw std::runtime_error(
              "duration_deg is the window inside each period: 0 < "
              "duration_deg <= period_deg");
      }
      r.ratio = 1.0; // unused, but never zero (the zero check below)
      break;
    }
    case RelationKind::Contact: {
      // The follower stands where it first touches the cam
      // (docs/assemblies/relations.md#contact): no number says where.
      // rpc-params: cam, follower, cam_body, follower_body, toward, roller
      for (const char* k : {"ratio", "phase", "lift", "rise", "rise_deg",
                            "dof_b", "duration_deg", "start_deg"})
        if (p.contains(k))
          throw std::runtime_error(
              std::string(k) +
              " is not a contact relation's: the follower's pose comes from "
              "the shapes of the cam and the follower. A contact relation "
              "takes a (the cam's turn), b (the follower's slide or turn), "
              "and cam, follower, cam_body, follower_body, toward, roller");
      // a turns the cam, or slides it: a follower driven by a sliding
      // follower (docs/assemblies/relations.md#a-follower-driving-a-follower).
      if (a->type == MateType::Slider)
        r.dofA = MateDof::Offset;
      else if (assembly::MateHasDof(a->type, MateDof::Rotation))
        r.dofA = MateDof::Rotation;
      else
        throw std::runtime_error(
            "a contact relation's a is the cam's turn (a revolute or "
            "cylindrical mate) or its slide (a slider); mate " +
            std::to_string(a->id) + " does neither");
      r.dofB =
          b->type == MateType::Slider ? MateDof::Offset : MateDof::Rotation;
      const auto id = [&](const char* k) -> uint64_t {
        if (!p.contains(k))
          return 0;
        if (!readctx::IsWhole(p.at(k)) || p.at(k).get<int64_t>() <= 0)
          throw std::runtime_error(std::string(k) + ": " + p.at(k).dump() +
                                   " is not an id");
        return p.at(k).get<uint64_t>();
      };
      r.camOccurrence = id("cam");
      r.followerOccurrence = id("follower");
      r.camBody = id("cam_body");
      r.followerBody = id("follower_body");
      r.rollerMate = id("roller");
      const auto parts = ui::PartResolverFor(state);
      if (p.contains("toward")) {
        const std::string t = p.at("toward").get<std::string>();
        if (t != "positive" && t != "negative")
          throw std::runtime_error("toward is '" + t +
                                   "'; it is positive or negative (the way "
                                   "b's value moves to reach the cam)");
        r.toward = t == "positive" ? 1 : -1;
      } else {
        std::string why;
        r.toward = contact::TowardFromGravity(*state.assembly, r, parts, &why);
        if (r.toward == 0)
          throw std::runtime_error(why);
      }
      // A follower standing free between two walls is captive in a groove
      // (docs/assemblies/relations.md#grooves-barrel-and-face-cams): the
      // pose it stands in picks the wall it rests on, and is kept.
      std::string why;
      {
        const double a0 = assembly::MateDofValue(*a, r.dofA);
        const double b0 = assembly::MateDofValue(*b, r.dofB);
        const auto captive =
            contact::Captive(*state.assembly, r, parts, a0, b0, &why);
        if (!captive)
          throw std::runtime_error("a contact relation here is refused: " +
                                   why);
        if (*captive) {
          r.grooved = true;
          r.grooveA = a0;
          r.grooveB = b0;
        }
      }
      // Built now, so a relation that cannot work is refused here rather
      // than added broken; the solve below then reads it from the cache.
      const auto model = contact::ModelFor(*state.assembly, r, parts, &why);
      if (!model)
        throw std::runtime_error("a contact relation here is refused: " + why);
      // A roller rolls from where its pin stands: adding moves nothing.
      if (model->roll)
        r.rollerPhase =
            assembly::MateDofValue(*state.assembly->FindMateById(r.rollerMate),
                                   MateDof::Rotation) -
            contact::PinValue(*model, assembly::MateDofValue(*a, r.dofA));
      r.ratio = 1.0; // unused, but never zero (the zero check below)
      break;
    }
    case RelationKind::LinearN:
    case RelationKind::Epicyclic:
    case RelationKind::Planet:
      break; // handled above, before a and b are read
    }
    if (p.contains("ratio") && r.kind != RelationKind::Cam &&
        r.kind != RelationKind::Contact)
      r.ratio = p.at("ratio").get<double>();
    else if (r.kind != RelationKind::Cam && r.kind != RelationKind::Click &&
             r.kind != RelationKind::Worm &&
             r.kind != RelationKind::Intermittent &&
             r.kind != RelationKind::Contact &&
             !(p.contains("teeth_a") || p.contains("pitch_radius") ||
               p.contains("pitch") || p.contains("ratio_mm_per_deg") ||
               p.contains("ratio_deg_per_mm") || r.threadPart))
      throw std::runtime_error(
          "give the ratio, or what it is derived from: teeth_a + teeth_b for "
          "a gear or a chain, pitch_radius for a rack, pitch for a screw, a "
          "lift table for a cam; a click needs none, holding one mate's own "
          "rotation");
    if (r.ratio == 0.0)
      throw std::runtime_error("a relation's ratio cannot be zero");
    BindRelation(ex, r, state.projectSymbols);
    if (r.ratio == 0.0)
      throw std::runtime_error("a relation's ratio cannot be zero");
    const auto lacks = [](const Mate& mm, MateDof dof) {
      return !assembly::MateHasDof(mm.type, dof);
    };
    if (lacks(*a, r.dofA) || lacks(*b, r.dofB)) {
      const Mate& bad = lacks(*a, r.dofA) ? *a : *b;
      const MateDof dof = lacks(*a, r.dofA) ? r.dofA : r.dofB;
      // Name what THIS side needs, from the dof it lacks. Naming it from the
      // driver's dof refused a cam's revolute follower with "a cam needs
      // revolute or cylindrical mates" — the refused type offered as the
      // cure.
      const bool followerSide = !lacks(*a, r.dofA);
      // A cam's follower chosen from the mate (no dof_b) may slide OR turn,
      // so a mate with neither is told both.
      const bool camEither =
          r.kind == RelationKind::Cam && followerSide && !p.contains("dof_b");
      const std::string need = camEither ? "a slider, revolute or "
                                           "cylindrical mate"
                               : dof == MateDof::Rotation
                                   ? "a revolute or cylindrical mate"
                                   : "a slider or cylindrical mate";
      const std::string why = r.kind != RelationKind::Cam ? ""
                              : camEither    ? " — a cam's follower slides or "
                                               "turns"
                              : followerSide ? ""
                                             : " — a cam's driver turns";
      throw std::runtime_error(
          "mate " + std::to_string(bad.id) + " (" +
          DocumentIO::MateToJson(bad).at("mate_type").get<std::string>() +
          ") has no " + DocumentIO::MateDofToString(dof) + " to couple — " +
          (followerSide ? "b" : "a") + " of a " +
          DocumentIO::RelationKindToString(r.kind) + " needs " + need + why);
    }
    // The geometry a kind implies, checked against the mates' own frames —
    // a mate's DOF axis is its A connector's Z. A rack that slides ALONG the
    // pinion's axis is never a rack (the first demo did exactly that, and
    // read as "the pinion moves up"), so it is refused; gears on skew axes
    // are unusual but real (bevel, crossed helical), so those get a warning.
    std::vector<std::string> warnings;
    {
      const auto fa = ui::MateConnectorWorldAt(state, r.mateAPath, a->a);
      const auto fb = ui::MateConnectorWorldAt(state, r.mateBPath, b->a);
      if (r.kind == RelationKind::Worm && !(fa && fb))
        throw std::runtime_error(
            "a worm relation reads its sign from where the two mates' axes "
            "are, and these mates' frames cannot be resolved");
      if (fa && fb) {
        const glm::dvec3 za = glm::normalize(glm::dvec3((*fa)[2]));
        const glm::dvec3 zb = glm::normalize(glm::dvec3((*fb)[2]));
        const double along = std::abs(glm::dot(za, zb)); // 1 parallel, 0 across
        if (r.kind == RelationKind::Rack && along > 0.7071)
          throw std::runtime_error(
              "mate " + std::to_string(b->id) + " slides along mate " +
              std::to_string(a->id) +
              "'s axis; a rack slides ACROSS the pinion's axis. Mate the "
              "rack by faces whose normal is the direction it travels "
              "(a slider slides along its connector frames' Z), not by "
              "origin frames, which are Z-up");
        if (r.kind == RelationKind::Worm) {
          if (along > 0.0872) // > 5 degrees off square
            warnings.push_back(
                "a worm and its wheel turn on axes at 90 degrees; these are " +
                std::to_string(glm::degrees(std::acos(along))) +
                " degrees apart");
          std::string whyNot;
          const double ratio = worm::RelationRatio(
              *state.assembly, *a, *b, r.mateAPath == r.mateBPath,
              r.mateAPath.empty() && r.mateBPath.empty(), *fa, *fb,
              IntParam(p.at("starts"), "starts"),
              IntParam(p.at("teeth"), "teeth"), r.ratio > 0.0, &whyNot);
          if (ratio == 0.0)
            throw std::runtime_error(whyNot);
          r.ratio = ratio;
        }
        if (r.kind == RelationKind::Gear && along < 0.9962) // > 5 degrees
          warnings.push_back(
              "the two axles are not parallel (" +
              std::to_string(glm::degrees(std::acos(along))) +
              " degrees apart): fine for a bevel or crossed pair, wrong "
              "for spur gears");
      }
    }
    if (r.kind == RelationKind::Freewheel) {
      // A clutch has no preferred angle. Made between two parts that already
      // stand somewhere, it engages WHERE THEY ARE: `lead` starts as the gap
      // between them, so adding one moves nothing and never reads as two
      // drivers disagreeing — which is what a reverser's second clutch is,
      // with both its ends already placed by the gears around it.
      r.lead =
          p.contains("lead")
              ? p.at("lead").get<double>()
              : assembly::MateDofValue(*b, r.dofB) -
                    (r.ratio * assembly::MateDofValue(*a, r.dofA) + r.phase);
    } else if (r.kind == RelationKind::Intermittent && !p.contains("phase")) {
      // Made where the parts stand, so adding a carry moves nothing: b's
      // count starts from where it is.
      r.phase = assembly::MateDofValue(*b, r.dofB) -
                IntermittentValue(r, assembly::MateDofValue(*a, r.dofA));
    } else if (r.kind == RelationKind::Click) {
      // And a pawl is made where its wheel STANDS: its mark is that angle,
      // not zero, which would hold a wheel that starts behind it.
      r.lead = p.contains("lead") ? p.at("lead").get<double>()
                                  : assembly::MateDofValue(*b, r.dofB);
    }
    ui::SnapshotAssembly(state);
    const uint64_t id = state.assembly->AddRelation(std::move(r));
    ui::SolveActiveAssembly(state);
    RelationEdited out =
        RelationEditedOf(*state.assembly->FindRelationById(id));
    // This branch has always left the held member out.
    out.held.reset();
    if (!warnings.empty())
      out.warnings = warnings;
    return remote::Answer(out);
  }
  if (m == "set_relation") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: ratio_expr, phase_expr, constant_expr, start_deg_expr
    const ExprArgs ex(p, {"ratio", "phase", "constant", "start_deg"},
                      state.projectSymbols);
    const RpcParams& p = ex.Params();
    Relation* r = state.assembly->FindRelationById(p.at("id").get<uint64_t>());
    if (!r)
      throw std::runtime_error("no such relation; list_relations shows them");
    if (p.contains("ratio") && r->threadPart)
      throw std::runtime_error(
          "edit the referenced thread; its pitch owns this ratio");
    if (p.contains("lead") && r->kind != RelationKind::Freewheel &&
        r->kind != RelationKind::Click)
      throw std::runtime_error(
          "lead is a freewheel's or a click's history; a " +
          std::string(DocumentIO::RelationKindToString(r->kind)) + " has none");
    // v171: what a relation's numbers came from is what is edited. Every
    // key is checked against the kind before anything changes.
    const std::string kindName = DocumentIO::RelationKindToString(r->kind);
    const auto refuse = [&](const std::string& key, const std::string& why) {
      throw std::runtime_error(key + " is not a " + kindName +
                               " relation's: " + why);
    };
    if (r->TwoInputs()) {
      // A sum's phase and the name; the inputs, ratios and table are what
      // the relation is, and a new one is made with them
      // (docs/assemblies/relations.md#relations-with-two-inputs).
      for (auto it = p.raw_view().begin(); it != p.raw_view().end(); ++it) {
        const std::string& key = it.key();
        if (key == "id" || key == "name" || key == "expect_revision" ||
            (key == "phase" && r->kind == RelationKind::Sum))
          continue;
        refuse(key, r->kind == RelationKind::Sum
                        ? "a sum takes its phase and name here; remove it "
                          "and add_relation again for other inputs or ratios"
                        : "a table_2d takes its name here; remove it and "
                          "add_relation again for another table");
      }
      ui::SnapshotAssembly(state);
      if (p.contains("name"))
        r->name = p.at("name").get<std::string>();
      if (p.contains("phase"))
        r->phase = -p.at("phase").get<double>();
      const uint64_t id = r->id;
      ui::SolveActiveAssembly(state);
      return remote::Answer(
          RelationEditedOf(*state.assembly->FindRelationById(id)));
    }
    if (r->HasTerms()) {
      if (p.contains("ratio"))
        refuse("ratio", r->kind == RelationKind::LinearN
                            ? "its terms carry their coefficients"
                            : "its coefficients follow from its teeth");
      if (p.contains("phase"))
        refuse("phase", "a relation over several mates has a constant");
    } else if (p.contains("constant")) {
      refuse("constant", "it is dof_b = ratio * dof_a + phase");
    }
    if (p.contains("ratio") && r->teethA > 0)
      refuse("ratio", "it is derived from teeth_a and teeth_b — edit those");
    const bool toothed =
        r->kind == RelationKind::Gear || r->kind == RelationKind::Chain;
    for (const char* k : {"teeth_a", "teeth_b"})
      if (p.contains(k) && (!toothed || r->teethA <= 0))
        refuse(k, toothed ? "it was made from a bare ratio"
                          : "only a gear's or a chain's");
    if (p.contains("internal") && r->kind != RelationKind::Gear)
      refuse("internal", "only a gear's");
    if (p.contains("internal") && r->teethA <= 0)
      refuse("internal", "a gear made from a bare ratio carries its sign "
                         "in the ratio");
    if (p.contains("teeth_sun") && r->kind != RelationKind::Epicyclic &&
        r->kind != RelationKind::Planet)
      refuse("teeth_sun", "only an epicyclic's or a planet's");
    if (p.contains("teeth_ring") && r->kind != RelationKind::Epicyclic)
      refuse("teeth_ring", "only an epicyclic's");
    if (p.contains("teeth_planet") && r->kind != RelationKind::Planet)
      refuse("teeth_planet", "only a planet's");
    // rpc-params: teeth_planet_sun, teeth_planet_ring
    for (const char* k : {"teeth_planet_sun", "teeth_planet_ring"})
      if (p.contains(k) && r->kind != RelationKind::Epicyclic)
        refuse(k, "only an epicyclic's: a stepped planet's gear meshing the "
                  "sun or the ring");
    if (r->kind == RelationKind::Epicyclic && r->planetTeethSun <= 0 &&
        p.contains("teeth_planet_sun") != p.contains("teeth_planet_ring"))
      throw std::runtime_error(
          "this epicyclic's planets are simple: stepping them takes both "
          "teeth_planet_sun and teeth_planet_ring");
    // rpc-params: ratio_mm_per_deg, ratio_deg_per_mm
    // A linear across kinds says its ratio with its unit
    // (docs/assemblies/relations.md#linear); a bare one would be read in
    // radians and mm, a unit nobody meant.
    const bool mixedLinear =
        r->kind == RelationKind::Linear && r->dofA != r->dofB;
    if (mixedLinear && p.contains("ratio"))
      refuse("ratio", std::string("it couples a ") +
                          (r->dofA == MateDof::Rotation ? "turn to a slide"
                                                        : "slide to a turn") +
                          ": give " + LinearRatioKey(*r) +
                          ", whose unit is in its name");
    for (const char* k : {"ratio_mm_per_deg", "ratio_deg_per_mm"}) {
      if (!p.contains(k))
        continue;
      if (!mixedLinear || std::string(LinearRatioKey(*r)) != k)
        refuse(k, mixedLinear
                      ? std::string("its ratio is ") + LinearRatioKey(*r)
                      : "a unit-carrying ratio is a linear's "
                        "between a turn and a slide; this one "
                        "takes a bare ratio");
      if (const double v = p.at(k).get<double>();
          !(v != 0.0) || !std::isfinite(v))
        throw std::runtime_error(std::string(k) +
                                 " cannot be zero: it would couple nothing");
    }
    if (p.contains("start_deg") && r->kind != RelationKind::Intermittent)
      refuse("start_deg", "only an intermittent relation's");
    if (p.contains("ratio") && r->kind == RelationKind::Intermittent)
      refuse("ratio", "it steps; remove it and add one with the new step");
    for (const char* k : {"toward", "cam_body", "follower_body"})
      if (p.contains(k) && r->kind != RelationKind::Contact)
        refuse(k, "only a contact relation's");
    if (r->kind == RelationKind::Contact)
      for (const char* k : {"ratio", "phase"})
        if (p.contains(k))
          refuse(k, "the follower's pose comes from the shapes; a contact "
                    "relation takes toward, cam_body and follower_body");
    Relation edited = *r;
    if (r->kind == RelationKind::Contact &&
        (p.contains("toward") || p.contains("cam_body") ||
         p.contains("follower_body"))) {
      // rpc-params: toward, cam_body, follower_body
      if (p.contains("toward")) {
        const std::string t = p.at("toward").get<std::string>();
        if (t != "positive" && t != "negative")
          throw std::runtime_error("toward is '" + t +
                                   "'; it is positive or negative");
        edited.toward = t == "positive" ? 1 : -1;
      }
      for (const char* k : {"cam_body", "follower_body"})
        if (p.contains(k)) {
          const json& v = p.at(k);
          if (!readctx::IsWhole(v) || v.get<int64_t>() < 0)
            throw std::runtime_error(std::string(k) + ": " + v.dump() +
                                     " is not a feature id (0 = the one "
                                     "body)");
          (std::string(k) == "cam_body" ? edited.camBody
                                        : edited.followerBody) =
              v.get<uint64_t>();
        }
      std::string why;
      if (!contact::ModelFor(*state.assembly, edited,
                             ui::PartResolverFor(state), &why))
        throw std::runtime_error("refused: " + why);
    }
    if (p.contains("teeth_a"))
      edited.teethA = TeethFromRequest(p.at("teeth_a"), "teeth_a");
    if (p.contains("teeth_b"))
      edited.teethB = TeethFromRequest(p.at("teeth_b"), "teeth_b");
    if (p.contains("internal"))
      edited.internal = p.at("internal").get<bool>();
    if (p.contains("teeth_sun"))
      edited.terms[0].teeth = TeethFromRequest(p.at("teeth_sun"), "teeth_sun");
    if (p.contains("teeth_ring"))
      edited.terms[1].teeth =
          TeethFromRequest(p.at("teeth_ring"), "teeth_ring");
    if (p.contains("teeth_planet"))
      edited.terms[2].teeth =
          TeethFromRequest(p.at("teeth_planet"), "teeth_planet");
    if (p.contains("teeth_planet_sun"))
      edited.planetTeethSun =
          TeethFromRequest(p.at("teeth_planet_sun"), "teeth_planet_sun");
    if (p.contains("teeth_planet_ring"))
      edited.planetTeethRing =
          TeethFromRequest(p.at("teeth_planet_ring"), "teeth_planet_ring");
    if (edited.teethA > 0 || !edited.terms.empty())
      (void)assembly::DeriveFromTeeth(edited);
    if (p.contains("constant"))
      edited.phase = p.at("constant").get<double>();
    if (p.contains("ratio") && p.at("ratio").get<double>() == 0.0)
      throw std::runtime_error("a relation's ratio cannot be zero");
    ui::SnapshotAssembly(state);
    r->toward = edited.toward;
    r->camBody = edited.camBody;
    r->followerBody = edited.followerBody;
    r->teethA = edited.teethA;
    r->teethB = edited.teethB;
    r->internal = edited.internal;
    r->terms = edited.terms;
    r->planetTeethSun = edited.planetTeethSun;
    r->planetTeethRing = edited.planetTeethRing;
    if (r->teethA > 0 || r->HasTerms()) {
      r->ratio = edited.ratio;
      r->phase = edited.phase;
    }
    if (p.contains("lead")) {
      // Putting the history back moves the OUTPUT onto the input's drive
      // line at that lead — otherwise the next solve reads the output as
      // standing ahead of the line and grows `lead` straight back.
      r->lead = p.at("lead").get<double>();
      const Mate* a = state.assembly->FindMateById(r->mateA);
      if (Mate* b = state.assembly->FindMateById(r->mateB); a && b)
        assembly::SetMateDof(
            *b, r->dofB,
            assembly::RelationValue(*r, assembly::MateDofValue(*a, r->dofA)));
    }
    if (p.contains("ratio"))
      r->ratio = p.at("ratio").get<double>();
    for (const char* k : {"ratio_mm_per_deg", "ratio_deg_per_mm"})
      if (p.contains(k))
        r->ratio = LinearRatioFromUnit(*r, p.at(k).get<double>());
    if (p.contains("phase"))
      r->phase = p.at("phase").get<double>();
    if (p.contains("start_deg")) // the carry's timing (v174)
      r->intermittent.startDeg = p.at("start_deg").get<double>();
    if (p.contains("name"))
      r->name = p.at("name").get<std::string>();
    {
      // Evaluated on a copy first: a refused text changes nothing.
      Relation trial = *r;
      BindRelation(ex, trial, state.projectSymbols);
      *r = trial;
    }
    state.assembly->BumpVersion();
    ui::SolveActiveAssembly(state);
    return remote::Answer(RelationEditedOf(*r));
  }
  if (m == "remove_relation") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    ui::SnapshotAssembly(state);
    if (!state.assembly->RemoveRelation(p.at("id").get<uint64_t>())) {
      state.assemblyHistory.undo.pop_back(); // nothing changed; drop snapshot
      throw std::runtime_error("no such relation");
    }
    ui::SolveActiveAssembly(state);
    return remote::Answer(ProjectEdit{});
  }
  if (m == "list_relations") {
    // rpc-params: path
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    RelationList out;
    // A flexible placement's relations, with the errors ITS last solve left
    // (the sub-assembly's own tab says its own).
    if (const std::optional<ListPath> at = ListPathOf(state, p)) {
      for (Relation r : at->sub->GetRelations()) {
        if (at->sub->RelationSuppressedIn(at->placement->configurationId, r.id))
          continue;
        r.error =
            InnerErrorOf(*at->placement, InnerError::Kind::Relation, r.id);
        out.relations.push_back(RelationRowOf(r));
      }
      return remote::Answer(out);
    }
    for (const Relation& r : state.assembly->GetRelations())
      out.relations.push_back(RelationRowOf(r));
    return remote::Answer(out);
  }
  if (m == "select_mate") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const uint64_t id = p.value("id", uint64_t{0}); // 0 clears the selection
    if (id && !state.assembly->FindMateById(id))
      throw std::runtime_error("no such mate");
    ui::SelectMate(state, id);
    return remote::Answer(SelectedAnswer{id});
  }
  if (m == "select_occurrence") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // `occurrence` as well as `id`, like its neighbours. 0 (or neither)
    // clears the selection.
    const uint64_t id = p.contains("occurrence")
                            ? p.at("occurrence").get<uint64_t>()
                            : p.value("id", uint64_t{0});
    if (id && !state.assembly->FindById(id))
      throw std::runtime_error(
          "no occurrence with id " + std::to_string(id) +
          ". Occurrences: " + OccurrenceCandidates(*state.assembly));
    ui::SelectOccurrence(state, id); // highlights + shows the drag gizmo
    return remote::Answer(SelectedAnswer{id});
  }
  if (m == "solve_assembly") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(state);
    SolveAssemblyAnswer out;
    const std::set<uint64_t> redundant(rep.redundantMates.begin(),
                                       rep.redundantMates.end());
    for (const Mate& mate : state.assembly->GetMates()) {
      // `status` in words, because the absence of an `error` key is not a
      // statement: a caller filtering on a field that is only sometimes
      // there reads "no news" as "not satisfied" (or the reverse) and
      // reports every mate as broken.
      SolveMateRow& mj = out.mates.emplace_back();
      mj.id = mate.id;
      mj.name = mate.name;
      mj.status = MateStatus(mate, redundant);
      if (!mate.error.empty())
        mj.error = mate.error;
      if (mate.residualMm > 0.0) // its OWN miss, not the document's worst
        mj.residual_mm = mate.residualMm;
    }
    // A6: report what the loop pass found HERE, in the mutating call's own
    // response, rather than leaving it for a get_state the caller has to know
    // to poll (the regen-honesty rule).
    // How much of the assembly the mate system actually DETERMINES. Without
    // this, `dof: 0` reads as a full bill of health and is not one: it is the
    // freedom left in the LOOPED components (AssemblySolve.h says so), and it
    // is silent about every occurrence no mate touches. The drone reports
    // "56 mates, dof 0, loops True" over 105 occurrences of which 64 — all
    // four standoffs, both camera plates, the camera, every nut — hold their
    // position because someone typed it.
    //
    // That is not an error. Placing a nut by transform is a legitimate thing
    // to do, and refusing it would be wrong. It is an unstated fact, and the
    // fix for an unstated fact is to state it.
    std::set<uint64_t> mated;
    for (const Mate& mate : state.assembly->GetMates()) {
      mated.insert(mate.a.occurrenceId);
      mated.insert(mate.b.occurrenceId);
    }
    size_t byTransform = 0;
    for (const Occurrence& o : state.assembly->GetOccurrences())
      if (!mated.count(o.id))
        byTransform++;
    out.errored_mates = rep.erroredMates;
    out.placed = rep.placed;
    out.occurrences = state.assembly->GetOccurrences().size();
    out.placed_by_mates = state.assembly->GetOccurrences().size() - byTransform;
    out.placed_by_transform = byTransform;
    // Joint mates held apart (docs/assemblies/solver.md#holding-mates): a
    // check that failed, not a solve that did, so not in errored_mates.
    if (!rep.heldApartMates.empty())
      out.held_apart_mates = rep.heldApartMates;
    // v129: every flexible placement, per path — its mates are the
    // sub-assembly's and are not in `mates` above.
    if (std::vector<FlexibleRow> rows = FlexibleRowsOf(state, rep);
        !rows.empty())
      out.flexible = std::move(rows);
    // A rider whose hole is gone stays where it was: said here, in the
    // answer to the solve that found it
    // (docs/parts/README.md#attached-and-mated).
    if (rep.erroredAttachments > 0) {
      out.errored_attachments = rep.erroredAttachments;
      std::vector<AttachmentErrorRow>& lost = out.attachment_errors.emplace();
      for (const Occurrence& o : state.assembly->GetOccurrences())
        if (!o.attachError.empty())
          lost.push_back(AttachmentErrorRow{o.id, o.name, o.attachError});
    }
    if (rep.loopMates > 0) {
      out.loop_mates = rep.loopMates;
      out.dof = rep.dof;
      out.loops_closed = rep.loopsClosed;
      out.residual_mm = rep.residualMm;
      out.redundant_mates = rep.redundantMates;
      // Which connector, tilted, would close a loop that did not close
      // (docs/assemblies/solver.md#naming-the-mate-that-keeps-a-loop-open).
      // `closes` groups them by loop; `sole` is false when that loop has
      // several equally good suspects and the numbers do not pick one.
      std::vector<LoopSuspect> suspects;
      for (const assembly::LoopDiagnosis& d : rep.diagnoses)
        for (const assembly::LoopTiltTrial& t : d.suspects) {
          const Mate* sm = state.assembly->FindMateById(t.mate);
          LoopSuspect& sj = suspects.emplace_back();
          sj.mate = t.mate;
          sj.name = sm != nullptr ? sm->name : std::string();
          sj.tilt_deg = angles::ToDegrees(t.tiltRad);
          sj.closes = d.conflicting;
          sj.sole = d.suspects.size() == 1;
          if (t.connector != 0)
            sj.connector = std::string(1, t.connector);
        }
      if (!rep.loopsClosed)
        out.suspects = std::move(suspects);
    }
    // errored_routes and failing_routes: the dispatcher puts them beside
    // errored_mates (RemoteUiActions.cpp), as on every answer carrying it.
    return remote::Answer(out);
  }
  if (m == "add_exploded_view") {
    // params: {name?} — appends an empty view. Returns its id.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    ui::SnapshotAssembly(state);
    ExplodedView v;
    v.name = p.value("name", std::string{"Exploded"});
    ExplodedViewAdded out;
    out.id = state.assembly->AddExplodedView(std::move(v));
    return remote::Answer(out);
  }
  if (m == "remove_exploded_view") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const uint64_t id = p.at("id").get<uint64_t>();
    ui::SnapshotAssembly(state);
    if (!state.assembly->RemoveExplodedView(id))
      throw std::runtime_error("no such exploded view");
    if (state.activeExplodedView == id) {
      state.activeExplodedView = 0;
      state.gpu.syncedDocumentVersion = UINT64_MAX;
    }
    state.assembly->BumpVersion();
    return remote::Answer(ProjectEdit{});
  }
  if (m == "list_exploded_views") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    ExplodedViewList out;
    for (const ExplodedView& v : state.assembly->GetExplodedViews())
      out.views.push_back(ExplodedViewRowOf(v));
    out.active = state.activeExplodedView;
    out.factor = state.explodeFactor;
    return remote::Answer(out);
  }
  if (m == "set_explode_step") {
    // params: {view, occurrence, offset: [x,y,z]} — find-or-create the step.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    // rpc-params: offset_expr
    const ExprArgs ex(p, {"offset"}, state.projectSymbols);
    const RpcParams& p = ex.Params();
    ExplodedView* v =
        state.assembly->FindExplodedViewById(p.at("view").get<uint64_t>());
    if (!v)
      throw std::runtime_error("no such exploded view");
    const uint64_t occId = p.at("occurrence").get<uint64_t>();
    std::vector<uint64_t> path;
    if (p.contains("path") && !p.at("path").is_null())
      path = p.at("path").get<std::vector<uint64_t>>();
    if (!path.empty()) {
      // v130: a moving part of a flexible placement, named as a mate is.
      const Occurrence* F =
          path.size() == 1 ? state.assembly->FindById(path.front()) : nullptr;
      if (path.size() != 1)
        throw std::runtime_error(
            "path: only one level of sub-assembly is flexible, so a path is "
            "one occurrence: [placement]");
      if (F == nullptr)
        throw std::runtime_error(
            "path: no occurrence with id " + std::to_string(path.front()) +
            ". Occurrences: " + OccurrenceCandidates(*state.assembly));
      const AssemblyDocument* sub = ui::FlexibleSub(state, *F);
      if (sub == nullptr)
        throw std::runtime_error(
            "path: '" + F->name +
            "' is not a flexible sub-assembly placement, so its parts explode "
            "as one block with it — set_occurrence_flexible first, or explode "
            "the placement itself");
      if (sub->FindById(occId) == nullptr) {
        std::vector<std::string> known;
        for (const Occurrence& o : sub->GetOccurrences())
          known.push_back(std::to_string(o.id) + " (" + o.name + ")");
        throw std::runtime_error("no occurrence " + std::to_string(occId) +
                                 " inside '" + F->name +
                                 "'. Its occurrences: " + KnownList(known));
      }
    } else if (!state.assembly->FindById(occId)) {
      throw std::runtime_error(
          "no occurrence with id " + std::to_string(occId) +
          ". Occurrences: " + OccurrenceCandidates(*state.assembly));
    }
    const glm::dvec3 offset = remote::Vec3Param(p.at("offset"), "offset");
    ui::SnapshotAssembly(state);
    ExplodeStep* step = nullptr;
    for (ExplodeStep& s : v->steps)
      if (s.occurrenceId == occId && s.path == path) {
        step = &s;
        break;
      }
    if (!step) {
      ExplodeStep made;
      made.occurrenceId = occId;
      made.path = path;
      v->steps.push_back(std::move(made));
      step = &v->steps.back();
    }
    step->offset = offset;
    for (int k = 0; k < 3; k++)
      ex.Bind("offset", step->offsetExpr[k], k);
    state.assembly->BumpVersion(); // resyncs when this view is active
    ExplodedViewEdited out;
    static_cast<ExplodedViewRow&>(out) = ExplodedViewRowOf(*v);
    return remote::Answer(out);
  }
  if (m == "auto_explode") {
    // params: {view?} — radial seed from the assembly centroid (snapshots).
    // With no `view` (or view 0), create a fresh exploded view first so the
    // common "just explode this" call doesn't fault on a missing view.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    uint64_t id = p.value("view", uint64_t{0});
    const bool created = id == 0;
    if (created) {
      ui::SnapshotAssembly(state);
      ExplodedView v;
      v.name = "Exploded";
      id = state.assembly->AddExplodedView(std::move(v));
    }
    if (!ui::AutoExplode(state, id)) {
      if (created)
        state.assembly->RemoveExplodedView(id); // don't leak it
      throw std::runtime_error(
          created ? "auto_explode needs at least two placed occurrences"
                  : "no such exploded view (or fewer than two placed "
                    "occurrences) — call add_exploded_view first, or omit "
                    "`view` to auto-create one");
    }
    // A just-created view becomes the active one (the GUI's create button
    // does the same) so a following set_explode {factor} applies it without
    // the silent-nothing trap.
    if (created)
      state.activeExplodedView = id;
    AutoExplodeAnswer out;
    static_cast<ExplodedViewRow&>(out) =
        ExplodedViewRowOf(*state.assembly->FindExplodedViewById(id));
    out.view = id; // the (possibly just-created) view id
    return remote::Answer(out);
  }
  if (m == "set_explode") {
    // Display state (transient, never saved): which view is applied and how
    // far. params: {view?, factor?} — view omitted keeps the current view;
    // view 0 explicitly = none.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    if (p.contains("view")) {
      const uint64_t id = p.at("view").get<uint64_t>();
      if (id && !state.assembly->FindExplodedViewById(id))
        throw std::runtime_error("no such exploded view");
      state.activeExplodedView = id;
    }
    if (p.contains("factor")) {
      const double factor = std::clamp(p.at("factor").get<double>(), 0.0, 1.0);
      // A positive factor with no active view used to succeed and visibly do
      // NOTHING. Auto-activate the only view when that's unambiguous;
      // otherwise say what's missing. factor 0 stays a no-op success (the
      // reset idiom).
      if (factor > 0.0 && state.activeExplodedView == 0) {
        const auto& views = state.assembly->GetExplodedViews();
        if (views.size() == 1)
          state.activeExplodedView = views[0].id;
        else
          throw std::runtime_error(
              "no active exploded view — pass view: <id> (see "
              "list_exploded_views, or auto_explode to create one)");
      }
      state.explodeFactor = factor;
    }
    state.gpu.syncedDocumentVersion =
        UINT64_MAX; // display change: force resync
    return remote::Answer(
        ExplodeDisplayAnswer{state.activeExplodedView, state.explodeFactor});
  }
  if (m == "check_attachment") {
    // rpc-params: ground, occurrences
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — joints and the "
          "attachment check are an assembly's; switch tabs with "
          "set_active_part (see list_parts)");
    return remote::Answer(AttachmentOf(ui::CheckActiveAttachment(
        state, LeafRefs(p, "ground"), LeafRefs(p, "occurrences"))));
  }
  if (m == "check_fasteners") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — a fastener is placed in "
          "one, so switch tabs with set_active_part (see list_parts)");
    // The loads are read, and refused, before anything is judged.
    std::optional<ui::BoltLoadsRequest> loadReq;
    if (p.contains("loads") || p.contains("slip_friction")) {
      if (!p.contains("loads"))
        throw std::runtime_error(
            "slip_friction is read with `loads`, which it judges slip under");
      loadReq = BoltLoadsParam(state, p.at("loads"));
      if (p.contains("slip_friction")) {
        const json& f = p.at("slip_friction");
        if (!f.is_number())
          throw std::runtime_error(
              "slip_friction is a coefficient between 0 and 1, not " +
              f.dump());
        loadReq->slipFriction = f.get<double>();
      }
    }
    std::optional<ui::BoltLoadReport> bolts;
    if (loadReq) {
      std::string why;
      bolts = ui::CheckBoltLoads(state, *loadReq, &why);
      if (!bolts)
        throw std::runtime_error(why);
    }
    // `occurrences`: judge only the screws under these top-level
    // placements (a mirrored unit, without the whole car); every body
    // still counts as a layer a screw may cross.
    std::optional<std::set<uint64_t>> only;
    if (p.contains("occurrences")) {
      const json& list = p.at("occurrences");
      if (!list.is_array() || list.empty())
        throw std::runtime_error(
            "check_fasteners: `occurrences` is a non-empty list of top-level "
            "occurrences (ids or names), not " +
            list.dump());
      only.emplace();
      for (const json& oj : list) {
        const Occurrence* occ = nullptr;
        if (oj.is_number_unsigned())
          occ = state.assembly->FindById(oj.get<uint64_t>());
        else if (oj.is_string())
          occ = UniqueNamed(
              state.assembly->GetOccurrences(), oj.get<std::string>(),
              "occurrence",
              [](const Occurrence& x) -> const std::string& { return x.name; },
              [](const Occurrence& x) { return x.id; });
        if (occ == nullptr)
          throw std::runtime_error(
              "check_fasteners: occurrence " + oj.dump() +
              " is not a top-level placement of this assembly. "
              "Occurrences: " +
              OccurrenceCandidates(*state.assembly));
        only->insert(occ->id);
      }
    }
    bool stacks = false;
    if (p.contains("stacks")) {
      if (!p.at("stacks").is_boolean())
        throw std::runtime_error("check_fasteners: `stacks` is true or false, "
                                 "not " +
                                 p.at("stacks").dump());
      stacks = p.at("stacks").get<bool>();
    }
    const ui::FastenerReport rep =
        ui::CheckFasteners(state, only ? &*only : nullptr, stacks);
    FastenerCheckAnswer out;
    for (const ui::FastenerCheck& c : rep.findings) {
      FastenerFinding f{c.occurrence, c.part, c.why, c.kind};
      if (!c.layer.empty())
        f.layer = c.layer;
      f.overlap_mm = c.overlapMm;
      f.distance_mm = c.distanceMm;
      out.findings.push_back(std::move(f));
    }
    if (stacks) {
      const auto v3 = [](const glm::dvec3& v) {
        return std::array<double, 3>{v.x, v.y, v.z};
      };
      out.fasteners.emplace();
      for (const ui::FastenerStack& st : rep.stacks) {
        FastenerStackAnswer a{st.occurrence, st.path, st.part, st.standard,
                              st.size};
        if (!st.propertyClass.empty())
          a.property_class = st.propertyClass;
        a.material = st.material;
        a.length_mm = st.lengthMm;
        a.pitch_mm = st.pitchMm;
        for (const ui::FastenerStackLayer& l : st.layers) {
          FastenerStackLayerAnswer la{l.part};
          if (!l.hardware.empty())
            la.hardware = l.hardware;
          la.enter_mm = l.enterMm;
          la.exit_mm = l.exitMm;
          a.layers.push_back(std::move(la));
        }
        if (!st.nut.empty())
          a.nut = st.nut;
        a.past_nut_mm = st.pastNutMm;
        a.origin = v3(st.origin);
        a.axis = v3(st.axis);
        a.box_min = v3(st.boxMin);
        a.box_max = v3(st.boxMax);
        out.fasteners->push_back(std::move(a));
      }
    }
    out.ok = out.findings.empty();
    out.examined = rep.examined;
    out.skipped = rep.skipped;
    if (bolts) {
      if (!bolts->study.empty())
        out.study = bolts->study;
      if (!bolts->loadCase.empty())
        out.load_case = bolts->loadCase;
      out.bolts = BoltAnswers(*bolts);
      out.rows = BoltRowCounts{bolts->pass, bolts->fail, bolts->unchecked};
      out.ok = out.ok && bolts->fail == 0 && bolts->unchecked == 0;
    }
    {
      // Empty findings over zero screws and empty findings over forty-two are
      // the same `ok: true`. The receipt tells them apart: a fastener check
      // that examined nothing has not passed, it has not run.
      receipt::Receipt receipt;
      const receipt::Oracle oracle{"designer/fastener-stack", "1"};
      const std::string claim = "every fastener reaches the thread it is "
                                "supposed to reach";
      if (rep.examined == 0) {
        receipt.Unverifiable(claim, oracle,
                             rep.skipped > 0
                                 ? std::to_string(rep.skipped) +
                                       " screw(s) could not be sized, and no "
                                       "other fastener was examined"
                                 : "there are no fasteners in this assembly — "
                                   "`ok` is vacuously true here");
      } else {
        receipt::Claim c(claim, oracle,
                         rep.findings.empty() ? receipt::Verdict::Pass
                                              : receipt::Verdict::Fail);
        c.basis = receipt::Basis::Verified;
        c.value = static_cast<double>(rep.examined);
        c.unit = "fasteners";
        c.note = "each re-derived against the stack it is in" +
                 (rep.skipped > 0
                      ? "; " + std::to_string(rep.skipped) +
                            " more could not be sized and were NOT judged"
                      : std::string{});
        receipt.Add(std::move(c));
        // A skipped screw is not covered by the pass above, so the receipt
        // must not roll up verified while any remain unjudged.
        if (rep.skipped > 0)
          receipt.Unverifiable(
              "every fastener was judged", oracle,
              std::to_string(rep.skipped) +
                  " screw(s) have a standard or size this build cannot "
                  "resolve; nothing is known to be wrong with them, and "
                  "nothing is known to be right");
      }
      out.receipt = ReceiptOf(receipt);
    }
    return remote::Answer(out);
  }
  if (m == "set_fastener_preload") {
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — a fastener is placed in "
          "one, so switch tabs with set_active_part (see list_parts)");
    // The row's contract refuses a call without `occurrence` (an id or a
    // name) before this runs.
    const json& oj = p.at("occurrence");
    const Occurrence* occ = nullptr;
    if (oj.is_number_unsigned())
      occ = state.assembly->FindById(oj.get<uint64_t>());
    else if (oj.is_string())
      occ = UniqueNamed(
          state.assembly->GetOccurrences(), oj.get<std::string>(), "occurrence",
          [](const Occurrence& x) -> const std::string& { return x.name; },
          [](const Occurrence& x) { return x.id; });
    if (occ == nullptr)
      throw std::runtime_error("set_fastener_preload: occurrence " + oj.dump() +
                               " names nothing in this assembly. "
                               "Occurrences: " +
                               OccurrenceCandidates(*state.assembly));
    // rpc-params: clear, friction, occurrence, preload_n, torque_n_m
    const std::optional<BoltTightening> next = TighteningParam(p);
    const uint64_t id = occ->id;
    std::string why;
    if (!ui::SetFastenerTightening(state, id, next, &why))
      throw std::runtime_error(why);
    occ = state.assembly->FindById(id);
    FastenerTightened out;
    out.occurrence = id;
    out.part = occ->name;
    out.preload_n = occ->tightening.preloadN;
    out.torque_n_m = occ->tightening.torqueNm;
    out.friction = occ->tightening.friction;
    return remote::Answer(out);
  }
  if (m == "bom") {
    // Bill of materials (A4): derived, one row per (part, configuration,
    // material) placed.
    // Unknown masses (a body without a density) are null and taint the total.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const ui::BomTable bom = ui::ComputeBom(state);
    BomAnswer out;
    for (const ui::BomRow& r : bom.rows) {
      BomLine& row = out.rows.emplace_back();
      row.part_id = r.partId;
      row.part = r.partName;
      row.configuration = r.configuration;
      row.configuration_id = r.configurationId;
      row.hand = r.mirrored ? "mirrored" : "as_modelled";
      if (!r.cutInAssembly.empty())
        row.cut_in_assembly = r.cutInAssembly;
      row.quantity = r.quantity;
      row.material = r.material;
      row.standard = r.standard;
      row.designation = r.designation;
      row.unit_volume = r.unitVolume;
      if (r.massKnown) {
        row.unit_mass_g = r.unitMassG;
        row.total_mass_g = r.unitMassG * r.quantity;
      }
      // The bodies whose mass is an override, not their material's.
      if (!r.overridden.empty())
        row.overridden = r.overridden;
      // The bodies weighed as laid up, by a simulation's laminate.
      if (!r.laidUp.empty())
        row.laid_up = BomLaidUp{r.laidUp, r.laidUpIn};
      // A printed part: what one weighs as it prints, or why that is not
      // known; null for a part not printed. And the plates it prints on.
      if (r.printed) {
        BomPrinted& printed = row.printed.emplace();
        if (r.printedKnown) {
          printed.unit_mass_g = r.unitPrintedMassG;
          printed.total_mass_g = r.unitPrintedMassG * r.quantity;
        } else {
          printed.why = r.printedWhy;
        }
      }
      for (const auto& [name, n] : r.plates)
        row.plates.push_back(BomPlate{name, n});
      if (r.pair >= 0)
        row.pair = r.pair;
      // Where it comes from (docs/assemblies/README.md#part-sources).
      row.source = r.source;
      row.vendor = r.vendor;
      row.part_number = r.partNumber;
      row.process = r.process;
      row.output = r.output;
      if (!r.url.empty())
        row.url = r.url;
      row.catalogue_mass_g = r.catalogueMassG;
      row.length_mm = r.lengthMm;
    }
    out.by_source = BomBySource{0, 0, 0};
    for (const ui::BomRow& r : bom.rows)
      ++(r.source == "bought" ? out.by_source.bought
         : r.source == "made" ? out.by_source.made
                              : out.by_source.unsourced);
    if (bom.massKnown)
      out.total.mass_g = bom.totalMassG;
    if (bom.madeMassKnown)
      out.total.made_mass_g = bom.totalMadeMassG;
    if (!bom.warnings.empty())
      out.warnings = bom.warnings; // V2: WHY a mass went null
    // A loom's wires as bought: the spool usage per type, colour, number.
    if (!bom.wires.empty()) {
      std::vector<BomWire>& wires = out.wires.emplace();
      for (const ui::BomWireSpool& w : bom.wires)
        wires.push_back(BomWire{w.type, w.gaugeMm2, w.odMm, w.colour,
                                w.partNumber, w.wires, w.lengthMm, w.massG,
                                w.routes});
    }
    // The pieces welds and brazes make one of
    // (docs/assemblies/README.md#joints-and-attachment): the parts are still
    // rows above, each bought or made; a weldment is what leaves the welder.
    std::vector<BomWeldment> weldments;
    for (const std::vector<std::string>& piece : ui::ActiveWeldments(state))
      weldments.push_back(BomWeldment{piece});
    if (!weldments.empty())
      out.weldments = std::move(weldments);
    return remote::Answer(out);
  }
  if (m == "set_hand_names") {
    Document* part = remote::ResolvePartParam(state, p.at("part"));
    if (part == nullptr)
      throw std::runtime_error("set_hand_names: no such part (see list_parts)");
    Document::HandNames names = part->GetHandNames();
    // rpc-params: as_modelled, mirrored
    for (const auto& [key, out] : {std::pair<const char*, std::string*>{
                                       "as_modelled", &names.asModelled},
                                   {"mirrored", &names.mirrored}}) {
      if (!p.contains(key))
        continue;
      if (!p.at(key).is_string())
        throw std::runtime_error(std::string("set_hand_names: `") + key +
                                 "` is a name (a string)");
      *out = p.at(key).get<std::string>();
    }
    // One undo step on that part's own stack (none for the same names).
    remote::CommandsOf(state, *part)
        .Execute(std::make_unique<SetHandNamesCommand>(names), *part);
    std::string partName;
    for (const ui::PartSlot& slot : state.parts)
      if (ui::PartDocById(state, slot.id) == part)
        partName = slot.name;
    return remote::Answer(
        HandNamesAnswer{names.asModelled, names.mirrored, partName});
  }
  if (m == "export_bom") {
    // params: {path} — writes the BOM as CSV. Same rows as `bom`.
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    const std::string path = p.at("path").get<std::string>();
    const ui::BomTable bom = ui::ComputeBom(state);
    std::ofstream out(path);
    if (!out)
      throw std::runtime_error("cannot write " + path +
                               " — does the parent directory exist?");
    out << ui::BomToCsv(bom);
    return remote::Answer(BomExported{path, bom.rows.size()});
  }
  if (m == "set_active_part") {
    // {part: name|id|index} through the ONE resolver rename_part uses —
    // three sibling RPCs once took three different keys, and the
    // missing-param error named only 'index', hiding that names worked.
    // Legacy {name}/{index} stay accepted -- one of them: a second used to go
    // unread and be refused as unknown AFTER the tab had switched.
    if (int(p.contains("part")) + int(p.contains("name")) +
            int(p.contains("index")) >
        1)
      throw std::runtime_error(
          "name the tab once: {part} (or legacy {name} or {index}), not "
          "several");
    size_t slot;
    if (p.contains("part")) {
      slot = remote::ResolveSlotIndex(state, p.at("part"));
    } else if (p.contains("name")) {
      slot = remote::ResolveSlotIndex(state, p.at("name"));
    } else if (p.contains("index")) {
      slot = p.at("index").get<size_t>();
    } else {
      throw std::runtime_error(
          "pass the tab as {part: name|id|index} (legacy {name} or {index} "
          "also work); list_parts shows every tab");
    }
    ui::SetActivePart(state, slot);
    return remote::Answer(ActiveTabAnswer{state.activePart});
  }
  if (m == "edit_in_context") {
    // In-context editing (A4): activates the occurrence's part tab with the
    // assembly ghosted around it. Exit with set_active_part. params:
    // {occurrence}
    if (!state.assembly)
      throw std::runtime_error(
          "the active document is not an assembly — switch tabs with "
          "set_active_part (see list_parts)");
    if (const Occurrence* o =
            state.assembly->FindById(p.at("occurrence").get<uint64_t>());
        o != nullptr && o->mirror)
      throw std::runtime_error(
          "'" + o->name +
          "' is placed mirrored; edit its part in context through an "
          "occurrence of it as modelled, and the mirrored one follows");
    if (!ui::EnterInContextEdit(state, p.at("occurrence").get<uint64_t>()))
      throw std::runtime_error("no such occurrence (or its part is missing)");
    return remote::Answer(InContextAnswer{state.activePart,
                                          state.inContext.assemblySlotId,
                                          state.inContext.occurrenceId});
  }
  if (m == "delete_part") {
    // One way of naming the tab: a second went unread and was refused as
    // unknown only once the tab had been deleted.
    if (p.contains("part") && p.contains("index"))
      throw std::runtime_error(
          "name the tab once: {part} (or legacy {index}), not both");
    size_t slot;
    if (p.contains("part")) {
      slot = remote::ResolveSlotIndex(state, p.at("part"));
    } else if (p.contains("index")) {
      slot = p.at("index").get<size_t>();
    } else {
      throw std::runtime_error(
          "pass the tab as {part: name|id|index} (legacy {index} also "
          "works); list_parts shows every tab");
    }
    std::string why;
    if (!ui::DeletePart(state, slot, &why))
      throw std::runtime_error(why.empty() ? "cannot delete that tab" : why);
    PartDeleted out;
    out.active = state.activePart;
    return remote::Answer(out);
  }
  return std::nullopt;
}

bool LeaveAssemblyMeshing(ui::AppState& state, const std::string& method,
                          const json& params) {
  if (method != "set_active_part" || !state.assembly ||
      state.tessellationJobs.empty() || !params.is_object())
    return false;
  // Read as the handler reads it: {part} or legacy {name} through the
  // shared resolver, legacy {index} as a slot.
  const json* sel = nullptr;
  bool bySlot = false;
  for (const char* key : {"part", "name", "index"})
    if (params.contains(key)) {
      if (sel != nullptr)
        return false; // two keys: the handler refuses it
      sel = &params.at(key);
      bySlot = std::string_view(key) == "index";
    }
  if (sel == nullptr)
    return false;
  size_t slot = 0;
  try {
    slot = bySlot ? sel->get<size_t>() : remote::ResolveSlotIndex(state, *sel);
  } catch (...) {
    return false; // the handler says why
  }
  if (slot >= state.parts.size() ||
      slot == static_cast<size_t>(state.activePart))
    return false;
  LOG_INFO("tab: leaving '{}' while it meshes; its tessellation job stops",
           state.parts[static_cast<size_t>(state.activePart)].name);
  ui::CancelTessellationJobs(state); // each worker stops at its body
  return true;
}

} // namespace remote
