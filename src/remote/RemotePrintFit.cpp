// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemotePrintFit.h"
#include "remote/InspectionContracts.h"
#include "remote/results/PrintFitResults.h"

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Configuration.h"
#include "core/Document.h"
#include "core/FitBands.h"
#include "core/FitStandards.h"
#include "core/InputHash.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/Requirements.h" // OccurrenceChainText
#include "core/ThreadStandards.h"
#include "core/ToleranceStack.h"
#include "core/features/ThreadFeature.h"
#include "core/io/Serialization.h"
#include "core/tube/Rules.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteInspectionInternal.h"
#include "render/ClipPlanes.h"
#include "ui/AppState.h"

#include "ui/PrintCheckActions.h"
#include "ui/PrintProfileActions.h"
#include "ui/ToleranceActions.h"
#include <Standard_Failure.hxx>
#include <TopLoc_Location.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Trsf.hxx>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

using nlohmann::json;

namespace remote {

// describe: one row per `m ==` branch in HandlePrintFitRpc below --
// extend together.
static constexpr MethodDoc PrintFitMethods[] = {
    {"check_print",
     "Will this PART print? (docs/tolerances/README.md#checking-a-print) "
     "Nine items over its bodies (or `bodies`: names or creating-feature "
     "ids) as ONE print along `direction` (default [0,0,1], the bed the "
     "plane below it through the origin), each {status: pass|fail|skipped, "
     "the measured value, the limit, note}: `bed` (the lowest point within "
     "1 µm of the bed), `shells` (one piece per body: bodies within 1 µm "
     "of each other are one piece, and a print-in-place pair that touches "
     "fails), `overhang` (downward faces steeper than `max_overhang_deg` "
     "FROM VERTICAL, 0 a wall and 90 a ceiling: angles from the B-Rep's "
     "surface normals, so a 45° flank reads 45; area past it in mm², the "
     "worst angle and where), `bridges` (downward faces within 1° of "
     "horizontal off the bed: each span, its inscribed diameter in mm, "
     "against `max_bridge_mm`), `clearance` (the minimum distance between "
     "any two bodies in mm against the gap a side, passing down to a tenth "
     "under it) and `chords` (the STL chord deviation export_stl meshes at "
     "against a fifth of the gap a side) and `stacking` (every piece -- "
     "solids that touch -- starts on the bed: `lifted` lists each that "
     "does not with its height; and no downward face lies within "
     "`min_air_mm` of vertical air over ANOTHER piece, passing down to a "
     "tenth under it: rays down from the faces, exact on the B-Rep, and "
     "`pairs` gives each piece over another with the area under the limit, "
     "the least air and where. A part's own bridge over its own floor is "
     "the bridges item's) and `bed_fit` (the plate's box -- x along the "
     "bed's x, z up the print direction -- inside the print profile's "
     "`bed_mm`, the printer's build volume: `extent_mm` against `bed_mm`, "
     "and `shortfall_mm` per axis where it does not fit, `profile` the "
     "part's print profile whenever it has one; skipped, saying so, without "
     "a profile that states one -- nothing guesses a printer. A profile "
     "with keep-out zones (`bed_exclude_mm`) makes it positional: the part's "
     "x and y are the bed's from its front-left corner, printed up +Z, and "
     "`intrusions` names every piece whose footprint box is off the bed or "
     "in a zone, with the zone; `exclude_mm` the zones) and `slender` "
     "(docs/tolerances/README.md#slender: each piece -- solids that touch -- "
     "by its height over the least width of its first layer, the convex "
     "hull of its downward planar faces on its lowest point, a brim (its "
     "print settings', as the job prints it) adding its width each side; "
     "and over every section narrower than that, the height above it: "
     "`pieces` worst first, each {piece, height_mm, footprint_mm, brim_mm, "
     "ratio, worst_ratio, over, brim_holds (past the limit without its brim, "
     "within it with), neck? {at_mm, width_mm, above_mm, ratio}, on_edge?}, "
     "`over` how many are past `limit`, a ratio: `max_slender_ratio`, else "
     "the profile's slender_ratio, else a built-in 8 stated as unmeasured, "
     "`limit_from` asked | profile | default; a process that is not FDM "
     "skips it) and `flex` (docs/tolerances/README.md#flex: every member "
     "declared to bend -- the part's SnapHook features, and those `flex` "
     "names: [{member, body (as `bodies` names one), axis [x, y, z] from "
     "its root along the beam, bends [x, y, z] the way it bends, both "
     "unitless, root_strain_pct, design_factor? (1)}] -- by how it lies to "
     "the print direction: `members` worst first, each {member, body, "
     "flex_plane: in_layer | across_layers | upright, root_stress_mpa (the "
     "printed material's modulus times the member's root strain), "
     "across_share (the square of the beam's lean out of the bed's plane), "
     "across_layers_mpa (their product), limit_mpa (the material's "
     "interlayer strength over the member's design factor), over}; it FAILS "
     "a member whose root's bending stress pulls its layers apart past that "
     "limit, a hook stood up the print direction, and is skipped where "
     "nothing is declared to bend). Every limit "
     "defaults to the "
     "part's print process (set_print_process): the process's overhang and "
     "bridge, the profile's smallest gap a side and its STL deflection, and "
     "the minimum air from the profile's z_gap_mm, else 3 layers of its "
     "layer_height_mm, else 3 layers of 0.2 mm (`limit_from` profile | "
     "layers | process; a process that is not FDM skips it); an "
     "unprinted part skips what has no limit unless it is stated. `ok` is "
     "every item that ran passing. Read-only; `part` reads any part from "
     "any tab. A part of MESH bodies is read off its triangles (overhang by "
     "triangle normal, shells by closed components; bridges, stacking and "
     "slender skipped saying so); an open mesh is refused naming its holes, "
     "and a part mixing mesh and B-Rep bodies is refused "
     "(docs/inspect/README.md#mesh-bodies).",
     "part?:string|int, bodies?:any[], direction?:number[3], "
     "max_overhang_deg?:number>0<90, overhang_allowance_mm2?:number>=0, "
     "max_bridge_mm?:number>0, min_gap_mm?:number>0, "
     "stl_deflection_mm?:number>0, min_air_mm?:number>0, "
     "max_slender_ratio?:number>0, flex?:object[]",
     remote::ReadOnly, remote::Returns<CheckPrintAnswer>()},
    {"check_fit",
     "ISO 286 limits and fits. {hole:{class:\"H7\"}} alone gives that "
     "class's band; adding {shaft:{class:\"g6\"}} gives the fit between "
     "them — `kind` (clearance|transition|interference) and the signed "
     "`min_clearance`/`max_clearance`, where NEGATIVE is interference. The "
     "nominal comes from `size`, or is MEASURED when a side also names a "
     "face ({feature_id, element, part?}) — what the kernel built is what "
     "gets made. Two measured faces that disagree are REFUSED naming both: "
     "an ISO fit is defined on one common basic size, so a clearance "
     "modelled into the geometry AND asked for as a class is counted twice. "
     "`intent` adds a verdict. Carried: sizes to 500 mm, IT4-IT13, shafts "
     "d e f g h js k m n p and their uppercase holes — but shaft `k` only at "
     "IT4-IT7 (it is `h` elsewhere), and holes K/M/N only to IT8 and P to "
     "IT7, which is as far as the standard defines the delta correction they "
     "need. Past that it REFUSES naming the limit, because dropping delta "
     "anyway is wrong by exactly one grade step. Worst case over independent "
     "limits — no distribution, no form or position error. "
     "`part` (on a side, or shared) resolves faces against another part "
     "without switching tab, so a bore and its shaft can live in two. "
     "A PRINTED part (set_print_process) is judged at what it PRINTS: a "
     "measured face there carries the process allowance in its model, so "
     "its basic size is the modelled one less the allowance (`size_from: "
     "printed`), and `print` says for each printed side what to MODEL — "
     "\"H7 on a printed Ø8 bore (fdm petg): model Ø8.2\" — whether it is "
     "(`compensated`) and whether the class is finer than the process holds. "
     "A side with no face may say {print: {process, material}} to ask before "
     "there is a model.",
     "hole?:object, intent?:string, part?:int|string, shaft?:object, "
     "size?:number",
     remote::ReadOnly, remote::Returns<CheckFitAnswer>()},
    {"list_print_profiles",
     "Your print profiles, from ~/.config/lobole/print_profiles/*.json "
     "(docs/tolerances/README.md#print-profiles): each a named copy of an "
     "allowance table for one printer, filament and slicer preset — {name, "
     "process, material, conditions, stl_deflection_mm (the chord deviation "
     "a printed part's STL is exported at: the stated one, else the "
     "material's own (TPU's 0.02), else a tenth of the smallest gap a "
     "side), stl_deflection_stated, layer_height_mm? "
     "(the slicer preset's layer), z_gap_mm? (the vertical air a face "
     "needs over another part to come away from it, whole layers; "
     "check_print's stacking limit; both absent when not stated), "
     "bed_mm? ([x, y, z], the printer's build volume, check_print's "
     "bed_fit; absent when not stated), bed_exclude_mm? (the bed's "
     "keep-out rectangles [x0, y0, x1, y1] in mm, which make bed_fit "
     "positional), line_width_mm? (the slicer's wall line width, what the "
     "printed mass takes a wall as), slender_ratio? and "
     "slender_ratio_source? (check_print's slender limit and where it was "
     "read; absent when not stated), snap_strain_in_layer_pct?, "
     "snap_strain_across_layers_pct? and snap_strain_source? (the root "
     "strain, percent, a flexing member survived on the snap coupon, "
     "flexing in the layer plane and across the layers, and where it was "
     "read; absent when not stated), rows[]{kind, "
     "from_mm, to_mm (absent = and up), allowance_mm, source}}. A printed "
     "part names one (set_print_process {profile}) and EMBEDS a copy. "
     "`defaults` are the built-in tables, read-only, that a new profile "
     "starts from (get_print_process's `tables`).",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<PrintProfiles>()},
    {"save_print_profile",
     "Write a print profile to your store {profile: {name, process, "
     "material, conditions?, stl_deflection_mm?, layer_height_mm?, "
     "z_gap_mm? (the vertical air a face needs over another part, whole "
     "layers of layer_height_mm), bed_mm? ([x, y, z] in mm, the printer's "
     "build volume: what check_print's bed_fit fits a plate into), "
     "bed_exclude_mm? ([[x0, y0, x1, y1], ...] mm, the bed's keep-out "
     "zones in its own coordinates; needs bed_mm), line_width_mm? (the "
     "slicer's wall line width), slender_ratio? (the tallest a piece "
     "stands over the least width it stands on, check_print's slender "
     "limit; needs slender_ratio_source, where it was read), "
     "snap_strain_in_layer_pct? and snap_strain_across_layers_pct? (the "
     "root strain, percent, a member meant to bend survived on the snap "
     "coupon: flexing in the layer plane, and across the layers; either "
     "needs snap_strain_source, where it was read), "
     "rows?: [{kind: hole|shaft|"
     "internal_thread|external_thread|gap|press, from_mm?, to_mm? (absent "
     "= and up), allowance_mm (signed, on the DIAMETER; a gap's is the whole "
     "diametral clearance, a press's the cap's bore less its pin), "
     "source?}]}}, replacing one of that name; without "
     "`rows` it starts as the built-in table of its process and material, "
     "the defaults to correct. Or {from_part: true, part?} saves the part's "
     "embedded copy (\"Save as mine\"). Refused: no name, an unknown "
     "process/material or kind (naming the accepted ones), a size range "
     "empty, overlapping or out of order within its kind, an allowance of "
     "the wrong sign for its kind (a hole/internal thread not negative, a "
     "gap positive, a shaft/external thread not positive; a press may be "
     "either), a z_gap_mm "
     "without a layer_height_mm or not whole layers of it (naming the two "
     "nearest that are), a bed_mm that is not three positive numbers, or a "
     "name that "
     "would share a file with another. Open parts keep their copy; "
     "get_print_process then reports `match: differs`.",
     "from_part?:bool, part?:int|string, profile?:object", remote::NotInBatch,
     remote::Returns<PrintProfileRow>()},
    {"delete_print_profile",
     "Remove a print profile from your store {name}. A part printed with it "
     "keeps its copy and reports `match: missing`.",
     "name:string", remote::NotInBatch, remote::Returns<PrintProfileDeleted>()},
    {"set_print_process",
     "Declare how this PART is printed (a thread's `pitch` in mm): "
     "{process, material} — `fdm` with "
     "`petg`, `pla` or `tpu`, the built-in tables, the defaults — or "
     "{profile}, one "
     "of YOUR print profiles (list_print_profiles), whose copy the part "
     "embeds and reads from then on — or {clear: true} for a part that is "
     "not printed. Picking the same profile again after it changed in the "
     "store replaces the copy (\"use mine\"). It lives on the part because "
     "a part is made one way, "
     "whichever machine or tab opens it. The geometry it drives is a "
     "Hole's: a clearance fit, modelled at the fit's size plus the hole "
     "allowance (M6 normal in PETG: Ø6.8 to print Ø6.6), and a printed "
     "teardrop (refused without a process, its flat the process's bridge), "
     "so those holes rebuild; otherwise it changes what check_fit, check_fits "
     "and the Thread "
     "reports say to MODEL, since a printer makes a hole smaller than its "
     "model and a shaft larger (a PETG Ø8 H7 bore: model Ø8.2). An unknown "
     "process, or a material the table has no data for, is REFUSED naming "
     "what is carried — never borrowed from a neighbour. Undoable. The "
     "answer lists every Thread on the part with what it should be modelled "
     "at. `part` (name, stable id or slot index) sets it on any part, not "
     "only the active one, in that part's undo history.",
     "clear?:bool, material?:string, process?:string, profile?:string, "
     "part?:int|string",
     remote::NoFlags, remote::Returns<SetPrintProcessAnswer>()},
    {"get_print_process",
     "This part's print process (null when it is not printed; a thread's "
     "`pitch` in mm) and the whole "
     "allowance table: per process and material, the signed allowance ON "
     "THE DIAMETER for a hole, a shaft, an internal and an external thread "
     "(model = basic + allowance), the size range each row covers, the "
     "conditions it assumes and where each number comes from. Every number "
     "is community practice and CAD-tool defaults, to be confirmed with a "
     "test coupon (generators/print_coupon.py) and kept in a print profile. "
     "A part printed with a profile reports its name, the rows of its "
     "embedded copy and `match` against your store: same, differs (your "
     "profile of that name says something else: set_print_process {profile} "
     "uses yours, save_print_profile {from_part} keeps the part's) or "
     "missing. `stl_deflection_mm` is what export_stl meshes it at. A "
     "printed part also lists its Threads with what to model for each.",
     "part?:int|string",
     remote::Deferrable | remote::ReadOnly | remote::BuildAware,
     remote::Returns<GetPrintProcessAnswer>()},
    {"print_allowance",
     "What to MODEL for one printed diameter (a thread's `pitch` in mm): "
     "{kind: hole|shaft|"
     "internal_thread|external_thread|gap|press, size_mm} (the size it "
     "should PRINT at) or, for a thread, {designation: \"M8\"} for the "
     "table's major. A `gap` is two surfaces printed together that must come "
     "apart (print-in-place): size_mm is the inner one's diameter, model_mm "
     "the outer's, and allowance_mm the whole diametral clearance. A `press` "
     "is two parts printed apart and pressed together to stay (a cap on a "
     "pin): size_mm is the pin's modelled diameter, model_mm the cap's bore, "
     "allowance_mm the bore less the pin (negative: the bore under the pin), "
     "and `interference_side_mm` its interference a side as modelled; a "
     "profile with no press row of its own answers its pair's built-in "
     "default and says so (`from: builtin`, "
     "docs/tolerances/README.md#press-allowance). "
     "The process is the part's (set_print_process), {process, material} "
     "given here, or {profile}, one of yours. Answers the signed "
     "`allowance_mm` on the diameter, `model_mm`, the row's source, and what "
     "the STL export takes off a round surface at `stl_deflection_mm` (when "
     "omitted, the one export_stl meshes this print at). Drives no "
     "geometry: a generator applies it where it models the part. Refused: "
     "an unknown kind, process, material or profile, naming what is "
     "accepted.",
     "designation?:string, kind:string, material?:string, "
     "process?:string, profile?:string, part?:int|string, "
     "size_mm?:number, stl_deflection_mm?:number",
     remote::Deferrable | remote::ReadOnly,
     remote::Returns<PrintAllowanceAnswer>()},
    {"set_tolerance",
     "Record what a face's SIZE is allowed to vary by: {feature_id, element, "
     "class: \"H7\"} — or {lower, upper} in mm for limits no class "
     "expresses, never both; either limit may be `lower_expr`/`upper_expr`, "
     "an expression of the part's variables, evaluated now (refused naming "
     "the key when it does not) and again when a variable changes. Only a "
     "round face has a size of its own, and "
     "anything else is refused saying so. Adding {b: {feature_id, element}} "
     "tolerances "
     "the DISTANCE between the two faces instead (a shoulder-to-seat length, "
     "a slot width), which takes lower/upper and REFUSES a class: a class "
     "says how a shaft or a bore may vary, not how far apart two faces are. "
     "Design intent only: it moves no surface, so it rebuilds nothing. One "
     "per subject — a face's own size, and each ordered pair of faces — so "
     "setting a second REPLACES the first. The class is validated against "
     "the face's measured size when you set it, not when something later "
     "looks. `part` (name, stable id or slot index) records it on ANY "
     "part — a generator need not switch tabs — in that part's own undo "
     "history; without it, the active part. {printed: \"press\"} instead "
     "of a class (\"press\" is the one accepted) marks a PRINTED PRESS, "
     "set on both faces of a printed cap pressed on a printed pin "
     "(docs/tolerances/README.md#printed-press-fits): its band is not "
     "stored but read from the part's print profile -- the bore at the "
     "profile's `press` allowance, the pin at zero, each give or take a "
     "tenth of the profile's gap -- so the exact contact checks relieve "
     "the press and report it. Refused on a part with no print process "
     "or one that is not FDM, and where the profile has no row for the "
     "size, naming why. The reply carries the band (`press_mm`, "
     "`tolerance_mm`, `min`/`max` the face may print at in the model's "
     "terms).",
     "b?:object, class?:string, comment?:string, element:string, "
     "feature_id:int, lower?:number|string, lower_expr?:string, "
     "part?:int|string, printed?:'press', upper?:number|string, "
     "upper_expr?:string",
     remote::NoFlags, remote::Returns<ToleranceSet>()},
    {"list_tolerances",
     "Every tolerance on this part, each tagged `kind: size|distance`, with "
     "the limits it implies at the measured nominal — the face's diameter, "
     "or the distance between the two faces; and its `datum_features` and "
     "`geometric_tolerances` (a frame's `tolerance_mm` is its zone in mm, "
     "its `diameter` true when that zone is a Ø). A ref whose element no "
     "longer "
     "resolves is listed `resolved: false` rather than dropped: the intent "
     "outlives the topology that carried it.",
     "part?:int|string", remote::ReadOnly, remote::Returns<ToleranceList>()},
    {"clear_tolerance",
     "Remove one tolerance, datum feature or geometric tolerance by {id} "
     "(one id counter: an id names one of them), from the active part or "
     "`part` (name, stable id or slot index). A datum feature a frame names "
     "is refused, naming the frame: clear the frame first.",
     "id:int, part?:int|string", remote::NoFlags,
     remote::Returns<ToleranceCleared>()},
    {"set_datum_feature",
     "Make a face of the part a datum feature (ISO 5459): {feature_id, "
     "element, letter} -- one capital letter, not I, O or Q, once per part "
     "(a letter already on another face is refused, naming it). Setting a "
     "face that already carries one replaces its letter (refused while a "
     "frame names the old letter). Design intent outside the regeneration, "
     "like a tolerance: nothing is rebuilt. A STEP export writes it as a "
     "semantic datum (docs/interchange/README.md#pmi); a drawing's datum "
     "note may draw it (`gdt`). Listed by list_tolerances, removed by "
     "clear_tolerance {id}.",
     "element:string, feature_id:int, letter:string, part?:int|string",
     remote::NoFlags, remote::Returns<DatumFeatureSet>()},
    {"set_geometric_tolerance",
     "A feature control frame (ISO 1101) on one or more faces of the part: "
     "{faces: [{feature_id, element}], symbol, tolerance_mm, diameter?, "
     "modifier?, datums?} -- a position on a pattern of bores is one frame "
     "on all of them. `symbol` is one of straightness, flatness, "
     "circularity, cylindricity, profile_line, profile_surface, parallelism, "
     "perpendicularity, angularity, position, coaxiality, symmetry, "
     "circular_runout, total_runout; `tolerance_mm` the zone's width in mm "
     "(its diameter with `diameter: true`, Ø, where the symbol has a "
     "cylindrical zone); `modifier` none, mmc or lmc where the symbol's "
     "feature is a "
     "size; `datums` the part's datum feature letters, primary first, at "
     "most three -- required for orientation, location and runout, refused "
     "for form. A letter the part has no datum feature for is refused, "
     "naming the ones it has. `id` replaces that frame. Rebuilds nothing; a "
     "STEP export writes it as a semantic geometric tolerance, a drawing's "
     "fcf note may draw it (`gdt`).",
     "datums?:string[], diameter?:bool, faces:object[], id?:int, "
     "modifier?:string, part?:int|string, symbol:string, tolerance_mm:number",
     remote::NoFlags, remote::Returns<GeometricToleranceSet>()},
    {"stack_up",
     "Worst case, RSS and Monte Carlo along a STATED chain: {terms: "
     "[{tolerance: id, subtract?, distribution?}]} gives the summed nominal "
     "and, from the same resolved terms, `worst_case` (the min/max the bands "
     "allow), `rss` and `monte_carlo`. The chain is stated and not inferred "
     "— a mate names the two faces that TOUCH, but a stack alternates a "
     "contact and a length inside a part, and nothing says which of a part's "
     "distances lies along the axis. The statistical convention: a term's "
     "band is the ±3σ range of a process centred in it (Cp = 1), so its mean "
     "is the band's centre and σ a sixth of the band; `distribution: "
     "\"uniform\"` takes every size in the band as equally likely (σ = half "
     "band / √3), the honest choice when nothing is known of the process; "
     "anything but normal or uniform is refused. `rss` is the signed sum of "
     "the term means ∓ 3·√Σσ². `monte_carlo` draws each term `trials` times "
     "(default 100000, at most 10000000) from `seed` (default 1, always "
     "answered so a run replays), a normal term truncated at its band — a "
     "part outside its tolerance is rejected, not assembled — and answers "
     "the sample mean, sigma, the 0.135th and 99.865th percentiles (p0_135, "
     "p99_865: ±3σ's equivalents) and the extremes sampled. `limits_mm: "
     "{min?, max?}` states what the stack must stay within (a gap ≥ 0); each "
     "method then says `within` (worst case and RSS by their min/max, Monte "
     "Carlo by its percentiles), and Monte Carlo answers `outside_fraction` "
     "and `outside_ppm`. What it does NOT account for is correlation: two "
     "lengths driven by one variable cancel rather than add, and a "
     "tolerance's nominal is measured, so there is no path back to the "
     "variable that drove it. The terms must be independent, and the answer "
     "says so. A term may also be a bare tolerance id when it adds. Refused: "
     "fewer than two terms (one tolerance is a tolerance, and summing it "
     "would dress a lookup up as an analysis), an unknown id, a term whose "
     "geometry no longer resolves — rather than counting that one as zero "
     "and silently shortening the chain — trials outside 1..10000000, and "
     "limits whose min is above their max. Every length in the answer is "
     "mm.",
     "limits_mm?:object, part?:int|string, seed?:int, terms:any[], "
     "trials?:int",
     remote::NeedsPart | remote::ReadOnly, remote::Returns<StackUpAnswer>()},
    {"check_fits",
     "Every fit this assembly declares, checked. A round mate already names "
     "the two faces that mate, so nothing has to pair them up: where both "
     "faces carry a tolerance, the fit is computed. The mate type is the "
     "intent — a joint that MOVES (revolute, slider, cylindrical) cannot "
     "have an interference fit, so that combination FAILS and a transition "
     "fit warns. A FASTENED round joint is `reported` and not judged: "
     "nothing-moves is equally true of a shrunk-on gear and of a bracket "
     "bolted through a clearance hole, and the two want opposite fits. "
     "Reaches into sub-assemblies, naming each side by its path. Anything "
     "not fully answerable is `unverified` WITH the reason and never a pass — "
     "an anchor that is a frame rather than a face, one side untoleranced, "
     "two faces of different basic size, a side stating explicit deviations "
     "(which say nothing about which side is the bore), or both sides the "
     "same case. The summary counts each kind apart. A side on a PRINTED "
     "part is at the size it prints (its model carries the allowance) and "
     "carries `print` with what to model; one modelled at the bare size is "
     "unverified as two basic sizes, and the reason says what to model.",
     "", remote::ReadOnly, remote::Returns<CheckFitsAnswer>()},
};
std::span<const MethodDoc> PrintFitMethodDocs() { return PrintFitMethods; }

// A printed side of a fit on the wire
// (docs/tolerances/README.md#printed-parts).
PrintedDiameterRow PrintedDiameterOf(const ui::PrintedDiameter& d,
                                     const std::string& cls) {
  PrintedDiameterRow j;
  j.process = d.process.process;
  j.material = d.process.material;
  j.kind = d.hole ? "bore" : "shaft";
  j.basic = d.basic;
  j.allowance_mm = d.allowance;
  j.model = d.model;
  j.sentence = d.Sentence(cls);
  j.source = d.source;
  j.confirm = printfit::ConfirmNote(d.source);
  if (d.modelled) {
    j.modelled = *d.modelled;
    j.prints = d.Prints();
    j.compensated = d.Compensated();
  }
  if (!d.bandNote.empty())
    j.band_note = d.bandNote;
  return j;
}

json PrintedDiameterJson(const ui::PrintedDiameter& d, const std::string& cls) {
  return Answer(PrintedDiameterOf(d, cls));
}

PrintedThreadRow PrintedThreadOf(const ui::PrintedThread& t) {
  PrintedThreadRow j;
  j.feature_id = t.featureId;
  j.name = t.name;
  j.designation = t.designation;
  j.side = t.external ? "external" : "internal";
  j.modeled = t.modeled;
  j.known = t.known;
  j.pitch = t.pitch;
  j.allowance_mm = t.allowance;
  j.modelled_major = t.modelledMajor;
  j.prints_major = t.printsMajor;
  j.notes = t.notes;
  j.sentence = t.Sentence();
  j.confirm = printfit::ConfirmNote(t.source);
  if (!t.failed.empty())
    j.failed = t.failed;
  if (t.known) {
    j.want_major = t.wantMajor;
    j.model_major = t.modelMajor;
    j.model_face = t.modelFace;
  }
  return j;
}

json PrintedThreadJson(const ui::PrintedThread& t) {
  return Answer(PrintedThreadOf(t));
}

namespace {

std::vector<PrintTable> PrintTablesOf() {
  std::vector<PrintTable> tables;
  for (const printfit::Table& t : printfit::Tables()) {
    PrintTable& out = tables.emplace_back();
    for (const printfit::Row& r : t.rows) {
      PrintTableRow& row = out.rows.emplace_back();
      row.kind = printfit::PrintedName(r.kind);
      row.from_mm = r.fromMm;
      row.allowance_mm = r.allowanceMm;
      row.source = r.source;
      if (r.toMm < 1e8)
        row.to_mm.emplace(r.toMm);
    }
    const printfit::Process pr{t.process, t.material};
    out.process = t.process;
    out.material = t.material;
    out.conditions = t.conditions;
    out.repeatability_mm = printfit::ProcessRepeatabilityMm(pr);
    out.repeatability_source = printfit::ProcessRepeatabilitySource(pr);
    out.min_reliable_thread_mm = printfit::MinReliableThreadMm(pr);
  }
  return tables;
}

// A profile's row as DocumentIO::PrintRowToJson writes it: "and up" is no
// `to_mm`, and an empty source none.
PrintRow PrintRowOf(const printfit::Row& r) {
  PrintRow j;
  j.kind = printfit::PrintedName(r.kind);
  j.from_mm = r.fromMm;
  j.allowance_mm = r.allowanceMm;
  if (r.toMm < printfit::kAboveMm)
    j.to_mm = r.toMm;
  if (!r.source.empty())
    j.source = r.source;
  return j;
}

// What a profile states beyond its pair and rows, each only when stated:
// the one list the profile and a part's process both carry.
template <class Row>
void FillProfileSettings(Row& j, const printfit::Profile& pr) {
  if (!pr.table.conditions.empty())
    j.conditions = pr.table.conditions;
  if (pr.layerHeightMm > 0.0)
    j.layer_height_mm = pr.layerHeightMm;
  if (pr.zGapMm > 0.0)
    j.z_gap_mm = pr.zGapMm;
  if (pr.bedMm)
    j.bed_mm = *pr.bedMm;
  if (!pr.bedExcludeMm.empty()) // v181
    j.bed_exclude_mm = pr.bedExcludeMm;
  if (pr.lineWidthMm > 0.0) // v181
    j.line_width_mm = pr.lineWidthMm;
  if (pr.slenderRatio > 0.0) { // v185
    j.slender_ratio = pr.slenderRatio;
    j.slender_ratio_source = pr.slenderSource;
  }
  // v237
  if (pr.snapStrainInLayerPct > 0.0)
    j.snap_strain_in_layer_pct = pr.snapStrainInLayerPct;
  if (pr.snapStrainAcrossLayersPct > 0.0)
    j.snap_strain_across_layers_pct = pr.snapStrainAcrossLayersPct;
  if (!pr.snapStrainSource.empty())
    j.snap_strain_source = pr.snapStrainSource;
}

// A print process on the wire: the pair, and with a profile its name, the
// embedded copy's rows and how it stands against the store. Null when the
// part is not printed.
remote::Nullable<PrintProcessRow>
ProcessOf(const ui::AppState& state,
          const std::optional<printfit::Process>& p) {
  if (!p)
    return std::nullopt;
  PrintProcessRow j;
  j.process = p->process;
  j.material = p->material;
  if (p->profile) {
    j.profile = p->profile->name;
    j.match = printfit::ProfileMatchName(
        printfit::MatchProfile(state.printProfiles, *p));
    std::vector<PrintRow> rows;
    for (const printfit::Row& r : p->profile->table.rows)
      rows.push_back(PrintRowOf(r));
    j.rows = std::move(rows);
    FillProfileSettings(j, *p->profile);
  }
  j.stl_deflection_mm = printfit::StlDeflectionMm(*p);
  return j;
}

// The note a report adds when a part's profile is not the store's: the
// answer came from the part's own copy, and the user's says otherwise (or
// is not there).
std::string ProfileMatchNote(const ui::AppState& state,
                             const printfit::Process& p) {
  switch (printfit::MatchProfile(state.printProfiles, p)) {
  case printfit::ProfileMatch::Differs:
    return "modelled with a different '" + p.profile->name +
           "' than yours: answered from the part's copy (set_print_process "
           "{profile} uses yours)";
  case printfit::ProfileMatch::Missing:
    return "'" + p.profile->name +
           "' is not one of your print profiles: answered from the part's "
           "copy (save_print_profile {from_part: true} keeps it)";
  case printfit::ProfileMatch::Builtin:
  case printfit::ProfileMatch::Same:
    break;
  }
  return {};
}

// {process, material} -- a built-in table -- or {profile}, one of the
// user's: the one parser set_print_process, print_allowance and check_fit
// share. Refused, naming what is accepted; never substituted.
template <class Params>
printfit::Process ProcessFromParams(const ui::AppState& state, const Params& p,
                                    const std::string& method) {
  if (p.contains("profile")) {
    if (p.contains("process") || p.contains("material"))
      throw std::runtime_error(
          method + ": `profile` or {process, material}, not both — a "
                   "profile already says its process and material");
    const std::string name = p.at("profile").template get<std::string>();
    const printfit::Profile* mine =
        printfit::FindProfile(state.printProfiles, name);
    if (mine == nullptr) {
      std::string known;
      for (const printfit::Profile& pr : state.printProfiles)
        known += (known.empty() ? "" : ", ") + pr.name;
      throw std::runtime_error(
          method + ": no print profile called '" + name + "'. " +
          (known.empty() ? std::string("You have none yet: "
                                       "save_print_profile makes one")
                         : "Yours: " + known));
    }
    return printfit::FromProfile(*mine);
  }
  printfit::Process proc{p.at("process").template get<std::string>(),
                         p.at("material").template get<std::string>(),
                         std::nullopt};
  if (const std::string why = printfit::Validate(proc); !why.empty())
    throw std::runtime_error(method + ": " + why);
  return proc;
}

// A printed press's band on the wire: the allowance and the tolerance it is
// banded by, and the sizes the face may be in the model's terms (the pin's
// modelled diameter plus the band).
// A printed press's band, on a tolerance as set (ToleranceSet) or as listed
// (ToleranceRow).
template <class T> void AddPressBand(T& out, const fitband::PrintedBand& pb) {
  out.printed = "press";
  out.press_mm = pb.band.pressMm;
  out.tolerance_mm = pb.band.toleranceMm;
  out.min = pb.band.basicMm + pb.band.lowerMm;
  out.max = pb.band.basicMm + pb.band.upperMm;
  out.side = pb.bore ? "bore" : "pin";
  if (pb.band.builtinFallback)
    out.press_from = "the built-in default: the profile has no press row";
}

// A profile as DocumentIO::PrintProfileToJson writes it, with the chord
// deviation an export takes and whether the profile states it.
PrintProfileRow PrintProfileOf(const printfit::Profile& pr) {
  PrintProfileRow j;
  j.name = pr.name;
  j.process = pr.table.process;
  j.material = pr.table.material;
  FillProfileSettings(j, pr);
  for (const printfit::Row& r : pr.table.rows)
    j.rows.push_back(PrintRowOf(r));
  j.stl_deflection_mm = printfit::StlDeflectionMm(printfit::FromProfile(pr));
  j.stl_deflection_stated = pr.stlDeflectionMm > 0.0;
  return j;
}

// save_print_profile's `profile`, read: without rows it starts as the
// built-in table of its pair, the defaults to correct.
printfit::Profile ProfileFromParam(const json& given) {
  json pj = given;
  if (!pj.is_object())
    throw std::runtime_error("save_print_profile: `profile` is an object");
  if (!pj.contains("rows")) {
    const printfit::Table* base =
        printfit::FindBuiltin(pj.value("process", std::string()),
                              pj.value("material", std::string()));
    if (base != nullptr) {
      json rows = json::array();
      for (const printfit::Row& r : base->rows)
        rows.push_back(DocumentIO::PrintRowToJson(r));
      pj["rows"] = std::move(rows);
      if (!pj.contains("conditions"))
        pj["conditions"] = base->conditions;
    }
  }
  try {
    return DocumentIO::PrintProfileFromJson(pj);
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("save_print_profile: ") + e.what());
  }
}

// check_print's `flex`: members declared to bend
// (docs/tolerances/README.md#flex), each read whole before any is taken.
std::vector<ui::PrintCheckAsk::Flex> FlexFromParam(const Document& part,
                                                   const json& fl) {
  std::vector<ui::PrintCheckAsk::Flex> out;
  const char* shape =
      "check_print: `flex` lists members that are meant to bend, each "
      "{member: a name, body: one of the part's bodies as `bodies` "
      "names them, axis: [x, y, z] from its root along the beam, bends: "
      "[x, y, z] the way it bends, root_strain_pct: its root strain at "
      "its designed deflection, design_factor?: 1 or more}";
  if (!fl.is_array())
    throw std::runtime_error(shape);
  for (const json& f : fl) {
    if (!f.is_object())
      throw std::runtime_error(shape);
    for (auto it = f.begin(); it != f.end(); ++it)
      if (it.key() != "member" && it.key() != "body" && it.key() != "axis" &&
          it.key() != "bends" && it.key() != "root_strain_pct" &&
          it.key() != "design_factor")
        throw std::runtime_error("check_print: a flex member has no key '" +
                                 it.key() +
                                 "' (accepted: member, body, axis, bends, "
                                 "root_strain_pct, design_factor)");
    const auto dir = [&](const char* key) {
      if (!f.contains(key) || !f.at(key).is_array() || f.at(key).size() != 3 ||
          !f.at(key)[0].is_number() || !f.at(key)[1].is_number() ||
          !f.at(key)[2].is_number())
        throw std::runtime_error(shape);
      const glm::dvec3 v(f.at(key)[0].get<double>(), f.at(key)[1].get<double>(),
                         f.at(key)[2].get<double>());
      if (!(glm::length(v) > 1e-9))
        throw std::runtime_error(std::string("check_print: a flex "
                                             "member's `") +
                                 key + "` " + f.at(key).dump() +
                                 " has no direction");
      return glm::normalize(v);
    };
    ui::PrintCheckAsk::Flex m;
    if (!f.contains("member") || !f.at("member").is_string() ||
        !f.contains("body") || !f.contains("root_strain_pct") ||
        !f.at("root_strain_pct").is_number())
      throw std::runtime_error(shape);
    m.name = f.at("member").get<std::string>();
    const std::set<uint64_t> body =
        ResolvePartBodies(part, json::array({f.at("body")}), "flex body");
    m.body = *body.begin();
    m.axis = dir("axis");
    m.bends = dir("bends");
    if (std::abs(glm::dot(m.axis, m.bends)) > 1e-6)
      throw std::runtime_error(
          "check_print: flex member '" + m.name +
          "' bends along its own axis: `bends` is square to `axis`");
    m.rootStrainPct = f.at("root_strain_pct").get<double>();
    if (!std::isfinite(m.rootStrainPct) || !(m.rootStrainPct > 0.0))
      throw std::runtime_error("check_print: flex member '" + m.name +
                               "' needs a root_strain_pct over 0");
    if (f.contains("design_factor")) {
      if (!f.at("design_factor").is_number() ||
          !(f.at("design_factor").get<double>() >= 1.0))
        throw std::runtime_error("check_print: flex member '" + m.name +
                                 "' has a design_factor under 1");
      m.designFactor = f.at("design_factor").get<double>();
    }
    out.push_back(std::move(m));
  }
  return out;
}

// check_print's answer from the run: every item, and the receipt over them.
CheckPrintAnswer CheckPrintOf(const Document& part,
                              const ui::PrintCheckRun& run) {
  const printcheck::Report& r = run.report;
  const auto& all = part.GetBodies();
  const auto bodyName = [&](int i) {
    return all[static_cast<size_t>(run.bodyIndex[static_cast<size_t>(i)])].name;
  };
  const auto where = [&](const printcheck::Where& w) {
    const Body& b =
        all[static_cast<size_t>(run.bodyIndex[static_cast<size_t>(w.body)])];
    PrintWhere out;
    out.body = run.bodyIndex[static_cast<size_t>(w.body)];
    out.name = b.name;
    out.face = w.face;
    out.point_mm = Xyz(w.point);
    if (const std::string* n = b.elementMap.NameOf(w.face))
      out.element = PrintElementRef{b.createdBy, *n};
    return out;
  };
  const auto names = [&](const std::vector<int>& v) {
    std::vector<std::string> out;
    for (int i : v)
      out.push_back(bodyName(i));
    return out;
  };
  constexpr size_t kListed = 20;
  const auto status = [](printcheck::Status s) {
    return std::string(printcheck::StatusName(s));
  };

  CheckPrintAnswer out;
  out.ok = r.Ok();
  if (!run.process.empty())
    out.process = run.process;
  out.direction = Xyz(run.options.up);
  for (size_t i = 0; i < r.bodies.size(); ++i)
    out.bodies.push_back({run.bodyIndex[i], r.bodies[i].lowestMm,
                          bodyName(static_cast<int>(i)), r.bodies[i].solids,
                          r.bodies[i].watertight});
  out.bed = {r.bed.contactAreaMm2, r.bed.lowestMm, names(r.bed.onBed),
             status(r.bed.status), r.bed.tolMm};

  PrintShells& sh = out.shells;
  sh.status = status(r.shells.status);
  sh.pieces = r.shells.pieces;
  sh.expected = r.shells.expected;
  sh.watertight = r.shells.watertight;
  for (const auto& g : r.shells.joined)
    sh.joined.push_back(names(g));
  sh.split = names(r.shells.split);

  PrintOverhang& oh = out.overhang;
  for (size_t i = 0; i < r.overhang.faces.size() && i < kListed; ++i) {
    OverhangFace f;
    static_cast<PrintWhere&>(f) = where(r.overhang.faces[i].where);
    f.worst_deg = r.overhang.faces[i].worstDeg;
    f.area_mm2 = r.overhang.faces[i].areaMm2;
    oh.faces.push_back(std::move(f));
  }
  oh.status = status(r.overhang.status);
  oh.limit_deg = r.overhang.limitDeg;
  oh.limit_from = run.overhangFrom;
  oh.allowance_mm2 = r.overhang.allowanceMm2;
  oh.area_mm2 = r.overhang.areaMm2;
  oh.worst_deg = r.overhang.worstDeg;
  oh.note = r.overhang.note;
  if (r.overhang.worst)
    oh.worst = where(*r.overhang.worst);
  if (!run.overhangSource.empty())
    oh.source = run.overhangSource;

  PrintBridges& br = out.bridges;
  for (size_t i = 0; i < r.bridges.faces.size() && i < kListed; ++i) {
    BridgeFace f;
    static_cast<PrintWhere&>(f) = where(r.bridges.faces[i].where);
    f.span_mm = r.bridges.faces[i].spanMm;
    f.area_mm2 = r.bridges.faces[i].areaMm2;
    f.height_mm = r.bridges.faces[i].heightMm;
    br.faces.push_back(std::move(f));
  }
  br.status = status(r.bridges.status);
  br.limit_mm = r.bridges.limitMm;
  br.limit_from = run.bridgeFrom;
  br.worst_span_mm = r.bridges.worstSpanMm;
  br.area_mm2 = r.bridges.areaMm2;
  br.note = r.bridges.note;
  if (!run.bridgeSource.empty())
    br.source = run.bridgeSource;

  PrintClearance& cl = out.clearance;
  for (size_t i = 0; i < r.clearance.pairs.size() && i < kListed; ++i) {
    const printcheck::Pair& pr = r.clearance.pairs[i];
    cl.pairs.push_back({bodyName(pr.a), bodyName(pr.b), pr.solidA, pr.solidB,
                        pr.distanceMm, pr.overlap});
  }
  cl.status = status(r.clearance.status);
  cl.required_mm = r.clearance.requiredMm;
  cl.required_from = run.gapFrom;
  cl.tolerance_mm = r.clearance.toleranceMm;
  cl.pruned = r.clearance.pruned;
  cl.note = r.clearance.note;
  cl.min_mm = r.clearance.minMm;

  out.chords = {run.deflectionFrom, r.chords.deflectionMm, r.chords.limitMm,
                r.chords.note, status(r.chords.status)};

  const printcheck::Stacking& st = r.stacking;
  const auto piece = [&](int pc) {
    return names(st.pieces.at(static_cast<size_t>(pc)).bodies);
  };
  PrintStacking& sk = out.stacking;
  for (size_t i = 0; i < st.lifted.size() && i < kListed; ++i) {
    LiftedPiece l;
    l.piece = piece(st.lifted[i].piece);
    l.height_mm = st.lifted[i].heightMm;
    if (st.lifted[i].where.body >= 0)
      l.where = where(st.lifted[i].where);
    sk.lifted.push_back(std::move(l));
  }
  for (size_t i = 0; i < st.pairs.size() && i < kListed; ++i)
    sk.pairs.push_back({piece(st.pairs[i].above), piece(st.pairs[i].below),
                        st.pairs[i].areaMm2, st.pairs[i].minAirMm,
                        where(st.pairs[i].where)});
  sk.status = status(st.status);
  sk.limit_mm = st.limitMm;
  sk.limit_from = run.airFrom;
  sk.tolerance_mm = st.toleranceMm;
  sk.pieces = static_cast<int>(st.pieces.size());
  sk.samples = st.samples;
  sk.note = st.note;
  if (!run.airSource.empty())
    sk.source = run.airSource;

  {
    // The slender item: every piece standing, the worst first.
    const printcheck::Slender& sl = r.slender;
    const auto finite = [](double v) {
      return std::isfinite(v) ? remote::Nullable<double>(v)
                              : remote::Nullable<double>();
    };
    PrintSlender& so = out.slender;
    for (size_t i = 0; i < sl.pieces.size() && i < kListed; ++i) {
      const printcheck::SlenderPiece& sp = sl.pieces[i];
      SlenderPieceRow e;
      e.piece = names(sp.bodies);
      e.height_mm = sp.heightMm;
      e.footprint_mm = sp.footprintMm;
      e.brim_mm = sp.brimMm;
      e.ratio = finite(sp.ratio);
      e.worst_ratio = finite(sp.worstRatio);
      e.over = sp.worstRatio > sl.limit + 1e-9;
      e.brim_holds = sp.brimHolds;
      e.where = where(sp.where);
      if (sp.footprintMm <= 0.0)
        e.on_edge = true;
      if (sp.neck)
        e.neck = SlenderNeck{sp.neck->atMm, sp.neck->widthMm, sp.neck->aboveMm,
                             sp.neck->ratio};
      so.pieces.push_back(std::move(e));
    }
    int over = 0;
    for (const printcheck::SlenderPiece& sp : sl.pieces)
      over += sp.worstRatio > sl.limit + 1e-9 ? 1 : 0;
    so.status = status(sl.status);
    so.limit = sl.limit;
    so.limit_from = run.slenderFrom;
    so.over = over;
    so.sections = sl.sections;
    so.note = sl.note;
    if (!run.slenderSource.empty())
      so.source = run.slenderSource;
  }
  {
    // The flex item: every member declared to bend, the worst first.
    const printcheck::Flex& fx = r.flex;
    PrintFlex& fo = out.flex;
    for (size_t i = 0; i < fx.members.size() && i < kListed; ++i) {
      const printcheck::FlexResult& m = fx.members[i];
      FlexMemberRow e;
      e.member = m.name;
      e.body = bodyName(m.body);
      e.flex_plane = m.flexPlane;
      e.root_stress_mpa = m.rootStressMPa;
      e.across_share = m.acrossShare;
      e.across_layers_mpa = m.acrossMPa;
      e.over = m.over;
      e.where = where(m.where);
      if (m.limitMPa > 0.0)
        e.limit_mpa = m.limitMPa;
      fo.members.push_back(std::move(e));
    }
    int over = 0;
    for (const printcheck::FlexResult& m : fx.members)
      over += m.over ? 1 : 0;
    fo.status = status(fx.status);
    fo.over = over;
    fo.note = fx.note;
  }
  {
    const printcheck::BedFit& f = r.bedFit;
    PrintBedFit& bf = out.bed_fit;
    bf.status = status(f.status);
    bf.note = f.note;
    if (f.status != printcheck::Status::Skipped) {
      bf.bed_mm = Xyz(f.bedMm);
      bf.extent_mm = Xyz(f.extentMm);
      bf.shortfall_mm = Xyz(f.shortfallMm);
    }
    // v181: keep-out zones make the fit positional; each piece that is
    // off the bed or in a zone, named.
    if (f.positional) {
      bf.exclude_mm = f.zonesMm;
      std::vector<BedIntrusionRow> bad;
      for (const printcheck::BedIntrusion& in : f.intrusions) {
        BedIntrusionRow e;
        e.body = bodyName(in.body);
        e.footprint_mm = {in.minMm.x, in.minMm.y, in.maxMm.x, in.maxMm.y};
        if (in.zone >= 0) {
          e.zone = in.zone;
          e.zone_mm = f.zonesMm[static_cast<size_t>(in.zone)];
          e.overlap_mm2 = in.overlapMm2;
        } else {
          e.off_bed = true;
        }
        bad.push_back(std::move(e));
      }
      bf.intrusions = std::move(bad);
    }
    // The profile, whenever the part has one: a skip with a profile is a
    // bed nobody stated, without one there is no printer at all.
    if (part.PrintProcess() && part.PrintProcess()->profile)
      bf.profile = part.PrintProcess()->profile->name;
  }
  receipt::Receipt rc;
  const receipt::Oracle oracle{"designer/print_check", "1"};
  const auto claim = [&](const std::string& what, printcheck::Status s,
                         double value, const char* unit,
                         const std::string& note) {
    if (s == printcheck::Status::Skipped) {
      rc.Unverifiable(what, oracle, note);
      return;
    }
    receipt::Claim c(what, oracle,
                     s == printcheck::Status::Pass ? receipt::Verdict::Pass
                                                   : receipt::Verdict::Fail);
    // A piece that stands on an edge has no ratio (its footprint has no
    // width): the claim then carries no number, where it carried an
    // infinite one that made the whole answer unreadable.
    if (std::isfinite(value))
      c.value = value;
    c.unit = unit;
    c.note = note;
    rc.Add(std::move(c));
  };
  claim("the part stands on the bed", r.bed.status, r.bed.lowestMm, "mm",
        "its lowest point along the print direction");
  claim("one piece per body", r.shells.status, r.shells.pieces, "pieces",
        "bodies within 1 µm of each other print as one");
  claim("no overhang past the limit", r.overhang.status, r.overhang.areaMm2,
        "mm2", r.overhang.note);
  claim("every bridge within the limit", r.bridges.status,
        r.bridges.worstSpanMm, "mm", r.bridges.note);
  claim("the bodies keep the gap", r.clearance.status,
        r.clearance.minMm.value_or(0.0), "mm", r.clearance.note);
  claim("the STL chords keep the gap", r.chords.status, r.chords.deflectionMm,
        "mm", r.chords.note);
  claim("every piece on the bed, with air over the others", st.status,
        st.pairs.empty() ? st.limitMm : st.pairs.front().minAirMm, "mm",
        st.note);
  // Claimed only where there is a printer to fit: without a profile's
  // bed there is no such claim to make, and bed_fit says why it skipped.
  if (r.bedFit.status != printcheck::Status::Skipped) {
    const glm::dvec3& sf = r.bedFit.shortfallMm;
    claim("the plate fits the printer's bed", r.bedFit.status,
          std::max({sf.x, sf.y, sf.z}), "mm", r.bedFit.note);
  }
  claim("no piece stands too slender", r.slender.status,
        r.slender.pieces.empty() ? 0.0 : r.slender.pieces.front().worstRatio,
        "ratio", r.slender.note);
  // Claimed only where something was declared to bend.
  if (r.flex.status != printcheck::Status::Skipped)
    claim("no member that bends is stressed across its layers", r.flex.status,
          r.flex.members.front().acrossMPa, "MPa", r.flex.note);
  out.receipt = ReceiptOf(rc);
  return out;
}

// Every thread a printed part carries, reported.
std::vector<PrintedThreadRow> PrintedThreadsOf(const Document& part) {
  std::vector<PrintedThreadRow> out;
  for (size_t i = 0; i < part.FeatureCount(); i++)
    if (const auto* th = dynamic_cast<const ThreadFeature*>(part.GetFeature(i)))
      if (const auto r = ui::PrintedThreadFor(part, *th))
        out.push_back(PrintedThreadOf(*r));
  return out;
}

} // namespace

// Printing and fits: the print profiles and process, check_print,
// print_allowance, check_fit, the tolerances, stack_up and check_fits.
// `docIn` is null on an assembly/drawing tab.
std::optional<json> HandlePrintFitRpc(ui::AppState& state, Document* docIn,
                                      const std::string& m,
                                      const RpcParams& p) {
  Document* doc = docIn;
  if (m == "list_print_profiles") {
    PrintProfiles out;
    for (const printfit::Profile& pr : state.printProfiles)
      out.profiles.push_back(PrintProfileOf(pr));
    // The built-in tables beside them: the defaults a profile starts from.
    out.defaults = PrintTablesOf();
    out.dir = ui::PrintProfileDir();
    return remote::Answer(out);
  }
  if (m == "save_print_profile") {
    // The user's own table (docs/tolerances/README.md#print-profiles):
    // written to the store, never to a document. Every check is made before
    // the file is written, so a refusal changes nothing.
    const bool fromPart = p.value("from_part", false);
    if (fromPart == p.contains("profile"))
      throw std::runtime_error(
          "save_print_profile: `profile` {name, process, material, "
          "conditions?, stl_deflection_mm?, layer_height_mm?, z_gap_mm?, "
          "bed_mm?, rows?} or `from_part: true` (the "
          "part's embedded copy), one of the two");
    if (!fromPart && p.contains("part"))
      throw std::runtime_error(
          "save_print_profile: `part` says whose copy `from_part` saves");
    printfit::Profile pr;
    if (fromPart) {
      const Document& part = p.contains("part")
                                 ? *ResolvePartParam(state, p.at("part"))
                                 : RequirePartDoc(doc, "save_print_profile");
      if (!part.PrintProcess() || !part.PrintProcess()->profile)
        throw std::runtime_error(
            "save_print_profile: this part is printed with no profile (" +
            std::string(part.PrintProcess() ? "the built-in table"
                                            : "not printed at all") +
            ") — there is no copy to save; pass `profile`");
      pr = *part.PrintProcess()->profile;
    } else {
      pr = ProfileFromParam(p.at("profile"));
    }
    std::string error;
    if (!ui::SavePrintProfile(state, pr, &error))
      throw std::runtime_error("save_print_profile: " + error);
    // Open parts are not changed: a part keeps the copy it was modelled
    // with, and get_print_process says when it now differs.
    return remote::Answer(PrintProfileOf(pr));
  }
  if (m == "delete_print_profile") {
    std::string error;
    const std::string name = p.at("name").get<std::string>();
    if (!ui::DeletePrintProfile(state, name, &error))
      throw std::runtime_error("delete_print_profile: " + error);
    return remote::Answer(PrintProfileDeleted{.deleted = name});
  }
  if (m == "set_print_process") {
    // How the part is printed (docs/tolerances/README.md#printed-parts).
    // Drives no geometry, so it rebuilds nothing; it is what the fit checks
    // read for the allowance to model.
    Document& part = PartToEdit(state, doc, p, "set_print_process");
    std::optional<printfit::Process> next;
    if (p.value("clear", false)) {
      if (p.contains("process") || p.contains("material") ||
          p.contains("profile"))
        throw std::runtime_error("set_print_process: `clear` or a {process, "
                                 "material} or a {profile}, not both");
    } else {
      if (!p.contains("profile") &&
          (!p.contains("process") || !p.contains("material")))
        throw std::runtime_error(
            "set_print_process needs both `process` and `material` (e.g. "
            "fdm, petg) — an allowance is a property of the pair, and half "
            "of one would be guessed — or `profile`, one of yours "
            "(list_print_profiles). Or `clear: true` for a part that is not "
            "printed. get_print_process lists what is carried.");
      next = ProcessFromParams(state, p, "set_print_process");
      // rpc-params: material, process, profile
    }
    // The same process again is no edit: no undo step, and no version
    // moved under a study solved on this part (a generator that re-declares
    // its print before reading a result read it stale). The same profile
    // with different rows IS an edit: it is how "use mine" is done.
    const auto& have = part.PrintProcess();
    const bool same = have == next;
    if (!same)
      CommandsFor(state, part)
          .Execute(std::make_unique<SetPrintProcessCommand>(next), part);
    return remote::Answer(SetPrintProcessAnswer{
        ProcessOf(state, part.PrintProcess()), PrintedThreadsOf(part)});
  }
  if (m == "check_print") {
    // The one printability check (docs/tolerances/README.md#checking-a-print):
    // ui::RunPrintCheck derives the limits from the part's print, and the
    // Print process section's Check print calls the same. Every parameter
    // is read and checked before anything is measured.
    const Document& part = SubjectPart(state, doc, p);
    std::optional<std::set<uint64_t>> only;
    if (p.contains("bodies"))
      only = ResolvePartBodies(part, p.at("bodies"), "bodies");
    ui::PrintCheckAsk ask;
    if (p.contains("direction")) {
      const json& d = p.at("direction");
      if (!d.is_array() || d.size() != 3 || !d[0].is_number() ||
          !d[1].is_number() || !d[2].is_number())
        throw std::runtime_error("check_print: `direction` is the print "
                                 "direction [x, y, z], not " +
                                 d.dump());
      const glm::dvec3 v(d[0].get<double>(), d[1].get<double>(),
                         d[2].get<double>());
      const double len = glm::length(v);
      if (!std::isfinite(len) || len < 1e-9)
        throw std::runtime_error("check_print: `direction` " + d.dump() +
                                 " has no direction; the bed's normal is a "
                                 "non-zero [x, y, z], [0, 0, 1] for a part "
                                 "printed as modelled");
      ask.up = v / len;
    }
    const auto number = [&](const char* key, bool given, double lo, double hi,
                            const char* what) -> std::optional<double> {
      if (!given)
        return std::nullopt;
      const json& v = p.at(key);
      if (!v.is_number() || !std::isfinite(v.get<double>()) ||
          !(v.get<double>() >= lo && v.get<double>() <= hi))
        throw std::runtime_error(std::string("check_print: `") + key + "` is " +
                                 what + ", not " + v.dump());
      return v.get<double>();
    };
    ask.maxOverhangDeg = number(
        "max_overhang_deg", p.contains("max_overhang_deg"), 1e-9, 90.0 - 1e-9,
        "the steepest overhang, in degrees from vertical, between 0 "
        "and 90 (45 is FDM's rule)");
    ask.overhangAllowanceMm2 = number(
        "overhang_allowance_mm2", p.contains("overhang_allowance_mm2"), 0.0,
        1e12, "an area in mm² past the limit that passes, 0 or more");
    ask.maxBridgeMm = number("max_bridge_mm", p.contains("max_bridge_mm"), 1e-9,
                             1e12, "the widest bridge in mm, more than 0");
    ask.minGapMm = number("min_gap_mm", p.contains("min_gap_mm"), 1e-9, 1e12,
                          "the gap a side in mm, more than 0");
    ask.stlDeflectionMm =
        number("stl_deflection_mm", p.contains("stl_deflection_mm"), 1e-9, 1e12,
               "the STL chord deviation in mm, more than 0");
    ask.minAirMm =
        number("min_air_mm", p.contains("min_air_mm"), 1e-9, 1e12,
               "the vertical air in mm a face needs over another piece, "
               "more than 0");
    if (p.contains("flex"))
      ask.flex = FlexFromParam(part, p.at("flex"));
    ask.slenderRatio =
        number("max_slender_ratio", p.contains("max_slender_ratio"), 1e-9, 1e12,
               "the tallest a piece stands over the least width it stands "
               "on, a ratio more than 0");

    const ui::PrintCheckRun run =
        ui::RunPrintCheck(state, part, only ? &*only : nullptr, ask);
    return remote::Answer(CheckPrintOf(part, run));
  }
  if (m == "get_print_process") {
    const Document& part = p.contains("part")
                               ? *ResolvePartParam(state, p.at("part"))
                               : RequirePartDoc(doc, "get_print_process");
    GetPrintProcessAnswer out;
    out.print = ProcessOf(state, part.PrintProcess());
    out.tables = PrintTablesOf();
    out.confirm = printfit::ConfirmNote();
    if (part.PrintProcess())
      out.threads = PrintedThreadsOf(part);
    return remote::Answer(out);
  }
  if (m == "print_allowance") {
    // One printed diameter: what to MODEL for it. The process is the part's,
    // or stated here ({process, material}) to ask before there is a part.
    std::optional<printfit::Process> proc;
    if (p.contains("process") || p.contains("material") ||
        p.contains("profile")) {
      if (!p.contains("profile") &&
          (!p.contains("process") || !p.contains("material")))
        throw std::runtime_error(
            "print_allowance: `process` and `material` come as a pair");
      proc = ProcessFromParams(state, p, "print_allowance");
      // rpc-params: material, process, profile
    } else {
      const Document& part = p.contains("part")
                                 ? *ResolvePartParam(state, p.at("part"))
                                 : RequirePartDoc(doc, "print_allowance");
      proc = part.PrintProcess();
      if (!proc)
        throw std::runtime_error(
            "print_allowance: this part declares no print process — "
            "set_print_process {process, material} or {profile} on it, or "
            "pass them here");
    }
    const std::string kindName = p.at("kind").get<std::string>();
    const auto kind = printfit::PrintedFromName(kindName);
    if (!kind)
      throw std::runtime_error("print_allowance: unknown kind '" + kindName +
                               "'. Accepted: " + printfit::PrintedNames());
    const bool thread = *kind == printfit::Printed::InternalThread ||
                        *kind == printfit::Printed::ExternalThread;
    double basic = 0.0;
    PrintAllowanceAnswer out;
    if (p.contains("designation")) {
      if (!thread)
        throw std::runtime_error(
            "print_allowance: a `designation` names a thread; a " + kindName +
            " takes `size_mm`");
      if (p.contains("size_mm"))
        throw std::runtime_error(
            "print_allowance: `designation` or `size_mm`, not both — the "
            "designation already says the major diameter");
      const std::string des = p.at("designation").get<std::string>();
      std::string why;
      const auto res = threads::Resolve(des, &why);
      if (!res)
        throw std::runtime_error(
            "print_allowance: " +
            (why.empty() ? "'" + des +
                               "' is not a thread the tables carry — pass its "
                               "major as `size_mm`"
                         : why));
      basic = res->standard.majorDia;
      out.designation = res->standard.designation;
      out.pitch = res->standard.pitch;
    } else if (p.contains("size_mm")) {
      basic = p.at("size_mm").get<double>();
    } else {
      throw std::runtime_error(
          "print_allowance: the diameter to print, as `size_mm`" +
          std::string(thread ? " (the major) or a thread `designation`" : ""));
    }
    std::string why;
    const auto a = printfit::ForBasic(*proc, *kind, basic, &why);
    if (!a)
      throw std::runtime_error("print_allowance: " + why);
    // What export_stl would mesh this print at, unless asked about another.
    const double printed = printfit::StlDeflectionMm(*proc);
    const double deflection =
        p.value("stl_deflection_mm", printed > 0.0 ? printed : 0.1);
    if (proc->profile)
      out.profile = proc->profile->name;
    out.process = proc->process;
    out.material = proc->material;
    out.kind = kindName;
    out.basic_mm = a->basicMm;
    out.allowance_mm = a->allowanceMm;
    out.model_mm = a->modelMm;
    out.source = a->row->source;
    out.confirm = printfit::ConfirmNote(a->row->source);
    out.stl_deflection_mm = deflection;
    out.stl_chord_loss_mm = printfit::ChordLossMm(deflection);
    out.stl_note = "an STL's chords sit inside a round surface by up to its "
                   "deflection, so a hole's diameter can come out up to "
                   "twice that small (a shaft's that large). The table "
                   "came through somebody's export: export the parts and "
                   "the print_coupon at the same deflection and the coupon "
                   "calibrates both";
    if (*kind == printfit::Printed::Press) {
      out.interference_side_mm = -a->allowanceMm / 2.0;
      out.from = a->builtinFallback ? "builtin"
                 : proc->profile    ? "profile"
                                    : "builtin";
      if (a->builtinFallback)
        out.note = "profile '" + proc->profile->name +
                   "' has no press row: this is the built-in " + proc->process +
                   " " + proc->material +
                   " default -- print the coupon's press row and keep "
                   "its answer (print_coupon.py --record --press-side)";
    }
    if (thread) {
      const double floor = printfit::MinReliableThreadMm(*proc);
      if (floor > 0.0 && basic < floor)
        out.note = "printed threads are unreliable below this size in " +
                   proc->process +
                   " (community practice) — tap a plain bore or use a "
                   "heat-set insert";
    }
    return remote::Answer(out);
  }
  if (m == "check_fit") {
    // ISO 286 limits and fits (docs/tolerances/README.md#checks). Two jobs in
    // one method because they are one question asked at two depths: `hole`
    // alone is "what may this bore be", `hole` + `shaft` is "will they go
    // together".
    //
    // Nothing here touches geometry. A size tolerance leaves nominal alone —
    // that is what separates it from a clearance-hole fit, which picks a
    // different diameter outright (parts::HoleDiameter).
    //
    // params: {hole: {class, feature_id?, element?, part?}, shaft?: {...},
    //          size?, intent?}
    const auto measureSide =
        [&](const json& s, const char* which,
            const Document** measuredIn) -> std::optional<double> {
      const bool hasFeature = s.contains("feature_id");
      const bool hasElement = s.contains("element");
      if (!hasFeature && !hasElement)
        return std::nullopt;
      if (!hasFeature || !hasElement)
        throw std::runtime_error(
            std::string("check_fit: ") + which +
            " needs BOTH feature_id and element to name a face — "
            "list_elements gives the pair");
      const Document* d2 =
          s.contains("part")   ? ResolvePartParam(state, s.at("part"))
          : p.contains("part") ? ResolvePartParam(state, p.at("part"))
                               : &RequirePartDoc(doc, "check_fit");
      const ElementRef ref{s.at("feature_id").get<uint64_t>(),
                           s.at("element").get<std::string>()};
      const auto el = Measure::Describe(d2->GetBodies(), ref);
      if (!el)
        throw std::runtime_error(std::string("check_fit: ") + which +
                                 " element '" + ref.name +
                                 "' does not resolve (list_elements)");
      if (!el->hasRadius)
        throw std::runtime_error(
            std::string("check_fit: ") + which + " is a " + el->shape +
            ", which has no diameter. A fit is between round things — a "
            "cylindrical face or a circular edge on each side");
      *measuredIn = d2;
      return el->radius * 2.0;
    };
    // Whether a side is PRINTED (docs/tolerances/README.md#printed-parts): a
    // measured face on a part that declares a print process is, and a side
    // may say so itself with {print: {process, material}} — the way to ask
    // "what do I model for an H7 bore in PETG" before there is a model. The
    // two must agree: a face is printed one way.
    const auto sidePrint =
        [&](const json& s, const char* which,
            const Document* measuredIn) -> std::optional<printfit::Process> {
      std::optional<printfit::Process> declared;
      if (s.contains("print")) {
        const json& pj = s.at("print");
        if (!pj.is_object() ||
            !(pj.contains("profile") ||
              (pj.contains("process") && pj.contains("material"))))
          throw std::runtime_error(
              std::string("check_fit: ") + which +
              ".print is {process, material}, e.g. {process: \"fdm\", "
              "material: \"petg\"}, or {profile: \"<one of yours>\"}");
        declared = ProcessFromParams(state, pj, "check_fit");
      }
      std::optional<printfit::Process> part;
      if (measuredIn != nullptr)
        part = measuredIn->PrintProcess();
      if (declared && part &&
          printfit::Label(*declared) != printfit::Label(*part) &&
          !(declared->profile == std::nullopt &&
            declared->process == part->process &&
            declared->material == part->material))
        throw std::runtime_error(
            std::string("check_fit: ") + which + ".print says " +
            printfit::Label(*declared) +
            " but the part it is measured on is printed in " +
            printfit::Label(*part) +
            " (set_print_process) — a face is printed one way");
      // The face's own part, when there is one: it carries the copy the
      // face was modelled with.
      return part ? part : declared;
    };

    if (!p.contains("hole"))
      throw std::runtime_error(
          "check_fit: `hole` is required, as {class: \"H7\"} at least");
    const json& holeJson = p.at("hole");
    if (!holeJson.contains("class"))
      throw std::runtime_error(
          "check_fit: hole.class is required, e.g. \"H7\"");
    const std::string holeCls = holeJson.at("class").get<std::string>();
    const Document* holeDoc = nullptr;
    const std::optional<double> holeMeasured =
        measureSide(holeJson, "hole", &holeDoc);
    const std::optional<printfit::Process> holeProc =
        sidePrint(holeJson, "hole", holeDoc);

    const bool hasShaft = p.contains("shaft");
    std::string shaftCls;
    std::optional<double> shaftMeasured;
    std::optional<printfit::Process> shaftProc;
    if (hasShaft) {
      const json& shaftJson = p.at("shaft");
      if (!shaftJson.contains("class"))
        throw std::runtime_error(
            "check_fit: shaft.class is required, e.g. \"g6\"");
      shaftCls = shaftJson.at("class").get<std::string>();
      const Document* shaftDoc = nullptr;
      shaftMeasured = measureSide(shaftJson, "shaft", &shaftDoc);
      shaftProc = sidePrint(shaftJson, "shaft", shaftDoc);
    }
    // A printed, measured side is at what it PRINTS: the model carries the
    // allowance. The basic size below is decided from these.
    std::optional<ui::PrintedDiameter> holeFromModel, shaftFromModel;
    {
      std::string why;
      if (holeProc && holeMeasured) {
        holeFromModel = ui::PrintedForModelled(*holeProc, true, *holeMeasured,
                                               holeCls, &why);
        if (!holeFromModel)
          throw std::runtime_error("check_fit: hole: " + why);
      }
      if (shaftProc && shaftMeasured) {
        shaftFromModel = ui::PrintedForModelled(*shaftProc, false,
                                                *shaftMeasured, shaftCls, &why);
        if (!shaftFromModel)
          throw std::runtime_error("check_fit: shaft: " + why);
      }
    }
    const std::optional<double> holeBasic =
        holeFromModel ? std::optional<double>(holeFromModel->basic)
                      : holeMeasured;
    const std::optional<double> shaftBasic =
        shaftFromModel ? std::optional<double>(shaftFromModel->basic)
                       : shaftMeasured;

    // What nominal to work at. An explicit `size` wins; otherwise the model
    // is asked, and two answers that disagree are refused rather than
    // averaged or silently halved. See the describe row for why.
    const auto mm = [](double v) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.4f mm", v);
      return std::string(buf);
    };
    double size = 0.0;
    std::string sizeFrom;
    if (p.contains("size")) {
      size = p.at("size").get<double>();
      sizeFrom = "given";
    } else if (holeBasic && shaftBasic) {
      constexpr double kAgree = 1e-5; // mm, far under the finest grade (3 um)
      if (std::abs(*holeBasic - *shaftBasic) > kAgree) {
        std::string printed;
        if (holeFromModel)
          printed += "; the printed hole comes out " + mm(*holeBasic);
        if (shaftFromModel)
          printed += "; the printed shaft comes out " + mm(*shaftBasic);
        if (holeFromModel && !shaftFromModel)
          printed += " — to print " + mm(*shaftBasic) + " model the hole " +
                     mm(*shaftBasic + holeFromModel->allowance);
        else if (shaftFromModel && !holeFromModel)
          printed += " — to print " + mm(*holeBasic) + " model the shaft " +
                     mm(*holeBasic + shaftFromModel->allowance);
        throw std::runtime_error(
            "check_fit: the two faces are not the same basic size — the hole "
            "measures " +
            mm(*holeMeasured) + " and the shaft " + mm(*shaftMeasured) +
            printed +
            ". An ISO fit is a band either side of ONE nominal, so a "
            "clearance already modelled into the geometry would be counted "
            "twice. Model both at the same size, or pass `size` to say which "
            "nominal the classes are against.");
      }
      size = *holeBasic;
      sizeFrom = holeFromModel || shaftFromModel ? "printed" : "measured";
    } else if (holeBasic || shaftBasic) {
      size = holeBasic ? *holeBasic : *shaftBasic;
      sizeFrom = holeFromModel || shaftFromModel ? "printed" : "measured";
    } else {
      throw std::runtime_error(
          "check_fit: no nominal size — pass `size`, or name a face on either "
          "side with {feature_id, element} and it is measured");
    }

    const auto band = [&](const fits::Band& b, const std::string& cls) {
      return FitBand{cls,         b.it,        b.grade, b.lower,
                     b.Max(size), b.Min(size), b.upper};
    };

    CheckFitAnswer out;
    out.size = size;
    out.size_from = sizeFrom;
    if (holeMeasured || shaftMeasured)
      out.measured = FitMeasured{holeMeasured, shaftMeasured};

    // What to MODEL, per printed side, at the basic size decided above.
    {
      FitPrintSides print;
      std::vector<std::string> sentences;
      const auto printedSide =
          [&](const std::optional<printfit::Process>& pr, bool hole,
              const std::string& cls, const std::optional<double>& measured,
              const char* key, std::optional<PrintedDiameterRow>& into) {
            if (!pr)
              return;
            std::string why;
            const auto d =
                ui::PrintedForBasic(*pr, hole, size, measured, cls, &why);
            if (!d)
              throw std::runtime_error(std::string("check_fit: ") + key + ": " +
                                       why);
            into = PrintedDiameterOf(*d, cls);
            sentences.push_back(d->Sentence(cls));
            // A part printed with a profile that is not the store's says so:
            // the answer is from the part's own copy
            // (docs/tolerances/README.md#print-profiles).
            if (const std::string note = ProfileMatchNote(state, *pr);
                !note.empty())
              sentences.push_back(note);
          };
      printedSide(holeProc, true, holeCls, holeMeasured, "hole", print.hole);
      if (hasShaft)
        printedSide(shaftProc, false, shaftCls, shaftMeasured, "shaft",
                    print.shaft);
      if (print.hole || print.shaft) {
        out.print = std::move(print);
        out.print_notes = std::move(sentences);
      }
    }

    std::string why;
    if (!hasShaft) {
      const auto b = fits::Limits(size, holeCls, &why);
      if (!b)
        throw std::runtime_error("check_fit: " + why);
      out.hole = band(*b, holeCls);
      return remote::Answer(out);
    }

    const auto pair = fits::Fit(size, holeCls, shaftCls, &why);
    if (!pair)
      throw std::runtime_error("check_fit: " + why);
    out.hole = band(pair->hole, holeCls);
    out.shaft = band(pair->shaft, shaftCls);
    out.kind = fits::FitKindName(pair->kind);
    out.min_clearance = pair->minClearance;
    out.max_clearance = pair->maxClearance;
    out.note = "worst case over two independent bands; form, position and "
               "surface finish are not evaluated";
    if (p.contains("intent")) {
      const std::string intent = p.at("intent").get<std::string>();
      const auto want = fits::FitKindFromName(intent);
      if (!want)
        throw std::runtime_error(
            "check_fit: unknown intent '" + intent +
            "'. Accepted: clearance, transition, interference.");
      out.intent = intent;
      out.intent_ok = *want == pair->kind;
    }
    return remote::Answer(out);
  }
  if (m == "set_tolerance") {
    // What a face's SIZE is allowed to vary by, or — with `b` — what the
    // DISTANCE between two faces is
    // (docs/tolerances/README.md#the-stored-tolerance). params: {feature_id,
    // element, b?: {feature_id, element},
    //          class? | lower?+upper?, comment?}
    Document& part = PartToEdit(state, doc, p, "set_tolerance");
    const ElementRef ref{p.at("feature_id").get<uint64_t>(),
                         p.at("element").get<std::string>()};
    const auto el = Measure::Describe(part.GetBodies(), ref);
    if (!el)
      throw std::runtime_error("set_tolerance: element '" + ref.name +
                               "' does not resolve (list_elements)");

    ElementRef ref2;
    double nominal = 0.0;
    const bool hasClass = p.contains("class");
    const bool printed = p.contains("printed");
    if (printed) {
      const json& v = p.at("printed");
      if (!v.is_string() || v.get<std::string>() != "press")
        throw std::runtime_error("set_tolerance: printed " + v.dump() +
                                 " is not a printed tolerance; accepted: "
                                 "press");
      if (hasClass || p.contains("lower") || p.contains("upper") ||
          p.contains("lower_expr") || p.contains("upper_expr"))
        throw std::runtime_error(
            "set_tolerance: a printed press takes no `class` and no "
            "`lower`/`upper` -- its band is the print profile's");
      if (p.contains("b"))
        throw std::runtime_error(
            "set_tolerance: a printed press is a SIZE, of a bore or a pin, "
            "not a distance between two faces");
    }
    if (p.contains("b")) {
      const json& bj = p.at("b");
      if (!bj.contains("feature_id") || !bj.contains("element"))
        throw std::runtime_error(
            "set_tolerance: `b` needs both feature_id and element to name the "
            "face the distance is measured to");
      ref2 = ElementRef{bj.at("feature_id").get<uint64_t>(),
                        bj.at("element").get<std::string>()};
      if (ref2.featureId == ref.featureId && ref2.name == ref.name)
        throw std::runtime_error(
            "set_tolerance: `b` names the same face as `element` — a face is "
            "no distance from itself");
      if (!Measure::Describe(part.GetBodies(), ref2))
        throw std::runtime_error("set_tolerance: element '" + ref2.name +
                                 "' does not resolve (list_elements)");
      // An ISO class states how a shaft or a bore may vary. It says nothing
      // about the gap between two faces, so accepting one here would store a
      // band that means something else entirely.
      if (hasClass)
        throw std::runtime_error(
            "set_tolerance: an ISO class is a SIZE — it says how a shaft or a "
            "bore may vary, not how far apart two faces are. Give `lower` and "
            "`upper` in mm for a distance.");
      const auto dist = Measure::DistanceDetailed(part.GetBodies(), ref, ref2);
      if (!dist)
        throw std::runtime_error(
            "set_tolerance: the distance between those two faces could not be "
            "measured — an OpenCASCADE extrema failed");
      nominal = dist->distance;
    } else {
      // Only round features carry a SIZE yet, and a tolerance nothing can
      // check is a silent no-op — so it is refused rather than stored. A
      // planar face is not sizeless, though: name a second face and it
      // becomes a distance.
      if (!el->hasRadius)
        throw std::runtime_error(
            "set_tolerance: " + ref.name + " is a " + el->shape +
            ", which has no size of its own — only a cylindrical face or a "
            "circular edge does. For a length, name the face it is measured "
            "to as `b`.");
      nominal = el->radius * 2.0;
    }

    // Each limit a number or an expression of the part's variables
    // (docs/tolerances/README.md#limits-that-are-expressions).
    const bool hasLower = p.contains("lower") || p.contains("lower_expr"),
               hasUpper = p.contains("upper") || p.contains("upper_expr");
    // Checked against the face and the part's profile before anything is
    // stored: a press nothing can band is refused now, not when a contact
    // check later finds no band to relieve.
    std::optional<fitband::PrintedBand> pressBand;
    if (printed) {
      std::string why;
      pressBand = fitband::PrintedPressBand(part, ref, &why);
      if (!pressBand)
        throw std::runtime_error("set_tolerance: " + why);
    }
    if (hasClass && (hasLower || hasUpper))
      throw std::runtime_error(
          "set_tolerance: give a `class` OR a `lower`/`upper` pair, not both "
          "— two statements of the same band can disagree, and then which is "
          "the part made to?");
    if (!printed && !hasClass && !(hasLower && hasUpper))
      throw std::runtime_error(
          hasLower || hasUpper
              ? "set_tolerance: `lower` and `upper` come as a pair — half a "
                "band silently becomes an unbounded one"
              : "set_tolerance: needs a `class` (\"H7\"), a "
                "`lower`/`upper` pair in mm, or `printed: \"press\"`");

    Tolerance t;
    t.ref = ref;
    t.ref2 = ref2;
    t.comment = p.value("comment", std::string{});
    if (printed) {
      t.printedPress = true;
    } else if (hasClass) {
      t.isoClass = p.at("class").get<std::string>();
      // Validated HERE, against this face's own size, rather than when
      // something later looks: a class that cannot apply to the face it is
      // being put on is a typo, and the moment to say so is now.
      std::string why;
      if (!fits::Limits(nominal, t.isoClass, &why))
        throw std::runtime_error("set_tolerance: " + why);
    } else {
      ExprParam(p, "lower", t.lower, part.Symbols());
      ExprParam(p, "upper", t.upper, part.Symbols());
      if (t.lower > t.upper)
        throw std::runtime_error(
            "set_tolerance: lower must not exceed upper — a reversed band "
            "admits nothing and reads as a valid one");
    }

    auto cmd = std::make_unique<SetToleranceCommand>(std::move(t));
    SetToleranceCommand* raw = cmd.get();
    CommandsFor(state, part).Execute(std::move(cmd), part);
    const Tolerance* stored = part.FindTolerance(raw->ToleranceId());
    ToleranceSet out{.id = stored->id,
                     .element = stored->ref.name,
                     .feature_id = stored->ref.featureId,
                     .kind = stored->IsDistance() ? "distance" : "size",
                     .nominal = nominal};
    if (stored->IsDistance())
      out.b = ToleranceFaceRef{stored->ref2.featureId, stored->ref2.name};
    if (stored->printedPress) {
      AddPressBand(out, *pressBand);
    } else if (!stored->isoClass.empty()) {
      out.class_ = stored->isoClass;
      std::string why;
      const auto b = fits::Limits(nominal, stored->isoClass, &why);
      out.min = b->Min(nominal);
      out.max = b->Max(nominal);
    } else {
      out.lower = stored->lower.value;
      out.upper = stored->upper.value;
      if (!stored->lower.expr.empty())
        out.lower_expr = stored->lower.expr;
      if (!stored->upper.expr.empty())
        out.upper_expr = stored->upper.expr;
      out.min = nominal + stored->lower;
      out.max = nominal + stored->upper;
    }
    return remote::Answer(out);
  }
  if (m == "set_datum_feature") {
    Document& part = PartToEdit(state, doc, p, "set_datum_feature");
    DatumFeature d;
    d.ref = ElementRef{p.at("feature_id").get<uint64_t>(),
                       p.at("element").get<std::string>()};
    d.letter = p.at("letter").get<std::string>();
    const auto el = Measure::Describe(part.GetBodies(), d.ref);
    if (!el || el->kind != "face")
      throw std::runtime_error("set_datum_feature: element '" + d.ref.name +
                               "' is not a face of the part (list_elements)");
    if (const std::string why = part.CheckDatumFeature(d); !why.empty())
      throw std::runtime_error("set_datum_feature: " + why);
    auto cmd = std::make_unique<SetDatumFeatureCommand>(std::move(d));
    SetDatumFeatureCommand* raw = cmd.get();
    CommandsFor(state, part).Execute(std::move(cmd), part);
    const DatumFeature* stored = part.FindDatumFeature(raw->DatumId());
    return remote::Answer(DatumFeatureSet{.id = stored->id,
                                          .letter = stored->letter,
                                          .feature_id = stored->ref.featureId,
                                          .element = stored->ref.name,
                                          .requirements = {}});
  }
  if (m == "set_geometric_tolerance") {
    Document& part = PartToEdit(state, doc, p, "set_geometric_tolerance");
    GeometricTolerance g;
    const json& faces = p.at("faces");
    if (faces.empty())
      throw std::runtime_error("set_geometric_tolerance: `faces` names one "
                               "or more faces, {feature_id, element}");
    for (const json& f : faces) {
      if (!f.contains("feature_id") || !f.contains("element"))
        throw std::runtime_error("set_geometric_tolerance: a face is "
                                 "{feature_id, element}, not " +
                                 f.dump());
      const ElementRef ref{f.at("feature_id").get<uint64_t>(),
                           f.at("element").get<std::string>()};
      const auto el = Measure::Describe(part.GetBodies(), ref);
      if (!el || el->kind != "face")
        throw std::runtime_error("set_geometric_tolerance: element '" +
                                 ref.name +
                                 "' is not a face of the part (list_elements)");
      g.refs.push_back(ref);
    }
    const std::string symbol = p.at("symbol").get<std::string>();
    if (!GeoSymbolFromString(symbol, g.fcf.symbol))
      throw std::runtime_error("set_geometric_tolerance: " +
                               UnknownGeoSymbol(symbol));
    g.fcf.tolerance = p.at("tolerance_mm").get<double>();
    g.fcf.diameterZone = p.value("diameter", false);
    const std::string modifier = p.value("modifier", std::string("none"));
    if (!MaterialModifierFromString(modifier, g.fcf.modifier))
      throw std::runtime_error("set_geometric_tolerance: " +
                               UnknownMaterialModifier(modifier));
    if (p.contains("datums"))
      g.fcf.datums = p.at("datums").get<std::vector<std::string>>();
    if (p.contains("id")) {
      g.id = p.at("id").get<uint64_t>();
      if (part.FindGeometricTolerance(g.id) == nullptr)
        throw std::runtime_error("set_geometric_tolerance: no geometric "
                                 "tolerance with id " +
                                 std::to_string(g.id) +
                                 " to replace (list_tolerances)");
    }
    if (const std::string why = part.CheckGeometricTolerance(g); !why.empty())
      throw std::runtime_error("set_geometric_tolerance: " + why);
    auto cmd = std::make_unique<SetGeometricToleranceCommand>(std::move(g));
    SetGeometricToleranceCommand* raw = cmd.get();
    CommandsFor(state, part).Execute(std::move(cmd), part);
    const GeometricTolerance* stored =
        part.FindGeometricTolerance(raw->FrameId());
    GeometricToleranceSet out{
        .id = stored->id,
        .symbol = GeoSymbolToString(stored->fcf.symbol),
        .tolerance_mm = stored->fcf.tolerance.value,
        .diameter = stored->fcf.diameterZone,
        .modifier = MaterialModifierToString(stored->fcf.modifier),
        .datums = stored->fcf.datums,
        .faces = {},
        .requirements = {}};
    for (const ElementRef& r : stored->refs)
      out.faces.push_back({r.featureId, r.name});
    return remote::Answer(out);
  }
  if (m == "list_tolerances") {
    const Document& part = p.contains("part")
                               ? *ResolvePartParam(state, p.at("part"))
                               : RequirePartDoc(doc, "list_tolerances");
    ToleranceList list;
    const auto resolves = [&](const ElementRef& r) {
      return Measure::Describe(part.GetBodies(), r).has_value();
    };
    for (const DatumFeature& d : part.GetDatumFeatures())
      list.datum_features.push_back({.id = d.id,
                                     .letter = d.letter,
                                     .feature_id = d.ref.featureId,
                                     .element = d.ref.name,
                                     .resolved = resolves(d.ref)});
    for (const GeometricTolerance& g : part.GetGeometricTolerances()) {
      GeometricToleranceRow& row = list.geometric_tolerances.emplace_back();
      row.id = g.id;
      row.symbol = GeoSymbolToString(g.fcf.symbol);
      row.tolerance_mm = g.fcf.tolerance.value;
      row.diameter = g.fcf.diameterZone;
      row.modifier = MaterialModifierToString(g.fcf.modifier);
      row.datums = g.fcf.datums;
      row.resolved = true;
      for (const ElementRef& r : g.refs) {
        row.faces.push_back({r.featureId, r.name});
        row.resolved = row.resolved && resolves(r);
      }
    }
    for (const Tolerance& t : part.GetTolerances()) {
      ToleranceRow& e = list.tolerances.emplace_back();
      e.id = t.id;
      e.feature_id = t.ref.featureId;
      e.element = t.ref.name;
      e.kind = t.IsDistance() ? "distance" : "size";
      if (!t.comment.empty())
        e.comment = t.comment;
      if (t.IsDistance())
        e.b = ToleranceFaceRef{t.ref2.featureId, t.ref2.name};
      // A size resolves to a radius; a distance resolves to an extrema
      // between two faces, and either can stop resolving on its own.
      const auto el = Measure::Describe(part.GetBodies(), t.ref);
      std::optional<double> measured;
      if (t.IsDistance()) {
        if (el && Measure::Describe(part.GetBodies(), t.ref2))
          if (const auto d =
                  Measure::DistanceDetailed(part.GetBodies(), t.ref, t.ref2))
            measured = d->distance;
      } else if (el && el->hasRadius) {
        measured = el->radius * 2.0;
      }
      // Kept, not dropped: a tolerance whose face an upstream edit renamed is
      // still what somebody decided about this part, and saying so is more
      // use than quietly having fewer tolerances than yesterday.
      e.resolved = measured.has_value();
      if (t.printedPress) {
        e.printed = "press";
      } else if (t.isoClass.empty()) {
        e.lower = t.lower.value;
        e.upper = t.upper.value;
        if (!t.lower.expr.empty())
          e.lower_expr = t.lower.expr;
        if (!t.upper.expr.empty())
          e.upper_expr = t.upper.expr;
      } else {
        e.class_ = t.isoClass;
      }
      if (measured && t.printedPress) {
        e.nominal = *measured;
        std::string why;
        if (const auto pb = fitband::PrintedPressBand(part, t.ref, &why))
          AddPressBand(e, *pb);
        else
          e.error = why;
      } else if (measured) {
        const double nominal = *measured;
        e.nominal = nominal;
        if (t.isoClass.empty()) {
          e.min = nominal + t.lower;
          e.max = nominal + t.upper;
        } else {
          std::string why;
          if (const auto b = fits::Limits(nominal, t.isoClass, &why)) {
            e.min = b->Min(nominal);
            e.max = b->Max(nominal);
          } else {
            e.error = why;
          }
        }
      }
    }
    return remote::Answer(list);
  }
  if (m == "clear_tolerance") {
    Document& part = PartToEdit(state, doc, p, "clear_tolerance");
    const uint64_t id = p.at("id").get<uint64_t>();
    if (!part.FindTolerance(id) && !part.FindDatumFeature(id) &&
        !part.FindGeometricTolerance(id))
      throw std::runtime_error("clear_tolerance: no tolerance, datum feature "
                               "or geometric tolerance with id " +
                               std::to_string(id) +
                               " (list_tolerances shows them)");
    if (const std::string why = part.CheckRemoveGdt(id); !why.empty())
      throw std::runtime_error("clear_tolerance: " + why);
    CommandsFor(state, part)
        .Execute(std::make_unique<ClearToleranceCommand>(id), part);
    return remote::Answer(
        ToleranceCleared{.ok = true, .id = id, .requirements = {}});
  }
  if (m == "stack_up") {
    const Document& part = p.contains("part")
                               ? *ResolvePartParam(state, p.at("part"))
                               : RequirePartDoc(doc, "stack_up");
    // Every parameter is read and checked before anything is computed.
    // The row's contract refuses `terms` missing or not an array.
    std::vector<tolstack::Term> terms;
    for (const json& tj : p.at("terms")) {
      tolstack::Term t;
      if (tj.is_number_unsigned() || tj.is_number_integer()) {
        t.toleranceId = tj.get<uint64_t>();
      } else {
        if (!tj.is_object() || !tj.contains("tolerance"))
          throw std::runtime_error(
              "stack_up: each term needs a `tolerance` id");
        t.toleranceId = tj.at("tolerance").get<uint64_t>();
        t.subtract = tj.value("subtract", false);
        if (tj.contains("distribution")) {
          std::string why;
          if (!tj.at("distribution").is_string() ||
              !tolstack::ParseDistribution(
                  tj.at("distribution").get<std::string>(), t.distribution,
                  &why))
            throw std::runtime_error(
                "stack_up: " +
                (why.empty() ? "a term's distribution is normal or uniform, "
                               "not " +
                                   tj.at("distribution").dump()
                             : why));
        }
      }
      terms.push_back(t);
    }
    tolstack::MonteCarloOptions mc;
    if (p.contains("trials"))
      mc.trials = p.at("trials").get<int64_t>();
    if (p.contains("seed")) {
      if (p.at("seed").get<int64_t>() < 0)
        throw std::runtime_error("stack_up: seed is a whole number from 0, "
                                 "not " +
                                 p.at("seed").dump());
      mc.seed = p.at("seed").get<uint64_t>();
    }
    tolstack::Limits limits;
    if (p.contains("limits_mm")) {
      const json& l = p.at("limits_mm");
      if (!l.is_object())
        throw std::runtime_error("stack_up: limits_mm is {min?, max?} in mm");
      for (const auto& [key, v] : l.items()) {
        if (key != "min" && key != "max")
          throw std::runtime_error("stack_up: limits_mm takes min and max, "
                                   "not '" +
                                   key + "'");
        if (!v.is_number())
          throw std::runtime_error("stack_up: limits_mm." + key +
                                   " is a number of mm, not " + v.dump());
        (key == "min" ? limits.min : limits.max) = v.get<double>();
      }
      if (!limits.Any())
        throw std::runtime_error(
            "stack_up: limits_mm names neither min nor max");
    }
    std::string why;
    const auto sum = tolstack::Sum(part, terms, &why);
    if (!sum)
      throw std::runtime_error("stack_up: " + why);
    const auto sim = tolstack::Simulate(*sum, mc, limits, &why);
    if (!sim)
      throw std::runtime_error("stack_up: " + why);
    const auto within = [&](double lo, double hi) -> std::optional<bool> {
      if (!limits.Any())
        return std::nullopt;
      return !(limits.min && lo < *limits.min) &&
             !(limits.max && hi > *limits.max);
    };
    StackUpAnswer out{
        .terms = {},
        .nominal = sum->nominal,
        .worst_case = {.min = sum->min,
                       .max = sum->max,
                       .within = within(sum->min, sum->max)},
        .rss = {.mean = sum->rss.mean,
                .sigma = sum->rss.sigma,
                .min = sum->rss.min,
                .max = sum->rss.max,
                .within = within(sum->rss.min, sum->rss.max)},
        .monte_carlo = {.trials = sim->trials,
                        .seed = sim->seed,
                        .mean = sim->mean,
                        .sigma = sim->sigma,
                        .p0_135 = sim->low,
                        .p99_865 = sim->high,
                        .sampled_min = sim->sampledMin,
                        .sampled_max = sim->sampledMax,
                        .within = within(sim->low, sim->high),
                        .outside_fraction = std::nullopt,
                        .outside_ppm = std::nullopt},
        .limits_mm = std::nullopt,
        .note =
            "the terms are assumed INDEPENDENT. Two lengths driven by one "
            "variable cancel rather than add, and this cannot tell — a "
            "nominal is measured, so nothing links it back to what drove it. "
            "RSS and Monte Carlo take each band as the ±3σ range of a process "
            "centred in it (Cp = 1) unless a term says uniform; a normal "
            "term is sampled truncated at its band. No form or position "
            "error."};
    if (limits.Any()) {
      const double f =
          static_cast<double>(sim->outside) / static_cast<double>(sim->trials);
      out.monte_carlo.outside_fraction = f;
      out.monte_carlo.outside_ppm = f * 1e6;
      out.limits_mm = StackLimits{.min = limits.min, .max = limits.max};
    }
    for (const tolstack::TermResult& r : sum->terms)
      out.terms.push_back(
          {.tolerance = r.toleranceId,
           .what = r.what,
           .subtract = r.subtract,
           .distribution = tolstack::DistributionName(r.distribution),
           .nominal = r.nominal,
           .lower = r.lower,
           .upper = r.upper,
           .mean = r.mean,
           .sigma = r.sigma});
    return remote::Answer(out);
  }
  if (m == "check_fits") {
    // The walk lives in ui::CheckFits so a person clicking "Check fits" and a
    // script calling this get the same verdict from the same code — the
    // arrangement check_fasteners already uses. This is only its wire form.
    if (!state.assembly)
      throw std::runtime_error(
          "check_fits needs an assembly tab — a fit is between two placed "
          "parts, and only an assembly says which faces meet");
    CheckFitsAnswer out;
    std::vector<MateFitRow>& entries = out.fits;
    int verified = 0, unverified = 0, failed = 0, warned = 0, reported = 0;
    for (const ui::FitCheck& c : ui::CheckFits(state)) {
      MateFitRow& e = entries.emplace_back();
      e.mate = c.mateId;
      e.mate_name = c.mateName;
      e.mate_type = c.mateType;
      e.status = c.status;
      if (!c.reason.empty())
        e.reason = c.reason;
      if (c.computed) {
        e.size = c.size;
        FitSideRow hole{c.holeOccurrence, c.holeClass, c.holeMin, c.holeMax,
                        std::nullopt};
        FitSideRow shaft{c.shaftOccurrence, c.shaftClass, c.shaftMin,
                         c.shaftMax, std::nullopt};
        if (c.holePrint)
          hole.print = PrintedDiameterOf(*c.holePrint, c.holeClass);
        if (c.shaftPrint)
          shaft.print = PrintedDiameterOf(*c.shaftPrint, c.shaftClass);
        e.hole = std::move(hole);
        e.shaft = std::move(shaft);
        e.kind = c.kind;
        e.min_clearance = c.minClearance;
        e.max_clearance = c.maxClearance;
        e.note = "worst case over two independent bands; form, position "
                 "and surface finish are not evaluated";
      }
      if (c.status == "pass")
        verified++;
      else if (c.status == "warn")
        warned++;
      else if (c.status == "fail")
        failed++;
      else if (c.status == "reported")
        reported++;
      else
        unverified++;
    }
    // Never a green badge over unknowns: unverified outranks pass.
    const std::string status = failed            ? "fail"
                               : unverified      ? "unverified"
                               : warned          ? "warn"
                               : verified        ? "pass"
                               : entries.empty() ? "none"
                                                 : "reported";
    out.status = status;
    out.passed = verified;
    out.warned = warned;
    out.failed = failed;
    out.reported = reported;
    out.unverified = unverified;
    {
      // The tolerances round arrived at this receipt's rule on its own — its
      // doc row says "anything not fully answerable is `unverified` WITH the
      // reason and never a pass" — in its own vocabulary. This is that
      // vocabulary made common, the same way run_motion_study's
      // collision_status was: a caller reads one field the same way across
      // every verdict RPC instead of learning each one's.
      //
      // `reported` is the interesting state. A FASTENED round joint is not
      // judged, because nothing-moves is equally true of a shrunk-on gear and
      // of a bracket bolted through a clearance hole. That is not a pass and
      // it is not a failure: it is a fit nobody stated the intent for.
      receipt::Receipt receipt;
      const receipt::Oracle oracle{"designer/iso286-fits", "1"};
      const std::string claim = "every declared fit matches what its mate is "
                                "for";
      if (entries.empty()) {
        receipt.Unverifiable(claim, oracle,
                             "no mate in this assembly has a tolerance on both "
                             "of its faces, so there is no fit to check");
      } else {
        receipt::Claim c(claim, oracle,
                         failed ? receipt::Verdict::Fail
                                : receipt::Verdict::Pass);
        c.basis = receipt::Basis::Verified;
        c.value = static_cast<double>(verified);
        c.unit = "fits";
        c.note = std::to_string(warned) + " warned, " +
                 std::to_string(reported) +
                 " reported but not judged (a fastened joint states no "
                 "intent)";
        receipt.Add(std::move(c));
        if (unverified)
          receipt.Unverifiable(
              "every declared fit was answerable", oracle,
              std::to_string(unverified) +
                  " fit(s) could not be computed; each says why in its own "
                  "entry");
      }
      out.receipt = ReceiptOf(receipt);
    }
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
