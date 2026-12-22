// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteProject.h"
#include "core/AssemblySolve.h"
#include "core/GeneratedComponent.h"
#include "core/Measure.h"
#include "core/features/ImportFeature.h"
#include "remote/InspectionContracts.h"
#include "remote/RemoteModeling.h"
#include "remote/results/ProjectResults.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/AssemblyActions.h"
#include "ui/SimExport.h"
#include "ui/StepExport.h"
#include "ui/StlExport.h"
#include "ui/ThreeMfExport.h"
#include <set>

#include "cad/CADKernel.h"
#include "cad/MeshExport.h"
#include "cad/MeshShape.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/ImportAlign.h"
#include "core/InputHash.h"
#include "core/Measure.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Units.h"
#include "core/cam/JobDocument.h"
#include "core/drawing/DrawingDocument.h"
#include "core/fem/SimDocument.h"
#include "core/io/Autosaver.h"
#include "core/io/Checkpoints.h"
#include "core/io/CrashReports.h" // the unsaved-work offer
#include "core/io/GitVault.h"
#include "core/io/ImportFormats.h"
#include "core/io/MeshImportCost.h"
#include "core/io/ProjectMerge.h"
#include "core/io/RecognitionJson.h"
#include "core/io/Serialization.h"
#include "remote/InputKeys.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RemoteServerInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/BodyMeasures.h"
#include "ui/ConflictsPanel.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/HistoryPanel.h"
#include "ui/ImportActions.h"
#include "ui/ImportJob.h"
#include "ui/OpenJob.h"
#include "ui/ProjectActions.h"
#include "ui/ProjectImportJob.h"
#include "ui/SimRunActions.h"
#include "ui/VariableActions.h"
#include "ui/ViewActions.h"

#include <glm/glm.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using nlohmann::json;

namespace remote {

// Project IO / checkpoint / history / export-import RPCs (new_project..) carved
// out of RemoteServer::HandleSemantic. `doc` is the active part document (may
// be null on an assembly tab, matching the original un-guarded behavior).
// describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc ProjectMethods[] = {
    {"new_project",
     "Reset to an empty project (one empty part). DISCARDS whatever is open, "
     "unsaved changes included — a script that resets between phases means "
     "exactly that, so it is not gated, and `ping` is how a caller checks "
     "which instance and which project it is talking to first.",
     "", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::ProjectReopened>()},
    {"open_project",
     "Open a project {path} (.lob directory, .json file, or a .dsgn -- the "
     "extension before the rename, still read). Returns "
     "rebuilt_parts (parts whose saved geometry could not be used, so they "
     "were rebuilt from their features) and rebuild_reason when they share "
     "one; saving re-bakes them, and the next open is a load. Returns "
     "dropped[] {path, pointer, reason, derived}: what the load kept going "
     "past -- a file the index does not list, a saved result that does not "
     "read (derived: true, rebuilt). Empty for a project that loaded whole. "
     "A damaged file is REFUSED, naming it; a drop is what loads around "
     "(docs/versioning/README.md#a-lossy-load). While a drop that is not "
     "derived stands, save_project to this same path is refused. Returns "
     "failed_features[] {part, feature, feature_id, error}: every feature "
     "of every part that the open left failed (an Import whose file and "
     "stored copy are both gone, a feature the kernel no longer builds), "
     "with a `warning` naming the first; empty when every part built. "
     "building_features[] {part, feature, feature_id}, when present: "
     "features still building off the frame (get_state's `build`); a "
     "call that reads geometry waits for them (describe's "
     "answers_while_building). The project is read off the frame, as an "
     "`open` job (background_jobs lists it; another open or an import "
     "running is waited for first), and the call answers once it is in: "
     "cancel_background_job {kind: \"open\"} refuses it with the open "
     "project unchanged, and a call from another connection that reads "
     "geometry waits for it (docs/ui/long-operations.md#opening-a-project). "
     "A part of many bodies answers once their "
     "volumes and exact boxes, which its `digest` reads, are measured off "
     "the frame (docs/ui/long-operations.md#body-measures).",
     "path:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::OpenProjectAnswer>()},
    {"save_project",
     "Save the project to {path, message?, force?, overwrite_lossy?}. "
     "`path` ends in .lob (a folder, versioned with git) or .json (one "
     "file), or has no extension (a folder); any other extension is "
     "refused, since nothing would open it as a project. A .dsgn is never "
     "written: saving the project opened from one writes the .lob beside it, "
     "starting from a copy of the .dsgn so its git history carries on, and "
     "the .dsgn is left as it was; a .lob already there, or any other .dsgn, "
     "is refused. Returns `path` (where it was written) and, after that, "
     "`migrated_from` (the .dsgn). "
     "Parts of many bodies whose input digests are not known yet wait "
     "while they are taken off the frame, then save as ever "
     "(docs/ui/long-operations.md#body-measures). "
     "Refuses when the project changed on disk since it was opened; "
     "{force:true} saves over it. Refuses, too, a save back over a project "
     "whose open_project reported a `dropped` entry that is not derived, "
     "naming each: the save would lose it for good. {overwrite_lossy:true} "
     "saves anyway and its reply carries `warning` listing what was lost. "
     "A save to any other path is never refused for it.",
     "path:string, message?:string, force?:bool, overwrite_lossy?:bool",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::SaveProjectAnswer>()},
    {"import_parts",
     "Copy parts {path, parts: [name]} from the saved project at `path` "
     "into this one, each under its name, with its features, baked bodies "
     "(read, not built), materials, mass and source. Each keeps its "
     "document id unless this project ever used that id, else takes the "
     "next; a copy (Derived, a hole pattern's) follows its source to its "
     "new id. Refused, changing nothing: a name the file does not hold "
     "(naming its parts), one this project already has, a copy whose "
     "source `parts` does not list, a project variable or table the part "
     "reads that is missing here or has another value. Returns parts[] "
     "{name, id, from_id, bodies, rebuilt, folder?} and failed_features "
     "(docs/modeling/README.md#importing-parts).",
     "path:string, parts:string[]", remote::NotInBatch,
     remote::Returns<ImportPartsAnswer>()},
    {"import_assembly",
     "Copy an assembly {path, assembly: name} from the saved project at "
     "`path` into this one with all it needs: the parts and sub-assemblies "
     "it places, the sources of their copies, its mates, relations, routes, "
     "springs, studies and configurations, and the project variables, tables "
     "and route types they read. Copies: nothing is shared with what is here "
     "or with another import of the same file. When any name brought is taken "
     "here, every one gets the same number behind it (`suffix`, variables "
     "`variable_suffix`); `prefix` puts words before each instead, and is "
     "refused where it does not free them. Read off the frame (the "
     "import_project job), from saved geometry; one undo step. The tab in "
     "front stays there: place it with add_occurrence. Returns `assembly` "
     "{name, id}, the counts, `variables` as named here, `not_placed` (what "
     "came for another reason than a placement, `because`), `left_behind` by "
     "kind (drawings, jobs, simulations, requirements, unread variables...), "
     "`unclaimed` generated parts, failed_features; {rows: true} adds "
     "`documents`, every one with its id here and there "
     "(docs/assemblies/README.md#importing-an-assembly).",
     "path:string, assembly:string, prefix?:string, rows?:bool",
     remote::NotInBatch, remote::Returns<ImportAssemblyAnswer>()},
    {"validation_revision",
     "Session revision of all model tabs, plus unresolved occurrence "
     "references. "
     "Use before/after staged validation; any mismatch makes the report stale.",
     "", remote::ReadOnly, remote::Returns<remote::ValidationRevision>()},
    {"input_hashes",
     "The input hash of each document, FEM study, motion study and project "
     "variable named -- {documents?: [id], studies?: [{document, study}], "
     "motion_studies?: [{document, study}], variables?: [name]} -- and "
     "`project`, the hash over every document and every project variable. "
     "No argument: every document. The hashes are the ones the app keeps "
     "results and requirements by (remote/InputKeys.h): a part's bodies, "
     "tolerances and print process; an assembly's placements, mates, "
     "relations, configurations and every placed part; a job's parts and "
     "setups; a drawing's sheet, views, dimensions and notes with what each "
     "view shows; a simulation's studies. A study's is its input hash as "
     "run_study computes it (nothing is meshed or solved; null, with "
     "`error`, for one a run would refuse), a motion study's as "
     "run_motion_study does. A study's `document` is its simulation tab or "
     "the part or assembly it analyses, `study` an id or a name; a motion "
     "study's `document` is its assembly. They read the model, never the "
     "session, so a project saved and reopened answers the same hashes "
     "(validation_revision does not). A document, study or variable that "
     "does not exist is refused, naming those that do.",
     "documents?:int[], studies?:object[], motion_studies?:object[], "
     "variables?:string[]",
     ReadOnly, remote::Returns<InputHashesAnswer>()},
    {"component_status",
     "Read generated component ownership and a guarded revision by stable "
     "part_id, or find it by namespace/key. Modified means human edits "
     "conflict.",
     "key?:string, namespace?:string, part_id?:int",
     remote::ReadOnly | remote::BuildAware, remote::Returns<ComponentStatus>()},
    {"claim_component",
     "Explicitly assign generated ownership to an existing part. Requires its "
     "current revision; never steals another component's ownership. Undoable.",
     "expected_revision:object, fingerprint:string, key:string, "
     "namespace:string, part_id:int",
     remote::NoFlags, remote::Returns<ComponentClaimed>()},
    {"update_component",
     "Preview or apply a validated staging part to an owned component. "
     "Preserves part/feature IDs, validates dependent assemblies, refuses "
     "human "
     "edits and stale revisions. apply defaults false. One undoable update.",
     "apply?:bool, expected_revision:object, fingerprint:string, "
     "part_id:int, source_part_id:int, source_revision:object",
     remote::NoFlags, remote::Returns<ComponentUpdate>()},
    {"import_step",
     "The importer for EVERY 3D file, meshes included, whatever its name "
     "says: a STEP, IGES, STL, OBJ, PLY, glTF (.glb, .gltf) or BREP into "
     "the current project "
     "(docs/interchange/README.md). A DXF or SVG goes into a sketch with "
     "import_sketch. STEP and IGES come in via XCAF: names, colors, real "
     "assemblies; IGES surfaces are sewn into solids, and what stays open "
     "is named in the feature's warning. A PLY (ASCII or binary) keeps a "
     "uniform vertex colour; a glTF's default scene is flattened, its nodes "
     "placed, its metres read as mm and its Y up stood on our Z "
     "(docs/interchange/README.md#ply-and-gltf). `units` is the length unit "
     "an STL, OBJ, PLY or BREP was drawn in "
     "— mm (default), cm, m, in — since none of them carries one; refused "
     "for STEP and IGES, which declare their own, and for glTF, which is "
     "metres. `keep_origin` keeps the "
     "file's OWN coordinates; without it the import is centred on its "
     "bounding box, which loses the placement a bought part was exported at "
     "and stacks every one of them on the origin — and the reply's "
     "`recentred_by` [x, y, z] (mm) says by how much. `up_axis` is which "
     "axis OF THE FILE is up: auto (default) reads the header — a SolidWorks "
     "file is +y and stands up on our Z, a glTF is +y — or none, +x, -x, +y, "
     "-y, -z; "
     "`turn_deg` turns about world Z after it. The reply's `up_axis` "
     "{requested, applied, turn_deg, because, system} says what was applied "
     "and why (docs/interchange/README.md#up-axis). The read runs off the "
     "frame as the `import` job (background_jobs lists it with its progress; "
     "cancel_background_job {kind: \"import\"} stops it and the call answers "
     "with the cancel, the part unchanged) and the call answers when it lands. "
     "A mesh (STL, OBJ, PLY, glTF) is counted first: the reply's `mesh` "
     "{triangles, "
     "expected_s, limit} says what it was expected to cost, and past the "
     "triangle limit "
     "(docs/interchange/README.md#what-a-mesh-costs) it is refused naming "
     "the count and the expected time unless `allow_large_mesh` is true -- "
     "except a mesh to be recognised, which sews nothing and goes ahead, "
     "refused only if the rebuild fails and it would have to be kept as "
     "facets. `representation` is what a mesh becomes: recognize (the "
     "planes, cylinders, cones and spheres its triangles were made from, "
     "rebuilt as true faces, so a hole has a diameter and an axis), facets "
     "(a face per triangle), mesh (a mesh body: the triangles as they are, "
     "for a scan or a sculpt; past what a mesh body holds it is refused "
     "naming the count to decimate to) or auto (a mechanical mesh "
     "recognised, an organic one or one past the recognition limit kept a "
     "mesh body); absent, the mesh_representation preference (auto). The "
     "reply's `representation` {chosen, why} says which and why "
     "(docs/interchange/README.md#mesh-bodies). "
     "`min_sides` (with recognize or auto; 5 to 1024, default 12) is the "
     "fewest "
     "sides a ring of facets needs to be round: a 6-sided nut trap stays "
     "flat, 5 takes OpenSCAD's pentagon holes. The reply's `recognition` "
     "lists every cylinder, cone, sphere and torus (radius -- a torus's "
     "major_radius_mm and minor_radius_mm --, axis, centre, sides, "
     "sagitta), the polygons left flat, and -- when the rebuilt solid failed "
     "a check and the mesh was kept as facets -- `fell_back`, naming the "
     "check (docs/interchange/README.md#recognising-a-faceted-mesh). "
     "`placement` {translate_mm?: [x, y, z], and ONE turn: rotate_deg?: "
     "[x, y, z] about the world axes, X then Y then Z; or rotate_axis: "
     "[x, y, z] with rotate_angle_deg; or x_axis and z_axis: [x, y, z], "
     "where the file's X and Z go} and `scale` (a factor > 0) place the "
     "import after the up axis and the centring: scaled about the origin, "
     "turned, moved; align_import writes them from the geometry "
     "(docs/interchange/README.md#placing-an-import). Not with as_assembly. "
     "One body is named after the feature (the file's name; rename the "
     "feature to rename it). The document keeps a copy of the file, so the "
     "part builds when the file is gone; an import outlives a client that "
     "disconnects (it lands, unanswered). A surfaces-only product is one "
     "open body: the feature's split_shells (modify_feature) makes a body "
     "of each shell.",
     "allow_large_mesh?:bool, as_assembly?:bool, keep_origin?:bool, "
     "min_sides?:int, path:string, placement?:object, "
     "representation?:string, scale?:number, turn_deg?:number, "
     "units?:string, up_axis?:string",
     remote::NeedsPart | remote::NotInBatch,
     remote::Returns<ImportStepAnswer>(), 1, "io"},
    {"export_step",
     "Export to STEP {path}: the active part (or {part}, from any tab), or — "
     "on an assembly tab — the assembly at its SOLVED placements. The file "
     "carries product structure: each (part, configuration, material) is ONE "
     "named, coloured product -- \"part (configuration) material\" -- placed "
     "once per occurrence in its configuration, each sub-assembly a nested "
     "assembly, a multi-body part ONE product whose bodies are its named, "
     "coloured solids; millimetres. {body} "
     "exports one body of a part. Replies {bodies} (part) or {shapes} "
     "(assembly) — placed body shapes — plus {products} and {instances}, "
     "and {faces_split} when a face along its seam line was written as two "
     "halves (the file then reads back with that many faces more; "
     "docs/interchange/README.md#step-round-trip). "
     "The part's tolerances, datum features and geometric tolerances go in "
     "as semantic PMI (AP242), on the faces they name, once per part "
     "product; `pmi: false` writes the geometry alone, as an AP214 reader "
     "wants it. The reply's `pmi` {schema, datums, dimensions, tolerances, "
     "not_written: [{id, why}]} says what went in and lists every item that "
     "did not: a printed press (its band is the print profile's allowance), "
     "a face that no longer resolves, a mirrored or assembly-cut product "
     "(its faces were remade), a datum letter another product already "
     "wrote, a frame naming a datum that was not written "
     "(docs/interchange/README.md#pmi). "
     "No `deflection`: STEP is exact, so it is refused.",
     "path:string, part?:string|int, body?:int, pmi?:bool", remote::NotInBatch,
     remote::Returns<remote::StepExportAnswer>(), 1, "io"},
    {"export_stl",
     "Export to STL {path, stl_deflection_mm?, body?}. On an ASSEMBLY tab "
     "it writes every visible placed body at its solved placement, as "
     "export_visual places them, in the assembly's frame and millimetres, "
     "one shell per body (not fused), at stl_deflection_mm (0.1 left out; "
     "the print defaults below are a part's) -- `body` is refused there. "
     "`stl_deflection_mm` "
     "is the tessellation chord tolerance (smaller = finer, more "
     "triangles); STEP and BREP are exact solids and refuse it. Left out, an "
     "unprinted part meshes at 0.1 mm and a PRINTED part (set_print_process) "
     "at its print profile's stl_deflection_mm, else its material's own "
     "(TPU's 0.02), else a tenth of its smallest gap a side, so the chords "
     "cannot close what the print needs open. A "
     "coarser one asked for is exported as asked and the reply's `warning` "
     "says how much of the smallest gap the chords can take. Replies the "
     "chord deviation used and where it came from (asked, profile, "
     "material, gap, default), and the SOURCE B-Rep's watertightness. The "
     "name is check_print's for the same deviation; `deflection` is refused, "
     "naming it. A mesh body is written as its own triangles, not "
     "re-meshed: `mesh_bodies` and `mesh_note` say so "
     "(docs/interchange/README.md#mesh-bodies).",
     "body?:int>=0, path:string, stl_deflection_mm?:number", remote::NotInBatch,
     remote::Returns<ExportStlAnswer>(), 1, "io"},
    {"export_3mf",
     "Export to 3MF {path, body?, deflection_mm?}, the mesh format slicers "
     "read: millimetres, named objects, colours as base materials "
     "(a face's own appearance on its triangles). A part is one object of "
     "its bodies as components (`body` writes one); an assembly writes "
     "each product's mesh once, placed by a component or a build item per "
     "occurrence, sub-assemblies nested. `deflection_mm` defaults as "
     "export_stl's stl_deflection_mm. Replies the counts written and "
     "`not_watertight`: meshes written as they are, not mended "
     "(docs/interchange/README.md#exporting-3mf).",
     "body?:int>=0, deflection_mm?:number, path:string", remote::NotInBatch,
     remote::Returns<Export3mfAnswer>(), 1, "io"},
    {"export_mjcf",
     "Export the ASSEMBLY on this tab to MuJoCo's MJCF {path}, for "
     "dynamics the motion studies leave out -- springs that accelerate a "
     "mass, followers that fall, impact, friction. SI units (m, kg, s, "
     "rad), Z up, gravity -Z. Parts that cannot move against each other "
     "(fastened and joint mates, riders, a rigid sub-assembly) merge into "
     "one body with its mass and inertia from mass_properties; each other "
     "mate is a joint whose coordinate is the mate's value; loops close as "
     "equalities; gear-like relations and relations over several mates "
     "couple joints; springs and dampers are tendons; each motion study's "
     "driver gets an actuator (`drivers`: position, velocity or none). "
     "Meshes are written as STL in metres beside the file, in "
     "<stem>_meshes/, at `deflection_mm` (0.1). `collision`: hull (each "
     "part body collides as its convex hull) or none (visuals only). "
     "`floating`: true gives a body no mate holds to a grounded one a free "
     "joint instead of refusing. `timestep_s` overrides the timestep, else "
     "a twentieth of the stiffest spring's period, else MuJoCo's 0.002. "
     "Replies the counts, `merged` (each body's occurrences), the timestep "
     "and where it came from, `hull_excess` ([{mesh, hull_over_volume}]: the "
     "meshes whose convex hull is largest against their volume, a ratio), "
     "and `not_mapped`: everything "
     "left out or approximated (a cam, a contact, a freewheel, a force-table "
     "spring...), with why. Refused before anything is written: a solve "
     "error, a moving body of unknown mass, a loop only a slider closes "
     "(docs/interchange/README.md#exporting-mjcf-and-urdf).",
     "collision?:string, deflection_mm?:number, drivers?:string, "
     "floating?:bool, path:string, timestep_s?:number",
     remote::NotInBatch, remote::Returns<ExportMjcfAnswer>(), 1, "io"},
    {"export_urdf",
     "Export the ASSEMBLY on this tab to URDF {path}: the tree MJCF's "
     "export_mjcf writes, as links and joints (each link's frame its "
     "joint's at mate value 0), meshes as STL in metres in <stem>_meshes/. "
     "URDF holds a tree: a loop-closing mate, springs, relations over "
     "several mates, actuators and contact exclusions are listed in "
     "`not_mapped` as not held; gear-like relations are mimics; a ball is "
     "three revolutes. `collision`, `floating`, `deflection_mm` and "
     "`hull_excess` ({mesh, hull_over_volume}, a ratio) as export_mjcf's "
     "(docs/interchange/README.md#exporting-mjcf-and-urdf).",
     "collision?:string, deflection_mm?:number, floating?:bool, path:string",
     remote::NotInBatch, remote::Returns<ExportUrdfAnswer>(), 1, "io"},
    {"export_brep",
     "Export to BREP {path}: every body as it is, several as a compound and "
     "never fused (Boolean them first for one solid), or `body` alone. A BREP "
     "holds no names and imports as ONE body of those solids: export_step "
     "keeps them apart. Exact, so no `deflection`. `valid` false: `warning` "
     "names each body that is not a valid solid, written as the part has it.",
     "body?:int>=0, path:string", remote::NeedsPart | remote::NotInBatch,
     remote::Returns<remote::BrepExportAnswer>(), 1, "io"},
    {"export_visual",
     "Export a visual-quality mesh (glTF/OBJ by extension) of "
     "the part or whole assembly. glTF is written in METRES and Y-up, as "
     "the format defines; OBJ/PLY stay in millimetres, Z-up. "
     "`deflection_mm` is the tessellation chord tolerance (smaller = finer, "
     "more triangles; default 0.1); STEP and BREP are exact solids and "
     "ignore it. Answers {path, items, document, kind}: which tab it "
     "wrote (the active one) and whether it is a part or an assembly.",
     "deflection_mm?:number, path:string", remote::NotInBatch,
     remote::Returns<remote::VisualExportAnswer>(), 1, "io"},
    {"checkpoint_create",
     "Name the current state of the whole project a version {name}.",
     "name:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::CheckpointCreated>()},
    {"checkpoint_list", "List named versions.", "",
     remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::CheckpointList>()},
    {"checkpoint_restore", "Put the project back to a named version {name}.",
     "name:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::ProjectEdit>()},
    {"history_log", "List the project's versions (every save).", "limit?:int",
     remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::HistoryLog>()},
    {"history_restore", "Put the project back to a version {commit}.",
     "commit:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::ProjectEdit>()},
    {"branch_list", "List separate lines of work, and which one is current.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::BranchList>()},
    {"branch_create", "Start a separate line of work {name, switch?:true}.",
     "name:string, switch?:bool", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::BranchAnswer>()},
    {"branch_switch", "Move to a separate line of work {name}.", "name:string",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::BranchAnswer>()},
    {"branch_merge",
     "Bring {name} into the current line of work. A "
     "'conflicted' status is an outcome, not an error.",
     "name:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::MergeAnswer>()},
    {"conflict_list",
     "What two merged versions disagree about, in document "
     "terms — including the duplicate ids git merges "
     "cleanly and never reports.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::ConflictList>()},
    {"conflict_resolve",
     "Resolve one conflict {path, take: mine|theirs|auto, field?}. 'auto' is "
     "the union merge for an order, a rebuild for derived geometry, and a "
     "renumber for a duplicate id.",
     "field?:string, path:string, take?:'mine'|'theirs'|'auto'",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::ConflictResolved>()},
    {"merge_finish",
     "Verify the merged project LOADS AND REGENERATES, then "
     "keep it. Refuses with {broken} when it does not.",
     "", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::ProjectReopened>()},
    {"merge_abort", "Throw an in-progress merge away.", "",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::ProjectReopened>()},
    {"set_variable",
     "Add or redefine a variable {name, expression, comment?, "
     "scope: project|part}; returns value, the active part's regen and "
     "digest (as add_feature's), and `requirements`: "
     "each expression or reported requirement whose state the edit changed "
     "(docs/requirements/README.md#expression). When the edit breaks a "
     "downstream assembly or leaves a follow-up assembly solve with errored "
     "or `held_apart` mates (or broken relations / detached occurrences), "
     "`regen.ok` is false and `regen.assemblies` names each affected "
     "assembly and problem.",
     "name:string, expression:string|number, scope?:'project'|'part', "
     "comment?:string",
     remote::Deferrable, remote::Returns<remote::SetVariableAnswer>()},
    {"list_variables", "Project variables and the active part's local ones.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<VariableList>()},
    {"set_table",
     "Add or replace a PROJECT table {name, columns: [names], rows, "
     "comment?} (docs/variables/README.md#tables), read in any expression "
     "as lookup(\"name\", key, \"column\") - so bearing and screw sizes "
     "live in the model. A row is {key, values: [one per column]} or {key, "
     "<column>: value, ...}; a key is a number or a string, and a numeric "
     "key matches a numeric expression (lookup(\"bearings\", 6002, "
     "\"D\")). Cells are numbers in base units (mm, deg), like a "
     "variable. Names and columns are identifiers. Undoable with the "
     "project variables; every part re-evaluates. A malformed table is "
     "refused saying what is wrong, never stored as a different one. An "
     "expression requirement the edit moves answers in `requirements`.",
     "columns:string[], comment?:string, name:string, rows?:object[]",
     remote::Deferrable, remote::Returns<SetTableAnswer>()},
    {"list_tables",
     "The project's tables {name?}: every one, or the one named (refused "
     "naming the tables there are).",
     "name?:string", remote::ReadOnly | remote::BuildAware,
     remote::Returns<TableList>()},
    {"delete_table",
     "Delete a project table {name}; refused while any expression reads it "
     "(a variable, a feature or a requirement, naming them), or when there "
     "is no such table (naming the ones there are).",
     "name:string", remote::Deferrable,
     remote::Returns<remote::VariableEdit>()},
    {"set_units",
     "The units the ACTIVE document is READ in {length?: mm|cm|m|in, mass?: "
     "g|kg|lb, angle?: deg|rad}. Display only — storage is always mm/g/deg, "
     "so this cannot move a vertex. Omitted keys keep their current value; "
     "an unrecognised one is refused, naming what is accepted.",
     "angle?:string, length?:string, mass?:string", remote::NoFlags,
     remote::Returns<remote::UnitsAnswer>()},
    {"get_units", "The active document's display units.", "",
     remote::ReadOnly | remote::BuildAware, remote::Returns<UnitsAnswer>()},
    {"rename_variable",
     "Rename a variable {name, new_name, scope?}, rewriting "
     "every referencing expression, a requirement's included.",
     "name:string, new_name:string, scope?:'project'|'part'",
     remote::Deferrable, remote::Returns<remote::VariableEdit>()},
    {"delete_variable",
     "Delete a variable {name, scope?}; refused while "
     "referenced (by a feature, a variable or a requirement), naming what "
     "reads it.",
     "name:string, scope?:'project'|'part'", remote::Deferrable,
     remote::Returns<remote::VariableEdit>()},
    {"remote_list",
     "The project's remotes, and how far ahead/behind this "
     "branch is.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::RemoteList>()},
    {"remote_add",
     "Give the project a remote {name?:origin, url}. A shared "
     "project stops committing built geometry.",
     "name?:string, url:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::Done>()},
    {"remote_remove", "Forget a remote {name}.", "name:string",
     remote::NotInBatch | remote::BuildAware, remote::Returns<remote::Done>()},
    {"fetch",
     "Bring down refs from {remote?:origin} without touching the "
     "working tree.",
     "remote?:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::FetchAnswer>()},
    {"pull",
     "Fetch {remote?:origin} and merge it in. A 'conflicted' status "
     "is an outcome — see conflict_list. It is also the status of a merge "
     "git calls clean that leaves a project which does not load (both sides "
     "minted the same id); `open_error` then carries the loader's message.",
     "remote?:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::MergeAnswer>()},
    {"push",
     "Send this branch to {remote?:origin}. 'rejected' means someone "
     "else pushed first; pull, then push again.",
     "remote?:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::PushAnswer>()},
    {"clone_project", "Clone {url} into {path} and open it.",
     "path:string, url:string", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::CloneAnswer>()},
    {"autosave_now",
     "Autosave every dirty document immediately, ignoring "
     "the interval; returns how many were written.",
     "", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::AutosaveNow>()},
    {"autosave_status",
     "Which documents have autosaved work waiting to be "
     "recovered. Also `unsaved_offer`: the never-saved work a stopped "
     "session left, which this start offers (windowed only; null when there "
     "is none), and `unsaved_slots`: every never-saved session's work no "
     "running instance owns, newest first. Each is {path, tag, "
     "modified_unix, documents, kind, offered}: `kind` the instance that "
     "wrote it (windowed, hidden, headless, gui-tests, or an older "
     "build's offscreen; null for "
     "a slot with no record), and `offered` whether File > Open Recent > "
     "Unsaved work lists it (a windowed instance's, or one with no record). "
     "open_project on a `path` opens that work untitled and dirty.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::AutosaveStatus>()},
    {"project_changed_on_disk",
     "Has anything else written to the project since it was opened or last "
     "saved? (a terminal command, another editor, a second instance)",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::ChangedOnDisk>()},
    {"create_folder",
     "Create a bottom-tab-bar folder {folder}, empty. Display grouping only "
     "— ids, references and storage are unaffected. Idempotent.",
     "folder:string", remote::BuildAware,
     remote::Returns<remote::FolderCreated>()},
    {"move_to_folder",
     "Put tabs in a folder: {part, folder}. `part` is a name/id/index or an "
     "ARRAY of them (parts, assemblies and drawings alike); folder \"\" "
     "moves them back to the top level. The folder must already exist, so a "
     "typo is an error instead of a new folder.",
     "folder:string, part:int|string|any[]", remote::BuildAware,
     remote::Returns<remote::FolderMoved>()},
    {"rename_folder",
     "Rename folder {folder} to {new_name}, members and "
     "all. Renaming onto an existing folder MERGES them "
     "(reported as merged:true).",
     "folder:string, new_name:string", remote::BuildAware,
     remote::Returns<remote::FolderRenamed>()},
    {"dissolve_folder",
     "Remove folder {folder}; its tabs return to the top level. Documents "
     "are never deleted with their folder — see delete_part for that.",
     "folder:string", remote::BuildAware,
     remote::Returns<remote::FolderDissolved>()},
};
std::span<const MethodDoc> ProjectMethodDocs() { return ProjectMethods; }

size_t ResolveSlotIndex(ui::AppState& state, const json& sel) {
  ui::EnsureParts(state);
  const auto byId = [&](uint64_t v) -> int {
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].id == v)
        return static_cast<int>(i);
    // A stable id wins over a slot index, so echoing list_parts' `id` back
    // can never silently address a different tab.
    return v < state.parts.size() ? static_cast<int>(v) : -1;
  };
  int slot = -1;
  if (sel.is_number_integer() || sel.is_number_unsigned()) {
    slot = byId(sel.get<uint64_t>());
  } else if (sel.is_string()) {
    const std::string s = sel.get<std::string>();
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].name == s) {
        slot = static_cast<int>(i);
        break;
      }
    if (slot < 0) {
      try { // numeric string: stable id, then slot index
        slot = byId(std::stoull(s));
      } catch (...) {
      }
    }
  }
  if (slot < 0) {
    std::vector<std::string> names;
    for (const ui::PartSlot& ps : state.parts)
      names.push_back(ps.name);
    // "part" is this API's word for a tab of any kind (list_parts returns
    // assemblies and drawings too), so the wording stays with it.
    throw std::runtime_error("no part " + sel.dump() +
                             " — pass a name, stable id or slot index; "
                             "list_parts shows every tab. Existing: " +
                             KnownList(names));
  }
  return static_cast<size_t>(slot);
}

void RequireFreshTabName(ui::AppState& state, const std::string& name) {
  ui::EnsureParts(state);
  for (const ui::PartSlot& ps : state.parts)
    if (ps.name == name)
      throw std::runtime_error(
          "a tab named '" + name +
          "' already exists — names address tabs (add_occurrence, "
          "set_active_part), so two answering to one would be ambiguous; "
          "pick another or rename_part the existing one");
}

std::string FreshDefaultTabName(ui::AppState& state, const char* stem) {
  ui::EnsureParts(state);
  for (size_t n = state.parts.size() + 1;; n++) {
    const std::string candidate = std::string(stem) + " " + std::to_string(n);
    bool taken = false;
    for (const ui::PartSlot& ps : state.parts)
      taken = taken || ps.name == candidate;
    if (!taken)
      return candidate;
  }
}

namespace {

// The tab-bar folder registry as JSON, appended to every folder RPC's reply.
// A caller that just changed the set should not have to ask what it is now.
std::vector<std::string> FolderList(const ui::AppState& state) {
  return state.tabFolders;
}

bool FolderExists(const ui::AppState& state, const std::string& folder) {
  if (std::find(state.tabFolders.begin(), state.tabFolders.end(), folder) !=
      state.tabFolders.end())
    return true;
  // A folder can also exist only as membership — an older project, or a
  // registry entry dropped by a merge. Treat that as existing rather than
  // telling someone a folder they can see is not there.
  for (const ui::PartSlot& ps : state.parts)
    if (ps.folder == folder)
      return true;
  return false;
}

// Non-empty, and it exists. The error names what there is, because "no such
// folder" without the list costs a round-trip to find a typo.
void RequireFolder(const ui::AppState& state, const std::string& folder,
                   const char* what) {
  if (folder.empty())
    throw std::runtime_error(std::string(what) + " must be a folder name");
  if (!FolderExists(state, folder)) {
    std::vector<std::string> known(state.tabFolders.begin(),
                                   state.tabFolders.end());
    throw std::runtime_error("no folder \"" + folder +
                             "\" — existing: " + KnownList(known) +
                             " (create_folder makes a new one)");
  }
}

} // namespace

namespace {
// An export's `body`: a body's 0-based index, or absent for all of them.
// `p.value("body", -1)` read -5 as "all" and 1e308 as whatever the narrowing
// made of it.
int BodyIndexParam(const RpcParams& p) {
  if (!p.contains("body"))
    return -1;
  const json& b = p.at("body");
  if (!b.is_number_integer() || b.get<long long>() < 0 ||
      b.get<long long>() > 1000000)
    throw std::runtime_error("body is a body's 0-based index, as get_state "
                             "lists them (omit it for every body); got " +
                             b.dump());
  return b.get<int>(); // checked above
}
// A mesh's chord deviation in mm: at least a tenth of a micron, at most a
// metre. Zero, less or 1e-308 reached BRepMesh as "invalid parameter value"
// (an OpenCASCADE throw).
std::optional<double> DeflectionParam(const RpcParams& p, const char* key) {
  if (!p.contains(key))
    return std::nullopt;
  const double d = p.at(key).get<double>();
  if (!(d >= 1e-4 && d <= 1000.0))
    throw std::runtime_error(std::string(key) +
                             " is the chord deviation in mm, in "
                             "[0.0001, 1000]; got " +
                             p.at(key).dump());
  return d;
}

// export_mjcf's and export_urdf's shared parameters, read and checked
// before anything is written, and their answer's rows.
ui::SimExportOptions SimOptionsParam(ui::AppState& state,
                                     const std::string& method,
                                     const RpcParams& p) {
  if (state.assembly == nullptr)
    throw std::runtime_error(method +
                             " writes an assembly; the active document is "
                             "not one -- switch to an assembly tab");
  ui::SimExportOptions o;
  if (p.contains("collision"))
    o.collision = p.at("collision").get<std::string>();
  if (p.contains("floating"))
    o.floating = p.at("floating").get<bool>();
  o.deflectionMm = DeflectionParam(p, "deflection_mm");
  return o;
}

std::vector<SimNotMappedRow> SimNotMappedRows(const ui::SimExportResult& r) {
  std::vector<SimNotMappedRow> rows;
  for (const sim::NotMapped& n : r.notMapped) {
    SimNotMappedRow row;
    row.kind = n.kind;
    if (n.ref.id != 0)
      row.id = n.ref.id;
    if (!n.ref.name.empty())
      row.name = n.ref.name;
    if (!n.ref.path.empty())
      row.path = n.ref.path;
    row.why = n.why;
    rows.push_back(std::move(row));
  }
  return rows;
}

std::vector<SimMergedRow> SimMergedRows(const ui::SimExportResult& r) {
  std::vector<SimMergedRow> rows;
  for (const auto& [body, occs] : r.merged)
    rows.push_back({body, occs});
  return rows;
}

std::optional<std::vector<SimHullRow>>
SimHullRows(const ui::SimExportResult& r) {
  if (r.hullExcess.empty())
    return std::nullopt;
  std::vector<SimHullRow> rows;
  for (const auto& [mesh, k] : r.hullExcess)
    rows.push_back({mesh, k});
  return rows;
}
} // namespace

namespace {

// An import_step that waits off the frame (ParkImportRequest): the handler,
// run with this slot set, checks every parameter, starts the job and leaves
// it here instead of reading the file on the frame.
struct OffFrameImport {
  std::shared_ptr<ui::ImportJob> job;
  // The part as it stood just before the import landed in it
  // (ImportJob::beforeLanding): an edit while it read is not the import's.
  struct Before {
    size_t bodies = 0;
    json digest;
  };
  std::shared_ptr<Before> before = std::make_shared<Before>();
};
thread_local OffFrameImport* g_offFrameImport = nullptr;

// What an import into a part answers, synchronous or parked.
// A generated part's stamp (Document::Generator, written by
// claim_component and update_component), read into its struct: a key the
// stamp lacks reads empty, as a hand-edited file may leave it.
ComponentGenerator ComponentGeneratorOf(const json& stamp) {
  return ComponentGenerator{stamp.value("namespace", std::string{}),
                            stamp.value("key", std::string{}),
                            stamp.value("fingerprint", std::string{}),
                            stamp.value("recipe_hash", std::string{})};
}

// generated::Revision as its struct.
ComponentRevision ComponentRevisionOf(const Document& part) {
  return ComponentRevision{part.InstanceId(), part.Revision(),
                           generated::RecipeHash(part)};
}

// A part's ownership as component_status answers it.
ComponentStatus ComponentStatusOf(uint64_t id, const Document& part) {
  ComponentStatus out;
  out.part_id = id;
  remote::Nullable<ComponentGenerator> generator;
  if (!part.Generator().is_null())
    generator = ComponentGeneratorOf(part.Generator());
  out.generator = generator;
  out.revision = ComponentRevisionOf(part);
  out.state = part.Generator().is_null()  ? "unowned"
              : generated::Modified(part) ? "modified"
                                          : "owned";
  return out;
}

ComponentClaimed ComponentClaimedOf(uint64_t id, const Document& part) {
  ComponentClaimed out;
  static_cast<ComponentStatus&>(out) = ComponentStatusOf(id, part);
  return out;
}

// The stamp claim_component writes on the part it claims.
json ClaimStamp(const std::string& space, const std::string& key,
                const std::string& fingerprint, const Document& part) {
  return {{"namespace", space},
          {"key", key},
          {"fingerprint", fingerprint},
          {"recipe_hash", generated::RecipeHash(part)}};
}

// claim_component's one undoable step: the stamp before and after.
class ClaimComponentCommand : public Command {
  json before_, after_;

public:
  ClaimComponentCommand(json before, json after)
      : before_(std::move(before)), after_(std::move(after)) {}
  std::string Description() const override {
    return "Claim generated component";
  }
  bool Execute(Document& d) override {
    d.SetGeneratorRaw(after_);
    d.Regenerate();
    return true;
  }
  void Undo(Document& d) override {
    d.SetGeneratorRaw(before_);
    d.Regenerate();
  }
};

ImportStepAnswer
ImportFeatureReply(Document& doc, size_t before, const json& preDigest,
                   const std::optional<interchange::MeshCost>& mesh) {
  ImportStepAnswer out;
  out.bodies = doc.GetBodies().size() - before;
  SetRegen(out, doc, preDigest);
  // Centred unless told otherwise: say by how much, as add_feature does for
  // an Import, so a caller who expected file coordinates is not left to
  // find the move by measuring.
  if (doc.FeatureCount() > 0)
    if (const auto* imp = dynamic_cast<const ImportFeature*>(
            doc.GetFeature(doc.FeatureCount() - 1));
        imp != nullptr) {
      if (imp->Shift() != glm::dvec3(0.0))
        out.recentred_by = Xyz(imp->Shift());
      out.up_axis = UpAxisOf(imp->UpApplied());
      if (!imp->placement.IsIdentity()) {
        out.placement = PlacementOf(imp->placement);
        out.scale = imp->placement.scale;
      }
      // What the reader left out or sewed, in the call that did it.
      if (!imp->GetWarning().empty())
        out.warning = imp->GetWarning();
      // What a mesh became and why: `auto`'s choice, or the one asked for
      // (docs/interchange/README.md#mesh-bodies).
      if (!imp->RepresentationChosen().empty())
        out.representation = ImportRepresentation{imp->RepresentationChosen(),
                                                  imp->RepresentationWhy()};
      // What a mesh became: the surfaces recognised, the polygons left
      // flat, or why it was kept as facets.
      out.recognition = RecognitionOf(*imp);
    }
  if (mesh)
    out.mesh = ImportMeshCost{mesh->triangles, mesh->expectedSeconds,
                              interchange::MeshTriangleLimit()};
  return out;
}

// What an import as an assembly answers: what did NOT come through as well.
// A STEP whose products include shapes OpenCASCADE will not rebuild leaves
// those part tabs empty and their occurrences drawing nothing, and this was
// visible only by opening each of 97 tabs: 12 were broken on the SO-101 arm
// and the response said the import had succeeded (the regen-honesty rule,
// for the one mutating RPC that was not keeping it).
// `partSlots`: the tabs the import made, by slot id -- not "every tab past
// the count there was", which a tab opened or closed while it read moves.
ImportStepAnswer ImportAssemblyReply(ui::AppState& state,
                                     const std::vector<uint64_t>& partSlots,
                                     const interchange::UpDecision& decided,
                                     const std::string& warning) {
  ImportStepAnswer out;
  if (!warning.empty())
    out.warning = warning;
  std::vector<ImportOccurrence>& occs = out.occurrences.emplace();
  if (state.assembly)
    for (const Occurrence& o : state.assembly->GetOccurrences())
      occs.push_back({o.id, o.name});
  std::vector<ImportFailedFeature> failed;
  size_t partTabs = 0;
  for (const uint64_t slot : partSlots) {
    const auto i = ui::SlotIndexById(state, slot);
    const Document* part = ui::PartDocById(state, slot);
    if (!i || part == nullptr)
      continue; // the assembly tab the import also creates, or one closed
    partTabs++;
    for (const auto& f : part->GetFeatures())
      if (!f->GetError().empty())
        failed.push_back({state.parts[*i].name, f->GetName(), f->GetError()});
  }
  out.assembly_index = state.activePart;
  out.parts = partTabs;
  out.ok = failed.empty();
  out.up_axis = UpAxisOf(decided);
  if (!failed.empty())
    out.failed = std::move(failed);
  return out;
}

// The `before` of a call that replaced the document: nothing.
const json& NothingBefore() {
  static const json none = json::array();
  return none;
}

// What open_project answers about the project just adopted, synchronous or
// parked (OpenWait).
OpenProjectAnswer OpenProjectAnswerOf(ui::AppState& state,
                                      bool autosaveAvailable) {
  // Loading is where a broken model most often ARRIVES: a project saved
  // against an older kernel, or one whose feature no longer builds, used to
  // open with a silent success and nothing to poll.
  // Where it autosaves NOW: an unsaved slot opens untitled
  // (state.projectPath ""), into this instance's own slot.
  OpenProjectAnswer out;
  out.autosave_available = autosaveAvailable;
  out.autosave_path = Autosaver::SidecarPath(state.projectPath);
  if (state.projectPath.empty())
    out.unsaved_work = true;
  out.rebuilt_parts = state.openRebuiltParts;
  if (!state.openRebuildReason.empty())
    out.rebuild_reason = state.openRebuildReason;
  for (const readctx::Drop& d : state.openDrops.drops)
    out.dropped.push_back({d.path, d.pointer, d.reason, d.derived});
  std::vector<OpenBuildingFeature> building;
  ui::EnsureParts(state);
  for (size_t i = 0; i < state.parts.size(); i++) {
    const Document* d = ui::SlotDoc(state, i);
    if (d == nullptr)
      continue;
    for (const auto& f : d->GetFeatures()) {
      if (!f->GetError().empty())
        out.failed_features.push_back(
            {state.parts[i].name, f->GetName(), f->GetId(), f->GetError()});
      if (d->BuildStateOf(f->GetId()) == Document::BuildState::Building)
        building.push_back({state.parts[i].name, f->GetName(), f->GetId()});
    }
  }
  if (!building.empty())
    out.building_features = std::move(building);
  if (const auto& failed = out.failed_features; !failed.empty())
    out.warning =
        std::to_string(failed.size()) +
        " feature(s) failed to build: " + failed[0].part + " / " +
        failed[0].feature + ": " + failed[0].error +
        (failed.size() > 1 ? " (failed_features lists every one)" : "");
  SetRegen(out, state.document.get(), NothingBefore());
  return out;
}

// A parked open_project (ParkImportRequest): the project is read on the
// `open` job, as a person's open is, and adopted in its finish; answered
// then. An open or an import already running is waited for first, as the
// synchronous open queued behind it. Cancelled, or a read that fails,
// refuses it with the open project unchanged: nothing in AppState moves
// until the adopt (docs/ui/long-operations.md#opening-a-project).
class OpenWait : public Parking {
public:
  OpenWait(std::string path, bool autosaveAvailable)
      : m_path(std::move(path)), m_autosaveAvailable(autosaveAvailable) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    (void)p.at("path");
    if (!m_job) {
      if (ui::OpenRunning(state) || ui::ImportRunning(state) ||
          ui::ProjectImportRunning(state))
        return Next::Wait;
      std::string error;
      ui::OpenJobOptions options;
      options.quietWaitMs = 0;
      options.forCaller = true;
      if (!ui::StartOpenProject(state, m_path, &error, options))
        throw std::runtime_error(error);
      m_job = state.openJob;
      if (!m_job)
        throw std::runtime_error("the open of '" + m_path + "' did not start");
    }
    switch (m_job->outcome) {
    case ui::OpenJob::Outcome::Running:
      return Next::Wait;
    case ui::OpenJob::Outcome::Cancelled:
      throw std::runtime_error("open_project: opening '" + m_path +
                               "' was cancelled; the open project is "
                               "unchanged");
    case ui::OpenJob::Outcome::Failed:
      throw std::runtime_error(m_job->error);
    case ui::OpenJob::Outcome::Opened:
      break;
    }
    // The part in front stopped at a heavy feature: answered when its build
    // lands, with the part as built, as the synchronous open's answer was
    // held (BuildWait). A cancelled build leaves no request and answers with
    // the feature not built, which `regen` says. Other parts' builds go on
    // after the answer (building_features).
    if (const Document* doc = state.document.get();
        doc != nullptr && doc->PendingBuild() != nullptr)
      return Next::Wait;
    // A part of many bodies: their volumes and boxes, which the digest
    // reads, are measured off the frame first, as a deferred digest is
    // (docs/ui/long-operations.md#body-measures).
    if (!m_measured) {
      m_measured = true;
      if (const Document* doc = state.document.get())
        m_landed = ui::StartBodyMeasures(
            state, *doc, ui::kMeasureTightBox | ui::kMeasureVolume);
    }
    if (m_landed && !m_landed->load())
      return Next::Wait;
    answer = remote::Answer(OpenProjectAnswerOf(state, m_autosaveAvailable));
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState& state) const override {
    if (!m_job)
      return ui::OpenRunning(state) ? "another open of a project" : "an import";
    if (m_job->outcome == ui::OpenJob::Outcome::Running)
      return "the read of '" + m_path + "' (the `open` job)";
    if (state.document && state.document->PendingBuild() != nullptr)
      return "the heavy features of the part in front, building off the "
             "frame";
    return "the bodies' volumes and boxes, measured off the frame";
  }

private:
  std::string m_path;
  bool m_autosaveAvailable = false;
  std::shared_ptr<ui::OpenJob> m_job;
  bool m_measured = false;
  std::shared_ptr<const std::atomic<bool>> m_landed;
};

// import_parts' parameters.
ui::ProjectImportRequest PartsImportOf(const RpcParams& p) {
  ui::ProjectImportRequest request;
  request.path = p.at("path").get<std::string>();
  request.parts = p.at("parts").get<std::vector<std::string>>();
  return request;
}

// import_assembly's, and whether the answer lists every document.
ui::ProjectImportRequest AssemblyImportOf(const RpcParams& p, bool* rows) {
  ui::ProjectImportRequest request;
  request.path = p.at("path").get<std::string>();
  request.assembly = p.at("assembly").get<std::string>();
  if (request.assembly.empty())
    throw std::runtime_error("import_assembly: `assembly` is empty; it is the "
                             "name of an assembly in that project");
  if (p.contains("prefix")) {
    request.prefix = p.at("prefix").get<std::string>();
    if (request.prefix.empty())
      throw std::runtime_error("import_assembly: `prefix` is empty; leave it "
                               "out to keep the names");
  }
  *rows = p.contains("rows") && p.at("rows").get<bool>();
  return request;
}

std::vector<OpenFailedFeature>
FailedFeaturesOf(const ui::ProjectImportReport& report) {
  std::vector<OpenFailedFeature> failed;
  for (const ui::ImportedFailure& f : report.failed)
    failed.push_back({f.part, f.feature, f.id, f.error});
  return failed;
}

ImportPartsAnswer ImportPartsAnswerOf(const ui::ProjectImportReport& report) {
  ImportPartsAnswer out;
  out.path = report.path;
  for (const ui::ImportedDocument& d : report.documents) {
    ImportedPartRow row{d.name,   d.id,      d.fromId,
                        d.bodies, d.rebuilt, std::nullopt};
    if (!d.folder.empty())
      row.folder = d.folder;
    out.parts.push_back(std::move(row));
  }
  out.failed_features = FailedFeaturesOf(report);
  if (const auto& f = out.failed_features; !f.empty())
    out.warning = std::to_string(f.size()) +
                  " feature(s) failed to build: " + f[0].part + " / " +
                  f[0].feature + ": " + f[0].error +
                  (f.size() > 1 ? " (failed_features lists every one)" : "");
  return out;
}

ImportAssemblyAnswer
ImportAssemblyAnswerOf(const ui::ProjectImportReport& report, bool rows) {
  ImportAssemblyAnswer out{};
  out.path = report.path;
  out.assembly = {report.assembly, report.assemblyId, 0};
  if (rows)
    out.documents.emplace();
  for (const ui::ImportedDocument& d : report.documents) {
    const bool part = d.kind == ui::DocKind::Part;
    (part ? out.parts : out.assemblies)++;
    out.rebuilt += d.rebuilt ? 1 : 0;
    if (d.id == report.assemblyId)
      out.assembly.from_id = d.fromId;
    ImportedDocumentRow row{};
    row.name = d.name;
    row.from_name = d.fromName;
    row.id = d.id;
    row.from_id = d.fromId;
    row.type = part ? "part" : "assembly";
    if (part) {
      row.bodies = d.bodies;
      row.rebuilt = d.rebuilt;
    }
    if (!d.folder.empty())
      row.folder = d.folder;
    if (!d.because.empty()) {
      row.because = d.because;
      out.not_placed.push_back(row);
    }
    if (rows)
      out.documents->push_back(std::move(row));
  }
  out.prefix = report.prefix;
  out.suffix = report.suffix;
  out.variable_prefix = report.variablePrefix;
  out.variable_suffix = report.variableSuffix;
  out.variables = report.variables;
  out.tables = report.tables;
  out.route_types = report.routeTypes;
  out.shared_route_types = report.sharedRouteTypes;
  constexpr size_t kLeftNames = 20;
  for (const auto& [kind, names] : report.leftBehind)
    out.left_behind.push_back(
        {kind, names.size(),
         std::vector<std::string>(
             names.begin(),
             names.begin() + static_cast<std::ptrdiff_t>(
                                 std::min(names.size(), kLeftNames)))});
  out.unclaimed = report.unclaimed;
  out.failed_features = FailedFeaturesOf(report);
  out.warnings = report.warnings;
  return out;
}

// A parked import_parts or import_assembly: the project is read on the
// `import_project` job and its documents land in the finish; answered then.
// An open or another import is waited for first. Refused, changing nothing,
// when the read refuses or the job is cancelled.
class ProjectImportWait : public Parking {
public:
  ProjectImportWait(std::string method, ui::ProjectImportRequest request,
                    bool rows)
      : m_method(std::move(method)), m_request(std::move(request)),
        m_rows(rows) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    for (const char* key : {"path", "parts", "assembly", "prefix", "rows"})
      (void)p.contains(key); // read when it parked
    if (!m_job) {
      if (ui::OpenRunning(state) || ui::ImportRunning(state) ||
          ui::ProjectImportRunning(state))
        return Next::Wait;
      std::string error;
      m_job = ui::StartProjectImport(state, m_request, &error);
      if (!m_job)
        throw std::runtime_error(m_method + ": " + error);
    }
    using Outcome = ui::ProjectImportJob::Outcome;
    switch (m_job->outcome) {
    case Outcome::Running:
      return Next::Wait;
    case Outcome::Cancelled:
      throw std::runtime_error(m_method + ": the import from '" +
                               m_request.path +
                               "' was cancelled; nothing changed");
    case Outcome::Failed:
      throw std::runtime_error(m_job->error);
    case Outcome::Landed:
      break;
    }
    answer =
        m_request.assembly.empty()
            ? remote::Answer(ImportPartsAnswerOf(m_job->report))
            : remote::Answer(ImportAssemblyAnswerOf(m_job->report, m_rows));
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState&) const override {
    return m_job ? "the read of '" + m_request.path +
                       "' (the `import_project` job)"
                 : "an open or another import";
  }

private:
  std::string m_method;
  ui::ProjectImportRequest m_request;
  bool m_rows = false;
  std::shared_ptr<ui::ProjectImportJob> m_job;
};

// A parked import_step: answered when its job lands, refused when it is
// cancelled or fails (the part is unchanged either way).
class ImportWait : public Parking {
public:
  ImportWait(OffFrameImport slot, std::string refusal)
      : m_slot(std::move(slot)), m_refusal(std::move(refusal)) {}
  Next Poll(ui::AppState& state, const RpcParams&, json& answer) override {
    if (!m_refusal.empty())
      throw std::runtime_error(m_refusal);
    const ui::ImportJob& job = *m_slot.job;
    // Answered when the cancel is asked, not when the worker stops: the step
    // a mesh read spends most of its time in cannot be interrupted, and its
    // result is dropped whenever it ends.
    const ui::BackgroundJob* bg = ui::FindBackgroundJob(state, "import");
    const bool cancelAsked = job.outcome == ui::ImportJob::Outcome::Running &&
                             state.importJob.get() == &job && bg != nullptr &&
                             bg->cancel.load();
    switch (cancelAsked ? ui::ImportJob::Outcome::Cancelled : job.outcome) {
    case ui::ImportJob::Outcome::Running:
      return Next::Wait;
    case ui::ImportJob::Outcome::Cancelled:
      throw std::runtime_error("import_step: '" + job.stepPath +
                               "' was cancelled while it was read; nothing "
                               "was imported");
    case ui::ImportJob::Outcome::Failed:
      throw std::runtime_error("import of '" + job.stepPath +
                               "': " + job.landedError);
    case ui::ImportJob::Outcome::Landed:
      break;
    }
    // The landing measures a big part's bodies off the frame: the answer's
    // digest reads them when they are in
    // (docs/ui/long-operations.md#body-measures).
    if (ui::BackgroundJobRunning(state, "body-measures"))
      return Next::Wait;
    if (job.kind == ui::ImportJob::Kind::Assembly) {
      answer = remote::Answer(
          ImportAssemblyReply(state, job.partIds, job.decided, job.warning));
      return Next::Answer;
    }
    // Where it landed, the live part: no occurrence, no configuration.
    Document* doc = ui::PartDocById(state, job.partId);
    if (doc == nullptr)
      throw std::runtime_error("import_step: the part it imported into was "
                               "closed before the call answered");
    answer = remote::Answer(ImportFeatureReply(
        *doc, m_slot.before->bodies, m_slot.before->digest, job.mesh));
    return Next::Answer;
  }

private:
  OffFrameImport m_slot;
  std::string m_refusal;
};

} // namespace

namespace {
// A save of parts whose bodies' digests are not yet known waits while a
// `body-measures` job takes them off the frame, then saves as it would have,
// reading them from the memo: a part imported from a whole car (4096 bodies)
// held the frame 12 s for them (docs/ui/long-operations.md#body-measures).
class SaveDigestsWait : public Parking {
public:
  Next Poll(ui::AppState& state, const RpcParams&, json&) override {
    if (ui::BackgroundJobRunning(state, "body-measures"))
      return Next::Wait; // its own, or an import's landing
    if (m_started)
      return Next::Dispatch;
    m_started = true;
    bool any = false;
    ui::EnsureParts(state);
    for (size_t i = 0; i < state.parts.size(); i++)
      if (const Document* d = ui::SlotDoc(state, i))
        any |= ui::StartBodyMeasures(state, *d, ui::kMeasureDigest) != nullptr;
    return any ? Next::Wait : Next::Dispatch;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "the bodies' digests, taken off the frame";
  }

private:
  bool m_started = false;
};

bool SaveNeedsDigests(ui::AppState& state) {
  if (ui::BackgroundJobRunning(state, "body-measures"))
    return true;
  ui::EnsureParts(state);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (const Document* d = ui::SlotDoc(state, i);
        d != nullptr && d->GetBodies().size() >= ui::kBodyMeasuresMinBodies &&
        ui::BodiesMissingMeasures(*d, ui::kMeasureDigest).size() >=
            ui::kBodyMeasuresMinBodies)
      return true;
  return false;
}
} // namespace

namespace {
// open_project waits off the frame (OpenWait); a path that is not a string
// is refused by the handler, as ever.
std::unique_ptr<Parking> ParkOpenRequest(const std::string& m,
                                         const RpcParams& p) {
  if (m != "open_project" || !p.raw_view().is_object() ||
      !p.raw_view().contains("path") || !p.raw_view().at("path").is_string())
    return nullptr;
  const std::string path = p.raw_view().at("path").get<std::string>();
  // Asked now, before the open replaces what it compares against.
  return std::make_unique<OpenWait>(path, Autosaver::HasNewerAutosave(path));
}
// import_parts and import_assembly read off the frame (ProjectImportWait).
// A parameter of the wrong type throws here, and the handler, run in the
// frame instead, says so.
std::unique_ptr<Parking> ParkProjectImport(const std::string& m,
                                           const RpcParams& p) {
  if (m != "import_parts" && m != "import_assembly")
    return nullptr;
  bool rows = false;
  ui::ProjectImportRequest request =
      m != "import_parts" ? AssemblyImportOf(p, &rows) : PartsImportOf(p);
  return std::make_unique<ProjectImportWait>(m, std::move(request), rows);
}
} // namespace

std::unique_ptr<Parking> ParkImportRequest(ui::AppState& state,
                                           const std::string& m, RpcParams& p) {
  if (m == "save_project")
    return SaveNeedsDigests(state) ? std::make_unique<SaveDigestsWait>()
                                   : nullptr;
  if (std::unique_ptr<Parking> open = ParkOpenRequest(m, p))
    return open;
  if (std::unique_ptr<Parking> import = ParkProjectImport(m, p))
    return import;
  if (m != "import_step" || !state.document)
    return nullptr; // without a part, the ordinary gate refuses it
  OffFrameImport slot;
  g_offFrameImport = &slot;
  std::string refusal;
  try {
    (void)HandleProjectRpc(state, m, p);
  } catch (const std::exception& e) {
    refusal = e.what();
  }
  g_offFrameImport = nullptr;
  if (refusal.empty() && !slot.job)
    return nullptr;
  // A refusal is answered from the wait, not by running the handler again on
  // the frame: what it refused ("an import is already running") would be
  // read synchronously there.
  return std::make_unique<ImportWait>(std::move(slot), refusal);
}

namespace {
// What a project-scope edit did to the assemblies, jobs and drawings
// (docs/assemblies/README.md#numbers-that-are-expressions): each whose
// expressions do not stand, and why.
struct ProjectExprProblems {
  std::vector<RegenAssembly> assemblies;
  std::vector<ProjectRegenJob> jobs;
  std::vector<ProjectRegenDrawing> drawings;
  bool Empty() const {
    return assemblies.empty() && jobs.empty() && drawings.empty();
  }
};

ProjectExprProblems ProjectExprProblemsOf(ui::AppState& state) {
  ProjectExprProblems out;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (const AssemblyDocument* a = ui::SlotAssembly(state, i)) {
      std::vector<RegenAssemblyFailed> failed;
      auto addFailure = [&](const std::string& owner, uint64_t id,
                            const std::string& error) {
        const bool listed = std::any_of(failed.begin(), failed.end(),
                                        [&](const RegenAssemblyFailed& f) {
                                          return f.id == id && f.owner == owner;
                                        });
        if (!listed)
          failed.push_back({owner, id, error});
      };
      for (const AssemblyExprProblem& pr : a->ExprProblems())
        failed.push_back({pr.owner, pr.id, pr.error});
      // And whatever the follow-up solve left broken or held apart
      // (docs/assemblies/README.md#assemblies-follow-their-parts): a part
      // moved under a mate, relation or attachment is said in the answer of
      // the call that moved it, as a broken feature is.
      for (const Mate& m : a->GetMates()) {
        if (m.error.empty())
          continue;
        addFailure("mate " + (m.name.empty() ? std::to_string(m.id)
                                             : "'" + m.name + "'"),
                   m.id, m.error);
      }
      for (const Relation& r : a->GetRelations()) {
        if (r.error.empty())
          continue;
        addFailure("relation " + (r.name.empty() ? std::to_string(r.id)
                                                 : "'" + r.name + "'"),
                   r.id, r.error);
      }
      // Inside a flexible placement, by its path and the sub-assembly's own
      // id (docs/assemblies/README.md#errors-inside-a-flexible-placement).
      for (const assembly::SolveError& e : assembly::SolveErrorsOf(*a)) {
        if (e.path.empty())
          continue; // this assembly's own: above
        const std::string in = " in '" + e.placement + "'";
        std::string owner =
            e.kind == InnerError::Kind::Placement
                ? "flexible placement '" + e.placement + "'"
                : (e.kind == InnerError::Kind::Mate ? "mate " : "relation ") +
                      (e.name.empty() ? std::to_string(e.id)
                                      : "'" + e.name + "'") +
                      in;
        failed.push_back({std::move(owner), e.id, e.error, e.path});
      }
      for (const Occurrence& o : a->GetOccurrences()) {
        if (o.attachError.empty())
          continue;
        addFailure("occurrence " + (o.name.empty() ? std::to_string(o.id)
                                                   : "'" + o.name + "'"),
                   o.id, o.attachError);
      }
      if (!failed.empty())
        out.assemblies.push_back({state.parts[i].name, std::move(failed)});
    }
  // A job's and a drawing's the same way (docs/cam/README.md,
  // docs/drawings/README.md, #numbers-that-are-expressions).
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (const cam::JobDocument* j = ui::SlotJob(state, i)) {
      std::vector<ProjectRegenJobFailed> failed;
      for (const cam::JobExprProblem& pr : j->ExprProblems())
        failed.push_back({pr.owner, pr.error});
      if (!failed.empty())
        out.jobs.push_back({state.parts[i].name, std::move(failed)});
    }
    if (const DrawingDocument* d = ui::SlotDrawing(state, i)) {
      std::vector<RegenAssemblyFailed> failed;
      for (const DrawingExprProblem& pr : d->ExprProblems())
        failed.push_back({pr.owner, pr.id, pr.error});
      if (!failed.empty())
        out.drawings.push_back({state.parts[i].name, std::move(failed)});
    }
  }
  return out;
}

} // namespace

// Adds them to `regen` (a bare ok one when the edit had no part to
// regenerate), which is then not ok. Silent when every one stands.
void AddProjectRegen(ui::AppState& state,
                     std::optional<ProjectRegenSummary>& regen) {
  ProjectExprProblems pr = ProjectExprProblemsOf(state);
  if (pr.Empty())
    return;
  if (!regen)
    regen.emplace().ok = true;
  if (!pr.assemblies.empty())
    regen->assemblies = std::move(pr.assemblies);
  if (!pr.jobs.empty())
    regen->jobs = std::move(pr.jobs);
  if (!pr.drawings.empty())
    regen->drawings = std::move(pr.drawings);
  regen->ok = false;
}

namespace {

// A variable or table edit's regen and digest: the active part's against
// `before`, and every assembly, job and drawing it broke.
void SetProjectRegen(ui::AppState& state, VariableEdit& out,
                     const Document* doc, const json& before) {
  if (doc != nullptr) {
    static_cast<RegenSummary&>(out.regen.emplace()) = RegenSummaryOf(*doc);
    out.digest = DigestOf(before, *doc);
  }
  AddProjectRegen(state, out.regen);
}

// The same, on an answer built as JSON.
void AttachProjectRegen(ui::AppState& state, json& out) {
  const ProjectExprProblems pr = ProjectExprProblemsOf(state);
  if (pr.Empty())
    return;
  if (!out.contains("regen"))
    out["regen"] = {
        {"ok", true}, {"failed", json::array()}, {"warnings", json::array()}};
  if (!pr.assemblies.empty())
    out["regen"]["assemblies"] = pr.assemblies;
  if (!pr.jobs.empty())
    out["regen"]["jobs"] = pr.jobs;
  if (!pr.drawings.empty())
    out["regen"]["drawings"] = pr.drawings;
  out["regen"]["ok"] = false;
}

// A list parameter, or an empty list when it is left out.
const json& ListParam(const RpcParams& p, const char* key) {
  static const json kEmpty = json::array();
  return p.contains(key) ? p.at(key) : kEmpty;
}

// A table as lookuptable::ToJson writes it, whose keys it reads back: a key
// that is a number's one spelling is that number, any other its text.
LookupTableDef TableOf(const lookuptable::Table& t) {
  LookupTableDef out;
  out.name = t.name;
  out.columns = t.columns;
  if (!t.comment.empty())
    out.comment = t.comment;
  const json stored = lookuptable::ToJson(t);
  for (size_t i = 0; i < t.rows.size(); i++) {
    LookupTableRow& row = out.rows.emplace_back();
    const json& key = stored.at("rows").at(i).at("key");
    if (key.is_number())
      row.key = key.get<double>();
    else
      row.key = key.get<std::string>();
    row.values = t.rows[i].values;
  }
  return out;
}
} // namespace

namespace {
// An unsaved session's autosave slot, as autosave_status lists it.
UnsavedSlotRow UnsavedSlotOf(const Autosaver::UnsavedSlot& slot) {
  UnsavedSlotRow out;
  out.path = slot.path;
  out.tag = slot.tag;
  out.modified_unix = slot.modifiedUnix;
  out.documents = slot.documents;
  if (!slot.kind.empty())
    out.kind = slot.kind;
  out.offered = Autosaver::OfferedToPerson(slot);
  return out;
}

// validation_revision's hash of what an assembly's solve reads: its
// occurrences, active configuration, configurations, mates, relations and
// motion studies, as the file writes them.
std::string AssemblyRecipeHash(const AssemblyDocument& assembly) {
  json recipe = json::array();
  for (const auto& occurrence : assembly.GetOccurrences())
    recipe.push_back(DocumentIO::OccurrenceToJson(occurrence));
  recipe.push_back({{"active_configuration", assembly.ActiveConfiguration()}});
  for (const auto& config : assembly.GetConfigurations())
    recipe.push_back(DocumentIO::ConfigurationToJson(config));
  for (const auto& mate : assembly.GetMates())
    recipe.push_back(DocumentIO::MateToJson(mate));
  for (const auto& relation : assembly.GetRelations())
    recipe.push_back(DocumentIO::RelationToJson(relation));
  for (const auto& study : assembly.GetMotionStudies())
    recipe.push_back(DocumentIO::MotionStudyToJson(study));
  return catalog::Sha256(recipe.dump());
}

// What a merge that would not finish broke, for its refusal: `: [...]`.
std::string BreakageText(const ui::AppState& state) {
  json broken = json::array();
  for (const ProjectMerge::Breakage& b : state.conflictsBreakage)
    broken.push_back({{"document", b.document},
                      {"document_kind", b.documentKind},
                      {"reason", b.reason}});
  return broken.empty() ? std::string() : ": " + broken.dump();
}

InputHashesAnswer InputHashes(ui::AppState& state, const RpcParams& p) {
  ui::EnsureParts(state);
  json spec = json::object();
  for (const char* k : {"documents", "studies", "motion_studies", "variables"})
    if (p.contains(k))
      spec[k] = p.at(k);
  ResolvedInputRefs refs;
  std::string why;
  if (!ResolveInputRefs(state, spec, "input_hashes", true, refs, why))
    throw std::runtime_error(why);

  InputHashesAnswer out;
  for (size_t slot : refs.documents)
    out.documents.push_back({state.parts[slot].id, state.parts[slot].name,
                             DocTypeName(state, slot),
                             inputhash::Hex(DocumentKey(state, slot))});
  for (const ResolvedFemStudy& f : refs.studies) {
    const fem::SimDocument* sim = ui::SlotSim(state, f.simSlot);
    const fem::Study* st = sim->FindStudy(f.studyId);
    const uint64_t key = ui::SimStudyInputHash(state, *sim, f.studyId);
    InputHashStudy& row = out.studies.emplace_back();
    row.document = state.parts[f.subjectSlot].id;
    row.simulation = state.parts[f.simSlot].id;
    row.study = f.studyId;
    row.name = st->name;
    if (key != 0)
      row.input_hash = inputhash::Hex(key);
    else
      row.error = "a run of it would be refused, so it has no input "
                  "hash (run_study says why)";
  }
  for (const ResolvedMotionStudy& r : refs.motionStudies) {
    const AssemblyDocument& a = *ui::SlotAssembly(state, r.slot);
    const MotionStudy& ms = *a.FindMotionStudyById(r.studyId);
    out.motion_studies.push_back(
        {state.parts[r.slot].id, ms.id, ms.name,
         inputhash::Hex(MotionStudyKey(state, a, ms))});
  }
  for (const std::string& name : refs.variables)
    out.variables.push_back({name, inputhash::Hex(VariableKey(state, name))});
  out.project = inputhash::Hex(ProjectKey(state));
  return out;
}
} // namespace

std::optional<json> HandleProjectRpc(ui::AppState& state, const std::string& m,
                                     const RpcParams& p) {
  Document* doc = state.document.get();
  AssemblyDocument* asmDoc = state.assembly.get();
  const auto componentPart = [&](uint64_t id) -> Document& {
    ui::EnsureParts(state);
    auto* part = ui::PartDocById(state, id);
    if (!part)
      throw std::runtime_error("no part with stable id " + std::to_string(id));
    return *part;
  };
  if (m == "input_hashes") {
    // rpc-params: documents, motion_studies, studies, variables
    const InputHashesAnswer out = InputHashes(state, p);
    return remote::Answer(out);
  }
  if (m == "validation_revision") {
    ui::EnsureParts(state);
    ValidationRevision out;
    for (const auto& slot : state.parts) {
      if (const auto* part = ui::PartDocById(state, slot.id)) {
        ValidationRevisionRow& row = out.revision.emplace_back();
        row.id = slot.id;
        row.instance = part->InstanceId();
        row.version = part->Revision();
      } else if (const auto* assembly = ui::AssemblyDocById(state, slot.id)) {
        for (const auto& occurrence : assembly->GetOccurrences())
          // the live part: whether it exists at all
          if (!ui::PartDocById(state, occurrence.partId) &&
              !ui::AssemblyDocById(state, occurrence.partId))
            out.missing_references.push_back({slot.id, occurrence.id});
        ValidationRevisionRow& row = out.revision.emplace_back();
        row.id = slot.id;
        row.instance = assembly->InstanceId();
        row.recipe = AssemblyRecipeHash(*assembly);
      }
    }
    return remote::Answer(out);
  }
  if (m == "component_status") {
    if (p.contains("part_id")) {
      const auto id = p.at("part_id").get<uint64_t>();
      return remote::Answer(ComponentStatusOf(id, componentPart(id)));
    }
    // Without a part_id the call names the component by {namespace, key}.
    // rpc-params: namespace, key
    const auto space = p.at("namespace").get<std::string>();
    const auto key = p.at("key").get<std::string>();
    ui::EnsureParts(state);
    ComponentStatus found;
    found.state = "missing";
    for (const auto& slot : state.parts) {
      auto* part = ui::PartDocById(state, slot.id);
      if (!part || !part->Generator().is_object())
        continue;
      const auto& stamp = part->Generator();
      if (stamp.value("namespace", std::string{}) == space &&
          stamp.value("key", std::string{}) == key) {
        if (found.part_id)
          throw std::runtime_error("duplicate component ownership");
        found = ComponentStatusOf(slot.id, *part);
      }
    }
    return remote::Answer(found);
  }
  if (m == "claim_component") {
    const auto id = p.at("part_id").get<uint64_t>();
    auto& part = componentPart(id);
    const auto expected = p.at("expected_revision");
    if (expected != generated::Revision(part))
      throw ContractError(m, "stale_revision", "/params/expected_revision",
                          generated::Revision(part), expected);
    const auto space = p.at("namespace").get<std::string>();
    const auto key = p.at("key").get<std::string>();
    const auto fingerprint = p.at("fingerprint").get<std::string>();
    if (space.empty() || key.empty() || fingerprint.empty())
      throw std::runtime_error(
          "component namespace, key and fingerprint must be nonempty");
    for (const auto& slot : state.parts) {
      auto* other = ui::PartDocById(state, slot.id);
      if (slot.id != id && other && other->Generator().is_object() &&
          other->Generator().value("namespace", std::string{}) == space &&
          other->Generator().value("key", std::string{}) == key)
        throw std::runtime_error(
            "component key already belongs to another part");
    }
    if (!part.Generator().is_null()) {
      if (part.Generator().value("namespace", std::string{}) != space ||
          part.Generator().value("key", std::string{}) != key ||
          generated::Modified(part))
        throw std::runtime_error("component ownership conflict: cannot claim "
                                 "edited or differently owned output");
      if (part.Generator().value("fingerprint", std::string{}) == fingerprint)
        return remote::Answer(ComponentClaimedOf(id, part));
      throw std::runtime_error(
          "use update_component to change an existing ownership fingerprint");
    }
    const auto stamp = ClaimStamp(space, key, fingerprint, part);
    for (size_t i = 0; i < state.parts.size(); ++i)
      if (state.parts[i].id == id) {
        ui::SetActivePart(state, i);
        break;
      }
    state.commands->Execute(
        std::make_unique<ClaimComponentCommand>(part.Generator(), stamp), part);
    return remote::Answer(ComponentClaimedOf(id, part));
  }
  if (m == "update_component") {
    const auto id = p.at("part_id").get<uint64_t>();
    const auto sourceId = p.at("source_part_id").get<uint64_t>();
    if (sourceId == id)
      throw std::runtime_error("staging source must be a different part");
    auto& part = componentPart(id);
    auto& source = componentPart(sourceId);
    const auto fingerprint = p.at("fingerprint").get<std::string>();
    if (fingerprint.empty())
      throw std::runtime_error("fingerprint must be nonempty");
    if (p.at("expected_revision") != generated::Revision(part) ||
        p.at("source_revision") != generated::Revision(source))
      throw ContractError(m, "stale_revision", "/params",
                          "unchanged source and target revisions", nullptr);
    if (!part.Generator().is_object() || generated::Modified(part))
      throw ContractError(m, "ownership_conflict", "/params/part_id",
                          "unmodified owned output", id);
    for (const auto& [d, docId] :
         {std::pair<const Document*, uint64_t>{&part, id},
          {&source, sourceId}}) {
      // A study stands on the part's faces: it is a simulation's whose
      // subject the part is.
      if (!d->GetAssets().empty() || !d->GetConfigurations().empty() ||
          ui::FindSimulationFor(state, fem::SubjectKind::Part, docId) !=
              SIZE_MAX ||
          d->Rollback() >= 0)
        throw std::runtime_error(
            "component update pilot does not replace assets, configurations, "
            "studies or rollback states");
    }
    if (generated::Recipe(part)["units"] != generated::Recipe(source)["units"])
      throw std::runtime_error(
          "component update requires matching document units");
    std::set<uint64_t> ids;
    for (const auto& f : source.GetFeatures()) {
      if (!ids.insert(f->GetId()).second)
        throw std::runtime_error("staging component has duplicate feature IDs");
      if (const auto* old = part.FindFeatureById(f->GetId());
          old &&
          (old->GetName() != f->GetName() || old->TypeName() != f->TypeName()))
        throw std::runtime_error(
            "feature identity conflict: stage with stable feature keys");
    }
    for (const auto& f : part.GetFeatures())
      if (!ids.contains(f->GetId()))
        throw std::runtime_error(
            "component update pilot cannot retire existing features; keep or "
            "suppress their stable keys");
    if (source.GetBodies().empty())
      throw std::runtime_error("staging component is empty");
    for (const auto& f : source.GetFeatures())
      if (!f->GetError().empty())
        throw std::runtime_error("staging feature failed: " + f->GetError());
    for (const auto& b : source.GetBodies())
      if (!Measure::CheckGeometry(b.shape).valid || b.shape.Volume() <= 0)
        throw std::runtime_error(
            "staging component has invalid or empty geometry");
    // Solve copies of every dependent assembly with the candidate resolver.
    // Missing datums and broken mates fail before any target mutation.
    std::vector<uint64_t> affected;
    // The staged part stands in for every configuration of it: its
    // configured copies do not exist yet, and its active one is what the
    // import changed.
    const assembly::PartResolver others = ui::PartResolverFor(state);
    const auto parts = [&](uint64_t partId,
                           uint64_t configuration) -> const Document* {
      return partId == id ? &source : others(partId, configuration);
    };
    for (const auto& slot : state.parts) {
      const auto* assembly = ui::AssemblyDocById(state, slot.id);
      if (!assembly)
        continue;
      bool depends = false;
      for (const auto& [child, version] :
           assembly::SubtreeVersions(*assembly, ui::PartResolverFor(state),
                                     ui::AssemblyResolverFor(state)))
        depends |= child == id;
      if (!depends)
        continue;
      AssemblyDocument candidate = *assembly;
      // Only the counts are read, so skip naming the mate at fault.
      const auto solved =
          assembly::Solve(candidate, parts, ui::AssemblyResolverFor(state), {},
                          /*diagnose=*/false);
      if (solved.erroredMates || !solved.loopsClosed)
        throw std::runtime_error("staging component breaks mates in assembly " +
                                 slot.name);
      affected.push_back(slot.id);
    }
    auto stamp = part.Generator();
    stamp["fingerprint"] = fingerprint;
    stamp["recipe_hash"] = generated::RecipeHash(source);
    const bool same =
        stamp == part.Generator() &&
        generated::RecipeHash(part) == generated::RecipeHash(source);
    ComponentUpdate out;
    out.action = same ? "reuse" : "update";
    out.part_id = id;
    out.affected_assemblies = affected;
    out.applied = false;
    if (!p.value("apply", false) || same)
      return remote::Answer(out);
    for (size_t i = 0; i < state.parts.size(); ++i)
      if (state.parts[i].id == id) {
        ui::SetActivePart(state, i);
        break;
      }
    const auto preDigest = remote::BodyDigestJson(part);
    if (!state.commands->Execute(
            std::make_unique<generated::UpdateCommand>(part, source, stamp),
            part))
      throw std::runtime_error("component update failed and was rolled back");
    out.applied = true;
    out.revision = ComponentRevisionOf(part);
    SetRegen(out, part, preDigest);
    out.regen->executed = part.LastRegenStats().executed;
    out.regen->cached = part.LastRegenStats().cached;
    bool reused = part.GetBodies().size() == source.GetBodies().size();
    for (size_t i = 0; reused && i < part.GetBodies().size(); ++i)
      reused =
          part.GetBodies()[i].shape.SameGeometryAs(source.GetBodies()[i].shape);
    out.geometry_reused = reused;
    return remote::Answer(out);
  }
  if (m == "new_project") {
    ui::ReplaceDocument(state, std::make_unique<Document>());
    state.parts.clear(); // reset to a single fresh part (A1)
    state.tabFolders.clear();
    state.nextPartId = 1;
    ui::ClearSections(state); // a new project starts uncut
    ui::EnsureParts(state, "Part 1");
    ui::MarkProjectOpened(state, "");
    return remote::Answer(ProjectReopened{});
  }
  if (m == "save_project") {
    // params: {path, message?, force?} — message becomes the git commit
    // subject for directory (.lob) projects (F5); ignored otherwise. `force`
    // saves over a project that changed on disk (F8), which an agent that
    // just did the changing may legitimately want.
    const std::string path = p.at("path").get<std::string>();
    // A project written under any other name is a file nothing opens as one:
    // `--file` and File > Open would both take it for something to import.
    if (!ui::IsProjectPath(path) &&
        !std::filesystem::path(path).extension().empty())
      throw std::runtime_error(
          "'" + path +
          "' is not a project path: save a project as .lob (a folder, "
          "versioned with git), .json (one file), or a folder name with no "
          "extension");
    // Every key read before the file is written: a `message` of the wrong
    // type used to be refused after the save had landed.
    const bool force = p.value("force", false);
    const bool overwriteLossy = p.value("overwrite_lossy", false);
    const std::string message = p.value("message", std::string("save"));
    // Said in the reply when the save goes over what the open lost: the
    // caller asked for it, and the answer still names what is gone.
    const bool losing = ui::SaveWouldLoseDrops(state, path);
    const std::string lost = state.openDrops.Summary(/*lossyOnly=*/true);
    std::string error;
    if (!ui::SaveProject(state, path, &error, force, overwriteLossy)) {
      // A refusal here is the caller's to act on, not the GUI's to ask.
      state.lossySaveBlocked = false;
      throw std::runtime_error(error);
    }
    // Also clears the autosave sidecar and commits git-backed projects.
    // A .dsgn's project went to the .lob beside it, which is now the project.
    ui::MarkProjectSaved(state, path, message);
    SaveProjectAnswer out;
    out.path = state.projectPath;
    if (state.projectPath != path)
      out.migrated_from = path;
    if (losing)
      out.warning = "saved over what the open could not keep, which is "
                    "now gone from " +
                    state.projectPath + ":\n" + lost;
    return remote::Answer(out);
  }
  if (m == "open_project") {
    // autosave_available: a sidecar newer than this file exists (crash
    // recovery). Recovering = open_project on Autosaver::SidecarPath(path);
    // callers see the same signal the GUI recovery modal acts on.
    const std::string path = p.at("path").get<std::string>();
    const bool autosaveAvailable = Autosaver::HasNewerAutosave(path);
    std::string error;
    if (!ui::OpenProject(state, path, &error)) // multi-part aware (A1)
      throw std::runtime_error(error);
    ui::MarkProjectOpened(state, path);
    return remote::Answer(OpenProjectAnswerOf(state, autosaveAvailable));
  }
  // Both are parked by the queue (ProjectImportWait); in the frame only
  // where a call cannot park, as a dispatch made from a test cannot.
  if (m == "import_parts") {
    // rpc-params: path, parts
    auto report = ui::ImportFromProject(state, PartsImportOf(p));
    if (!report)
      throw std::runtime_error(report.error());
    return remote::Answer(ImportPartsAnswerOf(*report));
  }
  if (m == "import_assembly") {
    // rpc-params: path, assembly, prefix, rows
    bool rows = false;
    const ui::ProjectImportRequest request = AssemblyImportOf(p, &rows);
    auto report = ui::ImportFromProject(state, request);
    if (!report)
      throw std::runtime_error(report.error());
    return remote::Answer(ImportAssemblyAnswerOf(*report, rows));
  }
  if (m == "checkpoint_create") {
    // A checkpoint is a NAMED VERSION of the whole project (F6): save, then
    // tag. It used to snapshot `*doc` alone — on a multi-part project that
    // silently left out the assembly, the other parts and the drawings.
    // params: {name}
    const std::string name = p.at("name").get<std::string>();
    std::string error;
    if (ui::CanVersionProject(state)) {
      if (!ui::NameCurrentVersion(state, name, &error))
        throw std::runtime_error(error);
      CheckpointCreated out;
      out.name = name;
      out.ref = GitVault::TagRef(name);
      return remote::Answer(out);
    }
    // No git: fall back to F4's file snapshot, which is part-only — say so
    // rather than pretending the whole project was captured.
    if (!doc)
      throw std::runtime_error("no active part to snapshot (and git, which "
                               "would version the whole project, is missing)");
    if (!Checkpoints::Create(*doc, state.projectPath, name, &error))
      throw std::runtime_error(error);
    CheckpointCreated out;
    out.name = name;
    out.path = Checkpoints::PathOf(state.projectPath, name);
    out.part_only = true;
    return remote::Answer(out);
  }
  if (m == "checkpoint_list") {
    CheckpointList out;
    if (ui::ProjectHasHistory(state)) {
      for (const auto& e : GitVault::Log(state.projectPath, 200))
        if (e.named)
          out.checkpoints.push_back({e.subject,
                                     e.tagRef, // READ, not recomputed (F9 C5)
                                     e.unixTime});
    } else {
      for (const auto& info : Checkpoints::List(state.projectPath))
        out.checkpoints.push_back({info.name, std::nullopt, info.modifiedUnix});
    }
    return remote::Answer(out);
  }
  if (m == "checkpoint_restore") {
    const std::string name = p.at("name").get<std::string>();
    std::string error;
    if (ui::ProjectHasHistory(state)) {
      // The whole project goes back to the tagged version, and the restore
      // is committed on top so history stays linear.
      // The ref may have been disambiguated when someone else had already
      // used this name (F9 C5), so find the one that exists rather than
      // recomputing it from the name.
      std::string ref = GitVault::TagRef(name);
      for (const auto& e : GitVault::Log(state.projectPath, 200)) {
        if (e.named && e.subject == name) {
          ref = e.tagRef;
          break;
        }
      }
      if (ref.empty() || !ui::RestoreVersion(state, ref, name, &error))
        throw std::runtime_error(error.empty() ? "no such version: " + name
                                               : error);
      return remote::Answer(ProjectEdit{}); // reopened: no regen of its own
    }
    const std::string path = Checkpoints::PathOf(state.projectPath, name);
    if (path.empty())
      throw std::runtime_error("no such checkpoint: " + name);
    const auto preDigest = BodyDigestOf(state.document.get());
    // Becomes the live part: a heavy feature builds off the frame.
    const Document::BuildOffFrameScope offFrame;
    auto loaded = DocumentIO::Load(path);
    if (!loaded)
      throw std::runtime_error(loaded.error().empty()
                                   ? "no such checkpoint: " + name
                                   : loaded.error());
    // An older checkpoint's studies move into simulations (AdoptPartFile).
    ui::AdoptPartFile(state, std::move(*loaded));
    ui::FitCameraToDocument(state);
    ui::MarkProjectRecovered(state, state.projectPath);
    ProjectEdit out;
    SetRegen(out, state.document.get(), preDigest);
    return remote::Answer(out);
  }
  if (m == "history_log") {
    // Git history of a directory project (F5). params: {limit?: 20}
    HistoryLog out;
    for (const auto& e : GitVault::Log(state.projectPath, p.value("limit", 20)))
      out.log.push_back({e.hash, e.subject, e.unixTime, e.named});
    return remote::Answer(out);
  }
  if (m == "history_restore") {
    // Put the WHOLE project back to a revision and reopen it; the restore is
    // committed on top, so history stays linear. It used to reload only the
    // active document, which on a multi-part project left the other tabs
    // showing pre-restore geometry.
    // params: {commit} (hash, tag like "cp/v1", or any git rev)
    const std::string commit = p.at("commit").get<std::string>();
    std::string error;
    const auto preDigest = BodyDigestOf(state.document.get());
    if (!ui::RestoreVersion(state, commit, commit, &error))
      throw std::runtime_error(error);
    ProjectEdit out;
    SetRegen(out, state.document.get(), preDigest);
    return remote::Answer(out);
  }
  if (m == "project_changed_on_disk") {
    return remote::Answer(
        ChangedOnDisk{ui::ProjectChangedOnDisk(state), state.projectPath});
  }
  if (m == "autosave_now") {
    // Testing and scripting: the interval is a wall clock, and a test should
    // not sleep for it. Uses its own Autosaver so the app's interval timing
    // is untouched.
    Autosaver immediate(0.001);
    immediate.Prime(0.0);
    const int written = ui::AutosaveProject(state, immediate, 1.0);
    return remote::Answer(AutosaveNow{written});
  }
  if (m == "autosave_status") {
    AutosaveStatus out;
    for (const std::string& rel :
         Autosaver::RecoverableDocuments(state.projectPath))
      out.documents.push_back(rel);
    for (const Autosaver::UnsavedSlot& slot : Autosaver::OrphanUnsavedSlots(
             Autosaver::StateDir(),
             crash::LiveSessionStems(Autosaver::StateDir())))
      out.unsaved_slots.push_back(UnsavedSlotOf(slot));
    out.single_file = Autosaver::HasNewerAutosave(state.projectPath);
    if (const auto& offer = crash::PendingUnsavedOffer())
      out.unsaved_offer = UnsavedSlotOf(offer->slot);
    return remote::Answer(out);
  }
  // --- Variables (moved here from RemoteModeling 2026-08-22) -------------
  //
  // They default to PROJECT scope, so they are not a property of the tab you
  // happen to be on — and living in the modeling module meant exactly that,
  // because HandleModelingRpc takes a Document REFERENCE and so cannot be
  // called at all on an assembly or drawing tab. Setting a project variable
  // from a drawing tab came back "the active document is a drawing, not a
  // part". Here `doc` is a pointer, and the handlers ask for a part only when
  // the scope is "part".
  if (m == "set_units" || m == "get_units") {
    // Units live on the DOCUMENT (core/Units.h), and an assembly tab has no
    // `doc` at all — the BOM's masses are shown there, so the assembly needs
    // its own. Hence the two branches rather than a Document& gate.
    units::System sys;
    if (asmDoc != nullptr)
      sys = asmDoc->Units();
    else if (doc != nullptr)
      sys = doc->Units();
    else
      throw std::runtime_error("no active document");

    if (m == "set_units") {
      // Refuse, don't substitute: a caller who writes "inch" and gets
      // millimetres is wrong in every dimension and looks fine.
      // The keys reach RpcParams through this lambda's argument, so the
      // describe-schema scanner cannot see them at the p.at() call.
      // rpc-params: length, mass, angle
      const auto parse = [&p](const char* key, auto&& from, auto& out,
                              const std::vector<const char*>& accepted) {
        if (!p.contains(key))
          return;
        const std::string v = p.at(key).get<std::string>();
        if (!from(v, out)) {
          std::string list;
          for (const char* a : accepted)
            list += (list.empty() ? "" : ", ") + std::string(a);
          throw std::runtime_error("unknown " + std::string(key) + " unit '" +
                                   v + "' (expected one of: " + list + ")");
        }
      };
      parse("length", units::LengthFromString, sys.length,
            units::LengthNames());
      parse("mass", units::MassFromString, sys.mass, units::MassNames());
      parse("angle", units::AngleFromString, sys.angle, units::AngleNames());
      // One undo step, as any edit (docs/scripting/rpc.md#batch takes it):
      // the assembly's snapshot, or a command on the part's stack. Saved, no
      // version: either moves the save stamp. The same units again are no
      // step.
      if (asmDoc != nullptr)
        ui::SetAssemblyUnits(state, sys);
      else
        state.commands->Execute(std::make_unique<SetUnitsCommand>(sys), *doc);
    }
    UnitsAnswer out;
    out.length = units::ToString(sys.length);
    out.mass = units::ToString(sys.mass);
    out.angle = units::ToString(sys.angle);
    return remote::Answer(out);
  }

  if (m == "set_variable") {
    // Add or redefine a variable; one undoable edit, regenerates every
    // expression-driven field. params: {name, expression, comment?,
    // scope?}. scope defaults to "project" (Phase V: define a driving
    // dimension once, shared by every part); "part" writes the active
    // document's local scope, which shadows a same-named project var.
    // Returns the evaluated value + scope (plus "error" if it didn't evaluate).
    const std::string name = p.at("name").get<std::string>();
    const json& expr = p.at("expression");
    const std::string expression =
        expr.is_string() ? expr.get<std::string>() : expr.dump();
    const std::string scope = p.value("scope", std::string("project"));
    if (scope != "project" && scope != "part")
      throw std::runtime_error("scope must be \"project\" or \"part\"");
    const bool partScope = scope == "part";
    // A PART-scope variable needs a part; a project-scope one does not, and
    // used to be refused on an assembly or drawing tab because the dispatch
    // gate asked before the scope was known.
    if (partScope && doc == nullptr)
      throw std::runtime_error(
          "a part-scope variable needs a part tab; scope \"project\" works "
          "from anywhere");
    // Omitting "comment" preserves an existing one (redefinitions usually
    // only change the expression).
    std::string comment;
    if (p.contains("comment")) {
      comment = p.at("comment").get<std::string>();
    } else {
      const Parameter* prior = partScope
                                   ? doc->FindParameter(name)
                                   : ui::FindProjectParameter(state, name);
      if (prior)
        comment = prior->comment;
    }
    const auto preDigest = BodyDigestOf(doc);
    const size_t tipBefore = doc != nullptr ? doc->TipChainHash() : 0;
    if (partScope) {
      if (!state.commands->Execute(
              std::make_unique<SetVariableCommand>(name, expression, comment),
              *doc))
        throw std::runtime_error("invalid variable name: " + name);
    } else if (!ui::SetProjectVariable(state, name, expression, comment)) {
      throw std::runtime_error("invalid variable name: " + name);
    }
    // A part-scope edit that changed the part moves what the assemblies
    // place (docs/assemblies/README.md#assemblies-follow-their-parts), as a
    // project variable's does; then the links that copy what moved are
    // taken here, the edit being their cause, and answered as
    // `links_updated` (docs/modeling/derived.md#reporting). Not inside a
    // batch, whose regeneration is deferred and whose gate runs before
    // each read.
    // A project variable's edit ran its gate in SyncProjectScope, before
    // solving the assemblies; a part-scope one runs it here, then solves
    // what places the part and what the gate updated, in that order, so no
    // solve reads a copy behind its source.
    NoteLinksTaken(ui::TakeScopeLinkUpdates());
    if (partScope && !doc->InBulkEdit()) {
      const std::vector<ui::LinkUpdate> links =
          ui::RefreshLinks(state, /*notice=*/true, /*follow=*/false);
      std::set<uint64_t> changed;
      for (const ui::LinkUpdate& u : links)
        changed.insert(u.partId);
      if (doc->TipChainHash() != tipBefore)
        changed.insert(state.parts[static_cast<size_t>(state.activePart)].id);
      if (!changed.empty())
        (void)ui::SolveAssembliesPlacing(state, std::move(changed));
      NoteLinksTaken(links);
    }
    const Parameter* param = partScope ? doc->FindParameter(name)
                                       : ui::FindProjectParameter(state, name);
    SetVariableAnswer result;
    result.value = param->value;
    result.scope = scope;
    if (!param->error.empty())
      result.error = param->error;
    // No active part on an assembly or drawing tab: nothing to report.
    SetProjectRegen(state, result, doc, preDigest);
    return remote::Answer(result);
  }
  if (m == "delete_variable") {
    // Refused while referenced, reporting what references it. A project
    // variable's references span every part. params: {name, scope?}. scope
    // auto-detects (project first, then the active part's local) when omitted.
    const std::string name = p.at("name").get<std::string>();
    const auto preDigest = BodyDigestOf(state.document.get());
    const bool haveProject = ui::FindProjectParameter(state, name) != nullptr;
    const bool haveLocal =
        doc != nullptr && doc->FindParameter(name) != nullptr;
    const std::string scope =
        p.value("scope", haveProject || !haveLocal ? "project" : "part");
    // Refused, not read as "project": a typo would delete the other one.
    if (scope != "project" && scope != "part")
      throw std::runtime_error("scope must be \"project\" or \"part\", not \"" +
                               scope + "\"");
    if (scope == "part") {
      if (!haveLocal)
        throw std::runtime_error("no such variable: " + name);
      std::vector<std::string> refs;
      if (!ui::RemovePartVariable(state, *doc, name, &refs)) {
        std::string msg = "variable is referenced by:";
        for (const std::string& r : refs)
          msg += " " + r + ";";
        throw std::runtime_error(msg);
      }
      VariableEdit out;
      SetProjectRegen(state, out, state.document.get(), preDigest);
      return remote::Answer(out);
    }
    if (!haveProject)
      throw std::runtime_error("no such variable: " + name);
    std::vector<std::string> refs;
    if (!ui::RemoveProjectVariable(state, name, &refs)) {
      std::string msg = "variable is referenced by:";
      for (const std::string& r : refs)
        msg += " " + r + ";";
      throw std::runtime_error(msg);
    }
    VariableEdit out;
    SetProjectRegen(state, out, state.document.get(), preDigest);
    return remote::Answer(out);
  }
  if (m == "rename_variable") {
    // Renames + rewrites every referencing expression (a project rename spans
    // all parts). params: {name, new_name, scope?}. scope auto-detects like
    // delete_variable.
    const std::string name = p.at("name").get<std::string>();
    const std::string newName = p.at("new_name").get<std::string>();
    const auto preDigest = BodyDigestOf(state.document.get());
    const bool haveProject = ui::FindProjectParameter(state, name) != nullptr;
    const bool haveLocal =
        doc != nullptr && doc->FindParameter(name) != nullptr;
    const std::string scope =
        p.value("scope", haveProject || !haveLocal ? "project" : "part");
    if (scope != "project" && scope != "part")
      throw std::runtime_error("scope must be \"project\" or \"part\", not \"" +
                               scope + "\"");
    if (scope == "part") {
      if (!ui::RenamePartVariable(state, *doc, name, newName))
        throw std::runtime_error(
            "rename failed: '" + name + "' -> '" + newName +
            "'. Either the source does not exist, the new name is not a "
            "valid identifier, or it is already taken — list_variables "
            "shows what exists in each scope");
      VariableEdit out;
      SetProjectRegen(state, out, state.document.get(), preDigest);
      return remote::Answer(out);
    }
    if (!ui::RenameProjectVariable(state, name, newName))
      throw std::runtime_error(
          "rename failed: '" + name + "' -> '" + newName +
          "'. Either the source does not exist, the new name is not a "
          "valid identifier, or it is already taken — list_variables "
          "shows what exists in each scope");
    VariableEdit out;
    SetProjectRegen(state, out, state.document.get(), preDigest);
    return remote::Answer(out);
  }
  if (m == "set_table") {
    // A project table (docs/variables/README.md#tables). Rows come as
    // {key, values} or {key, <column>: value}; anything else is refused.
    lookuptable::Table t;
    t.name = p.at("name").get<std::string>();
    t.comment = p.value("comment", std::string{});
    // The row's contract refuses a call without `columns`, a list of names.
    for (const json& c : p.at("columns")) {
      if (!c.is_string())
        throw std::runtime_error("set_table: a column name is a string, not " +
                                 c.dump());
      t.columns.push_back(c.get<std::string>());
    }
    // rpc-params: rows
    for (const json& rj : ListParam(p, "rows")) {
      if (!rj.is_object() || !rj.contains("key"))
        throw std::runtime_error(
            "set_table: a row is {key, values: [...]} or {key, <column>: "
            "value, ...}, not " +
            rj.dump());
      std::string why;
      const auto key = lookuptable::KeyFromJson(rj.at("key"), &why);
      if (!key)
        throw std::runtime_error("set_table: " + why);
      lookuptable::Row row;
      row.key = *key;
      const auto number = [&](const json& v, const std::string& where) {
        if (!v.is_number())
          throw std::runtime_error("set_table: row '" + row.key + "', " +
                                   where + " is not a number: " + v.dump());
        return v.get<double>();
      };
      if (rj.contains("values")) {
        if (rj.size() != 2 || !rj.at("values").is_array())
          throw std::runtime_error(
              "set_table: row '" + row.key +
              "' gives `values` as a list, and nothing else beside its key");
        for (const json& v : rj.at("values"))
          row.values.push_back(number(v, "a value"));
      } else {
        for (const auto& [k, v] : rj.items()) {
          if (k == "key")
            continue;
          if (std::find(t.columns.begin(), t.columns.end(), k) ==
              t.columns.end()) {
            std::string cols;
            for (const std::string& c : t.columns)
              cols += (cols.empty() ? "" : ", ") + c;
            throw std::runtime_error("set_table: row '" + row.key +
                                     "' names column '" + k +
                                     "', and the columns are " + cols);
          }
        }
        for (const std::string& c : t.columns) {
          if (!rj.contains(c))
            throw std::runtime_error("set_table: row '" + row.key +
                                     "' has no value for column '" + c + "'");
          row.values.push_back(number(rj.at(c), "column '" + c + "'"));
        }
      }
      t.rows.push_back(std::move(row));
    }
    const auto preDigest = BodyDigestOf(doc);
    if (const std::string why = ui::SetProjectTable(state, t); !why.empty())
      throw std::runtime_error("set_table: " + why);
    SetTableAnswer out;
    out.table = TableOf(t);
    if (doc != nullptr) {
      static_cast<RegenSummary&>(out.regen.emplace()) = RegenSummaryOf(*doc);
      out.digest = DigestOf(preDigest, *doc);
    }
    AddProjectRegen(state, out.regen);
    return remote::Answer(out);
  }
  if (m == "list_tables") {
    if (p.contains("name")) {
      const std::string name = p.at("name").get<std::string>();
      const lookuptable::Table* t =
          lookuptable::Find(state.projectTables, name);
      if (t == nullptr) {
        std::string names;
        for (const lookuptable::Table& x : state.projectTables)
          names += (names.empty() ? "" : ", ") + x.name;
        throw std::runtime_error(
            "no table '" + name + "' - " +
            (names.empty() ? std::string("this project has no tables")
                           : "the tables are " + names));
      }
      return remote::Answer(TableList{{TableOf(*t)}});
    }
    TableList list;
    for (const lookuptable::Table& t : state.projectTables)
      list.tables.push_back(TableOf(t));
    return remote::Answer(list);
  }
  if (m == "delete_table") {
    const auto preDigest = BodyDigestOf(state.document.get());
    if (const std::string why =
            ui::RemoveProjectTable(state, p.at("name").get<std::string>());
        !why.empty())
      throw std::runtime_error("delete_table: " + why);
    VariableEdit out;
    SetProjectRegen(state, out, state.document.get(), preDigest);
    return remote::Answer(out);
  }
  if (m == "list_variables") {
    // Both scopes, each tagged. Project variables first (the default scope),
    // then the active part's local variables. params: none.
    VariableList list;
    const auto emit = [&](const Parameter& param, const char* scope) {
      VariableRow& row = list.variables.emplace_back();
      row.name = param.name;
      row.expression = param.expression;
      row.value = param.value;
      row.scope = scope;
      if (!param.comment.empty())
        row.comment = param.comment;
      if (!param.error.empty())
        row.error = param.error;
    };
    for (const Parameter& param : state.projectParameters)
      emit(param, "project");
    if (state.document)
      for (const Parameter& param : state.document->GetParameters())
        emit(param, "part");
    return remote::Answer(list);
  }

  if (m == "remote_list") {
    RemoteList out;
    for (const auto& r : GitVault::Remotes(state.projectPath))
      out.remotes.push_back({r.name, r.url});
    const auto d = GitVault::AheadBehind(state.projectPath);
    out.upstream = GitVault::Upstream(state.projectPath);
    out.has_upstream = d.hasUpstream;
    out.ahead = d.ahead;
    out.behind = d.behind;
    return remote::Answer(out);
  }
  if (m == "remote_add") {
    std::string error;
    if (!ui::AddProjectRemote(state, p.value("name", "origin"),
                              p.at("url").get<std::string>(), &error))
      throw std::runtime_error(error);
    return remote::Answer(Done{});
  }
  if (m == "remote_remove") {
    std::string error;
    if (!GitVault::RemoveRemote(state.projectPath,
                                p.at("name").get<std::string>(), &error))
      throw std::runtime_error(error);
    return remote::Answer(Done{});
  }
  if (m == "fetch") {
    // Synchronous here on purpose: the RPC has no frame to keep drawing, and
    // a caller that asked for a fetch is waiting for its answer. The worker
    // thread exists for the GUI (ui::SyncJob).
    std::string error;
    if (!GitVault::Fetch(state.projectPath, p.value("remote", "origin"),
                         &error))
      throw std::runtime_error(error);
    const auto d = GitVault::AheadBehind(state.projectPath);
    return remote::Answer(FetchAnswer{d.ahead, d.behind});
  }
  if (m == "pull") {
    const std::string remote = p.value("remote", "origin");
    std::string error;
    if (!GitVault::Fetch(state.projectPath, remote, &error))
      throw std::runtime_error(error);
    const std::string upstream = GitVault::Upstream(state.projectPath);
    if (upstream.empty())
      throw std::runtime_error(
          "this branch does not track a remote yet — push it first");
    const GitVault::MergeStatus status =
        GitVault::Merge(state.projectPath, upstream, &error);
    if (status == GitVault::MergeStatus::Failed)
      throw std::runtime_error(error);
    static constexpr const char* kStatusName[] = {"up_to_date", "fast_forward",
                                                  "merged", "conflicted"};
    std::string openError;
    if (status != GitVault::MergeStatus::Conflicted &&
        status != GitVault::MergeStatus::UpToDate &&
        !ui::ReopenProject(state, &openError)) {
      // A merge git calls clean can still leave a project that does not
      // load — both sides minted the same feature id. That is a conflict to
      // decide, and conflict_list names it; the loader's message alone reads
      // like a corrupt file.
      ui::InvalidateConflicts(state);
      const auto report = ProjectMerge::Scan(state.projectPath);
      if (report.conflicts.empty())
        throw std::runtime_error(openError);
      MergeAnswer out;
      out.status = "conflicted";
      out.conflicts = report.conflicts.size();
      out.needs_decision = report.NeedsDecision();
      out.open_error = openError;
      return remote::Answer(out);
    }
    ui::InvalidateConflicts(state);
    const auto report = ProjectMerge::Scan(state.projectPath);
    MergeAnswer out;
    out.status = kStatusName[static_cast<int>(status)];
    out.conflicts = report.conflicts.size();
    out.needs_decision = report.NeedsDecision();
    return remote::Answer(out);
  }
  if (m == "push") {
    const std::string remote = p.value("remote", "origin");
    const std::string branch = GitVault::CurrentBranch(state.projectPath);
    std::string error;
    const GitVault::PushResult result =
        GitVault::Push(state.projectPath, remote, branch,
                       GitVault::Upstream(state.projectPath).empty(), &error);
    if (result == GitVault::PushResult::Failed)
      throw std::runtime_error(error);
    if (result == GitVault::PushResult::Rejected)
      throw std::runtime_error(error + " — pull, then push again");
    return remote::Answer(PushAnswer{
        result == GitVault::PushResult::UpToDate ? "up_to_date" : "pushed"});
  }
  if (m == "clone_project") {
    const std::string path = p.at("path").get<std::string>();
    std::string error;
    if (!GitVault::Clone(p.at("url").get<std::string>(), path, &error))
      throw std::runtime_error(error);
    if (!ui::OpenProject(state, path, &error))
      throw std::runtime_error(error);
    ui::MarkProjectOpened(state, path);
    CloneAnswer out;
    out.path = path;
    SetRegen(out, state.document.get(), NothingBefore());
    return remote::Answer(out);
  }
  if (m == "branch_list") {
    BranchList out;
    for (const std::string& branch : GitVault::Branches(state.projectPath))
      out.branches.push_back(branch);
    out.current = GitVault::CurrentBranch(state.projectPath);
    return remote::Answer(out);
  }
  if (m == "branch_create") {
    const std::string name = p.at("name").get<std::string>();
    std::string error;
    if (!GitVault::CreateBranch(state.projectPath, name,
                                p.value("switch", true), &error))
      throw std::runtime_error(error);
    BranchAnswer out;
    out.current = GitVault::CurrentBranch(state.projectPath);
    return remote::Answer(out);
  }
  if (m == "branch_switch") {
    const std::string name = p.at("name").get<std::string>();
    std::string error;
    if (!ui::SwitchToBranch(state, name, &error))
      throw std::runtime_error(error);
    BranchAnswer out;
    out.current = GitVault::CurrentBranch(state.projectPath);
    return remote::Answer(out);
  }
  if (m == "branch_merge") {
    const std::string name = p.at("name").get<std::string>();
    std::string mergeError;
    const GitVault::MergeStatus status =
        GitVault::Merge(state.projectPath, name, &mergeError);
    if (status == GitVault::MergeStatus::Failed)
      throw std::runtime_error(mergeError);
    static constexpr const char* kStatusName[] = {"up_to_date", "fast_forward",
                                                  "merged", "conflicted"};
    // Reopen on a clean merge; a conflicted one leaves the tree mid-merge on
    // purpose, for conflict_list to describe.
    if (status != GitVault::MergeStatus::Conflicted &&
        status != GitVault::MergeStatus::UpToDate) {
      std::string error;
      if (!ui::ReopenProject(state, &error))
        throw std::runtime_error(error);
    }
    const auto report = ProjectMerge::Scan(state.projectPath);
    MergeAnswer out;
    out.status = kStatusName[static_cast<int>(status)];
    out.conflicts = report.conflicts.size();
    out.needs_decision = report.NeedsDecision();
    return remote::Answer(out);
  }
  if (m == "conflict_list") {
    const auto report = ProjectMerge::Scan(state.projectPath);
    static constexpr const char* kKindName[] = {
        "item", "order", "duplicate_id", "project", "derived", "other"};
    ConflictList out;
    out.in_merge = report.inMerge;
    out.needs_decision = report.NeedsDecision();
    for (const ProjectMerge::Conflict& c : report.conflicts) {
      ConflictRow& row = out.conflicts.emplace_back();
      row.kind = kKindName[static_cast<int>(c.kind)];
      row.path = c.path;
      row.document = c.document;
      row.document_kind = c.documentKind;
      row.item_kind = c.itemKind;
      row.name = c.name;
      row.id = c.id;
      row.summary = c.summary;
      row.auto_resolvable = c.autoResolvable;
      row.mine_deleted = c.oursDeleted;
      row.theirs_deleted = c.theirsDeleted;
      for (const ProjectMerge::FieldDiff& f : c.fields)
        row.fields.push_back({f.field, f.ours, f.theirs, f.base});
    }
    return remote::Answer(out);
  }
  if (m == "conflict_resolve") {
    const std::string path = p.at("path").get<std::string>();
    const std::string take = p.value("take", "auto");
    const auto report = ProjectMerge::Scan(state.projectPath);
    const ProjectMerge::Conflict* found = nullptr;
    for (const ProjectMerge::Conflict& c : report.conflicts)
      if (c.path == path)
        found = &c;
    if (!found)
      throw std::runtime_error("no conflict at " + path);

    std::string error;
    bool ok = false;
    if (take == "auto") {
      ok = found->kind == ProjectMerge::ConflictKind::DuplicateId
               ? ProjectMerge::RenumberDuplicate(state.projectPath, *found,
                                                 &error)
               : ProjectMerge::AutoResolve(state.projectPath, *found, &error);
    } else if (take == "mine" || take == "theirs") {
      const GitVault::MergeSide side = take == "mine"
                                           ? GitVault::MergeSide::Ours
                                           : GitVault::MergeSide::Theirs;
      const std::string field = p.value("field", "");
      ok = field.empty()
               ? ProjectMerge::TakeSide(state.projectPath, *found, side, &error)
               : ProjectMerge::TakeField(state.projectPath, *found, field, side,
                                         &error);
    } else {
      throw std::runtime_error("take must be mine, theirs or auto");
    }
    if (!ok)
      throw std::runtime_error(error);
    ui::InvalidateConflicts(state);
    const auto after = ProjectMerge::Scan(state.projectPath);
    return remote::Answer(ConflictResolved{size_t(after.NeedsDecision())});
  }
  if (m == "merge_finish") {
    std::string error;
    // The bar is "the project works", so a failure has to say what broke
    // rather than leave a tree that opens to an error tomorrow.
    if (!ui::FinishMerge(state, &error))
      throw std::runtime_error(error + BreakageText(state));
    return remote::Answer(ProjectReopened{});
  }
  if (m == "merge_abort") {
    std::string error;
    if (!ui::AbandonMerge(state, &error))
      throw std::runtime_error(error);
    return remote::Answer(ProjectReopened{});
  }
  if (m == "export_step" || m == "export_stl" || m == "export_brep") {
    // Export the whole document (all bodies) or one body (by index) to
    // STEP / binary STL / native BREP. params:
    // {path, body?: index, stl_deflection_mm? (STL only; `deflection` is
    // refused, naming it: RenamedParams)}
    const std::string path = p.at("path").get<std::string>();
    // Where it goes and what it takes, checked before anything is meshed or
    // written: an empty path, a directory or a missing parent fell through to
    // the writer's "export failed (see log)", and `body: -5` exported every
    // body as if it had been left out (hostile_params_smoke).
    if (std::string why; !DocumentIO::AtomicTargetOk(path, &why))
      throw std::runtime_error(m + ": " + why);
    const int bodyIndex = BodyIndexParam(p);
    // An ASSEMBLY exports every occurrence at its solved placement — the
    // same walk export_visual uses. STEP is the interchange format, and
    // "export the assembly" refusing with "switch to a part tab" made the
    // one document kind a customer actually asks for unexportable except as
    // a mesh (found by the T4 benchmark task, agent-scale plan G6).
    // STEP goes through ui::ExportStep (X4): named, coloured products placed
    // by reference, nested as the assembly is.
    if (m == "export_step") {
      const bool onAssembly = state.assembly && !p.contains("part");
      Document* target = p.contains("part")
                             ? remote::ResolvePartParam(state, p.at("part"))
                             : doc;
      if (!onAssembly && target == nullptr)
        throw std::runtime_error(
            "no part to export: switch to a part tab or pass `part`");
      if (p.contains("pmi") && !p.at("pmi").is_boolean())
        throw std::runtime_error("export_step: pmi is true or false, not " +
                                 p.at("pmi").dump());
      const auto counts = ui::ExportStep(state, onAssembly ? nullptr : target,
                                         bodyIndex, path, p.value("pmi", true));
      if (!counts)
        throw std::runtime_error(counts.error());
      StepExportAnswer out;
      out.path = path;
      out.products = counts->products;
      out.instances = counts->instances;
      // `bodies` for a part, `shapes` for an assembly: the counts each reply
      // has always carried, so a caller reading either keeps working.
      (onAssembly ? out.shapes : out.bodies) = counts->bodies;
      if (counts->facesSplit > 0)
        out.faces_split = counts->facesSplit;
      out.pmi = {.schema = counts->schema,
                 .datums = counts->datums,
                 .dimensions = counts->dimensions,
                 .tolerances = counts->tolerances,
                 .not_written = {}};
      for (const auto& nw : counts->notWritten)
        out.pmi.not_written.push_back({nw.id, nw.why});
      return remote::Answer(out);
    }
    // STL: the one helper File > Export calls too
    // (docs/tolerances/README.md#exporting-a-printed-part). With no
    // `deflection`, a printed part meshes at its print profile's chord
    // deviation; an explicit coarser one is exported as asked and warned.
    // Read in a scope of its own so that only export_stl's row lists it, and
    // the dispatcher refuses it on BREP before anything is written.
    if (m == "export_stl") {
      // rpc-params: body, path, stl_deflection_mm
      // On an assembly tab, every placed body in the assembly's frame
      // (docs/interchange/README.md#an-assembly-as-stl); `body` picks one of
      // a part's.
      if (doc == nullptr && state.assembly == nullptr)
        throw std::runtime_error("export_stl writes a part or an assembly; "
                                 "the active document is neither -- switch "
                                 "to a part or an assembly tab");
      if (doc == nullptr && p.contains("body"))
        throw std::runtime_error(
            "export_stl: `body` picks one of a PART's bodies; on an assembly "
            "every placed body is written -- leave it out, or export the "
            "part from its own tab");
      const std::optional<double> asked =
          DeflectionParam(p, "stl_deflection_mm");
      const auto r = doc != nullptr
                         ? ui::ExportPartStl(*doc, path, bodyIndex, asked)
                         : ui::ExportAssemblyStl(state, path, asked);
      if (!r)
        throw std::runtime_error(r.error());
      ExportStlAnswer out;
      out.path = path;
      out.bodies = r->bodies;
      out.watertight = r->shells.watertight;
      out.shells = r->shells.shells;
      out.free_edges = r->shells.freeEdges;
      out.deflection_mm = r->deflectionMm;
      out.deflection_from = r->deflectionFrom;
      if (r->smallestGapSideMm > 0.0) {
        out.smallest_gap_side_mm = r->smallestGapSideMm;
        out.chord_share = r->chordShare;
      }
      if (!r->warning.empty())
        out.warning = r->warning;
      if (r->meshBodies > 0) {
        out.mesh_bodies = r->meshBodies;
        out.mesh_note = "mesh bodies were written as their own "
                        "triangles, not re-meshed: deflection_mm did not "
                        "apply to them";
      }
      return remote::Answer(out);
    }
    // BREP: the remaining verb, in a scope of its own so that its answer is
    // no other verb's.
    if (m == "export_brep") {
      // The one helper File > Export calls too
      // (docs/interchange/README.md#exporting-stl-and-brep).
      const auto r = ui::ExportPartBrep(*doc, path, bodyIndex);
      if (!r)
        throw std::runtime_error("export_brep: " + r.error());
      BrepExportAnswer out;
      out.path = path;
      out.bodies = r->bodies;
      out.valid = r->valid;
      if (!r->warning.empty())
        out.warning = r->warning;
      return remote::Answer(out);
    }
  }
  if (m == "export_mjcf") {
    // rpc-params: collision, deflection_mm, drivers, floating, path, timestep_s
    // The one helper File > Export calls too
    // (docs/interchange/README.md#exporting-mjcf-and-urdf); every parameter
    // and every refusal before the first file.
    ui::SimExportOptions o = SimOptionsParam(state, m, p);
    if (p.contains("drivers"))
      o.drivers = p.at("drivers").get<std::string>();
    if (p.contains("timestep_s"))
      o.timestepS = p.at("timestep_s").get<double>();
    const std::string path = p.at("path").get<std::string>();
    const auto r = ui::ExportSim(state, ui::SimFormat::Mjcf, o, path);
    if (!r)
      throw std::runtime_error(m + ": " + r.error());
    ExportMjcfAnswer out;
    out.actuators = r->actuators;
    out.bodies = r->bodies;
    out.collision = r->collision;
    out.deflection_mm = r->deflectionMm;
    out.equalities = r->equalities;
    out.joints = r->joints;
    out.mesh_files = r->meshFiles;
    out.meshes_dir = r->meshesDir;
    out.merged = SimMergedRows(*r);
    out.not_mapped = SimNotMappedRows(*r);
    out.path = path;
    out.tendons = r->tendons;
    out.timestep_from = r->timestepFrom;
    out.timestep_s = r->timestepS;
    out.hull_excess = SimHullRows(*r);
    return remote::Answer(out);
  }
  if (m == "export_urdf") {
    // rpc-params: collision, deflection_mm, floating, path
    const ui::SimExportOptions o = SimOptionsParam(state, m, p);
    const std::string path = p.at("path").get<std::string>();
    const auto r = ui::ExportSim(state, ui::SimFormat::Urdf, o, path);
    if (!r)
      throw std::runtime_error(m + ": " + r.error());
    ExportUrdfAnswer out;
    out.collision = r->collision;
    out.deflection_mm = r->deflectionMm;
    out.joints = r->joints;
    out.links = r->bodies;
    out.mesh_files = r->meshFiles;
    out.meshes_dir = r->meshesDir;
    out.merged = SimMergedRows(*r);
    out.not_mapped = SimNotMappedRows(*r);
    out.path = path;
    out.hull_excess = SimHullRows(*r);
    return remote::Answer(out);
  }
  if (m == "export_3mf") {
    // rpc-params: body, deflection_mm, path
    // The one helper File > Export calls too
    // (docs/interchange/README.md#exporting-3mf). Every parameter is checked
    // before anything is meshed or written.
    const std::string path = p.at("path").get<std::string>();
    if (doc == nullptr && state.assembly == nullptr)
      throw std::runtime_error("export_3mf writes a part or an assembly; "
                               "the active document is neither -- switch "
                               "to a part or an assembly tab");
    if (doc == nullptr && p.contains("body"))
      throw std::runtime_error(
          "export_3mf: `body` picks one of a PART's bodies; on an assembly "
          "every placed body is written -- leave it out, or export the "
          "part from its own tab");
    const int bodyIndex = BodyIndexParam(p);
    const std::optional<double> asked = DeflectionParam(p, "deflection_mm");
    const auto r = ui::Export3mf(state, doc, bodyIndex, asked, path);
    if (!r)
      throw std::runtime_error("export_3mf: " + r.error());
    Export3mfAnswer out;
    out.path = path;
    out.objects = r->objects;
    out.meshes = r->meshes;
    out.components = r->components;
    out.items = r->items;
    out.triangles = r->triangles;
    out.materials = r->materials;
    out.deflection_mm = r->deflectionMm;
    out.deflection_from = r->deflectionFrom;
    out.watertight = r->notWatertight.empty();
    out.not_watertight = r->notWatertight;
    if (r->smallestGapSideMm > 0.0) {
      out.smallest_gap_side_mm = r->smallestGapSideMm;
      out.chord_share = r->chordShare;
    }
    if (!r->warning.empty())
      out.warning = r->warning;
    if (r->meshBodies > 0) {
      out.mesh_bodies = r->meshBodies;
      out.mesh_note = "mesh bodies were written as their own triangles, not "
                      "re-meshed: deflection_mm did not apply to them";
    }
    return remote::Answer(out);
  }
  if (m == "export_visual") {
    // Visual-mesh export (interchange X2): glTF (.glb/.gltf), OBJ, or PLY,
    // chosen by the path extension. Works on a part (bodies at identity) OR
    // the active assembly (occurrences at solved placements). Materials carry
    // through (glTF is PBR). params: {path, deflection?: 0.1}
    const std::string path = p.at("path").get<std::string>();
    if (std::string why; !DocumentIO::AtomicTargetOk(path, &why))
      throw std::runtime_error(m + ": " + why);
    // rpc-params: deflection_mm, path
    const double deflection = DeflectionParam(p, "deflection_mm").value_or(0.1);
    const std::vector<MeshExport::Item> items =
        ui::BuildVisualExportItems(state);
    if (items.empty())
      throw std::runtime_error("nothing to export");
    std::string err;
    if (!MeshExport::SaveVisual(path, items, deflection, &err))
      throw std::runtime_error(err);
    // Which tab it wrote: the active one, which a project opens on and an
    // agent may not have chosen (a car exported without its driver, unseen).
    VisualExportAnswer out;
    out.path = path;
    out.items = items.size();
    if (state.activePart >= 0 &&
        state.activePart < static_cast<int>(state.parts.size())) {
      const auto& slot = state.parts[state.activePart];
      out.document = slot.name;
      out.kind = slot.kind == ui::DocKind::Assembly ? "assembly" : "part";
    }
    return remote::Answer(out);
  }
  if (m == "create_folder") {
    const std::string folder = p.at("folder").get<std::string>();
    if (folder.empty())
      throw std::runtime_error("folder must be a non-empty name");
    const bool existed = FolderExists(state, folder);
    {
      const ui::TabLayoutUndo undo(state); // one undo step, none if it existed
      ui::CreateFolder(state, folder);
    }
    return remote::Answer(FolderCreated{folder, !existed, FolderList(state)});
  }
  if (m == "move_to_folder") {
    // "" is the one legal empty folder: it means the top level, which is
    // how a tab gets OUT of a folder without a second verb.
    const std::string folder = p.at("folder").get<std::string>();
    if (!folder.empty())
      RequireFolder(state, folder, "folder");
    // One tab or many: a 100-part STEP import is the case that needs this,
    // and one call per tab would be the whole reason to skip organising it.
    const auto& sel = p.at("part");
    std::vector<nlohmann::json> targets;
    if (sel.is_array())
      targets.assign(sel.begin(), sel.end());
    else
      targets.push_back(sel);
    if (targets.empty())
      throw std::runtime_error("part must name at least one tab");
    // Resolve EVERY tab before moving any: a half-applied move over a typo
    // in the tenth name is a mess to unpick by hand.
    std::vector<size_t> slots;
    for (const json& one : targets)
      slots.push_back(ResolveSlotIndex(state, one));
    FolderMoved out;
    out.folder = folder;
    {
      const ui::TabLayoutUndo undo(state); // every tab moved, one undo step
      for (size_t slot : slots) {
        ui::MoveToFolder(state, slot, folder);
        out.moved.push_back(
            {slot, state.parts[slot].name, state.parts[slot].id});
      }
    }
    out.folders = FolderList(state);
    return remote::Answer(out);
  }
  if (m == "rename_folder") {
    const std::string from = p.at("folder").get<std::string>();
    RequireFolder(state, from, "folder");
    const std::string to = p.at("new_name").get<std::string>();
    if (to.empty())
      throw std::runtime_error("new_name must be a non-empty folder name");
    // Renaming onto an existing folder merges the two. That is the GUI's
    // behavior and a reasonable one, but it is not what "rename" implies —
    // so say which of the two happened.
    const bool merged = to != from && FolderExists(state, to);
    {
      const ui::TabLayoutUndo undo(state);
      ui::RenameFolder(state, from, to);
    }
    return remote::Answer(FolderRenamed{to, from, merged, FolderList(state)});
  }
  if (m == "dissolve_folder") {
    const std::string folder = p.at("folder").get<std::string>();
    RequireFolder(state, folder, "folder");
    FolderDissolved out;
    out.folder = folder;
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].folder == folder)
        out.moved_to_top_level.push_back(
            {i, state.parts[i].name, state.parts[i].id});
    {
      const ui::TabLayoutUndo undo(state);
      ui::DissolveFolder(state, folder);
    }
    out.folders = FolderList(state);
    return remote::Answer(out);
  }
  if (m == "import_step") {
    // Every parameter is checked before anything is read or created: a
    // refused call changes nothing.
    const std::string path = p.at("path").get<std::string>();
    const interchange::ImportFormat format = interchange::FormatOf(path);
    const bool structured = format == interchange::ImportFormat::Step ||
                            format == interchange::ImportFormat::Iges;
    if (format == interchange::ImportFormat::None)
      throw std::runtime_error(
          "path: '" + path + "' is not a file import_step reads (accepted: " +
          interchange::kImportExtensions +
          "; a .dxf or .svg goes into a sketch with import_sketch)");
    if (p.value("as_assembly", false) && !structured)
      throw std::runtime_error("as_assembly: an assembly import reads STEP or "
                               "IGES, which carry product structure");
    interchange::UpAxis up = interchange::UpAxis::Auto;
    if (p.contains("up_axis") && (!p.at("up_axis").is_string() ||
                                  !interchange::UpAxisFromString(
                                      p.at("up_axis").get<std::string>(), up)))
      throw std::runtime_error("up_axis: unknown " + p.at("up_axis").dump() +
                               ". Accepted: " + interchange::AcceptedUpAxes());
    double turnDeg = 0.0;
    if (p.contains("turn_deg")) {
      if (!p.at("turn_deg").is_number() ||
          !std::isfinite(p.at("turn_deg").get<double>()))
        throw std::runtime_error("turn_deg: a number of degrees about world "
                                 "Z");
      turnDeg = p.at("turn_deg").get<double>();
    }
    units::Length unit = units::Length::Millimetre;
    if (p.contains("units")) {
      if (!interchange::TakesUnits(format))
        throw std::runtime_error("units: '" + path + "' is " +
                                 interchange::DeclaredUnit(format) +
                                 " — `units` is for STL, OBJ, PLY and BREP");
      const std::string u = p.at("units").get<std::string>();
      if (!units::LengthFromString(u, unit)) {
        std::string accepted;
        for (const char* n : units::LengthNames())
          accepted += (accepted.empty() ? "" : ", ") + std::string(n);
        throw std::runtime_error("unknown units '" + u +
                                 "'. Accepted: " + accepted);
      }
    }
    std::optional<mesh::Representation> representation;
    if (p.contains("representation")) {
      const json& r = p.at("representation");
      representation =
          r.is_string() ? mesh::RepresentationFromString(r.get<std::string>())
                        : std::nullopt;
      if (!representation)
        throw std::runtime_error(
            "representation: unknown " + r.dump() +
            ". Accepted: " + mesh::AcceptedRepresentations());
      if (!ImportFeature::IsMesh(path))
        throw std::runtime_error("representation: '" + path +
                                 "' is not a mesh; it is for STL, OBJ, PLY "
                                 "and glTF");
    }
    const mesh::Representation resolved =
        ui::ResolveRepresentation(state, path, representation);
    int minSides = mesh::kDefaultMinSides;
    if (p.contains("min_sides")) {
      minSides = IntParam(p.at("min_sides"), "min_sides", mesh::kMinSidesLowest,
                          mesh::kMinSidesHighest);
      if (resolved != mesh::Representation::Recognize &&
          resolved != mesh::Representation::Auto)
        throw std::runtime_error(
            std::string("min_sides: it is for representation: recognize or "
                        "auto, and this import is ") +
            mesh::ToString(resolved));
    }
    importplace::Placement placement;
    if (p.contains("placement")) {
      // A placement's texts are the feature's, bound with modify_feature;
      // import_step places by numbers, and a text here would be dropped.
      const json& pl = p.at("placement");
      for (const char* k : {"translate_mm_expr", "rotate_deg_expr"})
        if (pl.is_object() && pl.contains(k))
          throw std::runtime_error(
              std::string("import_step: placement ") + k +
              " is the Import feature's (modify_feature binds it); "
              "import_step takes numbers");
      importplace::ReadPlacement(pl, placement, "import_step");
    }
    if (p.contains("scale"))
      importplace::ReadScale(p.at("scale"), placement, "import_step");
    if (p.value("as_assembly", false) && !placement.IsIdentity())
      throw std::runtime_error(
          "placement and scale: an Import feature's; an assembly import "
          "places each part as an occurrence (move those instead)");
    const bool asAssembly = p.value("as_assembly", false);
    const bool allowLarge = p.value("allow_large_mesh", false);
    const bool keepOrigin = p.value("keep_origin", false);
    // Counted before anything is built: past the limit, refused naming what
    // it would cost (docs/interchange/README.md#what-a-mesh-costs).
    const std::optional<interchange::MeshCost> mesh =
        interchange::MeshImportCost(path);
    // A mesh to be recognised off the frame sews nothing, so the sewing
    // law does not price it: the job refuses it only if it falls back to
    // facets past the limit.
    const bool recognisedOffFrame = g_offFrameImport != nullptr &&
                                    resolved == mesh::Representation::Recognize;
    // A mesh body sews nothing either: `mesh` and `auto` answer to the
    // mesh body's own limit, which the read checks
    // (docs/interchange/README.md#mesh-bodies).
    const bool meshBody = resolved == mesh::Representation::Mesh ||
                          resolved == mesh::Representation::Auto;
    if (mesh && mesh->overLimit && !allowLarge && !recognisedOffFrame &&
        !meshBody)
      throw std::runtime_error(interchange::LargeMeshRefusal(
          path, *mesh, "`allow_large_mesh: true`"));
    if (g_offFrameImport != nullptr) {
      // Off the frame: the job reads the file, the wait answers.
      ui::ImportRequest request;
      request.path = path;
      request.mode = asAssembly ? ui::ImportRequest::Mode::Assembly
                                : ui::ImportRequest::Mode::Feature;
      request.unit = unit;
      request.keepOrigin = keepOrigin;
      request.up = up;
      request.turnDeg = turnDeg;
      request.representation = representation;
      request.minSides = minSides;
      request.placement = placement;
      request.allowLargeMesh = allowLarge;
      request.overrideName = "`allow_large_mesh: true`";
      // The import is the document's, not the caller's: a client that
      // goes away (a timeout, an exit) does not cancel it, so it lands
      // whole, as its timeout told the caller ("do not send it again").
      // Only its answer is dropped (docs/ui/long-operations.md#import).
      request.owner = 0;
      std::string error;
      if (!ui::StartImport(state, request, &error, &g_offFrameImport->job))
        throw std::runtime_error("import_step: " + error);
      g_offFrameImport->job->beforeLanding =
          [before = g_offFrameImport->before](const Document& part) {
            before->bodies = part.GetBodies().size();
            before->digest = BodyDigestJson(part);
          };
      // Parked: the answer is the job's when it lands (ImportWait).
      return remote::Answer(ImportStepAnswer{});
    }
    if (asAssembly) {
      // Product structure → part tabs + an assembly (interchange I2).
      const size_t tabsBefore = state.parts.size();
      std::string error;
      interchange::UpDecision decided;
      std::string warning;
      if (!ui::ImportStepAsAssembly(state, path, &error, up, turnDeg, &decided,
                                    &warning)) {
        throw std::runtime_error(error);
      }
      std::vector<uint64_t> made; // synchronous: every tab past the count
      for (size_t i = tabsBefore; i < state.parts.size(); i++)
        made.push_back(state.parts[i].id);
      return remote::Answer(ImportAssemblyReply(state, made, decided, warning));
    }
    const size_t before = doc->GetBodies().size();
    const auto preDigest = BodyDigestJson(*doc);
    std::string error;
    if (!ui::ImportAsFeature(state, path, nullptr, &error, unit, keepOrigin, up,
                             turnDeg, representation, minSides, placement))
      throw std::runtime_error(error);
    return remote::Answer(ImportFeatureReply(*doc, before, preDigest, mesh));
  }
  return std::nullopt;
}

} // namespace remote
