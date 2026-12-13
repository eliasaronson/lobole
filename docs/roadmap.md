# Roadmap

What Loböle does not do yet, grouped by what it unblocks and ordered within
each group by what a real part needs first. Each item is absent from the code
as it stands; how the built parts work is in the area READMEs
([README.md](README.md)). A plan for an item goes in `docs/plans/` before
work starts.

## What the program is for

An open-source parametric CAD application with five goals that set it apart:

1. **Checkpoints** — named points in a model's history that can be inspected,
   rolled back to and branched from.
2. **Variables and expressions** — dimensions defined as expressions over
   parameters.
3. **Scripting** — an API that can do everything the GUI can.
4. **Git-based versioning** — models in a diffable, mergeable text format.
5. **The same interface for people and agents** — an AI assistant uses the
   same command layer, document format and feedback as a person.

All five rest on one design: a headless core with a serializable
command/document layer, of which the GUI is one client
([architecture.md](architecture.md)).

## 1. What a shop needs from a drawing

A drawing today has projected, section and detail views, driven
dimensions, callouts, notes, a parts list with balloons, datum features and
feature control frames, a title block and SVG/PDF export
([drawings](drawings/README.md)). Missing, in the order a shop asks for
them:

- **More view kinds:** broken, crop, offset- and half-section views; a
  section plane off the seven orientations; a detail boundary other than a
  circle.
- **Title-block fields** for finish and a structured general tolerance
  (`TitleBlock` holds project, document, material, scale, author, date and
  free-text notes), and a revision block.
- **Multi-sheet drawings** (a drawing document has one sheet).
- **Symbols:** surface finish and welds; datum targets, composite frames,
  projected zones and datum modifiers (datum features and single frames
  exist).
- Balloons laid out round several views as one problem (each view's ring
  is placed in turn).
- **DXF export of a drawing** (`export_drawing` writes SVG and PDF; DXF exists
  only for a sheet-metal flat pattern).
- Exploded views on a drawing.

## 2. Making what the modeller designs

- **Threads:** a modelled groove cut to its class rather than the basic
  profile; modelled threads on generated fasteners; inch fasteners beyond
  socket head cap screws (nuts, washers, hex heads, UNF) and deriving one
  from its hole ([holes and threads](modeling/holes-and-threads.md),
  [parts](parts/README.md)).
- **CAM for holes:** canned drilling cycles (pecking is expanded into plain
  moves); tapping (G84) for a machine with a spindle encoder (threads are
  milled today, [thread mill](cam/operations.md#thread-mill)); multi-tooth
  thread mills.
- **Distance tolerances between walls** in CAM: a floor or shoulder is cut
  to its band ([tolerance bands](cam/operations.md#tolerance-bands)), a
  slot's width between two walls as modelled.
- **Workholding follow-ons:** generated vises and toe clamps, the spindle nose
  as a collision body, and holding the
  part down on 3D operations (tabs are profile-only).
- **Other processes:** lathe turning (4th-axis milling of a turned part
  exists, [rotary](cam/rotary.md)); laser, plasma and waterjet posts (the
  posts are milling dialects); nesting sheet blanks.
- **Driving an installed slicer.** Print time, filament and the slicer's
  own warnings belong to the slicer, and Loböle is not one: `export_print_job`
  writes the job, and a generator that needs those numbers runs the Bambu
  CLI itself and reads `result.json`. A call that hands the job to the
  slicer the user has installed (Bambu Studio, Orca, PrusaSlicer, through
  their command lines) and returns what it reports would make that one
  step, without estimating anything ourselves.
- **Procurement data:** a material has a grade (alloy and temper), density
  and FEM constants but no cost, stock form or finish, and a BOM row has a
  standard and a designation but no price, supplier, part number or lead
  time.
- **Modelling a vehicle asked for:** a shell on a
  filleted loft (OpenCASCADE's offset fails there); lettering, raised or
  cut; SLS and SLA print processes.
- **A holder for a scanned object, made and tried.** Each step exists
  ([mesh bodies](interchange/README.md#mesh-bodies),
  [Cradle](modeling/README.md#cradle)); nothing has run them as one job.
  - A generator, `generators/scan_cradle/` (output in
    `scratch/scan_cradle/`), on the RPC surface alone: import a scan; align
    it (floor, then scale by a measured distance); sketch the stand's
    outline from a section; extrude the blank and add B-Rep fillets and
    screw bosses; cradle it at the print process's clearance; subtract the
    screw holes as a mesh Boolean; `check_print`, then `export_print_job`.
  - The object is a hand tool (a cordless drill or pliers) scanned with a
    phone, for a printed wall holder: its grip and trigger undercut test the
    cradle's pull direction, since the tool must lift out along `direction`
    with the undercut present. Where that scan is not available, a CC0 scan
    from the Smithsonian Open Access 3D collection stands in, fetched by the
    generator with its URL and licence on the generator's page (each file's
    licence checked).
  - The printed holder tried on the real tool, the only test of the
    clearance that means anything; the generator's page records the fit.
  - The [action matrix](modeling/README.md#action-matrix) run with a mesh
    body in the part, and with a Cradle's result in it: that is how a B-Rep
    consumer `MeshBodyRefusal` misses is found. `tools/fuzz.py run
    --mesh-body` does it for random designs only
    ([random designs](modeling/README.md#random-designs)).

## 3. Assemblies and cross-part design

- **Assembly-level features:** a cut made in the assembly that goes through
  several parts. Regeneration never crosses a document boundary, and the
  `Derived` feature pulls geometry *into* a part; this case pushes a cut *out*
  to several, and needs its own design.
- **Cross-part linked sketch copies.** A linked copy follows a sketch in the
  same part; across parts it falls back to a plain paste.
- **Mesh bodies in an assembly's checks.** A
  [mesh body](interchange/README.md#mesh-bodies) in an assembly is drawn,
  picked and measured, and mates reach it through the datums fitted to it;
  clashes, the contact sweep and motion studies there still read B-Rep
  shapes only.
- **Other designed overlaps.** The contact checks relieve an engaged
  thread, a retaining ring's grip, a press fit whose size bands allow it
  and a snap hook's nose
  ([designed overlaps](inspect/README.md#designed-overlaps)); any other
  overlap meant by design (a crush rib, a press fit on faces with no size
  tolerance) reads as a clash, and so does a snap hook in
  `check_insertion`, which reads sections along a slide.
- **Welds beyond a fillet and a butt.** A weld joint states its form
  (fillet or square butt), throat, length and sides, and a drawing writes it
  as an ISO 2553 note ([weld notes](drawings/README.md#weld-notes)); V, U,
  J, plug and spot welds, a weld table, a weld's strength from its size,
  and notes on welds inside a placed sub-assembly are not there.
- **Fasteners:** a nut's own property class (ISO 898-2) and inch
  classes (SAE J429), which a load check reads as unchecked today
  ([what a bolt carries](parts/README.md#what-a-bolt-carries)); fatigue
  of a bolt under a varying load (VDI 2230's alternating stress);
  Phillips drives; a countersunk screw in a plain bore (refused today);
  inserts, rivets, dowel pins and spring washers.
- **Relations with two inputs:** a relation reads one mate; a delivery valve
  whose timing follows both the camshaft and the rack cannot be expressed.
- **Springs** that stretch between two occurrences and follow the motion.
- **Contact beyond a disc cam.** The `contact` relation solves a follower
  from a cam's shape in the planar case only, with the cam's axle and the
  follower's guide rigid to each other: a barrel or face cam, a follower
  driven by another follower, and a roller that spins on its own pin are
  not built ([relations.md](assemblies/relations.md#contact)).
- **The space a moving part sweeps, as geometry.** A motion study says
  whether two parts clash at each sample; designing a part to clear a
  housing over a whole stroke needs the region the housing leaves free in
  the moving part's own frame (the intersection over the stroke), as a solid
  or a section to sketch inside. A generator today samples the poses and
  intersects the polygons itself.
- **Undo for project-level edits.** Units, tube rules, the rollback marker,
  part renames and the folder verbs change the document with no undo step,
  so none of them can be undone, in the GUI or over RPC. A batch
  refuses them for that reason
  ([rpc.md](scripting/rpc.md#a-refused-call-changes-nothing)); giving each a
  command would let a batch take them too.

- **Queries across an assembly:** a "near"
  neighbourhood query, and the nearest pair over a motion; a clash's
  penetration depth (an exact clearance on an overlap reads none); a
  `contact` per body; leaf pairs for a named pair of sub-assemblies.
- **Placement and structure:** a part riding on an occurrence inside a
  flexible placement; compound planets in `epicyclic`; parts from another
  project; nested tab folders (the tab bar and the format); a reference
  occurrence left out of the BOM; a quantity per sourced part.
- **Routes:** the car's hoses and loom clipped from the clip-site search
  ([plans/route-clip-sites.md](plans/route-clip-sites.md)); clearance between
  routes, which do not avoid each other, waits on deciding what a route
  must clear ([routing](assemblies/routing.md)).
- **Frame joins:** a bare pipe end joins only the nearest path, and a
  shallow cope misses its node in `check_frame`; each needs the joint model
  reworked.

## 4. Analysis

- **FEM:** hardening curves for the metals other than steel (large
  deformation, snap-through, contact and plasticity are built on CalculiX:
  [nonlinear static](simulation/README.md#nonlinear-static),
  [plasticity](simulation/README.md#plasticity)).
- **Buckling on a topology result:** a buckling study whose shape comes from
  a topology study (`shape_from`, as a static study's can), so an optimised
  shape's slender struts are checked. Buckling as a constraint inside the
  optimiser is a larger step: spurious modes in near-void elements, repeated
  eigenvalues and an adjoint per mode. Sized only if the check-and-rerun loop
  proves too blunt.
- **A topology result as a part.**
  - First, the smoothed result as a
    [mesh body](interchange/README.md#mesh-bodies): `topo_to_body` imports
    it as `facets` today.
  - Then a hybrid: the organic bulk unioned with the original part's exact
    keep faces (bores, bolt faces, mating surfaces), so it prints, bolts on
    and can be studied again. Netgen meshing a closed triangle surface for
    that study is measured first, on a real result.
  - A truly parametric rebuild (a strut skeleton as editable sweeps) is the
    far end, for machining and hand-editing.
- **Tolerances:** an inferred stack-up chain (`stack_up` sums a chain the
  caller states), and general-tolerance tables (ISO 2768).
- **Shell studies, further** ([shell studies](simulation/README.md#shell-studies)):
  a sandwich's core shear, a CalculiX `S3` cross-check, a Shell tool in
  the simulation toolbar, point loads and the convergence check on a shell
  are planned ([plans/shell-elements.md](plans/shell-elements.md));
  laminates, zones of different walls and a shell tied to a solid body are
  built; a wall joined inside another's face and shell and solid elements
  in one body are not.
- **Beam studies, further** ([beam studies](simulation/README.md#beam-studies)):
  the result drawn on the tubes, the panel's model combo and tube picks,
  and CalculiX `B32R` as a cross-check are built; modal and buckling on
  beams, a bent tube's flexibility (Karman) and thinning, and the panel's
  pinned, moment and couple tools are not.

- **Mate reactions, further** ([mate reactions](assemblies/README.md#mate-reactions)):
  reaction cases, the study load and requirement read from them and the
  beam study's spread load are built; the FS car still types its loads in
  by hand (generators/fs_ev's `corner_loads`, `joint_loads`,
  `mount_loads` and `bolt_group` are to become reaction cases,
  `load_cases_from_reactions`, `mate_reaction` requirements and `spread`
  loads, [plans/linkage-reactions.md](plans/linkage-reactions.md));
  reactions inside a flexible placement, through a cam or a
  contact relation, and a gear mesh's separating force on its bearings are
  not.

- **Studies, smaller:** bolt preload as a load on a study (a bolt check
  reads a study's interface forces and changes none); peak filters at re-entrant corners;
  beam studies with several materials; a live residual in `study_status`;
  `mesh_study` on an assembly study with no loads.

## 5. Interchange

- **PMI in STEP** (AP242 GD&T and tolerances); tolerances stay in the app.
- **IGES export**, and **3MF** import and a
  general 3MF export (a print job is written as
  one, [print jobs](tolerances/README.md#print-jobs)).
- **Healing a STEP only when it needs it.** OpenCASCADE's read-time
  repair (`ShapeProcess`) runs on every import and is most of a large file's
  read time (about 0.6 s of 1.5 s on a 4.3 MB module). Running it only when a
  validity check of the raw shapes fails could cut that, if the check is much
  cheaper than the repair; that needs measuring first.

## 6. The agent interface

- **Typed contracts for the rest of the request surface.** Every RPC answer
  is struct-backed (`remote::Returns<T>()`), enforced server-side and typed in
  `python/lobole/rpc.py`, and the most-used methods also have typed request
  rows — validated before the handler, published as `request_schema`, typed
  in the SDK stubs — with a revision guard on part writes
  ([scripting/rpc.md](scripting/rpc.md#typed-contracts)). The other rows'
  `params`, CAM's among them, still name keys only, so their wrong request
  types are caught inside the handler; and the revision guard covers the
  active part's writes, not an assembly's or a job's.
- Putting the current selection into an agent's context unasked: the
  workflow prompt has the agent read `get_state`'s `selection` before it
  acts on "this" ([mcp.md](scripting/mcp.md#the-workflow-prompt)).
- `design_sweep` with no `variables`: every variable at a default spread
  about its value, so a part's fragile parameters show without ranges stated
  first ([design sweep](requirements/README.md#design-sweep)).
- Benchmark tasks graded on relations (gears, racks, cams); mechanisms are
  graded only on their mates and a motion answer.
- **Benchmark tasks that edit an existing part.** Every task builds from
  nothing, so nothing measures whether an agent reads a part it did not build
  correctly. If those tasks show it misreads them, a read-only
  `describe_document` follows: the part as a short outline (its variables,
  one line per feature saying what it does, references by intent such as
  "the top face of Block"), with no promise that it reruns.
- **The prompt and the design sweep.** The prompt does not mention
  `expression` requirements or `design_sweep`. Adding them changes what the
  benchmark measures, so it waits on the benchmark.

## 7. Platform and presentation

- An **MSAA setting** (the sample count is chosen automatically, capped at
  4x, and is baked into every pipeline).
- **Real-time hybrid ray tracing** in the viewport; ray tracing is the offline
  `render_still` path today. The device and renderers are one owner table
  now (`app/GpuOwners.cpp`); it needs a TLAS kept current across edits.
- Shaded fill of sketch regions.
- Glass in the viewport: a per-body transmission override, and panes sorted
  back to front.
- **Packaging:** rpm, a signed and notarised macOS app (it ships ad-hoc
  signed: [macOS](packaging/README.md#signing-and-notarisation)), Windows
  signing and Netgen, and a Flathub submission for the existing Flatpak.

- **Speed at size**, each waiting on a profile: an exact clearance over
  420 cells, a Boolean's geometry check on a hollow wing, `open_project`'s
  variance, `new_project` keeping memory, and two hangs not yet reproduced
  ([performance](performance/README.md)).

## 8. Code structure

Split what the next feature extends, not as a standalone sweep:

- `HandleSketchViewport` (`ui/SketchInteraction.cpp`) is one ~850-line
  function. It is a pipeline, not a switch over tools, so it splits by phase
  (plane pick, escape ladder, snap inference, dimension-pill gate, per-tool
  handling, click) — one phase per commit, with the shuffled GUI suite between
  each, because its ordering is load-bearing and it has no headless coverage.
- The per-tool state structs inside `ui/AppState.h` (sketch edit, measure,
  simulation, gizmo drag, …) could move beside the actions that own them.
- `app/main.cpp` still holds the window, the frame loop and the captures in
  one file with no unit tests (the device is `app/GpuOwners.cpp`'s); split
  it on its own, against the pixel gate.
- `tests/rpc_gate_smoke.py` still regex-parses handler bodies; it could read
  the `MethodDoc` flags alone.
- `collide::Mesh` (`core/MeshCollide`, [mesh mode](inspect/README.md#mesh-mode))
  keeps an AABB tree of its own beside `mesh::Bvh` and decides containment
  by ray parity, which is wrong for an open mesh; as a user of `mesh::Bvh`
  it would share the tree and take the winding number's answer.

## Not planned

- NURBS surface modelling (boundary, fill, sew, thicken).
- **An interpreter inside regeneration.** It would bring a sandbox, a
  pinned runtime version and a determinism gate of its own. Feature types
  are a compiled table (`kFeatureTypes`); a composite that recurs is a
  [feature template](modeling/templates.md), which is data, and logic that
  computes geometry runs outside the app as a generator
  (`generators/gear.py`).
- **Exporting a part's history as a replayable script.** The document is
  already its history, and it rebuilds from it; a session replays with
  `lobole.replay`; a part meant to be code is a generator. A script that
  reran would have to translate every feature type and turn history names
  back into intent, and rerunning it would renumber every element that
  assemblies, drawings and jobs point at. What an agent would gain from it,
  reading a part, is the outline above.
- From the comparison with SolidCraft, deliberately not copied: a FreeCAD
  oracle (it shares OpenCASCADE, so it agrees with our kernel's mistakes),
  mutation testing of the code, heuristics that nudge a failing boolean,
  contributor and merge-queue machinery, i18n, themes and a web build, and a
  per-launch token on the control port.
