# Known bugs

Defects present in the code now. Each entry gives the symptom, the cause (or
what is known of it), where it lives, and the likely fix. Delete an entry in
the commit that fixes it, with a regression test. Missing features are not
bugs: they go in [roadmap.md](roadmap.md) or the area README's "does not do
yet".

Entries are grouped by area. Add a new one under its area's heading, creating
the heading if it is not here yet.

## Inspection

### A loose plane on a round offers a sphere on macOS

A plane asked of a scanned round, at three times the scan's own tolerance
(0.6 mm on the boss fixture of `tests/test_mesh_fit_scan.cpp`, "A concave
round between two faces is the generated torus"), is refused on every
platform as a strip along the crown of a round. What the refusal then offers
differs: the round's torus (R11.35, tube 3.44) from the Linux build, a sphere
of R262 from the macOS one, whose strip also turns 65.3 degrees where Linux's
turns 63.4. The fixture is the same to the printed digits, so the grown
region differs in its last triangles, by fused multiply-adds on arm64 or by a
container's order; neither has been looked for. At the scan's own tolerance
both name the torus, and that is what the test holds on macOS.

What would fix it: finding which comparison in `mesh::GrowFrom` turns on the
last digit, on a Mac, and a ranking of the offered surfaces that a 65 degree
strip cannot give to a sphere of R262.

## Modeling

### Sheet metal: 6061-T6's bend radius is unsourced

- **Symptom:** a sheet of `aluminum_6061_t6` bends at 1.5 t by default and
  takes the 0.41/0.46/0.50 K bands, numbers the table carried for the
  generic aluminium row before it left the library (a 5052-class sheet).
  6061-T6 cracks sooner than 5052 at a tight radius, and its minimum grows
  with thickness, so the default may be too tight for a thick 6061-T6
  sheet.
- **Cause:** the generic row's sheet data moved to the only aluminium sheet
  grade the library has; no 6061-T6 bend table is cited.
- **Where:** `MinRadiusMultiple` and `BandsFor` in `src/core/SheetMetal.cpp`.
- **Likely fix:** cite a 6061-T6 bend-radius table by thickness (the
  Aluminum Association's), or add a 5052-H32 row with cited data and move
  the sheet table to it.

### Two Shells of the clamp's screw are refused on every draw

- **Symptom:** on the toolmaker's clamp's M3 retaining screw
  (`generator/toolmakers_clamp`), the Shell tool's 0.05 mm wall opening
  `12/g1;M12` or `9/cap1;M12[12/g3;M12]` fails "shell failed (wall too
  thick for the geometry?)", on every copy and in every process. Before
  `occt-offset-arc-bind-order.patch` both built on about a third of 100
  draws, and the action matrix's baseline had them as passes; it now has
  them as fails.
- **Cause:** the patch fixes the order the arc-join offset registers its
  offset faces in, which used to follow shape addresses; whether the
  intersections after it succeed on this body depends on that order, and
  the order now fixed is one where they fail. Upstream's OCCT#1600 reports
  the same of one input (a fuse of two boxes), and that reversing the order
  built it.
- **Where:** `BRepOffset_MakeOffset` (`nix/patches/occt-offset-arc-bind-order.patch`);
  `ShellFeature::Execute` (`src/core/features/ShellFeature.cpp`), which now
  draws once on a kernel carrying the patch.
- **Kept as it is:** the same refusal every time is better than a coin
  toss, and a second fixed order (the reverse of the binding order) would
  cost a second build of every honest refusal. The fix belongs upstream, in
  the offset's intersections, not in the order.

### A blend along a curved edge is off its rolling-ball volume

- **Symptom:** a Fillet or Chamfer whose edge is an intersection curve or
  ends on a curved face measures up to 6e-4 off the closed form the case
  derives, where one along a straight or circular edge agrees to 1e-9: the
  rim of a tube bent through an arc (5e-5), a plane cutting a cylinder or
  a cone obliquely (2e-5, 4e-6), a round laid over a hole (3e-4), a tray's
  floor and three of its corners (1e-4), a chamfer where a pipe meets a
  plate (6e-4), a tapered extrude of arcs meeting at corners (one face
  more).
- **Cause:** not established case by case, and not the measure:
  [the face-by-face integrator](inspect/README.md#the-face-by-face-integrator),
  which checks every face the fixed Gauss rule can get wrong, moves none of
  these cases by more than 1e-8 of its volume (the pipe chamfer 40264.4913,
  the round over a hole 7582.6448, the tray 145524.7077, the bent tube's
  rim 131361.8716). OpenCASCADE's blend surface on
  such an edge is an approximation to its own tolerance, and where rounds
  meet at a corner it builds a patch of its own; neither is the rolling
  ball's envelope.
- **Where:** `src/core/features/FilletFeature.cpp`;
  `ExtrudeFeature::TaperPrism` for the tapered extrude.
- **Likely fix:** per case: tighten the blend's approximation tolerance
  where that closes the gap, and write down where the corner patch differs
  by construction.
- **Cases:** `solidcraft/fillets/1213-round-end-circle-of-bent-tube`,
  `cov-fillet-exact-oblique-plane-cylinder-rim-r2`,
  `cov-fillet-exact-oblique-plane-cone-rim-r1-5`,
  `324-fillet-over-hole-overlap`,
  `324-fillet-over-hole-cut-by-overlong-cylinder`,
  `1008-fillet-tray-floor-and-three-of-four-corners`,
  `cov-fillet-section-chamfer-pipe-on-plate-2`,
  `solidcraft/booleans/2810-taper-extrude-arcs-meeting-at-corners`,
  `solidcore/fillets/round-slot-back-wall-across-a-rounded-groove-r0-9`
  (3e-8 of 7931.9, a round along a tangent chain over a groove's round),
  `solidcraft/threads/3368-faceted-prism-with-bore-and-cross-hole` (8e-5,
  a faceted prism with a bore: no blend, kept here until it is looked at).

### A round runs on across a crease of a few degrees, and says so

- **Symptom:** a Fillet of one edge also rounds the edge beyond a crease
  of up to about five degrees, which nobody picked. A block whose bottom
  turns up 3° at x = 0.8, its bottom side edge's long piece rounded R2.6,
  comes back with both pieces round: 459.17945 mm³ where the short piece
  left sharp gives 459.94891. The feature warns, naming the crease, its
  angle and the edge it ran on to.
- **Cause:** OpenCASCADE's blend builder adds an edge's tangent chain, and
  it reads a crease under 0.1 rad as tangent; it has no way to stop the
  chain at a vertex. The run past a crease sharper than its own 1e-2 rad
  is reported, not refused
  ([a blend that runs on past a crease says so](modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so)).
- **Where:** `AddBlendEdges` (`src/core/ElementHistory.cpp`).
- **Likely fix:** a round that ends at the crease has to be built another
  way: split the run at the vertex (a face split across the crease) or end
  the builder's contour there, neither of which BRepFilletAPI offers.
- **Case:**
  `solidcore/fillets/15437-fillet-round-ends-at-crease-beside-drafted-side`,
  whose R2.6 is now refused for the 0.143 mm gap the run leaves at its end
  ([where the line is drawn](modeling/README.md#where-the-line-is-drawn));
  the size search finds 1.8.

### A size search seeds from one face's curvature at the edge's middle

- **Symptom:** a Fillet that does not fit along an edge whose face curves
  toward the round much tighter somewhere other than the edge's middle
  builds its search's candidates around that tight place, where a failing
  blend walks the builder's smallest steps: seconds of CPU a candidate,
  nine candidates. On a pad's planar cap beside a wall square to it the
  bend bound refuses first, so this is any other face: a loft's, a
  revolve's, a drafted wall's.
- **Cause:** the curvature bound (`ConcaveRadius`) reads the face's
  curvature at one station, the edge's middle, so its seed can miss the
  limit by orders of magnitude; the bend bound
  ([bounds that refuse](modeling/README.md#bounds-that-refuse)) covers only
  a planar face whose setback is constant along the edge.
- **Where:** `Measure::BlendProbe::ConcaveRadius`
  (`src/core/MeasureBlend.cpp`), seeded in `fit::BlendBounds`.
- **Likely fix:** sample the face's curvature toward the blend along the
  edge as the bend bound samples the edge, and seed from the least; it
  stays a guess (the corpus builds past it), so it only moves where the
  search starts.

### A blend that builds beside a split builds a patch more

- **Symptom:** an L bracket joined from two boxes, its bend rounded, then
  its front inner outline rounded R1, builds 13 faces where the case counts
  12 (the volume right).
- **Cause:** where a blend runs along the edge between two pieces of one
  plane an `add` left, OpenCASCADE's builder builds a corner patch there.
  The blend is built on the body as it is whenever that builds, and only a
  blend that does not is built on a copy with the pieces merged
  ([a blend beside a split](modeling/README.md#a-blend-beside-a-split)),
  because the merge renames the pieces.
- **Where:** `FilletFeature::Execute` (`src/core/features/FilletFeature.cpp`).
- **Likely fix:** merge for this blend too, which renames the piece the
  merged face does not take its name from; a choice between the face and
  the name.
- **Case:** `solidcraft/fillets/every-l-bracket-front-inner-outline-after-bend-round-r1`.

### A cavity touching the outer skin along a line is one shell with it

- **Symptom:** a box less a cylinder that lies inside it and touches a wall
  along a line (a cavity) has the right volume and passes
  `check_geometry`, and its mesh is one connected piece where the case
  counts two shells: the cavity's wall and the box's share the line's
  edge.
- **Cause:** the boolean keeps the tangent line as an edge both shells
  use; nothing splits the result into an outer shell and a void that only
  touch.
- **Where:** `ApplyBodyMode`, `src/core/BodyMode.cpp`.
- **Likely fix:** none needed for volume; a consumer that needs manifold
  shells (a mesh export, a print check) has to split at such an edge. A
  split has to do two things to count as two shells here: give the cavity
  a shell of its own, and take the tangent line out of the outer wall's
  face, where it is an edge the wall's triangles end on, so the wall's mesh
  and the cavity's no longer share it.
- **Cases:** `solidcore/booleans/17439-cylinder-cavity-touching-a-wall-along-a-line`,
  `17439-cylinder-cavity-along-x-touching-the-floor`,
  `17439-cylinder-cavity-touching-two-walls-along-lines`.

### A sphere placed on a face of a turned part cuts or adds another volume

- **Symptom:** under `--metamorphic`'s `moved` transform (the design
  replayed translated `(1000, -700, 300)` mm and turned 37°), a `Sphere`
  placed `on` a face with an `offset` -- added to a half ring
  (`moved-38.jsonl`: 5166.67 against 5136.82 mm³) or cut from a chamfered,
  drilled and filleted block (`moved-3.jsonl`: 20607.24 against
  20584.71 mm³) -- leaves a volume 0.1-0.6 % away from the unturned
  build's, far past what the two B-Reps' tolerances allow (0.02 and
  1.5 mm³). Every earlier step agrees.
- **Cause:** not traced. Both cases end in a sphere whose surface meets
  the part's edges (the inner wall and the end face of the half ring; the
  fillet and the holes of the block). `CADKernel::CreateSphere` builds the
  sphere about the world's axes, so its poles and seam turn with the world
  and not with the part, the shape of fault a `Hole`'s bore had; that it
  is the cause here is not shown.
- **Where:** `SphereFeature::Execute` (`src/core/Feature.cpp`),
  `CADKernel::CreateSphere` (`src/cad/CADKernel.cpp`), the boolean after it.
- **Likely fix:** first find which of the two builds is right (the volume
  of the sphere's part outside the half ring, worked out by hand on
  `moved-38`), then build the sphere about axes from the face it stands on.
- **Cases:** `tests/fuzz/open/moved-38.jsonl`, `moved-3.jsonl`.

### A union with a copy 1e-6 mm away can take a minute

- **Symptom:** random design 3 united with itself moved 1e-6 mm (`A u A''`
  of `--metamorphic`) spends 50-95 s in the exact boolean, which then fails;
  the fuzzy retry builds the right solid in 0.3 s. On a loaded machine the
  seed runs past `tools/fuzz.py`'s 90 s `--timeout` and is reported as a
  `hang`, as seed 93 is; seeds 43, 52 and 110 take 25-70 s.
- **Cause:** two cones of a drilled hole's tip, 1e-6 mm apart, meet in a
  hyperbola of a huge parameter range. `BRepLib::FindValidRange`, asked by
  `BOPAlgo_PaveFiller::MakeBlocks` and by every shrunk range after it, walks
  it in tiny steps (`Geom_Hyperbola::D0`, `sinh`). Traced on seed 3 only.
- **Where:** `BRepLib::FindValidRange` in OpenCASCADE, reached from
  `topo::BooleanNamed`.
- **Not done here:** a limit on the exact boolean's time would make the
  result depend on the machine's load, and running the fuzzy one first
  wherever two faces nearly coincide would use it on results nothing has
  shown wrong, where it can close a real gap.
- **Likely fix:** a kernel patch that steps `FindValidRange` by arc length on
  a hyperbola, or that trims the section curve to the faces' boxes before
  it.

### A shell opened at the bottom of a blind hole crosses itself

- **Symptom:** a box with a blind hole, shelled with the hole's bottom as the
  open face, is kept as a solid of the right volume that `check_geometry`
  passes and `check_geometry {deep: true}` fails ("self-intersecting shape").
  Booleans on it are refused: `A n A'`, two exact copies, as `bad shell
  nesting`, exact and fuzzy alike (random design 139, `--metamorphic`).
- **Cause:** the hole's floor and the cavity's end lie in one plane, and the
  shell should open there: one shell, whose rim is the cavity's end less the
  hole. `BRepOffsetAPI_MakeThickSolid` keeps both faces whole, the cavity a
  closed shell of its own, and the two lie on each other with no wall
  between. The boolean is right to refuse it.
- **Where:** `ShellOnce` (`src/core/features/ShellFeature.cpp`), which checks
  the result's tolerances and volume and not its shells.
- **Likely fix:** the union of the body with its own copy is the right solid
  (one shell, 20 faces, the same volume), so the two faces can be merged there
  with a boolean; its history has to be composed with the offset's for the
  names. Refusing a cavity that touches the outer shell is the short way, and
  takes a shell people can use today.
- **Case:** `tests/fuzz/open/self-139.jsonl`.

### A ball standing on a face cannot be cut by its own copy

- **Symptom:** a ball that touches a block at one point, less or united with
  an exact copy of the pair, is refused; so is a ball with the same ball less
  a cylinder beside its middle. The booleans used to be kept wrong
  (`tests/test_boolean_volume.cpp`).
- **Cause:** not traced further than the kernel: the two spheres' faces, with
  an edge or a vertex on one of them away from the seam, are not found to be
  the same surface, and the result holds both.
- **Where:** OpenCASCADE's `BOPAlgo_PaveFiller` and `BOPAlgo_Builder`.
- **Likely fix:** a kernel patch, or a sphere built with its seam through the
  point of contact, as a revolve's cut turns its seam out of the way.

### A union kept through the fuzzy retry can be short

- **Symptom:** two cylinders on one axis (r2.5 from x 5 to 15, r5 from x 0 to
  10, both through y 5, z 5) united with a third along Z (r5 at the origin,
  z 5 to 20) hold 1913 mm3 where 1996 is right, with the retry's warning and
  no refusal.
- **Cause:** the exact union is refused. The retry's is valid and of a
  volume the operands allow, and the check's samples (`BooleanRefusal`) miss
  the 83 mm3.
- **Where:** `CheckedBooleanNamed` (`src/core/BodyMode.cpp`).
- **Likely fix:** hold a retried union to `V(A) + V(B) - V(A n B)`; that is
  one more boolean, on a retry only, and the intersection can be wrong too.

### A loose vertex hides a wrong boolean from the check

- **Symptom:** A is a cone along +Z (base centre (5, 0, 0), r5 at the base,
  r2.5 at the top, 15 high) united with a box (corner (0, 5, 0), 2.5 x 10 x
  2.5). B is the same union, united with a ball of r10 at (5, 5, 0). A lies
  inside B, so their intersection is A, 749.7 mm3; it is kept at 684.9 mm3
  with no warning and no refusal, and `BRepCheck` passes it.
- **Cause:** the cone's base rim touches the ball from inside at (5, -5, 0).
  The exact union leaves a vertex there with a tolerance of 3.3 mm, the fuzzy
  retry does no better, and the union is kept as built with a line in the log
  only. B already lacks about 30 mm3 of the cone beside that point, and the
  intersection takes the same gap over (sampled; the volume it reports is
  further out). The checks of `BooleanRefusal` reach twice the operands'
  largest vertex tolerance, here 6.6 mm, and so pass over the place.
- **Where:** `CheckedBooleanNamed` and `BooleanRefusal`
  (`src/core/BodyMode.cpp`); the vertex is OpenCASCADE's.
- **Likely fix:** give the union's loose tolerance as a warning on the
  feature. Reaching by the tolerance of the vertices and edges near each
  point asked, rather than by the largest of the whole body, was tried and
  does not catch this one: what is missing lies within 6.6 mm of the loose
  vertex itself. It wants a check that does not lean on that tolerance, or
  B refused when it is made.

## Interchange

### A STEP with more than 500 shapes comes into a part cut short, and says ok

- **Symptom:** the Formula Student car exported with `export_step` (4101
  placed shapes, 559 products, 158 MB) and imported into a new part's
  `import_step` gives 500 bodies; the reply's `regen` is `ok` with no
  warning, so the caller is not told that 3601 shapes were left out.
- **Cause:** the import keeps at most 500 shapes and says so only in the
  log ([interchange](interchange/README.md)).
- **Where:** the Import feature's shape loop, behind `import_step`
  (`src/remote/RemoteProject.cpp`).
- **Likely fix:** refuse past the cap, naming the count and `as_assembly`,
  or keep going and put the cap in the feature's own warning
  (tests/regen_honesty_smoke.py).

### A STEP assembly import makes a part per placement, not per product

- **Symptom:** the same car file through `import_step {as_assembly: true}`
  (97 s, 1.13 GB peak) makes 2498 part documents for 559 products and 1974
  instances, so a part placed many times (bolts, rod ends) is many parts.
- **Cause:** not traced: whether the reader keys a part on the product or
  on each placed shape.
- **Where:** the assembly path of `import_step`
  (`src/remote/RemoteProject.cpp`).
- **Likely fix:** one part per product (and configuration), placed once per
  instance, as `export_step` writes them.

### An IGES box whose faces miss by more than 1/10000 of its size comes in open

- **Symptom:** a box of six trimmed planes whose edge stops 0.01 mm short
  of its corner in both faces that use it comes in as a shell with free
  edges (named by the import's check), not the closed 6000 mm³ box; an
  IGES surface of revolution trimmed at its rim over a flat disc (a dome)
  comes in with one free edge and is skipped as a surface.
- **Cause:** the faces are sewn at the file's resolution and then at
  1/10000 of the part's diagonal (`SewProduct`); a 0.01 mm gap on a 37 mm
  box is past both. The dome's one free edge is not traced yet: its rim
  and the disc's circle are not sewn into one, or the revolved face's seam
  is used once.
- **Where:** `SewProduct`, `src/cad/CADKernel.cpp`.
- **Likely fix:** a third sewing at the gap the open shell's free edges
  actually leave, when every free edge can close at it and that is still
  small against the part; the dome first needs its free edge named.
- **Cases:** `solidcraft/import/3845-iges-trim-pieces-miss-by-a-gap`,
  `solidcraft/import/3806-iges-revolved-arc-spherical-cap-dome`.

### A mirrored sphere's face loses its seam through STEP

- **Symptom:** `export_step` then `import_step(keep_origin: true)` fails
  `--metamorphic`'s `step` check on seed 163: a Ø10 sphere added on a half
  ring's top face and mirrored across YZ reads back 220.9 mm³ short
  (5801.31 against 5580.42 mm³; the minimised case 5671.19 against
  5147.59), valid. The mirrored sphere's face comes back as 39.2 mm² of its
  274.9: the reader drops the seam that runs from the south pole up to the
  ring's top plane, and the part of the face below it. The same sphere
  unmirrored, in the same body, reads back whole. Of seeds 0-199 (191
  run) it is the one `step` failure of this kind; seed 181 fails the same
  check's blend half, a Fillet of 1.11 mm the built body refuses ("the
  largest radius that fits is 0.933 mm") and its re-import does not, on
  main before this round as after it; not looked at.
- **Cause:** not traced. The face is on a left-handed sphere whose
  boundary runs along the seam meridian above the point where the seam
  stops being one; `StepReady` turns it right-handed and its pcurves are
  continuous in the first period, and the loss is the same without that
  (`docs/interchange/README.md#step-round-trip`). Neither reading with
  `read.surfacecurve.mode` 3 (pcurves recomputed: 4623.99 mm³) nor giving
  the edge on the seam its second pcurve before writing brings it back.
- **Where:** OpenCASCADE's STEP reader (`StepToTopoDS_TranslateEdgeLoop`)
  or the pcurves the writer derives for that face.
- **Likely fix:** read the written file in a second STEP reader to say
  which side is wrong; then patch the reader, or split such a face at its
  seam before writing.
- **Cases:** `tests/fuzz/open/step-163.jsonl`.

## Kernel

### A fault OpenCASCADE converts leaks its exception

- **Symptom:** every fault caught inside an OCC signal scope (a kernel
  operation that faults and fails instead of killing the app) leaves 90
  bytes allocated for the life of the process: the `OSD_SIGSEGV` and its
  message. LeakSanitizer reports it when nothing stale still points at the
  last one, which in the sanitized suite was once, in the threaded case of
  `tests/test_occ_signals.cpp`; a standalone program faulting 1000 times
  reports all 1000.
- **Cause:** OCC's `SegvHandler` raises `OSD_SIGSEGV::NewInstance(...)->Jump()`
  and `Standard_Failure::Jump` passes `this` to `Standard_ErrorHandler::Abort`,
  each a `Handle` temporary; the `longjmp` out of the handler skips both
  destructors, so the exception's count never reaches zero. OCCT 7.9 as
  shipped; not our scope code.
- **Where:** `OSD_signal.cxx` and `Standard_Failure.cxx` in OpenCASCADE;
  reached through `occsig::CallCatchingSignals` (`src/cad/OccSignals.cpp`).
- **Likely fix:** a patch under `nix/patches/` that hands the exception to
  the handler and drops both temporaries before the jump. 90 bytes a fault
  does not earn one yet; the tests hold their deliberate faults in
  `DeliberateFault`, so a leak anywhere else is still reported.

## Sketching

### A huge length edit refuses a shape that rides the line's end

- **Symptom:** a regular hexagon inscribed in a construction circle centred
  on the end of a line 100 long follows the line to 400, but driven to
  10000 the edit is refused, "would collapse line N to a point", where the
  hexagon could simply translate with the line's end.
- **Cause:** every solve starts from the pre-edit geometry, and the cheapest
  least-squares answer for points left 9900 mm behind is to slide them all
  to the circle's nearest point. Continuation steps a sixty-fourth at a
  time within 160 solves, and each step is still too far for the hexagon;
  the collapse guard then refuses it rather than keep it collapsed
  (docs/sketching/README.md#solving).
- **Where:** `Solver::SolveValueEdit`, `src/core/sketch/SketchSolver.cpp`.
- **Likely fix:** seed each step better: move a point held on a circle (or
  coincident with a moving point) with the circle's centre before the
  solve, as SolidCraft's 20cf1644f does; or finer steps when the budget
  allows.

## Performance

### The bench's big mesh rows are priced as faceted imports

- **Symptom:** `tools/bench.py run --set mesh` plans the 300k and 2M rows
  at an hour each (`estimate_s`, `setup_s` 3600), so `--dry-run` overstates
  the set's cost many times over.
- **Cause:** the rows were priced when a mesh imported as a face a
  triangle; under `auto` they are mesh bodies now, which import a 2M
  figure in seconds ([mesh bodies](interchange/README.md#mesh-bodies)).
- **Where:** `_mesh_rows` in `tools/bench_workloads.py`.
- **Likely fix:** price them from a measured run of each row as a mesh
  body instead of the faceted estimate.

### Mass properties cost three times today's rule on macOS

- **Symptom:** on the macOS CI runner, `ComputeMassProps` of the tube
  crossed by forty bars took 3.07 times the CPU time of OpenCASCADE's three
  passes (0.135 s against 0.044 s), where the Linux build measures 2.0 and
  the test's budget is 3.0 ("a tube trimmed by 40 intersection curves",
  `tests/test_integrate.cpp`). Two earlier runs on the same runner were
  under the budget, so it sits near 3 there. The answer is right: the
  volume and its uncertainty pass. The budget is not held on macOS.
- **Cause:** not known. The two sides are compiled by different toolchains
  than on Linux (Apple clang, arm64, OpenCASCADE built by
  `packaging/macos/deps.sh`), so either our integrator is slower there or
  OpenCASCADE's is faster.
- **Where:** `cad::Integrate`.
- **Likely fix:** `tools/profile.sh` has no macOS mode; a sample of the test
  under Instruments on a Mac would say which side moved.

### A new pose of a placement its routes pass costs under a second

`set_mate` with a `path` to a new value of the FS car's steering rack holds
the frame 0.5-0.95 s; the 10 routes the rack moves are solved again
(0.3-0.5 s of it, `routes: 10 of 39 solved`) and their parts regenerated,
on the main thread. It held it 3.3-4.4 s while each hollow `Pipe` cut its
bore by a boolean; a tube is now built from its two sweeps' faces
(docs/modeling/README.md#3d-curves-sweep-loft-and-pipe). The value the rack
just left takes about 0.17 s: the pose is the same one
([solver](assemblies/solver.md#the-same-inputs-give-the-same-pose)), so
every route takes the run it had
(docs/assemblies/routing.md#a-pose-seen-before), but only the last four a
route keeps. A value it had before another in between is built again: the
tie rods' free spin is carried from the pose before, and three swings
round leave it 5e-5 apart.

What would help: the solve after a mate off the frame, which needs an
answer that can say `routes_pending`
(docs/assemblies/routing.md#route-edits-off-the-frame).

## Rendering

### GPU pass times read zero on a virtualised Mac

- **Symptom:** on the macOS CI runner ("Apple Paravirtual device", through
  MoltenVK) `frame_stats` reports `gpu.supported: true` with samples taken
  and every pass at 0.0 ms. `offscreen_smoke` (a `--headless` instance rendering) and the GUI test
  `frametime/frame_stats_measure_hud_stays_hidden` fail there on exactly
  that; both steps are `continue-on-error` in ci.yml. Everything else that
  touches the device passes: the femgpu suite, the light rig, the device
  rebuild, the baseline render.
- **Cause:** not known. Either the device reports a `timestampPeriod` of
  zero, or its timestamp queries all return the same value. Whether a real
  Mac's GPU does the same has not been seen.
- **Where:** `src/render/GpuTimer.cpp`.
- **Likely fix:** on a Mac, print the period and two raw timestamps. If the
  virtual device alone is at fault, report `supported: false` when a
  frame's timestamps do not advance.

### A tessellation job copies a shape the frame may be meshing

- **Symptom:** none seen. Found by reading, beside the motion jobs' copies
  (docs/assemblies/README.md#background-motion-copies-share-no-shape).
- **Cause:** a tessellation job's worker deep-copies the document's shape
  itself (`BRepBuilderAPI_Copy` in `TessellationJob::Work`) so that it
  meshes a shape of its own, but the copy READS the document's faces and
  edges on the worker, while the frame may write onto the same TShape: its
  comment names the cases (a Derived copy on another tab, an in-context
  ghost), and the frame's own fallbacks mesh in place
  (`LookupOrBuildTessellation`, `PrewarmTessellations`). The mesher appends
  polygons to an edge's list of curves while the copy walks it.
- **Where:** `src/ui/TessellationCache.cpp` (`StartTessellationJob`,
  `TessellationJob::Work`).
- **Likely fix:** take the copies on the frame when the job starts, as the
  contact report and the motion jobs do, and measure what that moves onto
  the frame on the car; or leave out of the job a TShape another part of
  the sync also holds.

## Reader fuzz

### Which cases the full sweep runs depends on the machine's speed

- **Symptom:** two runs of one family's every-case sweep at the same seed run
  different case sets: `part directories 4/4` ran 13 603 cases on a quiet
  machine and 13 238 under load. A case that failed in one run may not run
  in the next, so "passes alone" can mean "was not run".
- **Cause:** an input whose unmutated read costs 0.25 s of CPU or more is
  `heavy` and runs an eighth of its cases; the cost is measured once, per
  run, and `v198-cam-profile`'s rebuild measured 0.14 s to 0.38 s across
  runs on this hybrid machine, so it lands on either side.
- **Where:** `heavy` in `Sweep::Impl::RunDocument`, `tests/mutate/ReaderFuzz.cpp`.
- **Likely fix:** decide `heavy` from the input rather than a clock (the
  corpus entry's features, or a list kept with the corpus), so a seed names
  one case set.

## Headless suite

### `study_reopen_smoke` once took 13 minutes in a stock Ubuntu container

- **Symptom:** one solo run of `tests/study_reopen_smoke.py` in the
  ubuntu:26.04 container (no GPU, apt's OpenCASCADE and Netgen) took 778 s
  of wall time for 66 s of CPU, and passed. The two runs after it took 49 s
  and 57 s, and the nix build takes 19 s. Every wait the test then had was
  a blocking call held to 60 s or a poll held to 240 s, so the time went to
  many waits that each ended in time, or to one outside the RPCs.
- **Cause:** not known. The machine was running two builds and another
  lane's sanitizer suite at the time, which adds CPU wait but not waits ten
  times the CPU time.
- **Where:** unknown; the run kept no timestamps.
- **Likely fix:** run it in that container with each RPC's wall time and
  the app's CPU logged (a `sitecustomize` wrapping `Client.request` did
  that) until it happens again, and find which call waited.

## Instances

### Any client can open a project in another tree's instance

- **Symptom:** a session in the main checkout ran `headless-preview.sh
  --start 8802` on a port a worktree agent's instance already served, then
  opened main's `scratch/fs_ev/car.lob` there. That replaced the worktree's
  open project in the agent's own instance, and the agent's later timings
  and stills were of the wrong car until it was told. Nothing was saved.
- **Cause:** ownership is checked only where an instance is started or
  stopped. `--start` refuses a port claimed by another worktree, and its
  `wait_ready` fails when another process answers the port, but a caller
  that goes on to drive the port reaches whatever instance answers. The
  registry records each instance's `owner` (the tree that started it), and
  no RPC client reads it before a call that changes the instance's state.
- **Where:** `python/lobole/client.py` (`Client`, the MCP server through it),
  `tools/headless-preview.sh`.
- **Likely fix:** the client compares the instance's `owner` with the
  caller's tree on connect and refuses `open_project`, `new_project` and
  other calls that change what is open, unless the caller passes an
  explicit override; a call that only reads stays allowed. A smoke test
  starts an instance owned by one tree and drives it from another.
