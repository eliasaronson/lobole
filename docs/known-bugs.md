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

### A face bounded by one kinked spline measures its area wrong

- **Symptom:** `list_elements` gives a 20 mm square 432.97 mm², not 400,
  when the file bounds it by one closed B-spline of degree 1 whose vertex
  sits at parameter 2e-7
  (`solidcraft/import/3963-closed-spline-edge-vertex-past-start`).
- **Cause:** not traced; the area integral over an edge with corners inside
  it is the likely one.
- **Where:** the face measures behind `list_elements`
  (`src/core/Measure.cpp`).
- **Likely fix:** try `cad::Integrate`, which `mass_properties` checks its
  integrals with, on such a face.

## Modeling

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
- **Seen since:** on the screw's fixture (`tests/fixtures/occ/shell-arc-bind-order.brep`),
  five of the eleven faces refuse a 0.05 mm shell before any intersection:
  `BRepOffset_MakeOffset::CheckInputData` answers `BRepOffset_NotConnectedShell`
  for the washer's rim, its two annuli, the shank and the head's cylinder,
  each a neck whose removal leaves the other faces in two pieces. The
  Shell reports those as "wall too thick for the geometry?" and searches
  walls that cannot build. Whether the two shells above are among them was
  not established: the generator's names do not map onto the fixture's.

### A Shell that opens a panel beside a bend builds at some radii only

- **Symptom:** opening the inside of a flange's wall, which runs on
  tangent from its bend, is refused "shell had no effect: OpenCASCADE handed
  the body back unchanged" at most bend radii and builds at a few. On
  `tests/golden/v110-flat-pattern.json` (1.5 mm sheet), Shell 0.1 mm open at
  `3/f0/face1` builds at a bend radius of 2.25, 2.9 and 4 mm and is refused
  at 1.5, 2, 2.3, 2.5, 2.75, 2.8, 2.884, 3 and 3.5. The outside of the wall
  (`3/f0/face3`) is refused at every one; the wall's end (`3/f0/face2`)
  builds at every one. `v113-closed-corner`'s `3/f0/face2` and `3/f1/face2`
  go the same way (built at 2.25, refused at 2.884). Set the radius with
  `set_sheet_metal_rules {bend_radius_mm}`.
- **Cause:** the kernel's arc join, not the shape: at 2.884 mm the same
  shell of the same body builds in 3 of 10 poses, and with
  `GeomAbs_Intersection` joins in 10 of 10 (1568.91 mm³ of wall, on the
  line of the radii that build). The opened face meets the bend at a
  tangent, so the wall's rim there is not where two offset faces cross;
  which comparison turns on the last digit was not traced.
- **Where:** `BRepOffset_MakeOffset` under `ShellOnce`
  (`src/core/features/ShellFeature.cpp`).
- **Likely fix:** the offset's rim at a tangent edge, upstream. A second
  try with the intersection joins is not one yet: the offset builder's other
  mode was tried as a second try before and left a body the next cut could
  not cut (the comment in `ShellFeature::Execute`), so it would first have
  to be judged over the whole action matrix.

### A Shell opened at one wall of a pocket is refused

- **Symptom:** a Shell opening one side wall of a pocket, the pocket's floor
  and other walls kept, is refused "shell missed a wall it should keep:
  OpenCASCADE's cavity does not stay inside the body". On
  `tests/golden/v164-face-appearance.json` (a 20 × 20 × 10 block, a
  10 × 10 × 3 pocket in its top), Shell 0.5 mm open at `5/g1080490096;M5`
  is, at every wall down to 0.0128 mm; open at the pocket's floor
  (`5/cap0`) it builds, 752.963 mm³. The same of a wall of a through slot
  or hole (golden `v52-extrude-through-all`, `v236-fold`,
  `reference/43-teardrop-hole`), of one flat of a hex socket (golden
  `v69-fastener`, `v281-fastener-class`), of a face inside an earlier
  Shell (`fuzz/9` at `100/cap0;G110;M130`), and of a blind hole's floor
  where the offset makes only a crumb round a rim (`fuzz/9` at
  `160/cap0;M160`, `fuzz/39` at `110/p2/bottom;M110`, the Torx recess of
  golden `v70-fastener-kinds`). Repeat with `tools/action_matrix.py run
  --design 'golden/v164*' --actions face.shell`.
- **Cause:** the offset builder's cavity. It answers with the whole box's,
  3249 mm³ with six faces, as if the pocket were not there, and reports
  success; for the hole's floor, with two rings on each other round the
  rim (1.4 mm³ each on `fuzz/39`). Why it drops the pocket's offset faces
  was not traced.
- **Where:** `BRepOffset_MakeOffset` under `ShellOnce`; the refusal is
  `OpenTouchingCavities` (`src/core/features/ShellFeature.cpp`).
- **Likely fix:** upstream, or the cavity built here where the builder's is
  wrong: the body's inside offset with every face kept, less the opened
  face's own thickness of wall.

### Deleting a wall beside a bevel is refused on a thin plate

- **Symptom:** Delete Face of a pocket's wall whose corner carries a
  chamfer, on a through pocket, is refused "could not heal around ...: the
  faces around them do not meet when extended (parallel or tangent)" on a
  thin plate and builds on a thicker one, though the bevel and the opposite
  wall do meet. In a 40 × 30 plate, a 2.5 × 7.5 through pocket with one
  corner chamfered 0.13: Delete Face of the 2.37 mm wall beside the bevel is
  refused at a plate thickness of 1.4, 2 and 2.3 mm and builds at 2.4, 2.6,
  3 and 7.5, each removing the triangle the bevel cuts off (21.0634 mm³ at
  7.5). In the action matrix, `fuzz/7` at `120/g1327262846;M120;M150`.
- **Cause:** the reach of the extension, by the numbers: it builds from the
  thickness that equals the wall's width (between 2.3 and 2.4 for a wall of
  2.37, between 1.4 and 1.6 for one of 1.5), which is where the deleted
  face's diagonal reaches the length the 45° bevel must grow by. The
  kernel's source was not read for it.
- **Where:** `BRepAlgoAPI_Defeaturing` under `directedit` in
  `src/core/features/DeleteFaceFeature.cpp`, whose message names the wrong
  reason here.
- **Likely fix:** extend the neighbours by the body's size where the first
  try is refused, in a patch to the kernel's feature removal.

### Deleting half a corner relief's round is refused between two radii

- **Symptom:** on `tests/golden/v113-closed-corner.json` (1.5 mm sheet, a
  round corner relief of radius 1 mm), Delete Face of the relief's larger
  half (`2/cap0;M3;M3;G4,…;L`) builds at bend radii of 1.5 to 2.5 mm and at
  4, and is refused at 2.75, 2.884, 3 and 3.5: "left a solid that crosses
  itself (a tolerance of 0.000335 mm at (0, -1, 0) reaches a face it does
  not bound)".
- **Cause:** the neighbours grown over the hole meet along curves the kernel
  approximates to 2e-4 to 6e-4 mm, and at (0, -1, 0), the relief's
  quarter point, where that vertex's tolerance reaches a face it does not
  bound the check refuses the solid. The solid itself is possible: the volume
  the radii that build gain runs on evenly past the gap (2.227 mm³ at 2 mm,
  2.208 at 2.5, 2.179 at 4).
- **Where:** the direct edit's rebuild in OpenCASCADE, and the check in
  `Measure::LooseGapLeft`, which is right to refuse a gap it cannot tell
  from a crossing.
- **Likely fix:** intersect the grown faces again at a tighter tolerance
  where the first result is refused for one.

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
  rim 131361.8716). OpenCASCADE's round along
  such an edge is [not the
  ball's](#a-round-along-a-slanted-or-curved-edge-is-not-the-balls), and
  where rounds meet at a corner it builds a patch of its own.
- **Where:** `src/core/features/FilletFeature.cpp`;
  `ExtrudeFeature::TaperPrism` for the tapered extrude.
- **Likely fix:** the round built on the ball's path; and write down where
  the corner patch differs by construction.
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

### A round along a slanted or curved edge is not the ball's

- **Symptom:** a Fillet along an edge that is neither straight nor a circle
  square to its two faces departs from the rolling ball by far more than any
  tolerance, growing faster than r: along the ellipse where an R4 bore
  leaves a plate at 45°, 0.015 mm at R1, 0.16 at R2.5 and 0.80 at R5. The
  surface is tangent to both faces and the solid is valid; the contact lines
  lie in the wrong place. [The rolling-ball
  check](modeling/README.md#the-rolling-ball-check) calls it `off`.
- **Cause:** `BlendFunc_ConstRad` puts a circle of radius r in the plane
  square to the *picked edge* at each station, tangent to the two faces'
  cuts by that plane (it projects each face's normal into it). A ball's
  section is square to the path of its *centre*. The two are the same plane
  only where the edge and that path run parallel.
  `BRepFilletAPI_MakeFillet::SetParams` changes nothing: its tolerances cut
  ten- to a thousandfold give the same departure to three digits.
- **Where:** OpenCASCADE's `src/BlendFunc/BlendFunc_ConstRad.cxx`
  (`ComputeValues`, `Section`).
- **Likely fix:** a blend built on the centre's path
  ([plan](plans/blend-solver.md)), or a patch that turns the section's plane
  to it.
- **Test:** "A round where two bars meet is as far off as its sections say"
  (`tests/test_blend_check.cpp`) holds the departure against the path worked
  out by hand.

### A round of an edge shorter than itself is built in three pieces, off the ball

- **Symptom:** a 0.19 mm edge between a shaft and a slanted wall, rounded
  R1.28 (it runs on past both ends of the edge, onto the faces there), comes
  back valid, as three spline faces up to 0.56 mm off the ball. Seen on a
  body of the action matrix's corpus
  (`tools/blend_scoreboard.py replay BUILD "matrix|fuzz__37-b0:2" 0.1`).
- **Cause:** not traced past the result: the middle piece follows the edge,
  the outer two are the builder's extensions beyond its ends.
- **Where:** OpenCASCADE's `ChFi3d_Builder`.
- **Likely fix:** as above: extend the ball's path, not the edge.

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

### A union with a copy 1e-6 mm away can take 20 s

- **Symptom:** random design 43 united with itself moved 1e-6 mm (`A u
  A''` of `--metamorphic`) spends 20 s in the one Boolean; seed 52's whole
  run takes 32 s. The exact boolean fails or comes back wrong (8 mm³ of a
  53 431 mm³ union) and is refused, and the fuzzy retry builds the right
  solid; each costs about 5 s of CPU.
- **Cause:** two cylinders 1e-6 mm apart meet along lines the pave filler
  approximates point by point: most of the time is
  `GeomInt_ParLeastSquareOfMyGradientOfTheComputeLineBezierOfWLApprox`
  (`MakeTAA`, `Error`) under the face/face intersection. Traced on seed 43
  only. The minute seeds 3 and 93 took, walking the hyperbola where two
  drill points meet, is gone (`nix/patches/occt-findvalidrange-branch-step.patch`;
  both now finish in 6.5 s).
- **Where:** OpenCASCADE's `GeomInt_WLApprox`, reached from
  `topo::BooleanNamed`.
- **Not done here:** as before, a limit on the exact boolean's time would
  make the result depend on the machine's load, and running the fuzzy one
  first wherever two faces nearly coincide would use it on results nothing
  has shown wrong.

### A ball cannot be cut by its own copy less a cylinder

- **Symptom:** a ball and the same ball less a cylinder beside its middle
  (`tests/test_boolean_volume.cpp`, "Two balls that share their surface
  are not kept as if apart"): the union, the intersection and the cut are
  each refused. The booleans used to be kept wrong.
- **Cause:** not traced further than the kernel: the two spheres' faces,
  with an edge on one of them away from the seam, are not found to be the
  same surface, and the result holds both or neither. A ball standing on a
  block, cut by an exact copy of the pair, failed the same way, and that
  came from the point of touch kept in the block's face; a body made by
  our booleans no longer keeps it
  (modeling/README.md#two-shells-that-touch-keep-nothing-of-each-other).
- **Where:** OpenCASCADE's `BOPAlgo_PaveFiller` and `BOPAlgo_Builder`.
- **Likely fix:** a kernel patch, or a sphere built with its seam through
  the cut's edge, as a revolve's cut turns its seam out of the way.

## Interchange

### An IGES dome over a disc comes in with one free edge

- **Symptom:** an IGES surface of revolution (120) of a 60-to-90 degree arc
  of radius 50, trimmed by a circle at its rim, over a flat base disc (a
  spherical cap 50 mm across and 6.7 mm tall) comes in as an open body
  with one free edge, not the 6733.85 mm³ cap.
- **Cause:** not traced, and not a gap: sewing at every tolerance the import
  tries, up to 1/1000 of the part's size, leaves the same one free edge.
  The translated dome's wire holds its rim circle and a B-spline edge of
  the full turn, and no seam edge; the disc's, one circle. The free edge is
  most likely that B-spline -- the pole, or the seam used once -- but it is
  not named yet.
- **Where:** OpenCASCADE's IGES translation of the trimmed surface of
  revolution, before `SewProduct` (`src/cad/CADKernel.cpp`).
- **Likely fix:** name the free edge (which face, which curve) first; then
  rebuild the revolved face's wire with its seam, or sew the rim to the
  disc's circle.
- **Case:** `solidcraft/import/3806-iges-revolved-arc-spherical-cap-dome`.

### A STEP file's edges that miss their faces read back elsewhere

- **Symptom:** NIST's `nist_ctc_02_asme1_rc` and `nist_ftc_07_asme1_ap242-e2`
  imported, exported with `export_step` and imported again are 6.1e-6 and
  3.8e-6 of their volume away from the first import (289 and 6.5 mm³), where
  a file of our own comes back to 1e-9. `nist_ctc_02_asme1_rc` also misses
  the volume it states by 2.0e-5, and its stated area by 1.8e-3.
- **Cause:** the first import, not the export. The import's
  `max_tolerance_mm` is 0.108 and 0.104 mm, and on the widest edges it is
  the p-curve that is that far off: the 3D curve lies on its surface to
  under 1e-6 mm (so do 162 of the 512 edge uses in `ftc_07` that are off by
  more than 1e-5 mm, and 110 of 411 in `ctc_02`). The reader's repair (`ShapeFix_Edge::FixSameParameter`, by way
  of `BRepLib::SameParameter`) rewrites a p-curve to run at its 3D curve's
  parameter and keeps the result with a tolerance as wide as it missed by.
  A face ends where its p-curves say. Read again from our export those
  edges come out within 1e-6 mm, so the second import is the better one:
  projecting the off p-curves again on the first import gives `ctc_02`'s
  second volume and area to under 1e-7 of them. The stated area is the
  writer's: the same system's `nist_ctc_05_asme1_rd` states 0.19 % over
  what another system's file of the same part states and both measure, and
  `nist_ctc_02_asme1_ap203`, from another system again, measures 2481837
  mm² where this file measures 2481842 and states 2486265.
- **Where:** `STEPCAFControl_Reader`'s repair, before `LoadSTEPStructured`
  (`src/cad/CADKernel.cpp`) has the shape.
- **What does not help:** writing the p-curves beside the curves: the export
  already does (`write.surfacecurve.mode` is on by default), and reading it
  with any `read.surfacecurve.mode` gives the same volume, but for the one
  that ignores them (3), which is 0.2 mm³ nearer of 6.5.
- **Likely fix:** project again, on import, each p-curve that misses while
  its 3D curve lies on the surface. Tried over the corpus on 1e-5 mm and up,
  every body stayed valid and `ftc_07`'s volume and area came from 2.0e-6
  and 4.0e-7 of the stated ones to 5.4e-7 and 3.7e-8. It is not in, because
  it does not move every file towards what it states (`nist_ctc_02`'s AP242
  volume goes from 6e-9 to 2.7e-7 away, `nist_ctc_05`'s AP203 one from
  8.4e-7 to 9.1e-7, `ctc_02_asme1_rc`'s from 2.1e-5 to 2.7e-5), and it moves
  twelve files' accepted numbers. The edges left are those whose 3D curve
  misses the surface too: they need the intersection of their two faces.

### One of NIST's files comes in loose

- **Symptom:** `check_geometry` finds `nist_ctc_02_asme1_ap203` loose: a
  vertex's 0.0074 mm tolerance reaches an edge 8.7e-5 mm away that it does
  not bound. It encloses the right volume.
- **Cause:** the file's own geometry: its edges lie up to 0.035 mm off their
  faces, so the vertex that joins them needs that tolerance.
- **Where:** the STEP import, `src/cad/CADKernel.cpp`.
- **Likely fix:** none in the reader short of moving the file's edges; the
  same rebuild as [the entry above](#a-step-files-edges-that-miss-their-faces-read-back-elsewhere)
  would.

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
(docs/assemblies/routing.md#route-edits-off-the-frame). A film does not
pay it: a display pose draws the routes it moves carried by their nodes
or solved off the frame, without writing them
(docs/assemblies/README.md#routes-at-a-display-pose).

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

## Assemblies

### A placement whose part is not in the project is left out without a word

- **Symptom:** a project file whose assembly names a part the project does
  not hold (edited or merged outside the app; `delete_part` refuses a placed
  part) opens with no warning, and the placement is missing from the picture,
  the BOM and its mass. Only `check_model` reports it (`part_missing`).
- **Cause:** `assembly::Flatten` skips such a placement, so the BOM's own
  "references a missing part" is never reached.
- **Where:** `src/core/AssemblySolve.cpp` (`FlattenInto`), `src/ui/Bom.cpp`.
- **Likely fix:** say it where the project is opened, and give the BOM the
  placements the walk left out.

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
