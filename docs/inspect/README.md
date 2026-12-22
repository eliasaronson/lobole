# Inspection

The "is it right?" toolset: measuring, mass properties, looking inside,
checking for clashes and floating parts, checking the B-Rep, and comparing
against a reference. Every inspection a person does by clicking, an agent can
do over RPC with the same numbers, and every verdict says how it knows.

Core code is `src/core/Measure.{h,cpp}` (measurement, contact, sections,
comparison, geometry checks), `src/core/MeasureSight.{h,cpp}` (ray casting
and line of sight across placed assemblies) and `src/core/MeshCollide.{h,cpp}`
(triangle clash and segment tests). A part's mass and the area a plane cuts through it are
`src/core/PartMeasures.{h,cpp}` (`partmeasure::MassOf`,
`partmeasure::SectionOf`, `partmeasure::ResolveBodies`; a part's body
count and measured box, `partmeasure::BodyCount` and `partmeasure::BoxSize`), on a
`const Document&`: `mass_properties` on a part and `section` answer with
them, and a [requirement](../requirements/README.md#measures) and a
[design sweep](../requirements/README.md#design-sweep)'s point read them,
so the three agree. The RPCs are in `src/remote/RemoteMeasure.cpp` (measure,
mass and geometry queries, sections), `src/remote/RemoteContact.cpp`
(interference, contact, near, insertion, seals, containment) and
`src/remote/RemotePrintFit.cpp` (print checks, tolerances and fits); the measure
tool's GUI in `src/ui/MeasureActions.cpp` and `src/ui/MeasureOverlay.{h,cpp}`.
`describe {method}` is the authority for any RPC's parameters and response
shape (`describe {area: "measure"}` lists them); this page is what they mean.

Two rules run through all of it:

- **A number says what it is of.** `0.000 mm` between two edges that meet at
  a corner is true and useless; "touching — 90° between the face normals" is
  the same geometry, said. Every readout carries its basis, units and
  qualifier.
- **A verdict says whether it was checked.** A sweep that ran out of budget
  is not a clean sweep. Verdict RPCs attach a `receipt`
  ([../scripting/rpc.md](../scripting/rpc.md#what-a-response-carries)) whose
  standing is `unverified` whenever an oracle could not run.

Kernel queries never modify their arguments: every boolean in `Measure.cpp`
goes through `BuildQuery`, which runs it non-destructive, because an
OpenCASCADE boolean writes p-curves onto its arguments' edges and two threads
querying pairs that share a body otherwise corrupt the heap.
`test_conventions.cpp` fails on a boolean built any other way.

## Measure

**RPC.** `measure {a, b?, kind?, distance_kind?, mode?, within_mm?, part?}`. Each side
names one thing: `{feature_id, element}` for a face or edge,
`{feature_id}` for a whole body, or `{occurrence: id|name|"Unit/Part"}` for a
placed part; each side may carry its own `part` or `occurrence`, so one
measurement can span two parts or two occurrences.

- `{a}` alone: that thing's own measure — face area, edge length, the shape
  kind, radius and diameter for a round face or edge; a body reports volume,
  surface area and bounding size.
- `{a, b}`: distance, the closest points, a signed `delta`, and
  `overlap_volume_mm3` / `clash` for two whole shapes.
- `distance_kind`: `minimum` (default), `maximum` (the clearance question),
  `centres` (hole spacing — a circle's or bore's true centre, not a point on
  its rim).
- `kind: angle | both` adds the angle. Between two planar faces it is taken
  between the outward normals (adjacent box faces read 90°, opposite ones
  180°); when either direction's sign is arbitrary, as a line edge's is, it
  is unsigned in 0–90°. `basis` says which. An element with no direction (a
  sphere, a spline) refuses rather than inventing an axis.
- `mode: mesh` takes the minimum distance off the triangles, ± the
  `tolerance_mm` it reports (the two meshes' deflections summed), for pairs
  where the exact extrema search is pathological (every face pair equally
  far, nothing prunes).
- `within_mm` (with `mode: mesh`) asks only whether the two
  [come within a distance](#within-a-distance).

### Measuring inside a sub-assembly

In the viewport's measure tool a face, edge or corner pick names the
TOP-LEVEL occurrence it is under, which for a part inside a sub-assembly is
an assembly: no bodies and no faces of its own. The pick also keeps the path
below it to the leaf (`MeasureState::Element::innerPath`, from the picked
mesh's `DocumentRenderMesh::innerPath`), and it is measured against that
leaf's part where the tree places it. Without it the FS car listed a pick on
"Aero (car)" as "edge (no longer in the model)" and could not measure from
"Systems (car)" to it (`measure/between_sub_assemblies`).

### Within a distance

`measure {a, b, mode: mesh, within_mm}` answers `within` and
`tolerance_mm`, and no `distance`. The walk over the two meshes' trees
looks for any triangle pair within `within_mm` plus the two deflections,
prunes every box further than that and stops at the first pair it finds
(`collide::Within`; body pair by body pair, `Measure::MeshWithin`), where
the minimum has to visit every pair that might still beat the best so far.
`within: false` proves the exact surfaces further apart than `within_mm`;
`true` says they may be within it, which is the question a caller that
then asks the exact contact puts to every candidate pair: the car's joint
finder (`fs_mount.touching`) asks it of 481 pairs, which the minimum
answered in 4.4 s and `within_mm` in 2.2 s on the same saved car, the same
193 pairs within and 288 not. Its leaves pass over a triangle pair by the
pair's boxes and by [the planes](#a-triangle-beyond-the-others-plane), as
the minimum's walk does.
It is refused without `mode: mesh` (an exact distance has no early end),
without `b`, against a datum, a point or a mesh body, and for a value that
is not a number of 0 or more.

**Exact distance between whole shapes** (`ExactDistance`,
`src/core/Measure.cpp`) asks the meshes where the answer is and the B-Rep
what it is. The cached meshes name every face pair whose triangles lie within
two deflections of the nearest; a pair whose triangles are further from the
best exact answer found than the two deflections together cannot beat it and
is skipped; the rest are single face-pair extrema (`Extrema_ExtFlag_MIN`),
run on up to eight threads, each on copies of its own
([below](#exact-refinement-on-private-copies)). A list longer than 128 pairs is asked again of meshes ten
times finer, built on copies so the document's triangulation is untouched.
Only a list past 4096 pairs goes to BRepExtrema as two whole shapes. The cap
is fixed, not derived from the thread count, so a one-thread run gives the
same answer bit for bit. Extrema write nothing onto the shapes (unlike a
boolean, [below](#query-booleans-are-non-destructive)); the meshes are built
before the workers start, and a sweep warms every one first
(`collide::Warm`).

Between two whole occurrences (`Measure::DistanceBetween`) that runs body
pair by body pair, closest conservative box first, and stops at the first
pair whose boxes are farther apart than the best distance found: a box gap
is never more than the pair's distance, so no pair past it can hold the
minimum. The answer is the walk over every pair's: the smallest distance,
and among equal ones the first pair in body order, whatever order they were
asked in. A 27-body steering column measured against a frame tube asked
every body, 185-380 mm off, after the bearing 0.05 mm from it (7.6 s); the
car's mounting round's 536 measures went from 580 to 411 CPU seconds, every
answer the same.

Where nothing prunes, nothing does: two parallel walls of a battery box, a
hundred faces each and 116 mm apart, put 750 face pairs at the same
distance, and every one is asked (3-4 s on every core). Equal distances are
real ties, and the first pair in the list among them is the answer, so a
pair that could tie is never skipped.

### Exact refinement on private copies

Reading shared topology costs more than it looks. Every step down a face (an
edge, its vertices, a p-curve) multiplies `TopLoc_Location`s, and each product
takes a reference on the location it came from. A face's location and the
datums inside its edges are the same objects in every worker, so workers that
refine pairs of the same faces pass those reference counts' cache lines
between cores. A 96-sided shaft in its bore (674 planar pairs) took 20 CPU s
on 22 threads against 1.2 on one, in the same second of wall time; the whole
test case 73 CPU s against 6.8.

So each worker asks BRepExtrema about copies it owns: `PrivateFace` copies
the face's TShapes, geometry and triangulation (`BRepBuilderAPI_Copy` with the
mesh, so BRepExtrema bounds it from the same triangles and answers to the bit
what it did on the shared face), and gives it a location of its own (none for
an identity, otherwise the same transformation in a new datum). What stays
shared inside OpenCASCADE, its common allocator's count among it, still grows
with the threads, so the loop runs on at most `kRefineWorkers` (8) threads.
Measured on 22 hardware threads, both a planar case and a lofted one (63
pairs) were fastest at 8, and 12 or 22 took as long for 1.5 to 3 times the
CPU:

| threads | 674 planar pairs, before | after | 63 lofted pairs, after |
|---|---|---|---|
| 1 | 1.2 s wall, 1.2 CPU s | 1.0 s, 1.0 | 1.0 s, 1.0 |
| 4 | 1.0 s, 4.0 | 0.43 s, 1.6 | 0.31 s, 1.2 |
| 8 | -- | 0.32 s, 2.5 | 0.20 s, 1.5 |
| 22 | 1.0 s, 20 | as at 8 | as at 8 |

The cap bounds the threads only; which pairs are refined, and so the answer,
does not depend on it. `test_measure.cpp` "Refining many face pairs on every
core costs about what one core does" holds the CPU of an every-thread call
under six times a one-thread call's (about 2.4 measured, 1.5-2 on a loaded
machine; 15 with shared faces, 7 with private copies and no cap). The
car's mounting round, whose exact measures all come through here, went from
145 to 130-133 CPU s with every answer the same; its wall time (72-75 s) did
not move.

### An exact zero ends the refinement

A distance is never negative. Once a face pair answers exactly 0, no other
can be smaller, and the points reported are those of the first pair of the
list at the minimum, so only a pair EARLIER in the list can still matter (by
tying). The refinement keeps the smallest index that answered 0 and asks no
pair after it. Which pairs are skipped depends on which worker got where;
the answer does not, because every pair before the list's first zero is
still asked: the distance and the points are what refining every pair
gives, to the bit.

Parts in contact are the case. Their meshes cross, the list holds every face
pair within the slack, and the search for a pair whose surfaces meet runs in
blocks of 32 so that the answer does not depend on the workers' order: a
block was refined to its end though its first pair had answered 0. A bolt
head on its washer, a tab on its tube, one sheet of a box on the next: the
Formula Student car's clash sweep confirms 1028 leaf pairs exactly, 915 of
them touching and 709 of those at exactly 0, and three quarters of the
confirmation's CPU was BRepExtrema's edge-to-edge search (a global
minimisation per edge pair) on pairs that could not change the answer. A
contact the kernel reads as 4e-16 (a plane tangent to a cylinder) is not an
exact zero, and its block is refined to the end as before.

`test_measure.cpp` "Two bodies in contact stop refining at the first exact
zero" holds three contacts to the answer refining every pair gives
(`Measure::testing::Shortcuts(false)`), on one thread and on all,
and counts the pairs asked (`RefinedFacePairs`): two stacked 96-sided posts
ask at most 4 where they asked a block of 32.

### The meshes' floor passes over a body pair

Between two sets of bodies (a contact check's distance pass, a clearance, a
`measure` between two whole occurrences) the body pairs are asked closest
box first, and a pair whose boxes are farther apart than the best distance
found is not asked. A box is a poor floor where it matters: a diagonal
tube's box holds most of what stands near it, and a part beside a frame of
150 tubes has dozens of tubes whose boxes meet its own. Each was measured
exactly, and the exact distance of a pair that is merely NEAR is the
expensive one: every face pair within reach of the meshes' gap, each a
global search edge against edge.

The meshes give a better floor: a pair's distance is at least its
tessellations' less the two deflections. So among pairs whose boxes are as
near, the pair whose meshes are nearest is asked first, and a pair whose
floor is past the best distance in hand is passed over (`MeshFloor`,
`Measure.cpp`). The minimum is the same whatever the order: a pair passed
over is further than the best, and where `measure` gives a tie to the
earlier body pair, a pair that could tie is still asked. A contact check
reuses the mesh distance its overlap pass took (the one that proves a pair
needs no boolean); a clearance and `measure` ask it only of a pair they were
about to measure exactly, so no mesh is built that the exact distance would
not have built.

The Formula Student car's frame against its seat, touching at one tube, was
22 s of the clash sweep's exact confirmation: every tube whose box met the
seat's was measured after the touching one had answered 1e-13.
`test_measure.cpp` "A body pair the meshes put past the best is not asked
exactly" holds a bracket with twelve tubes in its hollow to the answers
asking every pair gives (distance, points, the tie to the earlier body) and
to two exact asks where there were twelve (`Measure::testing::ExactBodyPairs`).

### Crossing tessellations are not contact

Meshes that touch or cross say nothing about the solids. A chord of a
concave face (a bore, a ring's tooth space) stands proud of the surface by up
to the deflection, so a shaft 0.01 mm inside a bore meshed at 0.1 mm crosses
it while the solids are apart. `ExactDistance` refines the face pairs within
the slack exactly in that case too, and a pair whose surfaces really cross
answers 0 itself. It used to return 0 the moment the meshes crossed, with no
closest points: a planet pushed toward its ring read as touching 0.04 mm
before it did. When the meshes cross it does not re-mesh finer (seconds on
a gear), and a pair found whose surfaces cross ends the search, so two
solids that really interpenetrate still answer in about a second. It ends
between fixed blocks of 32 pairs of the (sorted) list, every pair of a block
refined: when it ended as soon as any worker found one, which pairs had been
refined -- and so a touching pair's distance (0 or 1.4e-14) and points --
was whichever got there first, and a contact requirement's detail moved
from one check to the next. A pair list past the 4096 cap answers 0 without refining: two
shapes that overlap that widely are the overlap pass's question, and
BRepExtrema over two interpenetrating solids takes minutes.
`test_measure.cpp` "A shaft whose mesh crosses its bore's is measured, not
called touching" and "A touching pair whose meshes cross reads the same
every time".

Between two whole shapes `measure` also reports `overlap_volume_mm3` / `clash`.
When the distance it has just measured is positive, the surfaces meet
nowhere, so the solids overlap only if one lies wholly inside the other; one
vertex of each solid classified against the other settles that, and the
boolean is not run. Measured on a 70 mm planetary gear set (herringbone teeth
0.1 mm apart): a sun and planet 15-24 s before, 0.6-1.3 s after; a planet in
the ring 29-32 s before, 4-6 s after; the same sun and planet with
twisted-extrude (helicoid) teeth 21.5 s before, 0.5-1 s after. A face or edge pair asks
BRepExtrema for the minimum only, not MINMAX.

**GUI.** The Measure tool (toolbar, `Ctrl+Shift+M`) works on part, assembly
and CAM job tabs. It picks faces, edges, whole bodies, whole occurrences, and
corners.

- It **seeds from the selection**: select two faces, arm it, read the answer.
- **One pick** reads out that element's own measure; **two** their distance
  and angle; **more than two** of one kind their total length or area (a mix
  refuses and says why).
- **The readout leads with the number that is not degenerate.** Touching or
  intersecting elements lead with the angle; parallel ones lead with the
  separation ("parallel, 45.000 mm apart"); otherwise distance then angle.
- **It is drawn on the geometry** on the on-top overlay channel, so a
  thickness through material is visible: a dimension line with arrowheads,
  witness lines, and the value in a pill at its midpoint; an arc for an angle.
  For parallel elements the dimension is placed by projecting one element's
  centroid onto the other, not at the arbitrary point pair the extrema solver
  returns. The picture and the text come from one computation
  (`UpdateMeasureReadout` fills both), so they cannot disagree.
- **Hover** measures the element under the cursor against what is picked
  (or reads its own measure with nothing picked), drawn dimmed; cached on the
  element, the pick and the document version, not recomputed per frame.
- **Pin** keeps a measurement drawn while you take the next; pinned rows
  highlight their dimension on hover and drop themselves when an edit breaks
  a reference. Measurements are session state, never saved.
- The readout uses the document's units. **Copy value**, and **create a
  variable from a measurement** (written in storage units, so it parses as an
  expression).
- Rows name what was picked in words ("Board — top face", "Bracket — Ø25
  bore"); the stable name is the tooltip.
- A **corner** is where two named edges of a face meet. A raw vertex has no
  stable name (the element map names faces and edges), but the pair of edges
  does, so a corner is stored as the two edge refs. One corner reports its
  coordinate; two report the exact distance between them. A pair of edges
  that meets at two vertices (a cylinder's seam) is refused as ambiguous.
- A tab switch, entering sketch mode, or re-arming clears the tool.

`measure_smoke` covers the RPC; a parity phase in `remote_smoke` asserts
that a measurement taken by clicking two occurrence faces and the same one
taken over RPC give the same numbers.

## Mesh bodies

A [mesh body](../interchange/README.md#mesh-bodies)'s triangles are its
geometry, so what is measured on it is exact to the mesh
(`src/core/MeshMeasure.{h,cpp}`).

- **On its own**, `measure {a: {feature_id}}` (or its one element) gives
  `kind: mesh`, the triangles, components, `closed`, `surface_area_mm2`,
  `size` and `boundary_loops`, and `volume_mm3` when it closes. When it is
  open the volume is null and `volume_refused` names the loops and where to
  close them (MeshLab, Blender, the scanning app). `list_elements` lists its
  one element with the same statistics and the median edge length, and
  never trips `max_faces`.
- **A point on a body** is `{feature_id, point_mm: [x, y, z]}` on either
  side of `measure`: snapped to the nearest surface point (a mesh's by its
  tree, a B-Rep's exactly), and the reply's `snapped_a` / `snapped_b` give
  the snapped point and `moved_mm`. They also say whether the point was
  INSIDE the material: `inside`, and `signed_mm`, which is `moved_mm`
  negated inside, so a point buried 4 mm in an upright reads -4 (a depth)
  and not "4 mm clear". A point inside any of the side's solids is inside,
  whichever surface it snapped to (a B-Rep by `BRepClass3d_SolidClassifier`,
  a mesh body by its generalised winding number, over a half); one already
  on the surface is not. Two points measure point to point.
- **Between a mesh body and anything else** the minimum distance comes from
  `mesh::Bvh`; a B-Rep side is tessellated on a copy at a thousandth of its
  size, and that deflection is the reply's `tolerance_mm` (0 between two
  meshes). Only the minimum and `kind: distance` are answered; anything
  else is refused, naming them.
- **`mass_properties`** uses the divergence theorem over the triangles
  (`mesh::ComputeMassProperties`: volume, area, centroid, inertia) for a
  closed mesh, and refuses an open one naming its loops.
- **`interference`, `contact_report` and motion studies** read a mesh body
  on a part tab and in an assembly alike, off its triangles
  ([mesh bodies in the contact checks](#mesh-bodies-in-the-contact-checks)):
  a closed pair's overlap weighed by manifold, an open mesh's crossing a
  clash with no volume, every number to the `tolerance_mm` it states.
- **Exact mode** in a measurement -- `measure`, a `clearance` requirement,
  `motion_clearance` -- refuses a mesh body by name
  (`meshmeasure::ExactRefusal`). A reference mesh body is measured when
  `measure` names it by `feature_id`.
- **The Measure tool** keeps the point clicked on a mesh body (a `Point`
  measurable, like a corner), and measures point to point or point to
  anything.
- **`check_print`** reads a part of mesh bodies off its triangles
  (`printcheck::CheckMeshes`): the bed by the lowest vertex, the shells by
  the closed components, the overhang by each triangle's normal (a ceiling
  counts as 90°), the clearance between bodies by their trees, the bed fit
  by the vertices. Bridges, stacking and slender read a B-Rep's surfaces and
  are skipped saying so; chords do not apply. An open mesh body is refused
  for printing, naming its holes and where to close them. A part mixing
  mesh and B-Rep bodies is refused: check either set with `bodies`.

## Datums

A scan is measured through the datums fitted to it
([datums on a scan](../modeling/README.md#datums-on-a-scan)): a side of
`measure` may be `{datum: <id or name>}`, a DatumPlane or DatumAxis of the
part (on its tab, or with `part`), measured exactly as the plane or line it
is (`MeasureDatums`, `src/remote/RemoteMeasure.cpp`).

- **On its own**: its `kind` (plane or axis), `origin_mm` and `normal` or
  `direction`.
- **Against a bare point** `{point_mm: [x, y, z]}` (a point in space, not
  snapped to a body): the distance to the plane or line, the foot of the
  perpendicular as the closest point, and for a plane `signed_mm` (positive
  on the normal's side). `kind: distance` only.
- **Against another datum**: `angle_deg` -- two planes between their
  normals (0-180), two lines unsigned in 0-90 (an axis's sense is
  arbitrary), a line against a plane 0-90 -- and `basis` saying which;
  the minimum distance (0 where they meet or cross, the offset when
  parallel) with the closest points; and `parallel`.

A face, edge or body against a datum is refused naming the sides that are
accepted, as is a datum with an `occurrence` (in an assembly, `frame`
`{occurrence, frame: <datum>}` gives it placed in the world).

## Mass properties

`mass_properties {body?, part?}` → per body `volume_mm3`, `surface_area_mm2`,
`center_of_mass_mm`, `inertia` (3×3 about the centre of mass), `material`,
`density`, `mass_g`, a measured `bbox` and a box along its own axes
(`obox_mm`, [the oriented box](#the-oriented-box)), each row's `body` its index
among the part's bodies (a Derived ghost is not weighed, and the rows after
it keep their own indices and boxes); plus `total {volume_mm3,
center_of_mass_mm, center_of_mass_from, mass_g}` and `bbox_mm {min, max,
size}`, the measured box of everything it weighed together (on an assembly,
every visible leaf where the solve put it). The total's centre is weighted
by MASS when every body's density is known (`center_of_mass_from: "mass"`);
when one is not, `mass_g` is null and the centre is the VOLUME centroid,
labelled `"volume"`, since it is the centre of mass only if everything
shares one density. An assembly's occurrence rows say the same of each
occurrence. `part` names a part to read without switching to it, or an
assembly (by name or slot id), which is weighed as its own tab would weigh
it, from any tab.

**An open body has no mass.** A body with a shell outside every solid, or
a loose face (`CADShape::OpenPieces`) -- a surfaces-only STEP, an IGES that
did not sew -- encloses no volume, so `mass_properties` refuses it, naming
the body and how many pieces are open, as it refuses an open mesh body
(`Measure::MassOfBodies`). It used to report the divergence theorem's
number (190,183 mm^3 for a damper's open body) and a centre from it, and a
mass override put a catalogue mass there; `set_mass_override` on an open
body is refused too. Close it in the source, or model the part's solid and
keep the import as a reference; an Import's `split_shells` makes each open
shell a body ([importing into a part](../interchange/README.md#importing-into-a-part)).

**Two inertias, and only one is a mass's.** A body's `inertia` is the
VOLUME's second moment -- mm^5, unit density -- about the body's centre,
world axes; dividing it by `mass_g` gives a number with no meaning. `inertia_g_mm2` is the
MASS's, g mm^2, world axes, about the centre of mass of its row: on each
body (its `inertia` times its density), on the part's `total` (every body
carried to the common centre by the parallel-axis theorem), on each
assembly occurrence (its part's, turned with its placement) and on the
assembly's `total` (every occurrence carried to the assembly's centre of
mass). Where a mass is unknown it is absent and `inertia_why` says which
row has no material; `total.printed` keeps its own as-built inertia.
A part's body row also carries
`volume_uncertainty_mm3` and `area_uncertainty_mm2`, how far each figure
can be off, where that is not zero: a body with a face
[the integrator](#the-face-by-face-integrator) had to check. Past 1e-9 of
the figure (the kernel cases' floor) `warnings` names the body and the faces
whose estimate did not settle, and `compare_geometry` repeats the warning
beside its volumes. `get_state`'s digest stays a bare `volume_mm3`; an
assembly's occurrence rows carry no uncertainty yet. Density comes from
the body's material, or its [mass override](#mass-overrides); a body with
neither has no mass rather than an assumed density, and the BOM names it
in `warnings`. On an assembly tab without `part` it aggregates every visible
occurrence in world space. Its bbox is measured off the surfaces, and so are
`get_state`'s and every mutating reply's `digest`: the conservative bound
wraps a B-spline face by its control points, which read a STEP bracket's box
five times its size. The measured box is memoized on the shape, so a body
pays for it once per regeneration
([bounding boxes](../modeling/README.md#bounding-boxes-are-memoized-on-the-shape)).
A PRINTED part's bodies also carry `printed`, what the slicer's walls,
shells and infill weigh at its slicer settings, and `total.printed` their
sum ([printed mass](../tolerances/README.md#printed-mass)); `{why}` when a
setting is unstated. On an assembly each occurrence says `mass_from`
(printed or solid), and `total.printed` weighs the assembly as built: its
printed parts' occurrences printed, the rest solid, with the inertia about
that centre (`inertia_g_mm2`).

The Properties dock shows the same numbers for the active part (cached by
document version), and a centre-of-gravity marker can be drawn in the
viewport.

### Mass overrides

Some bodies are what geometry cannot weigh: a CFRP/Nomex sandwich panel
that no library row is, a bought sealed unit (a cell, a motor) modelled by
its outside with its inside left out. Their volume times their material's
density is wrong, and so is every centre of mass and inertia built on it. A
body's mass override says what it weighs instead. It is not the fix for a
part modelled as its envelope -- a solid tyre, a solid tank: that part is
modelled in its real shape, wall and all
([designing a real thing](../modeling/design-realism.md#mass-is-honest)).
The override says what a body weighs; the material still says what it IS
(its look, a study's stiffness, its grade on a drawing, its CAM class).

`set_mass_override {feature_id | body | body_name, density_kg_m3? |
mass_g?}` addresses a body as `set_material` does and writes its creating
feature (`Feature::MassOverride`, saved as `mass_override`). One form,
never both; neither clears it; a value that is not positive is refused.
The body context menu in the feature tree has the same (Mass override:
none, a density or a mass, the fields starting at what the body weighs
now).

- `density_kg_m3`: its stuff weighs this per volume. A property of the
  stuff, so it is continued exactly as the material is
  ([the feature that holds a material](../rendering/materials.md#the-feature-that-holds-a-material)):
  through a Boolean, a body pattern or mirror and a Split, and into a
  Derived copy.
- `mass_g`: this one body weighs exactly this, spread evenly over its
  volume. A property of that body, and it follows the body: a Boolean or a
  Cradle makes its target over, so the body it makes keeps the mass (a
  bought motor drilled for its mounts still weighs its catalogue mass:
  what the tool adds or removes is not weighed), and a Split shares it
  among its pieces by their volumes (a Split of a 9 kg motor is two halves
  of 9 kg, not two 9 kg halves). A mirror keeps it on the seed and
  weighs the reflection the same, and a seed fused with its own
  reflection both shares ([mirror](../modeling/README.md#mirror)). A
  linear or circular body pattern of it, or a body further down from a
  Split of it, has a share that cannot be told and carries none; a
  Derived copy, which is the same body, does.

An override on a feature whose body a later feature took over (a Boolean
target, a linear pattern's seed) would change nothing, so
`set_mass_override` refuses it, naming the body and the feature that
holds it now, and leaves the document as it was.

`Measure::MassOfBodies` is the one reader, so everything that weighs a
body follows it: `mass_properties` (a body, a part, an occurrence, an
assembly's total, with its centre of mass and `inertia_g_mm2`), the BOM,
requirements and design sweeps on a mass, motion and contact. An override
makes the mass known on a body with no material, and wins over an
occurrence's material (that changes what the bodies are made of, not
what a body was declared to weigh). A study weighs the body's
elements by the override's density (a `mass_g`'s over the body's volume)
where it needs one, modal or under gravity (`fem::StudyMaterialRow`), and
its input key hashes it; a study's own material still replaces everything.

**A report says when a number is an override.** Each body row of
`mass_properties` has `mass_source`: `material`, `density_override` or
`mass_override`, beside the `mass_override` it was given (and `density`,
the effective one). A part's `total`, each assembly occurrence row and the
assembly's `total` list the overridden bodies in `overridden`; a BOM row
does too, and the BOM panel stars its mass and names them in the hover.
The Properties dock says "Includes a mass override" with the names.
A fourth source, `laid_up`, is a body a part simulation's shells give a
laminate, weighed as built and as the BOM weighs it
([simulation](../simulation/README.md#laid-up-mass)); a `mass_g`
override still wins over it.

The override is out of the regen chain hash, as the material is: setting
one is a cache hit and a restamp, never a rebuild.

### A part's mass

A bought part weighs its datasheet's mass, and it usually has several
bodies (a motor's housing, its cover, its plate). `set_part_mass {part?,
mass_g | from_source: true, basis?, note?}` says what the WHOLE part
weighs (`PartMass`, `src/core/MassBasis.h`, held by the part document and
saved as its `part_mass`). It is shared among the part's weighed bodies by
volume at every reading (`Measure::MassOfBodies` with the part's share,
`Measure::MassOfPart` for a whole part), so a body added later takes its
share and the centre of mass and the inertia follow the bodies: each body
weighs its share spread as its volume is. A body with a `mass_g` override
of its own keeps it and is left out of the sharing; a part mass smaller
than those overrides is refused, as is one where every body states its own
and none is left to take the rest (and `set_mass_override` refuses a
`mass_g` that would weigh more than the part). It wins over the bodies'
materials, density overrides, an occurrence's material and a laid-up mass.

`from_source: true` instead of `mass_g` is the
[source's](../assemblies/README.md#part-sources) `catalogue_mass_g`, read
at every reading, so the mass and the purchase order cannot drift apart:
editing the catalogue mass moves the part's mass at the next read.
`set_part_mass` refuses it on a part whose source gives none, and
`set_part_source` refuses to drop the catalogue mass a part weighs by.

Each body row of `mass_properties` says `mass_source: "part_mass"` and the
part's `total.part_mass` names what it was ({`mass_g` | `from_source` with
`catalogue_mass_g`, `basis`, `note`}); the overridden lists name those
bodies, so the BOM stars the part's mass. The mirrored hand weighs the
same, its centre reflected. Like an override it drives no geometry and is
out of the regen hash: setting it moves the save stamp, not the Version, so
a reader that keeps a mass (the Properties dock) keys on the save stamp.
Every reader that weighs a part goes through `Measure::MassOfPart`: an
assembly's total, the BOM, a requirement and a sweep on a mass, motion and
contact. A study does not: it weighs its elements by the materials and
overrides (`fem::StudyMaterialRow`).

### Where a number came from

A mass override, a part mass and a
[mass item](../assemblies/README.md#mass-items) each take `basis`: `measured`, `datasheet` or `estimate`, with a `note`.
None is `unset`, and is reported as unset, never as one of the three; a
basis or a note with no mass is refused, as is a basis that is not one of
the three (`MassBasis`). A body row with a declared mass says its `basis`.
Every total whose mass is known has `by_source`: grams by `material`,
`laid_up`, and by each basis of what was declared (`measured`,
`datasheet`, `estimate`, `unset`), summing to its `mass_g`; an as-built
printed total adds `printed`. How much of a total is somebody's estimate
is one read.

### The oriented box

Beside every world box, `obox_mm` is a box along the body's OWN axes:
each body row's, and the top level's for everything weighed together (an
assembly's too, every visible leaf where the solve put it). `{size, axes,
center, axes_from, note?}`: the sizes in mm largest first, the three unit
axes in that order, the centre in world mm. A part lying at 30 degrees, or
a scan imported at whatever angle the scanner held it, reads its own
length without being turned by hand (`Measure::OwnAxesBoxOf`,
`src/core/MeasureExtents.{h,cpp}`).

- **The axes** are the principal axes of the volume's inertia -- the one
  the same reply reports, combined over the bodies by the parallel axis
  rule -- so a mesh body and the B-Rep it was made from agree.
- **The sizes** are measured along them exactly: a B-Rep's tight box in
  that frame (the [located-box memo](../modeling/README.md#bounding-boxes-are-memoized-on-the-shape)
  keeps it, so a repeat call does not pay again; the first call bounds the
  bodies, and each body's curved faces, on every core), a mesh's vertices. The
  box is the body's own for any body with three distinct moments; it is
  not promised to be the smallest box that fits.
- **Equal moments** leave axes that are not the body's. When two agree
  within 1% of the largest (a square or round section, a long thin bar),
  the axis of the odd one stays, and the two across it are the smallest
  rectangle round the body seen along it: `axes_from:
  inertia_and_outline`. When all three agree (a cube, a sphere), the first
  axis is the world axis -- Z, then Y, then X on a tie -- giving the
  smallest box, the others that rectangle: `world_and_outline`. Either
  says so in `note`; otherwise `axes_from` is `inertia`. The rectangle is
  taken round the mesh's vertices or the B-Rep's tessellation (remembered
  by the shape), and of rectangles within 0.1% of the smallest, the one at
  the smallest angle from the world axis nearest the plane wins, so a round
  body answers the same axes every time. A cube turned about one world axis reads its own sides; a cube
  turned off every axis does not, and the note says why.

### The face-by-face integrator

Every volume, centre, inertia and area above comes from `cad::Integrate`
(`src/cad/Integrate.h`): `CADShape::Volume` and `ComputeMassProps` call it
through the volume cache, and a shape measured once (a boolean's overlap, a
piece of a split, a sweep's sign check, the FEM mesh check) through
`cad::VolumeOf` or `Integrate` itself. `BRepGProp::VolumeProperties` is
called nowhere else (`tests/test_conventions.cpp` says so); a face's area
used only to choose or sort faces still comes from `SurfaceProperties`.

The cache is keyed on the TShape and holds the integral of the TShape in
its own frame (unlocated, forward); a lookup carries the centre and the
inertia through the shape's placement and negates the volume of a reversed
one. So a body reads the same bits whichever placement asked first, and the
mass properties of an unchanged body are a lookup. `Volume` integrates the
volume's figures alone; `ComputeMassProps` adds the area to the entry. The
two groups converge separately, so a figure is the same whether it was
integrated alone or with the other. A location that scales is integrated
where it is, uncached.

It integrates each face alone, about the centre of the shape's box, and sums
the faces in explorer order, so a shape gives the same bits every time. The
suspect faces' second estimates run on every core (each reads only its own
face's geometry); the sum is still taken in explorer order, so the bits are
the serial run's. A body is integrated whole after every boolean that made
it (the refusal below and every mutating reply's digest read its volume),
and a fused wing's suspect faces were most of that. A
face first gets the fixed rule's figure (`BRepGProp_Vinert` and
`BRepGProp_Sinert` on that face). That rule runs one Gauss rule along each
edge's p-curve and one across u from the face's lower u bound, which is
exact only where the integrand is smooth along both. So a face is
**suspect** when a p-curve is not a line or a conic, or when its surface
has a knot line inside the face (a B-spline surface, or a revolution or
extrusion of a B-spline curve). A suspect face gets a second estimate of the
same Green's-theorem integral: each p-curve cut at its own knots and where
it crosses a knot line of the surface, the span across u cut at the
surface's u knots and into quarter turns where u is an angle, then every
piece halved until two estimates agree to 1e-13 of the body's scale, at
most six times. The scale is the sum of the faces' volume magnitudes (times
the box's half diagonal for a moment, its square for the inertia) and the
sum of their areas. The fixed figure stands when it is within 1e-12 of that
scale of the second estimate; otherwise the second one is used. Each figure
carries an uncertainty: the last halving's change, plus the gap to the
fixed rule where that stood.

The span across u is cut at each of the surface's u knots for every point
of the rule along the edges, so where v has fewer knot lines inside the
face the inner integral runs across v instead (Green's theorem either way
round): an extrusion of a 360-span cam profile has all its knots along u,
and its side face with a hole took 0.74 s a level that way and 0.012 s
across v. Across a plane, or along an extrusion's rulings, the inner rule
is exact and is not halved. A face's second estimate may make 4 million
surface evaluations, every level together (the cam's planar cap makes
650 000, the thread's hardest face 270 000); a halving that would pass that is not taken, and the face is
reported unconverged rather than holding a measure for minutes. `LOBOLE_TEST_INTEGRATE_HALVINGS` (0 to 6) caps
the halvings for a test: at 0 every suspect face is left unconverged, which
is how `mass_uncertainty_smoke` sees an uncertain figure reported.

Those two thresholds come from `tests/test_integrate.cpp`. On faces where
the fixed rule is exact (boxes, cylinders, cones, spheres, tori, each given
a second estimate as if suspect) the two estimates sit at most 6e-14 of the
scale apart, rounding. The smallest gap on a face where the fixed rule was
wrong was 4.5e-12. A halving after the knot cuts moves a figure by 2e-15 of
the scale or less, except on rational p-curves and some thread faces, which
settle within three halvings.

The uncertainty is the integration's, not the model's. The closed form of
a tube joined with nine bars is 7.5e-7 mm³ above both the integrator and
the adaptive rule at 1e-10, which agree to 1.2e-8: the intersection curves
are B-spline approximations. Rounding over the 8280 faces of a level-3
Menger sponge is 6e-8 mm³ in 10⁶.

## Sections

**The number.** `section {base_plane | normal + (origin | offset),
offset?, part?, bodies?, regions?, loops?, enclosed?, direction?}` returns the cross-section area (`area_mm2`) where a plane cuts the
bodies — on an assembly tab, every visible occurrence in place. `offset` is
mm along the normal; omitted, the cut goes through the middle of what is
shown and the chosen offset comes back. `regions: true` adds each connected
island `{area_mm2, centroid}` and `region_count`: the total cannot say whether
material is where you think it is, an island can. `loops: true` adds each
island's outline as line/arc/other segments, for recovering the shape of a
part you did not draw, and the islands with it whether or not `regions` was
asked for. `bodies` (body names or the feature ids that created
them; part tabs only) cuts just those bodies, and an unknown one is refused
naming the bodies there are. An unknown `base_plane` is refused.

A [mesh body](#mesh-bodies) is cut by its slice, so a scan's cross-section
area and outline are numbers too.

The plane is `{base_plane, offset?}` or `{normal, origin | offset}`: with a
`normal`, `origin` is a point on the plane and `offset` the mm along the
normal from the world origin, as it is for a base plane. A `normal` with
neither, or with both, a zero normal, and a `base_plane` given with
`normal` or `origin` are refused naming the two forms.

### A section of open surfaces

A plane through surfaces that bound no material gives curves, not an area,
and an area of 0 would read as a plane that misses. So a body whose surfaces
do not close where the plane cuts is named: in `open_bodies` with
`open_bodies_note` (a surfaces-only STEP's open shells, a loose face;
`Measure::OpenAtSection`), in `open_meshes` with `open_meshes_note` (a mesh
whose slice runs out at a hole). `area_mm2`, `regions` and the enclosed area
never count it, nor a solid or a watertight shell in the same body, for what is
left is not that body's area:

- with no other body cut, `area_mm2` is `null` and `regions` empty;
- with others cut, `area_mm2` is theirs alone, and the note says so;
- `enclosed_area_mm2` is left out, `enclosed_note` saying why;
- a `section_area` requirement or a design sweep's point is refused naming
  the body, since what is left is not the part's area, and `at_most` would
  pass on it. `bodies` without the open one measures the rest.

`extents` needs no closed cut and answers as for any body. A watertight shell
that the file did not make a solid of (`Closed`, outside any solid) is
measured as the material it bounds. One inside another, or inside a solid of
the same body, may be a cavity or a part of its own, which surfaces do not
say: then none of the body's loose shells is measured and it is named as open
is. [Mass properties](#mass-properties) refuses any loose shell.

### Extents

Every reply carries `extents`, how big the cut is, without cutting slabs to
find out (`Measure::SectionExtentsOf`, `src/core/MeasureExtents.{h,cpp}`):
the smallest-area rectangle round every loop of the cut (rotating calipers
on their convex hull) as `{length_mm, width_mm, angle_deg, long_axis,
center_mm, u_axis, v_axis, chord_mm}`. `angle_deg` is the long side's angle
from `u_axis` toward `v_axis` in [0, 180), the plane's own axes (`u x v` is
the normal; for `xy` they are +X and +Y, for `xz` +X and -Z, for `yz` +Y and
+Z); `long_axis` is the same side as a world vector and `center_mm` the
rectangle's middle, on the plane. Of rectangles within 1e-9 of the smallest
area, the one with the smallest `angle_deg` is chosen, so a round cut
answers the same rectangle each time. `null` when the plane cuts
nothing.

`direction: [x, y, z]` (unitless, projected into the plane) adds `along
{direction, extent_mm, across_mm}`: the cut's extent along the projected
unit direction and in the plane at right angles to it -- a width measured
the way the drawing dimensions it. A zero direction, or one along the
normal, is refused before anything is cut.

A mesh body's slice is exact to its triangles, and an OPEN mesh's cut
counts too: its outline has an extent though it encloses no area. A
B-Rep's section edges (`BRepAlgoAPI_Section`, built non-destructively) are
sampled to within 1e-6 of the bodies' size, inside the true curve:
`chord_mm` says how far, and is 0 when only meshes were cut.

### Enclosed area

`enclosed: true` adds `enclosed_area_mm2`: the area the cut RINGS rather
than the area it crosses (`Measure::SectionEnclosedArea`). Each body's cut
face is taken out of one oversized plane in a single boolean, so faces of
separate bodies that meet or overlap act as one; what is left is the open
plane around the part plus one face per region the material closes, and
those regions' areas are the answer. A building's outer walls are four
bodies, and what they enclose is the floor a listing quotes, which no
material area can report; a plate encloses its bore.

- A ring with a gap encloses 0, and `enclosed_note` says so: a door or a
  window at the plane's height opens the walls, so a plan check cuts above
  the openings (a house's outer walls enclose nothing at the height of its
  windows, so its floor-area requirement cuts above them).
- Material of the chosen bodies standing inside the ring is not enclosed
  area. Leave a body out of `bodies` to count the floor under it, which is
  also how a slab under the walls stays out of the room.
- A requirement states the same thing as `section_area {of: enclosed}`
  ([measures](../requirements/README.md#measures)).

**The view.** The Section tool (toolbar, both part and assembly tabs) keeps a
list of up to four cuts. A fragment survives only on the kept side of every
enabled cut, so two cuts make a quarter-section. Per cut: a source plane —
a base plane, a datum plane of the active part, or a picked flat face — an
offset with a drag arrow in the viewport, two tilt angles (degrees, about the
source plane's in-plane axes), flip, and visibility.

- The tilt pivots about the cut's offset point, so tilting does not also
  slide the cut off the model.
- **To sketch** (part tabs) starts a new sketch on the active cut's plane
  with the cut drawn in it, lines, lines and arcs, or splines as the combo
  beside it says, and opens it for editing: the same section
  `project_section` adds ([a section into a sketch](../sketching/README.md#a-section-into-a-sketch)).
  A cut that crosses no body is refused in the window and makes nothing.
- Datum- and face-sourced cuts resolve live every frame: move the datum and
  the cut follows. A source that stops resolving stops its cut — the row says
  "source missing — this cut is off" and `list_sections` reports
  `source.resolved: false` — rather than cutting along some other plane.
- Cut faces are capped per body in the body's own colour, each cap trimmed
  by the other cuts. The shader clip previews every frame; the caps (an OCC
  half-space boolean per body) rebuild only when a slider or the drag arrow
  is released.
- Picking honours the cut: nothing on the removed side is pickable, and a ray
  that meets the plane inside a solid hits that body's cap (`RayHit::cap`). A
  cap is a body or occurrence pick, never a face — it has no element name —
  so the tools that need a face refuse it.
- Cuts persist in the project envelope (`project.json`, `"sections"`), not
  per document: a cut is a view of the whole project and applies on whichever
  tab is shown.
- The limit of four is the shadow pass's: it carries its planes in push
  constants beside a `mat4`, and four `vec4` planes fill Vulkan's guaranteed
  128 bytes (`kMaxClipPlanes`, `src/render/ClipPlanes.h`). A `project.json`
  listing more is refused on open: the app never writes one.

RPCs: `add_section`, `list_sections`, `update_section`, `remove_section`
(`{all: true}` clears), and `set_section` as the one-cut shorthand. The
default keeps the half opposite the plane's normal (z ≤ offset for `xy`);
`reverse` keeps the other half, and the response says which as `keeps`.

## Clashes, contact and floating parts

`interference`:

- `{a, b}` (bodies or occurrences; a part inside a sub-assembly by path,
  `"Gangway/Board 19"`, or id chain `"2/17"`) →
  `{clash, volume_mm3, distance, state: clash | touching | clear}`. `touch_tol`
  (mm, default 0.001) splits touching from clear, and the contact boolean
  runs with the same 1 µm fuzz, so parts designed to touch report contact,
  not a sliver of clash. The same holds for a part tangent on two sides at
  once: a meshing gear's tooth centred in its gap, flanks tangent, or a bar
  seated in a V, reads touching, and pushed a hundredth deeper reads a
  clash (`tests/gear_mesh_contact_smoke.py`, which holds the volume of a
  tooth-on-tooth pose to the outlines' overlap sampled without the kernel).
  Assert every bolted joint `touching` and every
  designed clearance by number; a clash-only check passes exactly when
  nothing touches. A side named by path is the visible matter under it at
  the SOLVED placements, the same bodies a `clearance` or `contact`
  requirement over that id chain measures: a flexible placement's insides
  stand where its own poses put them, not where its sub-assembly's
  document stores them.
- With no pair, an assembly sweep. It is bounded: pairs whose boxes do not
  overlap cost one box test; the rest are checked closest-first up to
  `max_pairs` (4000) or `deadline_s` (20, checked between pairs — one boolean
  can overrun it). The response says what it checked, box-cleared and left
  unchecked, and a truncated sweep's receipt is `unverified`. It sweeps every
  level of the tree: the top-level occurrences against each other, a placed
  sub-assembly as one unit, and inside each sub-assembly its own
  occurrences against each other, named by path (`"Box/Open/Lid"`), so any
  two parts are paired once, at the level where their branches part
  (`occurrences` counts the units). `contact_report` still pairs top-level
  occurrences only.
- Each clash carries `centroid_mm` and `bbox_min_mm` / `bbox_max_mm` of the
  overlap in world millimetres — where the solid-in-solid is, not just which
  two parts — in the named-pair check, the sweep and `contact_report` alike,
  from the intersection solid the exact check already builds. The centroid
  of an overlap in several pieces apart lies between them, in neither, so
  such a clash also lists its pieces as `sites` [{volume_mm3, centroid_mm,
  bbox_min_mm, bbox_max_mm}], largest first, at most 16 of `site_count`
  (`Measure::SetContact::sites`; `tests/test_measure.cpp`, "A clash in two
  pieces apart names each piece where it is"). A mesh-mode
  sweep knows only that two sides overlap, so its entries carry
  `within_min_mm` / `within_max_mm` instead: the region the two sides' boxes
  share, which holds the overlap somewhere. A named mesh pair that is apart
  answers the meshes' `distance_mm` and its `tolerance_mm` (the two
  deflections), the number a mesh-mode clearance requirement reads. Motion
  studies use the same names
  ([assemblies](../assemblies/README.md#motion-studies)).
- An exact named pair waits off the frame ([threads](#threads)).
- **A flagged unit pair names its leaves.** When the sweep finds a clash
  between two units and one of them is a sub-assembly, it checks every leaf
  pair under them whose boxes meet, the same way and on the same workers,
  and lists the ones that clash under the entry as `leaf_pairs`, with
  `leaf_pairs_checked`. Every entry and leaf pair carries `a_ref` / `b_ref`,
  what a named `{a, b}` call takes (a top-level occurrence's id, or the id
  chain `"2/17"`), and the response's `leaf_clashes` is every clashing leaf
  pair of the sweep in one list. `leaves: false` skips it. A caller that
  resolved the flagged pairs itself made one named call per leaf pair: the
  car's 3731 took 9-16 s of round trips, the sweep's own 2800 about a
  second on warm meshes.
- **`confirm: 'exact'`** (with `mode: mesh`) then checks every
  `leaf_clashes` entry exactly on the sweep's workers, the meshes built
  first on one thread and every query boolean non-destructive, and puts the
  named exact pair's answer under its `exact`; `confirm` says how many it
  checked, their `states` and its time, and `unchecked` when it passed
  `deadline_s`, which it gets afresh. The car's 985 leaf clashes: 112 s as
  named exact calls, 22 s here, the same states and volumes.

`contact_report` is the connectivity gate: `connected` (one component = one
structure; anything in its own component is floating), `components`, per-pair
`state`/`distance`, `near_misses` (gap ≤ `near_tol`, default 1 mm — almost
always an arithmetic slip), `clashes`. On an assembly with mates it adds
`unrealized_mates` and `unmated_contacts`. On a part tab it runs over the
part's bodies, which is how a body floating inside one part is found; there
an overlap joins two bodies into one component, like a weld. A pair whose
shapes carry more than `exact_face_budget` faces between them (default 20000
— an imported mesh is one face per triangle) is not started and is listed in
`not_checked`: the deadline cannot preempt a boolean already running, so one
such pair would hang the sweep. Both scopes are bounded the same way
(`max_pairs`, `deadline_s`, the coverage fields and a receipt), run their
pairs in parallel, and say `clash` when `clashes` is not empty, which the
receipt's "no pair interferes" reads.

- **`mode: mesh`** screens each pair on the tessellation first. A pair whose
  triangles cross goes to the exact boolean. One whose triangles do not has
  its exact distance measured (`Measure::ClearanceBetween`), and that settles
  it without a boolean when the distance is positive and no solid of either
  side lies wholly inside the other (one vertex of each solid, classified
  exactly). Anything else goes to the boolean. The answer is the exact one,
  with the same states, distances, clashes and press fits; each pair says
  how it was settled (`checked: distance | boolean`), and `mesh_cleared`
  counts the ones the distance settled. On a 70 mm planetary gear set (five
  lofted herringbone gears, teeth 0.1 mm apart) the print part's body scope
  took 445 s and the assembly 244 s; both now take about 30 s exact and
  24 s in mesh mode, which spares the booleans between meshing teeth.
- **`async: true`** runs the sweep as a `contact` job and answers `{job}`;
  `contact_status {job}` reports `fraction` (pairs checked) while it runs
  and the report once it is done, and `cancel_background_job {kind:
  "contact"}` stops it (a cancelled run keeps no report). One runs at a
  time. Like a study job it is cancelled when the connection that started it
  closes, unless `outlive_client: true`. The gather (the bodies, placed, and
  the mates) runs on the main thread and hands the worker deep copies
  (`CADShape::DetachedUnlocated`), because the frame may mesh the document's
  own shapes while the worker reads them; the copies' cached meshes are
  dropped when the run ends (`collide::Forget`).

### Leaf pairs of two named sides

`interference {a, b, leaves: true}` answers which parts of `a` clash with
which parts of `b`, where a named pair otherwise answers one verdict over
both subtrees. Each side is an occurrence by id, name or path, a
sub-assembly at any depth included. Every leaf under `a` is paired with
every leaf under `b` whose box meets its own, and each pair is checked as
the sweep checks a flagged pair's leaves: in the mode asked, on the sweep's
workers, closest box first, within `max_pairs` and `deadline_s`, and on
the frame as the sweep is rather than parked as a named exact pair is. The
clashing pairs are listed under `leaf_clashes` [{a, b, a_ref, b_ref, the
mode's site, and in exact mode the volume and depth}], and `clash` is true
when there is one. The answer also carries the sweep's coverage
(`pairs_checked`, `pairs_box_cleared`, `occurrences` counting the leaves of
both sides) and receipt. With mode mesh, `confirm: 'exact'` checks the
clashing pairs exactly, as on the sweep. A side inside the other (`"Unit"`
and `"Unit/Pod"`) is refused before anything runs, and so is `leaves` on a
part tab. Without `leaves` a named pair answers as it always has.

The leaves are the flattened tree's (`asmquery::Leaves`,
`src/core/AssemblyQueries.{h,cpp}`), each at its solved placement, labelled
and referred to as the sweep labels its units: `"Left/Inner/Q"` and
`"3/7/2"`. `test_assembly_queries.cpp` "A named pair of sub-assemblies is
resolved to its leaf pairs" holds a tree two levels deep on one side and
one on the other to the one pair sunk 3 mm (its volume and depth by hand)
and the seat beside it, which is not a clash; `contact_smoke` asks it over
the socket.

### Many named pairs

`interference {pairs: [{a, b}, ...], mode?, touch_tol?, separate?}` answers
`answers`, one per pair in the list's order, each what naming that pair
alone answers, and `clash` when any pair does. A named pair places both its
sides' bodies from the flattened tree, which on a car costs more than the
mesh check it is for; here a side is placed once however many pairs name it
and the pairs are checked on the sweep's workers, the booleans
non-destructive. A pair with a mesh body is checked on copies, as it is
alone. The list is answered on the frame and has no deadline. Every pair is read and resolved first: one that names no
occurrence, the same one twice or nothing solid refuses the call as
`pairs[k]: ...` before anything is checked, and so does a parameter of the
sweep or of one pair beside the list. `contact_smoke` compares a list with
its pairs asked one by one.

### One body of a part

An occurrence is all of its part's bodies at once, so a named pair of a
multi-body part answers one state for the lot: a housing whose cover body
seats on the frame while its lug clashes with it is a clash, and nothing
says which body. `interference {a, b, a_body?, b_body?}` narrows either
side to one body of the part it places, by the body's name or the id of
the feature that created it (the vocabulary `section_area`'s `bodies`
reads). The body stands where the occurrence puts it, and the pair is
checked as any named pair is -- exact or mesh, `touch_tol`, `separate`,
off the frame -- with the answer naming the body as `a_body` / `b_body`,
as a part tab's `contact_report` names one. A `contact` requirement takes
the same two keys ([requirements](../requirements/README.md#measures)), so
"the cover seats on the frame" can be held while the lug is a known clash.

Nothing else moves. The sweep and `contact_report` still pair whole
occurrences, and an occurrence's state is the worst of its bodies': a clash
when any body clashes, touching when none does and one touches. A
per-body answer refines a sweep entry; it never contradicts one.

Refused before anything is measured, naming what is accepted: a body on
the sweep (no pair), with `leaves: true` or on a part tab (where `a` and
`b` are bodies already); a side that is a sub-assembly (name the part
inside it by path); a body the part does not have (its bodies listed by
name and feature id); a name or id two bodies share (pass the other); a
reference body, a ghost that is not matter. A mesh body is answered as its
whole occurrence's pair answers it ([mesh bodies](#mesh-bodies)).
`contact_body_smoke` holds a two-body part whose seat touches a bar while
its lug sinks 2 mm into it: the seat touching, the lug the 200 mm³ clash,
the whole pair that same clash as before, the requirement per body, and
each refusal.

### Near

`near {of, within_mm, against?, mode?, limit?, deadline_s?}` answers what
stands within a distance of one occurrence: "what is within 20 mm of the
pump", which was a sweep or one `measure` per guess. `of` is an occurrence
by id, name or path, a sub-assembly included; `against` a list of the
same, by default every visible part not under `of`. Every part whose box
comes within `within_mm` of the box of a part of `of` is measured, on the
sweep's workers, closest box first: in `mesh` mode (the default) off the
cached triangles (`Measure::MeshGap`, ± `tolerance_mm`, the two
deflections), in `exact` mode by the B-Rep (`Measure::DistanceBetween`).
Those within are listed nearest first, `parts` [{occurrence, ref,
distance_mm, tolerance_mm, from, from_ref}], `from` being the part of `of`
it is nearest to, up to `limit` (20) of `count`. A mesh row is listed when
it may be within (its distance less its tolerance), so nothing within is
left out. A distance of 0 is touching or overlapping; `interference` says
which. The answer says what it measured (`leaves`, `pairs_checked`,
`pairs_box_cleared`, `elapsed_s`) and, when `deadline_s` stopped it,
`pairs_unchecked` and a `truncation` naming the nearest box left.
Refused before anything is measured: a `within_mm` missing or below 0, a
side that names nothing or places no matter, an `against` side that is
`of` or inside it, a mode other than mesh or exact, a part tab.

Only "further" is wanted past `within_mm`, so each mesh walk is pruned
from the start at `within_mm` plus its pair's two deflections, and in exact
mode the B-Rep is asked only of a pair the meshes put within that
(`asmquery::Distance`'s cut-off). On the Formula Student car (about 1800
parts), the accumulator within 20 mm (1415 pairs measured, 56 within) took
3.7 s of wall and 56 CPU-s with full walks and takes 0.6 s and 3 CPU-s;
exact, 15.9 s and 276 CPU-s before, 7.4 s and 61 after; the frame within
5 mm (2325 pairs, 425 within) 26.7 s before, 7 s after, the same rows.

`test_assembly_queries.cpp` "Near lists the parts within a distance of an
occurrence" measures a block sunk into one part, 3 mm from another and
13 mm from a third, in both modes, and a fourth 27 mm off past a 10 mm
cut-off; `contact_smoke` asks it over the socket
of a part and of a sub-assembly.

### How deep a clash goes

A volume does not rank clashes: four damper shafts each 754 mm³ inside
their bodies and a hose 6.8 mm³ into its clip are different repairs. So
every exact clash -- the named pair, the exact sweep and its leaf pairs,
`confirm: 'exact'` and `contact_report`'s clashes -- carries `depth_mm`
and `depth_dir`, and each of its `sites` its own; the pair's is its
deepest piece's.

The depth is the overlap's **thinnest width** (`Measure::ThinnestWidth`):
the overlap piece's exact extent along each of a set of directions -- the
normals of its planar faces, its principal axes and the world axes -- and
the least of them, with the direction it was taken along. The smallest
translation that separates two solids is a Minkowski-difference problem,
exact only for convex pairs; the width is what the overlap solid the
boolean has already built gives for little, and it is related to it like
this:

- Any shift along a direction that separates the two is at least the
  overlap's longest chord along it: both ends of the chord are in both
  solids, so every shorter shift still overlaps. For two convex parts the
  overlap is convex, and its least longest chord is its least width, so
  the width is a **lower bound** of the separating translation, and equal
  to it where the overlap is a slab between a face of each (two blocks
  sunk into each other, a hose pressed into its clip, a skin).
- It reads **less** where one part is inside the other or they interlock:
  a damper shaft inside its body reads the shaft's diameter (8 mm), and a
  pin through a plate the plate's thickness, though neither comes apart by
  that. It is then the material that meets, the cut to make rather than
  the move; the move is the [separating translation](#how-far-it-has-to-move),
  asked for apart.
- Only the listed directions are tried, so an overlap whose least width
  lies across two of its edges (a wedge on a wedge) reads somewhat wider.

Each width is `BRepBndLib::AddOptimal` on the piece turned so the
direction is Z, from the geometry, with no triangulation read or written:
a piece of a non-destructive boolean can share faces with the bodies it
came from, and those are read by other workers
([below](#query-booleans-are-non-destructive)). A motion study, a
clearance requirement and the print check do not ask for it
(`ContactBetween`'s `wantDepth`).

On the Formula Student car, `interference {mode: mesh, confirm: 'exact'}`
(1145 leaf pairs, 13 clashes) took 330 CPU-s before and 332 after, its
confirmation 17.1 s and 13.5 s of wall on a loaded machine: the 13 depths
are lost in the noise. Ranked, the clashes read: the four dampers 8 mm
(shaft in body), the pedal box into both master cylinders 5.5 mm, the two
front coolant hoses into their P-clips 2.4 mm, and six more under 0.6 mm.
`test_measure.cpp` "A clash's depth is the overlap's thinnest width":
blocks sunk 3 mm face to face and turned off the world's axes, an edge
pressed 2 mm into a face, a pin through a plate.

### How far it has to move

`separate: true` on `interference` (the named pair, the exact sweep and
its leaf pairs, `leaves`, `confirm: 'exact'`) and on `contact_report` adds
to every exact clash its `separation`: how far, and which way, side `a`
has to move to come free of `b` (b the opposite way).

    separation: {state: free | captive | unknown, distance_mm, dir,
                 exact, lower_mm, tolerance_mm, directions, checks}

It is the least **straight move along which the overlap never grows**: a
pull that frees the part without driving it deeper into the other. A pin
through a plate (both modelled solid) comes out along its axis, or sideways
off the plate's edge, whichever is shorter; a shaft through the end of a
closed damper body into its bore comes out the way it went in, since
sideways its foot drives into the tube's wall. A part pressed into every
wall of a closed cavity has no such move -- every pull drives it into the
wall ahead -- and that is what it says: `captive`, with no number.

`Measure::SeparatingTranslation` (`src/core/MeasureSeparation.cpp`), run by
`ContactBetween` after the overlap pass when asked (`wantSeparation`):

- **Directions:** each overlap piece's thinnest-width direction, its
  principal axes and the axes of its round faces (a pin's, a shaft's), the
  axes of each side's oriented box, and the world axes, at most 24 axes,
  each both ways (`directions`).
- **Along each,** the shift that surely frees it is the one that carries
  all of `a` past all of `b` (their oriented boxes' corners). Directions
  are tried in ascending order of it. A ladder of shifts from an eighth of
  the overlap's extent along the direction, doubling, never a step longer
  than that extent, up to that shift: each rung is a `ContactBetween`
  volume check of `a` moved, a rung whose overlap is larger than the last
  one's blocks the direction, and the first rung apart is bisected against
  the last that overlaps, to max(1 um, 0.1 %) (`tolerance_mm`). The
  answer is that rung apart: applied, the pair no longer clashes.
- **Pruned:** once a move `T` is found, a direction is first checked just
  short of `T`; still overlapping there, it is no shorter, for one check.
- **A lower bound:** a ball inside the overlap is crossed by every move
  that frees the pair (its diameter along the move is a chord of the
  overlap, both ends in both parts), so twice the radius of the ball about
  an overlap piece's centroid bounds every move from below (`lower_mm`).
  `exact` when the move found is within `tolerance_mm` of it: two blocks
  sunk face to face. Otherwise the move is one that frees the pair, the
  shortest of the directions tried, and a shorter one may lie between them.
- **Sampled:** growth is looked for at the rungs only, so a wall thinner
  than a rung's step can be passed through unseen.

At most 200 checks a pair (a pair that runs out of them before any
direction frees it is `unknown`, and so is one whose boolean failed).
Each check is a box-pruned boolean of the bodies that meet, built
non-destructive like every query boolean
([below](#query-booleans-are-non-destructive)), so the sweep's workers
run it on the shared shapes; the ball is read with
`BRepClass3d_SolidClassifier` and `BRepExtrema_DistShapeShape` against the
piece's shells, which read geometry and write nothing. A typical clash
costs 15-40 checks, a captive one about one per direction: tens of times
the clash's own boolean, which is why it is asked for rather than given.

`test_measure.cpp` "A clash's separating translation is the move that
frees it" applies every answer -- the pair apart at it, still clashing at
0.95 of it -- on blocks sunk 3 mm turned off the world's axes (3, exact),
a pin through a plate's middle (15 out along its axis) and near its edge
(9 sideways), a shaft into a closed body (15 back out) and a block in a
closed cavity (captive); `contact_smoke` asks it over the socket of the
named pair, the sweep, a leaf pair and `contact_report`.

### Seals

`check_seal {a, b}` (assembly tab, occurrences by id or name, or a path
into a sub-assembly, `"2/17"` or `"Unit/Pod"`)
answers whether the contact of two placed occurrences closes all the way
round: a lid on a jar, a gasket on its rim. The contact is where the two
overlap (a pressed gasket, the 1 µm-fuzzy boolean `interference` uses) and
where an analytic face of one lies on an analytic face of the other within
1 µm (a skirt flat on a shoulder: the faces' common, a 2-D boolean). The
axis is the one most of the contact's circular edges share, else the
contact's own principal axis that stands apart from the other two.

A half-plane through the axis every half degree cuts the contact into
**traces**: a chain of section edges through faces that lie on each other
(its width the chain's length), or a region of the overlap (its width its
longest extent, a pressed ring's chord, and its depth its area over that).
A **ring** is a path round of traces, each touching the next (their boxes
in the half-plane within 0.02 mm), that comes back to the trace it left;
of the paths from each trace on the first half-plane, the one whose
narrowest trace is widest. A thread's flank contact goes round too but
comes back a pitch along, so it is no ring.

The answer: `sealed`, `least_width_mm` (the widest closed ring's narrowest
trace; 0 when none closes), `rings[]` (`least_width_mm`, `at_deg`,
`least_interference_mm`, 0 where it only touches, `radius_mm`,
`centre_mm`), `open[]` (the arcs, `from_deg`-`to_deg`, with no contact at
all: a notch in a skirt), the axis and what gave it, the contact's area and
overlap volume. Angles run about the axis from world X (world Y for an
axis near X). Two that do not touch are refused. It runs on the frame:
seconds on modelled threads, whose helicoids are left out of the touching
faces but not of the overlap. The requirement kind `seal`
([requirements](../requirements/README.md#measures)) bounds
`least_width_mm`, off the frame and over a motion study if asked.

What it does not judge: whether the ring is pressed enough. It reports the
overlap's depth and leaves the pressure to the material: no study models a
25 % elastomer strain here, and a linear one would not be honest at it.

### Containment

`check_containment {a, b}` (assembly tab, occurrences by id or name, or a
path into a sub-assembly, `"2/17"` or `"Unit/Pod"`) answers whether `a` lies inside `b`, an ALLOWED volume: an aero
package inside the box a rule lets it occupy, modelled as a part. What lies
outside is the cut a - b (`Measure::Containment`,
`src/core/MeasureContainment.{h,cpp}`, built non-destructive); its volume
is `outside_volume_mm3`, and `protrusion_mm` is how far it reaches: the
largest distance from b over the outside piece's vertices, 8 points along
each of its edges and a 5 x 5 grid inside each of its faces, with
`worst_at_mm` where. The reach is exact where the farthest point is a
vertex (a flat-faced part out of a convex volume: the distance from a
convex set is convex, so its maximum over a polytope is at a corner) and
sampled otherwise, at or under the true reach. A part flush with a wall
is inside. Refused when b has no solid.

Each solid of `a` is cut by each solid of `b` in turn, and the outside
pieces fused before they are weighed: a part's bodies may overlap (an eye
bolt's ring with its stem through it), and one boolean argument holding
solids that overlap is not a valid one -- given as one compound, the
overlap read as outside, and the reach was measured to the volume's FACES
(a compound is not a solid to `BRepExtrema_DistShapeShape`), so an M22
eye bolt each of whose bodies was inside its zone read 73 mm outside it.
The reach is the distance to the nearest solid of `b`: 0 inside any of
them, else to its faces (`test_measure_containment.cpp`). Each point is
measured to the faces first, and only one that would be the farthest yet
is asked whether it lies inside a solid, with a classifier built once:
asked of the solid, OpenCASCADE's distance built that classifier again for
every point, and a car's rear wing (23,205 points) against a hull took
282 s; it takes 16 s, the same answer. The plane faces' p-curves are
built once on a copy too. The call is a request that waits: both sides
are copied on the frame and measured on a cancellable `containment` job,
the call answering when it lands
([long operations](../ui/long-operations.md#containment)); in a `batch`
it runs in place. When `b` is a single `ConvexHull`
body carrying its exact `hullPlanes` and every face of `a` is a plane,
`Measure::Containment` answers "inside" with no boolean when every vertex of
`a` lies under every hull plane (a polyhedron reaches furthest out of a
convex volume at a vertex). Anything else takes the boolean: a plane's
excess is the distance only off a face's middle (off a corner it reads up
to sqrt(3) short), it has no volume outside, and a curved face's extremes
fall between any fixed samples (`test_hull.cpp`).
The requirement kind `contained_in`
([requirements](../requirements/README.md#inside-a-volume)) bounds
`protrusion_mm`, off the frame on copies. A `b` that places no matter --
a reference part's envelope -- is read as its `ConvexHull` bodies and its
mesh bodies (`ui::OccurrenceChainVolume`), so a rollover envelope kept out
of the mass and the clash sweep still bounds what must lie inside it.

**Against a mesh body** (a [swept
volume](../assemblies/README.md#reading-an-envelope)) on either side there
is no boolean: every vertex and triangle centroid of `a` is asked of `b`'s
winding number (inside past a half), and the one outside reaches by its
distance to `b`'s triangles (`meshmeasure::Containment`); the outside
volume is `a`'s less its manifold intersection with `b` when `a` closes.
The answer says `mode: mesh` and `tolerance_mm`, the B-Rep side's
tessellation. An open mesh `b` bounds nothing and is refused.

### Insertion

A part must be able to reach where it is mated. The motion studies start
with every part already seated and the clash checks look at it there, so a
wheel whose press-D bore could only reach its D by being forced over a
round pivot -- the printed clock's escape wheel, which bound halfway
through its hub -- passed every check. `check_insertion {a, b, entry}`
(assembly tab, occurrences by id or name, or a path into a sub-assembly)
slides `a` along an
axis from clear of `b` to where it is placed, and fails the slide that
forces something through on the way.

- **The axis** is the Z of a mate's frame: `mate` (an id or name; a
  revolute, cylindrical, slider or fastened mate), else the one mate
  joining `a` and `b`, else an explicit `axis {origin_mm, direction}` in
  the assembly's frame. The `insertion` requirement takes the same three:
  an `axis` is how two fixed occurrences no mate joins -- a module seated
  in its bay -- keep their removal path as a requirement, refused at
  `add_requirement` when it is not two three-number lists with a
  direction of some length, or when `mate` stands beside it.
  `entry` is the side `a` goes on from: `positive` (from the side the
  axis points to), `negative`, or `either` (both tried, the better
  reported). An unknown entry, a mate with no axis, a pair no mate joins
  with no axis given, or both `mate` and `axis` is refused.
- **By sections.** Each side is cut into **bands** along the axis over
  which its cross-section does not change (core/MeasureSections.h): an
  extrusion, a bore, a straight tooth band is one band whatever its
  length, its outline the B-rep's own planar section. Where a face is not
  along the axis -- a chamfer, a fillet, a helical flank -- the span is
  sliced `slice_mm` thick (the travel over `samples`, 64 by default, and
  no thinner than 20 µm) on a grid anchored at the seat: only the grid
  cuts such a span, and each slice is sectioned at its grid cell's middle
  (or as near it as a span's end slice reaches), so the two sides compare
  level sections where the part ends up. A slice's reading holds within
  half a slice of where it lines up with the other side's, not over the
  whole overlap of their spans. Where the faces are free-form (a twisted
  flank, a modelled thread) the slices are cut from one triangulation of
  the solid, 0.5 µm or coarser as the free-form area grows -- a boolean
  section of a long thread flank is up to 40 s a slice
  ([sections](../performance/README.md#sections)) -- else from the B-rep's
  own exact sections. Two bands
  interfere or not whatever the slide: one 2D polygon question (Clipper2)
  -- an overlap thicker than 1 µm, or, with `allowance_mm`, outlines
  nearer than how much they close up as made. A printed bore prints under
  its model (print_allowance's hole allowance, a side), so a light press
  modelled 0.05 a side oversize is a press as printed, and a bore at the
  running gap is not; `allowance_mm` 0 reads the model as modelled. The
  allowance is a polygon offset **in the section's plane** -- how a
  printer's XY closing acts on a part printed along its axis -- so a
  helical or conical face's gap is its transverse one, wider than the
  normal gap by 1/cos of its lean: the planetary's planet reads a 0.097
  normal clearance to its ring as a transverse one at the 0.1 allowance.
- **The slides** at which two bands' spans overlap are one open interval
  from their ends, so the travel under interference is a union of
  intervals: exact, with no step. Faces that meet end to end -- a hub on
  its arbor's shoulder -- have no length between them: a **contact, not a
  press**, however the allowance closes them up.
- **The press** is the axial length over which the seated pair
  interferes. A part pressed on is pushed under interference exactly that
  far; the check **fails** a slide whose travel under interference is
  longer than its press plus `lead_in_mm` (a step, the travel over
  `samples`, by default). A round pivot passed through a D bore, a press
  band that runs on past the seat, or a bore too small for the whole shaft
  all fail; a press band that ends where the part goes on, or a pivot at
  the running gap under the bore, passes. Travel spent interfering
  **deeper** than the seat itself does (by more than half the allowance)
  fails past the lead-in too: the part is forced harder than the press it
  ends in, however long that press reads (`deeper_mm`).
- **Rotation** about the axis is free while sliding: when the placed
  orientation fails, `rotations` (12 by default) others are tried and the
  best reported, as `rotation_deg` from the placed one (a keyway past a
  lug). A turn is the outlines turned: no new section. A turn either side
  is symmetric under is skipped, and one that does not seat -- it
  interferes at the seat more than the placed part does, a D turned off
  its flat -- is reported (`seats: false`) and never chosen. A try that
  can no longer beat the best is abandoned.
- **One exact boolean confirms it**: at the reported try's worst offset
  (the seat when nothing interferes on the way), the clash check's 1 µm
  fuzzy, non-destructive boolean says whether there is matter in matter,
  and where the sections read only a gap under the allowance the exact
  least distance says so too (`confirm` {`at_mm`, `expected_overlap`,
  `expected_gap`, `overlaps`, `volume_mm3`, `gap_mm`, `agrees`}). A pass
  the boolean contradicts -- matter where the sections read none -- is
  not a pass; the sections reading more than the boolean finds (a slice
  standing for a chamfer's whole span) is the safe side, said in `agrees`
  and the log but not failed.
- **Bounded.** The mesh a solid is sliced from is refused past 6 M
  triangles, a solid cut past 20 000 bands, and a check that would read
  past 4 M band pairs -- each naming the ceiling -- and only the seat's
  orientation and one other are kept at a time; a sequence's kept
  sections (below) stop at 40 M points of outline, the least recently used
  dropped first. The engine's 68-step sequence peaks at 0.9 GB for the
  whole instance. Without these a whole-solid mesh at 0.5 µm and every
  orientation's outlines kept took an instance to 22 GB.
- **A screw turns by its helix.** A part going on by a modelled thread
  turns a turn a pitch of its offset from the seat, the other way about
  the axis when it comes from the other side; its steps are one length on
  both sides. (Spread over the longer side's travel and read along the
  shorter, the jar's lid read 7.3 mm forced through the neck's flanks.)
  A turned path has its one orientation and tries no other.
- **A threaded pair is refused**: when both sides carry modelled threads
  on the path the part goes on by turning along the helix, which a
  straight slide reads as the flanks forced through each other the whole
  way (the jar's lid). A thread elsewhere on either side -- a pillar's
  beside an arbor's path -- does not count; a modelled thread, whose
  marked face the helix replaced, is found by its helical faces.
  An [assembly sequence](../assemblies/README.md#assembly-sequences)'s
  step can say a part goes on by its thread, which judges the pair by the
  thread's own fit instead.
- **A side with nothing to slide is refused by name**: a hidden
  occurrence, or one whose part has no bodies -- a frames-only part like
  the planetary's kinematic carrier, which still gives its frames to mate
  on when the project is opened again. The RPC and the requirement both
  say which side and why, rather than "no visible matter".
- **Off the frame.** The call is read and refused on the frame, then runs
  as an `insertion` job (`background_jobs`, cancellable, with a fraction)
  while the call waits for it; the frame never waits on it, and the
  instance answers other clients meanwhile (`insertion_smoke`).

What it costs, before (an exact boolean a sample, every orientation) and
after (sections), on this machine -- `seconds` {`sections`, `pairs`,
`confirm`} in the answer says where it went:

| pair | before | after |
|---|---|---|
| the counter's wheel 1 in its housing (allowance 0.1) | 33 s | 1.1 s |
| a planetary planet in its herringbone ring (0.1) | 728 s | 4.2 s |
| the clock's stage 2: its 21 insertion requirements | 23 s | 4.6 s |

Most of the planet's 4.2 s is the one confirming boolean of two
herringbone solids.

**An assembly sequence keeps its sections** (`MeasureSections.h`,
`BandCache`): every step slides one part past mostly the same placed
parts, along a handful of directions, and cutting them again for each
step was nearly all of its time. A solid is cut once per direction and
slice thickness, in that direction's own frame -- the axis through the
origin, the reverse direction sharing the cut, mirrored -- and a later
step moves its bands to that step's axis and reach instead (a 2D shift
and turn, a clip to the reach). A part moved since by a pose is moved
with them when it only turned about the path and, if any band is a
slice, moved along it a whole number of slices; otherwise it is cut
again. Steps along one direction share one slice thickness where their
travels allow (from a ladder of 20 µm doubled, never thicker than the
step's own). A step whose part sweeps a short stretch of a long solid
cuts that stretch -- its own span and the travel the way it comes, a
slice to spare -- and a later step reuses it when its own stretch lies
within. A solid outside it meets no moving band at any slide a try reads,
so cutting more changes no answer, only the cost: the clock's bob step
cut three times its stretch and took 14.5 s, against 1.3 s now. The
same sequences, before and after, on this machine:

| sequence | before | after |
|---|---|---|
| the engine's, as built (68 steps, a group a cylinder, two poses) | 559 s | 74 s |
| the engine's first draft (78 steps) | 480 s | 97 s |
| the clock's stage 2 (33 steps, one group) | 212 s (36 steps) | 66 s |
| the Strandbeest's leg pair put together (37 steps, one pose) | 114 s | 19 s |

**A check that keeps nothing still cuts only what it can reach.** A
turned or screwed path cuts its slices a step thick, its own, so its bands
are not kept; it, and a check given no cache (`check_insertion`), cuts the
fixed side only over the stretch of the axis the moving side can come near
-- its own span, the longest travel either way it may come from, two
slices to spare -- as the kept path does. A fixed band outside that meets
no moving band at any slide a try reads, so the answer is the one a whole
cut gives. The clock's rating nut screws onto the foot of the pendulum
rod, whose line runs up through the movement: cutting every plate and
wheel along it was 93 of the step's 101 s, and the step is now 12 s
(sections under a second, 262 fixed bands for 3058), its stage's
sequence 163 s to 84 s, every step answering as before.

**A path whose reach finds faces but no matter is still a check.** The
travel comes from the fixed side's span over the faces whose box comes
within reach; the bands keep only the matter that does. When none does
-- the clock's centre spacer, going onto the back plate's centre beside
the third wheel's rim, whose face's box reaches the path and whose teeth
are 10 mm from it -- no band survives, and the check still runs: its
tries read no pair and pass at that travel, and the boolean confirms the
seat. Answered as clear instead (travel 0, no confirm), the answer would
turn on whether a solid the part never reaches was cut: the plate 0.4 mm
under the spacer's seat. Only a side with no face within reach at all is
clear without a try.

The answer: `pass`, the try reported (`entry`, `rotation_deg`,
`travel_mm`, `interfering_mm`, `press_mm`, `excess_mm`, `deeper_mm`,
`from_mm` -- where
the interference begins, from the seat -- `worst_depth_mm`, the most the
faces must give with the allowance counted, and `worst_volume_mm3`), the
step, slice, lead-in and allowance, the bands each side was cut into and
the pairs tested, the confirmation, the axis and what gave it, and every
try. The requirement kind `insertion`
([requirements](../requirements/README.md#measures)) states a pair once.

What it does not judge: a screw (above), the order parts go on in (each
pair is slid alone, against the one part it goes on -- an [assembly
sequence](../assemblies/README.md#assembly-sequences) puts them together in
order, each against everything before it), or the force a press takes.

### Designed overlaps

Some solid in solid is meant: an engaged thread, a retaining ring gripping
its groove, a press fit, a snap hook's nose riding over its catch.
`Measure::ContactBetween` — the one boolean the
named pair, the exact sweep, `contact_report`, an exact motion study and an
exact clearance requirement all take — removes each from the overlap before
it is weighed, as an exact solid (an annulus for the round ones, a box for
a nose), and reports it apart from the clash:

- an engaged thread: `engaged_thread_pairs`, `thread_engagement_volume_mm3`
  ([threads](../modeling/holes-and-threads.md));
- a ring in its groove (`RingGrip`): `ring_grip_pairs`, `ring_grip_volume_mm3`
  ([a ring in its groove](../parts/README.md#a-ring-in-its-groove));
- a press fit, two coaxial round faces whose size bands allow the overlap
  ([press fits](../tolerances/README.md#press-fits)): on the named pair
  `press_fit_pairs`, `press_fits` [{fit, diameter_mm, interference_mm,
  max_interference_mm, engaged_length_mm, volume_mm3}] and
  `press_fit_volume_mm3`; on every `contact_report` pair it applies to, the same
  `press_fits`; and a top-level `press_fits` list [{a, b, fits, volume_mm3}]
  on the exact sweep and on `contact_report`. A round overlap next to a
  banded face that is NOT a fit stays a clash and carries
  `press_fit_refused` [{fit, reason, excess_mm?}] saying why. A
  [printed press](../tolerances/README.md#printed-press-fits) is listed
  the same way, and also where the model shows no interference
  (`volume_mm3` 0);
- a snap hook's nose through the other part (`SnapNose`, stamped on its
  body by the [SnapHook](../modeling/README.md#snap-hook) that made it):
  on a pair's entry `snap_engagements` [{hook, hook_id, depth_mm,
  undercut_mm, volume_mm3, at_mm}] and `snap_volume_mm3`. See
  [below](#a-snap-hooks-nose).

A relieved pair is in contact, so `contact_report` counts it `touching` and
it joins its component. The ring grip and the press fit are one
designed-overlap step in `ContactBetween` (`RemoveRingGrip`, then
`RelievePressFits`, `src/core/Measure.cpp`), run only when a pair actually
overlaps and a side carries a grip or a band, or both sides carry a
printed press. An exact motion study lists
its press fits once per pair
([motion studies](../assemblies/README.md#motion-studies)). A mesh check has
no threads, grips or bands: its answers carry `relieves` saying so, and an
exact re-run is the one that tells a fit from a clash.

#### A snap hook's nose

A latch closing is a nose passing THROUGH its catch in the model: the real
hook bends out of the way by the nose's depth, and the model's does not
bend. So an overlap that lies inside the nose is what the hook was made to
do, and is relieved.

- **What is relieved** is a box: standing on the beam's front face (the
  side the nose is on), as high as the hook's undercut, over the last `lip`
  of the hook to its tip, across its width. Whatever of the pair's overlap
  lies in it is taken out and listed, with `depth_mm`, how far the other
  part reaches into the nose from its top: at most the undercut, which is
  how far the hook bends.
- **What is not** is everything else. An overlap that reaches past the
  nose into the beam is deeper than the hook bends; one on the beam away
  from the nose is not a snap at all. Both stay in the clash's volume, and
  where a nose was relieved beside it the pair carries `snap_refused`
  [{hook, hook_id, reason, volume_mm3}], so the clash says it is what the
  hook could not take and not the hook doing its work.
- **Whichever part it is.** Only the hook's side declares anything: the
  catch is any part the nose passes through, where a ring's grip needs a
  groove of its own size.
- **Where the nose is** is read off the hook's `flank_front` and `tip`
  faces on the body as it is placed, as a ring's grip is read off its
  face, so it follows the part into an assembly, a sub-assembly and a
  motion study's every sample. If a later feature removes either face
  nothing is relieved.
- **It is baked** with the body (geometry cache format 9) and hashed with
  it (`inputhash::Hasher::Bodies`), so a reopened project relieves what the
  fresh one did and a stored motion run is not reused across a change to a
  hook.
- **An exact motion study** relieves it at every sample and lists each
  pair and hook once: `snap_engagements` [{a, b, a_name, b_name, hook,
  hook_id, max_depth_mm, undercut_mm, first_sample, last_sample,
  engaged_at_end}]. `engaged_at_end` says the nose was still inside the
  other part at the run's last sample, where a latch that has closed is
  clear again. It is reported, not failed: a study may end mid-travel on
  purpose.

Not relieved: by a mesh check, which says so (`relieves`); by
`check_insertion` and `check_assembly_sequence`, which read sections along
a slide and never come through `ContactBetween`, so a hook pushed straight
through a window still fails its slide there; on a Pattern's or a Derived
copy's body, which does not carry the nose; and after a body-body Boolean,
which makes a new body. A saved motion result does not keep the list: it
is there on a run, and gone from a result read back from the file.

Tests: `[contact]` in `tests/test_snap_hook.cpp` (a lug half way into the
nose, the whole nose deep, into the beam, on the beam alone, clear; either
argument order; both carried elsewhere), `tests/snap_hook_smoke.py` (the
named pair, the sweep, `contact_report`, an exact motion study opening and
closing, mesh's `relieves`, and a lug too deep in all three).

### Mesh mode

`interference {mode: mesh}` (and the motion study's default check) answers
"do these overlap" off triangles with an AABB tree per shape
(`src/core/MeshCollide`). It is about ten times faster than the exact boolean
and is for questions asked over and over.

- It never reports a distance or a volume: those would be the
  tessellation's, not the part's. It returns the verdict and `deflection_mm`;
  a pair closer than the deflection may read either way, so anything that
  must be certain re-runs exact.
- The deflection is 0.2% of each body's bounding diagonal, the renderer's
  own, so a 2 mm screw and a 2 m frame get the same relative fidelity.
  `collide::Mesh::Build` also takes a stated deflection in mm (a motion
  study's `clash_deflection_mm`) and cuts the triangles to it, on a copy of
  the shape: BRepMesh writes its triangulation into the shape, and a finer
  one left there would be what the renderer draws from then on.
- A body wholly inside another is a clash, found by a ray-parity containment
  test that runs only when the two boxes nest. The test starts from a point
  on the inner body's surface, never its box centre: a bearing cap straddling
  a shaft has its box centre inside the shaft.
- The mesh cache keys on placement (`CADShape::PlacementId`), not geometry:
  two occurrences of one part share a shape and sit in different places.
  Each entry holds its shape as well as the mesh, because `PlacementId`
  mixes the TShape's address and a freed address is reused by the next shape
  allocated: an entry holding only the mesh served it for that next shape,
  and the print check read two overlapping boxes as apart. As it doubles,
  the cache drops the entries only it keeps alive, never one still in use,
  which would remesh on a sweep's worker.
- The triangle test uses the separating-axis theorem with the two face
  normals, the nine edge-edge crosses, **and** each triangle's in-plane edge
  normals. Without the last six, coplanar triangles have no separating axis
  and read as intersecting however far apart they are — and a pin whose end
  cap is flush with the face it passes through is coplanar.

#### A triangle beyond the other's plane

The distance walk descends two box trees, nearer child first, and skips a
pair of boxes no nearer than the best distance in hand. Boxes say little
where the triangles are long and lie askew. A tube's side is strips its
whole length, so each strip's box is the tube's own, and a diagonal tube's
box holds most of what stands near it: a tab 160 mm from a frame tube had
every one of its triangles measured against every strip, 100 ms for a
`measure {mode: mesh}`.

So before a triangle pair is measured, each triangle is asked where the
other lies about its plane (`PastPlane`, `MeshCollide.cpp`): one wholly
beyond it, by more than the cut-off, has no point within the cut-off of the
triangle, since a triangle is no nearer than its plane. It costs three dot
products a side. The margin is a length, 4e-12 of the coordinates' size:
more than the rounding of those products and of the distance the full
measure would have computed, so a pair passed over is one the full measure
could not have put within the cut-off, and every answer of the walk (the
distance, the faces that hold it, the face pairs within a slack and their
distances) is the same to the bit. A sliver (the sine of its corner under
1e-3) has no trustworthy normal and is measured in full.

It is every caller's walk: `measure {mode: mesh}`, the exact distance's
candidate face pairs, the proof that a pair needs no boolean, a clearance
over a motion study. `test_meshcollide.cpp` "A triangle beyond the other's
plane is passed over" holds six pairs to the answers of the full measure
(`collide::testing::PlaneBound(false)`) and counts the triangle pairs
measured (`TriangleTests`): 3160 of 4544 for the tab beside the tube, 30534
of 143712 for a tube through a ball. It is a share, not an order of
magnitude: a strip on the tube's flank has a plane that passes through the
tab, and its distance is within millimetres of the best, which no cheap
bound tells apart. That measure is 64 ms where it was 106; what would take
the rest is a tighter volume than a box round each node (see
[what it does not do yet](#what-it-does-not-do-yet)).

#### A sweep meshes its bodies side by side

The cache builds a mesh under its lock, so that two workers who both miss on
one body never run two meshers on it (the triangulation is written into the
shared TShape). A mesh sweep's workers each asked for their pair's meshes as
they came to them, and so queued behind one mesher at a time: the Formula
Student car's sweep spent 13 s of wall on 31 CPU s of meshing, two or three
cores busy, for under a second of triangle tests.

`collide::WarmAll` builds the meshes a caller is about to ask for on every
core, before its workers start. Shapes that share topology are meshed by one
worker in the order given: two placements of one part (the same TShape), and
any two bodies holding a common face or edge, found by a union over every
face's and edge's TShape. So no two meshers write to one TShape, and each
shape meets the triangulation its predecessors left exactly as a one-thread
pass leaves it; the cache stays locked throughout, as it is across one
build. The mesh sweep warms the bodies of every unit its plan pairs, on its
own clock (past `deadline_s` no further mesh is started, the pairs get what
is left of it, and `elapsed_s` counts both); `confirm: 'exact'` and
`contact_report` warm theirs the same way, where they warmed them one after
another. `test_meshcollide.cpp` "Meshes warmed side by side are the ones warmed
one by one" compares every triangle, placements of one part and bodies with
a shared face among them.

#### Touching is not a clash

Two faces seated on each other are coplanar triangles that overlap in their
plane, and the separating-axis test says any two such triangles meet. So
the mesh check used to call every seat a clash where the exact check (a
volume of 0) calls it touching: the clock spaced its wheels an end shake
apart to get a motion study past it. `collide::Mesh::Classify` answers
three ways instead:

- **Overlapping** -- a triangle pierces another, by however little, or one
  body is inside the other.
- **Touching** -- every pair that meets does so on a surface: one of the
  two lies wholly on one side of the other's plane, to the tessellation's
  float noise (a millionth of the part's size) -- two coplanar triangles,
  or one whose edge lies on the other's face. And a point a micron inside
  each solid, at the centroid of a spread of those triangles (24 of them),
  is outside the other solid: that is what tells a seat from two equal
  blocks sunk into each other end to end, where with flush sides no
  triangle pierces another and only the volume differs. NOT within the
  deflection: a nut's flank sunk 0.1 mm into its pillar's, meshed at
  0.26 mm, would read touching, and the clock's thread search took such a
  pose for a clean one.
- **Clear** -- nothing meets.

`interference {mode: mesh}` reports touching as `state: touching` (its sweep
lists clashes only), a motion study lists each sample's touching pairs
under `touching` and does not count them as clashes, and the contact
sweep's mesh screen still sends a touching pair to the exact check that
weighs it. Any overlap is a clash as before (`tests/test_meshcollide.cpp`:
blocks face to face touch, sunk by two deflections they clash, flush sides
included). A stored motion result keeps each sample's `touching` (v180).

`check_geometry`'s floating-bodies warning uses the mesh answer too: it is a
yes/no riding on a cheap check, and an exact contact on concentric bodies (a
spoked wheel) costs hundreds of times the validity check.

### Mesh bodies in the contact checks

A [mesh body](../interchange/README.md#mesh-bodies) -- a scan, an imported
STL kept as triangles, a [swept volume](../assemblies/README.md#swept-volumes)
made matter -- takes part in every contact check: `interference` (the named
pair, the sweep, its leaves and `confirm`), `contact_report` and a motion
study's clash check, on a part tab and in an assembly. A boolean cannot
take a mesh, so a pair with a mesh body on either side is read off
triangles, and **its numbers hold to the mesh's tolerance, not exactly**:
the answer's `tolerance_mm` is the B-Rep side's tessellation deflection
(0.2% of its diagonal), summed over the two sides, and 0 between two mesh
bodies, whose triangles are their geometry.

Every exact check goes through `Measure::ContactBetween`, which splits each
body pair: a B-Rep pair as before, a pair with a mesh body to
`meshmeasure::ContactOf` (`src/core/MeshMeasure.cpp`), merged into the same
answer. A set with no mesh body pays one look at each body.

- **The broad phase** is the mesh sweep's own: a mesh body becomes a
  `collide::Mesh` of its triangles (`collide::Mesh::FromTriangles`, kept
  while its triangles live, so a pair and a sample ask one tree), and
  `Classify` calls the pair clear, touching or overlapping by the
  triangle-vs-triangle test ([touching is not a clash](#touching-is-not-a-clash)).
  A B-Rep side is the shared cache's tessellation, or one made on a copy and
  filed there, so a worker never meshes a shape another reads. Boxes
  (`WorldBounds`, the oriented box) take a mesh body's vertices' box.
- **Apart**, the gap is the distance between the triangles.
- **Overlapping, both closed**: the overlap is the two meshes intersected by
  manifold (`mesh::Boolean`), each connected piece a site with its volume,
  centroid and box. A piece no thicker than the contact fuzz (1 µm) is a
  seat, as the exact check's fuzzy boolean reads one. Its depth is the
  piece's thinnest extent over its larger triangles' normals and the world
  axes (`meshmeasure::ThinnestWidth`), as [the B-Rep one](#how-deep-a-clash-goes)
  is over its planar faces' normals. `separate: true` looks for the
  separating translation the same way, the mesh pieces' widths among its
  directions, a manifold intersection each check
  ([how far it has to move](#how-far-it-has-to-move)).
- **An open mesh** (a scan with holes) bounds no volume, so it contains
  nothing: seated on a part it is touching, and where its triangles pierce
  the part, or one of its faces lies across the part's inside with every
  corner on the part's surface (flush sides, which the triangle test reads
  as touching: its vertices and triangle centres are tried by the winding
  number, deeper than the part's tessellation), it is a clash with
  `volume_mm3` 0 and `volume_refused` saying
  why (`body 'scan' is an open mesh, which bounds no volume: ...`). Its
  depth is how far its vertices reach inside the closed side (the winding
  number says inside, the nearest triangle how deep), and its site the box
  of those vertices. Two open meshes crossing are a clash with neither. No
  separating translation is looked for: there is no volume to steer by.
- **A motion study** places mesh bodies as matter, its mesh check classifies
  their own triangles, and its exact check weighs them as above; a clash
  with an open mesh keeps `known` false (no volume), as a mesh check's
  does, and an exact study's `deflection_mm` is the tolerance its mesh
  pairs held to.
- **A named side** that places no matter is its reference envelopes (a
  swept volume), as [the requirements read one](../assemblies/README.md#reading-an-envelope);
  no sweep takes one by default.
- Designed overlaps (threads, rings, press fits, snap hooks) are B-Rep
  features, so a mesh pair relieves none.

**What it costs** (measured on a loaded machine, wall clock over the
socket). The SO-101 arm as one open STL scan, 752,714 triangles, placed
among twelve 20 mm blocks and a 400 mm bar: the first sweep 2.0-2.5 s,
nearly all of it building the scan's collision tree once; every later
`interference` or `contact_report` on the unchanged assembly, exact or mesh,
0.01-0.05 s, and a 48-sample motion study of the bar turning through it
0.2-1.4 s. That reuse needs the placed mesh to be the same one each call:
`PlacedBody` keeps a mesh body placed where it was last placed (up to 4M
triangles, least recently used dropped), since a fresh copy per call was
rebuilding the tree each time (1.1 s a named pair). A closed 96,584-triangle
mesh sunk into a block: 0.12 s a named pair (the manifold intersection of
the whole mesh), 2.4-4.9 s with `separate: true`, 0.11 s the sweep. An
assembly with no mesh body is as before: the engine's 176-pair sweep
1.2-2.4 s and its `contact_report` 12-15 s, on this branch and on main
alike.

`tests/test_mesh_contact.cpp` holds each to the geometry: a closed mesh box
sunk 3 mm into a block (300 mm³ and 3 mm deep, to the stated tolerance,
turned off the axes too; seated, it touches; wholly inside, its own volume;
the move that frees it 3 mm up), two mesh boxes (their overlap to 1e-9, two
pieces as two sites), an open scan seated (touching) and pushed 2 mm in (a
clash, depth 2, no volume and why), and a motion study whose arm swings
through a mesh-body stop, closed and open, in both modes, clashing at the
stop's angle and nowhere else. `contact_smoke` asks `interference` (named,
swept, mesh mode) and `contact_report` over the socket of an imported STL
sunk into a block and an open one pushed into another.

## Geometry checks

`check_geometry {body?, deep?}` → `{ok, valid, body_count, feature_errors, bodies[]
{valid, bad_faces, bad_wires, bad_edges, free_edges, reasons, max_tolerance_mm?,
loose?, deep?}, deep?, receipt}`, plus
`connected` / `body_components` on a multi-body part and `stale_derived` for
derived parts whose source moved. Validity is `BRepCheck_Analyzer`; the
reasons are scanned at the face, wire, edge, shell and solid levels, so a
shape whose faces are each fine but whose shell is not ("not connected")
still names why. Each B-Rep body also reports `max_tolerance_mm`
(`ShapeAnalysis_ShapeTolerance` over vertices, edges and faces) and `loose`:
each vertex or edge whose tolerance exceeds 1.5e-5 mm (`kLooseWatchFloorMm`,
just over the 1e-5 mm a STEP writer stamps on every vertex, which a reader
stores a hair over it) and reaches a face or edge it does not bound
(`BRepExtrema_DistShapeShape` against non-incident faces and edges),
carrying `{kind, element?, tolerance_mm, reach_mm, vertex_mm?, reason}`
("a tolerance of X mm at (x, y, z) reaches face 'N', which it does not
bound"); `reach_mm` is how far away that face or edge is, never more than
the tolerance. **A loose entry fails `valid`**, whatever its width (the
[thresholds](#the-thresholds)). A Fillet, Chamfer, Draft, Shell or direct
edit refuses its own result on one, at any width the watch sees, that the
body it acted on did not carry, and a Fillet or Chamfer's refusal names the
place, the face it reaches and the short edges beside it
([modeling](../modeling/README.md#a-blend-that-leaves-a-gap-is-refused)). The watch is the RPC's alone: the
validity check every regeneration runs (`Measure::CheckGeometry` without
`GeometryChecks::tolerances`, after a boolean, a sweep, an import) skips
it, since it costs a distance query per loose sub-shape against every face
and edge near it. "Near" is not the whole boxes: the flanks of a modelled
thread each lie inside the others' boxes, and an exact distance between
two helical B-splines is a global search, so a check after one fillet on a
thread took 7-18 s. A pair is asked only when boxes round halves of each
curve's and surface's parameter range, split on demand, still come within
the tolerance; a B-spline piece is cut out and boxed by its poles, which
hold it (any curve or surface BndLib cannot bound is not split).
Passing `deep: true` runs
`BOPAlgo_ArgumentAnalyzer`'s self-interference check on a non-destructive copy
under a budget (`10 s` per body), answering `deep: {checked, reasons}` per body
and at the top level (self-intersections fail `valid`; over budget `checked` is
`false` with a reason; regeneration never runs `deep`). A solid with a cavity
also has every vertex and edge
midpoint of each inner shell classified against its outer skin ("a cavity
reaches outside the body"): `BRepCheck_Analyzer` tests one sample point per
shell, chosen by face order, so its verdict on a void that pokes through the
wall followed an order the offset builder takes from shape addresses.
Each point is asked of the skin's tessellation first, made once at 1e-4 of
the skin's diagonal (a twentieth of the body's own: a laid-up wing's 0.9 mm
skin is thinner than that; finer, the mesh cost more than the points it
spared, coarser, most points came back to the exact classifier): a point further from its triangles than four times
their deflection lies on the same side of the skin as of them, which a ray parity
down the mesh's tree answers (`collide::Mesh::DistanceTo`, `Contains`); only
a point nearer the skin -- a cavity coming up to it, which is where one
poking through the wall is -- is classified exactly. Classifying every point
exactly against the hollow front wing's B-spline skin was 14 s of its 15 s
check ([below](#the-cavity-check-asks-the-mesh-first)).
A solid with an edge only one face uses (`free_edges`) is open, which
`BRepCheck_Analyzer` passes, and is not valid; the count is the one
`check_print`'s shells and the mesh export's watertightness read
(`Measure::AnalyzeWatertight`). Only an edge's forward and reversed uses
count: a fuse draws the line where a plane is tangent to a cylinder (a rod
flush with a foot's end face) as an INTERNAL edge inside the plane's face,
which bounds nothing, and counting it called that closed solid open. A
boolean, sweep or direct-edit feature runs the same check on its own
result and fails, naming the reasons, rather than handing an invalid solid to
every later measurement — `CADShape::IsValid` is only a null check.

### Edge radius

`min_radius {part?, bodies?, facing? | away_from?, within_deg?}` answers the sharpest
convex turn of a part's surface (`Measure::MinConvexRadius`,
`src/core/MeasureRadius.{h,cpp}`): what a rule like "forward-facing edges
rounded to at least 3 mm" asks. In the B-Rep a rounded edge is a FACE — a
fillet's cylinder, a torus, a spline — and its radius is its least
principal radius of curvature, read on a 9 x 9 grid inside the face
(`BRepLProp_SLProps`, exact at each sample on an analytic face); a sharp
edge is two faces meeting at an angle, and reads 0. An edge is sharp when
`BRepOffset_Analyse` calls it convex with its faces more than 1 degree off
tangent. Concave curvature — a hole, an inside fillet — turns the surface
away from the outside, is not an edge a person catches, and is not counted.

With `facing` (a direction, unitless) and `within_deg` (both or neither),
only a face sample whose outward normal is within `within_deg` of
`facing`, and an edge sample whose two faces' mean normal is, counts.
The answer: `radius_mm`, `sharp`, `at_mm`, `normal`, the `body` and its
`face_index` or `edge_index` with the `element` name when the body names
it, and how many faces and edges were examined; nothing convex facing that
way answers `none: true` and why, with no radius. Reference bodies are
left out.

One direction does not say "the outside" of a panel that wraps round a
cockpit or of a ring: its outer face faces a different way at each place,
and an unfiltered reading of a plate is its inner face's sharp edges, 0.
`away_from` {`origin_mm`, `direction`?} with `within_deg` (instead of
`facing`, not with it) asks for the way from that point to each sample or,
with `direction`, from the axis through it, square to the axis: a sample
counts when its normal is within `within_deg` of that. A sample on the point
or the axis faces nowhere and is not counted. A spline face's least radius is sampled, so read at or above the
true one between the samples. The requirement kind `min_radius`
([requirements](../requirements/README.md#edge-radius)) bounds it.

#### Covered by fasteners

A drilled hole's rim is a sharp convex edge and reads 0, but a screw head,
a nut or a washer pressed on it hides it: no hand or panel catches a rim
under a bolt head. A part document cannot know that -- nothing in it says
where its screws go -- so the question is the assembly's, which seats them.
`min_radius {..., covered_in: <assembly>}` leaves out a face or edge sample
that lies under a fastener's bearing face in EVERY unmirrored placement of
the part in that assembly (a rim screwed in one placement and bare in
another is a bare rim), and answers `fasteners` (how many the assembly
places) and `covered_edges` (the sharp edges left out, wholly or in part).
`ui::FastenerCoversOn` (`src/ui/FastenerActions.cpp`) builds the covers:
each fastener's bearing face from its table row (`BearingOf`,
`src/core/features/FastenerFeature.cpp`: a socket or button head's
diameter, a hex head's or a nut's across flats, a washer's outside; a
countersunk head's height for how far up its cone the rim is), at the
fastener's own z = 0, taken into each placement's frame;
`Measure::MinConvexRadius` skips a sample within its radius and a tenth of
a millimetre of its plane. An assembly that does not place the part is
refused. The requirement kind does not take `covered_in` yet: a part
requirement reading an assembly needs its input key and the sweep's
reach to say so, and is not built
(`tests/test_actions.cpp`, "A hole's rim under a fastener is not an
exposed edge").


### The cavity check asks the mesh first

Every Boolean runs `Measure::CheckGeometry` on its result
([a boolean is checked before it is kept](../modeling/README.md#a-boolean-is-checked-before-it-is-kept)),
and on a hollow laid-up wing the cavity walk above was nearly all of it:
the front wing's three cavities against its B-spline skin took 14 s of a
15 s check, ~16 s a fuse and ~200 s of the wing's build, because
`BRepClass3d_SolidClassifier` rebuilds its maps and intersects its ray with
every B-spline edge near it for each point. Screened by the skin's mesh, the
same check takes 1.5 s, the rear wing's 9.3 s 0.8 s,
with the same verdicts. A cavity's surfaces cannot simply be proven apart
from the skin's and one point classified: the wing's aft web comes within
0.06 mm of the skin, so the per-point screen is what holds.
`[collide]` `A point's distance to a mesh and whether it is inside`; the
cavity cases (`tests/fuzz/cases/rebuild-139.jsonl`) still refuse.

### The record of real parts

The four tools that build many real bodies keep what the tolerance watch
(and, where asked, the deep check) says of them, beside each row's own
outcome, which the record does not change: the
[kernel case runner](../modeling/README.md#kernel-cases) (each built
case), the [fuzzer](../modeling/README.md#random-designs) (the finished
design, before its end checks), the
[STEP bake-off](../interchange/README.md#the-step-bake-off) (each file)
and the [action matrix](../modeling/README.md#action-matrix) (each unit as
built, and each body an accepted action made or changed). They go through
`tools/geometry_record.py` and write `geometry: {seconds, deep, bodies[]
{body, name, valid, max_tolerance_mm, loose, deep?, reasons?}}` into the
row; a refused call is `{error}`, and a dead instance is the tool's own
crash or hang.

The watch comes with every `check_geometry`, so where a tool already makes
one -- the kernel cases' validity check, the check each matrix action is
judged by -- the record is read off that answer and costs nothing. The
deep check costs: it was half of the action matrix's time (6300 s of
12600 s across its shards) and a third of the kernel cases', so those two
take it only with `--deep`, and their ctest configurations run without it.
The fuzzer (5 % of a run) and the bake-off (an audit already) always take
it. Run the deep record before a release, after a change to the kernel
layer, or when setting the [thresholds](#the-thresholds) again:

    tools/kernel_cases.py run build/lobole --deep --results OUT.json
    tools/action_matrix.py run --deep --out DIR [--shard K/N]
    tools/geometry_record.py summary OUT.json DIR

The deep check's 10 s budget a body is polled only between the analyzer's
stages (one call ran 65 s), so the record's calls carry their own timeout
and spend none of a case's, a seed's or an action's.

`tools/geometry_record.py summary PATH...` reads the record out of any of
their outputs (the kernel cases' `--results`, a fuzz run's seed files, the
matrix's JSONL, the bake-off's `--json`; the configuration runs of the
kernel cases and the matrix keep theirs under `build/records/`) and prints
the distribution of max tolerance, the loose entries, the deep failures
and what the record's own calls cost per body. `geometry_record_smoke`
puts two planted bodies through each tool and fails unless each row
carries them: a plate whose corner vertex carries 1.5 mm of tolerance past
the face 1 mm above it (through the kernel cases and the matrix without
`--deep`; it is not [valid](#the-thresholds), so the case and the action
fail as invalid with the record, and the fuzzer stops at its step), and a 5 mm circle swept along a helix of pitch 3, whose turns
run through each other -- every sweep in the app refuses it
([modeling](../modeling/README.md#a-sweep-that-crosses-itself-is-refused)),
so it is a fixture (`tests/fixtures/occ/sweep-coil-turns-meet.brep`), and
the plain check passes it (with `--deep`).

### The thresholds

Two of the record's readings act, and were set from it: the kernel cases
(910 cases, 528 bodies, `--deep`), the action matrix (all of it plain, 103
of its designs and 11105 bodies also `--deep`), a 200-seed fuzz run (268
bodies), every part golden opened (222 bodies) and the NIST bake-off (35
bodies).

**Every `loose` entry fails `valid`.** A sub-shape is loose only when the
face or edge it reaches lies within its tolerance, so `reach_mm` is never
more than `tolerance_mm`: a rule of "at least half the reach" holds for
every entry there is, and only a width could narrow it. No kernel case,
fuzz seed or golden has an entry. In the matrix, 16 accepted actions leave
one -- Shells of plain boxes, an L and a cup and of fuzz designs at the
shell's 1e-3 mm, Offset Faces and a Delete Face at 2e-4 to 3.5e-4 mm, and
fillets of a twisted extrude at 5e-4 mm -- and every one the deep check was
asked of (14) is self-intersecting to it; in most a vertex lies on a face
it does not bound (`reach_mm` under 1e-6). One more, a Shell of the cam
profile, carries 0.525 mm. Measured one by one, none of them was the
builder's approximation: each is a face lying on another or an edge under
a micrometre long, and each is now refused by the feature that made it
([where the line is drawn](../modeling/README.md#where-the-line-is-drawn)). The one entry
outside the matrix, NIST's `ctc_02`, is a vertex 8.7e-5 mm from an edge it
does not bound, where the deep check runs out of time. No healthy body has
an entry. A floor of 0.1 mm would have caught one of these bodies and 1e-3
mm a dozen; the panel rounds the car kept before blends were checked
carried 0.32 mm and are failed either way (`tests/test_fillet.cpp`). The
watch's floor sits at 1.5e-5 mm, so the 1e-5 mm a STEP writer stamps on
every vertex (NIST's `stc_06`: ten entries at it) is not an entry. The
worm's sliver faces before their fix never had an entry at all (largest
tolerance 7.7e-5 mm, [worm gears](../modeling/worm-gears.md)): a sliver is a
small face, not a wide tolerance, and no tolerance threshold sees it.

**A regeneration warns** (`regen.warnings`, beside the feature) when a
feature that replaced or consumed bodies leaves one whose tolerances close
a gap of at least 0.1 mm that is at least 100 times its inputs' largest
tolerance (`Measure::ToleranceGrowth`, `kGrowthWarnMm`,
`kGrowthWarnFactor`): "left a body whose tolerances close a gap of
0.44 mm, ...". The gap is the one the tolerances actually cover
(`Measure::RealGapMm`: the largest distance from an edge's 3D curve to its
curves on its faces, or from a vertex to those curves' ends,
`ShapeAnalysis_Edge`), not the number stamped on them: a builder stamps
some vertices ten times wider than the gap there (a closed spline's round,
0.13 mm over 0.013 mm), and those are not warned of. In the matrix 16
actions were: rounds and chamfers of a thread flank (0.14 mm), a twisted
extrude (0.22 mm) and fuzz designs (0.16 to 0.44 mm), and the cam profile's
Shell (0.525 mm, loose as well). Each was wrong downstream, so a Fillet,
Chamfer or Shell now refuses such a result instead and searches for the
size that does not leave one
([where the line is drawn](../modeling/README.md#where-the-line-is-drawn));
the warning is left to the features that cannot. In the kernel cases two would be (their
runner does not grade warnings): a round that comes out the wrong volume
(0.14 mm, [known](../known-bugs.md#a-round-runs-on-across-a-crease-of-a-few-degrees-and-says-so))
and the equal-tee round (0.93 mm, a vertex whose edges end that far apart;
its STEP round trip moves the volume 4e-5), both refused now; in the fuzz
run, one chamfer (0.75 mm). The deep check passes all but the Shell: a vertex its edges miss
is not a self-intersection, and only this sees it. At 0.2 mm the known-bad
round would pass unwarned. Growth alone separates nothing -- a blend on a
1e-7 mm box routinely leaves 1e-4 mm, a factor of 1e3 -- and a feature
that consumed nothing (an import, a new body from a sketch) has nothing to
grow from: an imported file's tolerances are the file's (two NIST files
come in at 0.104 and 0.108 mm, clean). The check costs one pass over a
changed body's tolerances; the gap is measured only past the stamped
threshold.

`deep` stays diagnostic. In the matrix's passing results of its blends,
shells and direct edits (18,249, `--deep`), 155 fail it without a loose
entry: 58 chamfers, 32 rounds, 9 Delete Faces and 56 Shells. Whether the
analyzer is right about those has not been checked one by one; of the
blends among them, some (rounds of `fuzz/15` that open a 0.055 mm gap)
also broke a boolean through the place.
## Finding and naming geometry

- `list_elements {body?, part?, max_faces?, made_by?, role?, entity?, via?, walls?}`
  (`walls: true` adds each body's `thinnest_wall_mm`, and the Draft tool's
  default angle about each world plane, `draft_angle_deg`:
  [draft default](../modeling/README.md#draft-default))
  — stable face and edge names per body, the handles `measure`, fillets and
  mates use, each with the feature that made it (`made_by`) and its `role`;
  the filters ask for a feature's faces in a role (a pocket's floor), and an
  empty answer says `why` ([toponaming](../modeling/toponaming.md)).
  `unnamed_faces` counts faces the element map never named; zero is what
  makes the list complete. A piece of a split face or edge carries `piece`
  {`of`, `bounded_by`, `ordinal`}, `ordinal: true` when its name is by
  position ([split pieces](../modeling/toponaming.md#split-pieces)).
  An edge is `smooth` when there is nothing to blend there: its two faces'
  outward normals agree at five points along it (G1, to 1e-4 rad; two planes
  at one), or it is
  a seam or degenerated (`Measure::EdgeIsSmooth`). A planar face carries
  `inside_point`, a point ON it, and `inset_mm`, that point's exact distance
  to the face's boundary (`Measure::FaceInsetOf`: an 8 x 8 sample of its UV
  box, 32 x 32 when that finds nothing inside, refined three times about the
  best, keeping the sample furthest from a
  polyline of the boundary that the face's classifier puts inside; then the
  exact distance to each boundary curve). The centroid is not such a point:
  an annulus's lies in its hole, an L's off its corner. Other faces carry
  neither: the sampling on a thread's spline faces cost more than the rest of
  the listing.
- `query_geometry` — declarative filters (`geometry_type`, `normal`/`axis`
  with `angle_tol_deg`, `radius` ± `radius_tol`, area and length bounds,
  `near_point`, `on_point`) and `expected_count`, which turns the query into
  a one-call assertion. Covers unnamed elements too. Matched edges always
  carry `dihedral_deg` (when between two faces) and `tolerance_mm` (mm);
  matched curved faces carry `min_curvature_radius_mm` (mm) and
  `min_curvature_radius_signed_mm`: the same radius, positive where the face
  bulges out of the body (a shaft, a ball, a torus) and negative where it
  hollows in (a bore, a dish), read with the face's orientation
  (`Measure::SignedMinCurvatureRadiusAt`). One blend probe per body serves
  every matched edge of it. `blend_measures: true`
  adds to each matched edge `faces[]` with `width_mm` (how far the face runs
  from the edge before its boundary), `width_ends_at` and `concave_radius_mm`
  ([modeling](../modeling/README.md#the-size-that-fits)). `near_point` measures
  to a face's centroid or an edge's midpoint; `on_point` `[x, y, z]` (mm)
  to the element ITSELF (`Measure::DistanceToElementAt`, a box test then
  `BRepExtrema_DistShapeShape` against a vertex), within `max_distance`,
  1e-3 mm by default. The box test runs first, per body and per element, so
  a body or element whose box is past `max_distance` is never described
  (an area integral and a classification each): a tab's face found on an
  82-body frame described every member's every face, 50 ms a call. A full circle's midpoint depends on where the kernel
  put its seam; any point on the circle finds it, so `on_point` with
  `expected_count: 1` picks an element from a fact of the drawing, which is
  how the [reference parts](../modeling/reference-parts.md) pick every edge
  and face. The two point filters read one `max_distance` two ways, so both
  at once are refused. It also filters by what made an element and by the
  faces an edge joins: [query geometry](#query-geometry).
- `grow_faces {faces}` — the faces of the one hole, boss or pocket the
  given faces belong to, with the names it `added` and the `host_normal` of
  the face it sits in; refused, saying why, when no inner loop bounds them.
  Changes nothing ([Delete Face](../modeling/README.md#delete-face)).
- `frame` — the origin and axes of a named datum frame, a face, a circular
  edge or an occurrence, in part space or (with `occurrence`) world space:
  exactly the frame a mate connector with the same spec uses.
- `geometry_snapshot` / `validate_snapshot` — frozen, revision-bound edge
  measurements ([../scripting/sdk.md](../scripting/sdk.md#measurement-snapshots)).

### Query geometry

`query_geometry` and `list_elements` select through one resolver,
`src/remote/ElementQuery.{h,cpp}`, so the two cannot disagree. Beside the
geometric filters above, `query_geometry` takes list_elements' maker
filter -- `made_by` (a feature id or name; a pattern means its copies, a
template instance what it expanded into), `role` (`floor` = `end_cap`,
`walls` = `side`), `entity`, `via` (a Derived feature: `made_by` then names
a feature of its source part) -- read off the element's stable name, so an
element with no name passes none of them. `circular: true` keeps an edge
that is a circle or an arc: whether a rim is one circle or two half arcs is
a detail of the file it came from. `between: [a, b]` keeps an edge joining
a face of side `a` to a different face of side `b`, each side a face name, a
list of them, or a face query on the same body (its own `expected_count`
checked): the top rim of a slab is `between: ["2/cap1", {made_by: 2, role:
"side", geometry_type: "plane"}]`. `circular` and `between` on a face query
are refused rather than ignored.

The same object, without `part`, `element_type`, `max_results` and
`blend_measures`, is what a Fillet's edges, a Shell's open faces and a
Draft's faces take in place of their list, with `expected_count` required
there ([selecting by query](../modeling/README.md#selecting-by-query)): a
query is tried here before it is used.

## Mutating responses and pictures

Every geometry-mutating RPC already returns a `digest` — per-body volume,
bbox and solid count, and a delta — and a `regen` summary
([../scripting/rpc.md](../scripting/rpc.md#what-a-response-carries)), so the
measure step of execute → measure → render needs no extra call.

`render_sheet {path, views?, focus?}` renders up to six named views (default
iso/front/right/top) into one PNG with a numeric footer — bbox, volume, mass,
and on an assembly the `contact_report` summary — so the numbers sit in the
same image as the pixels. `focus` frames one occurrence in every view. It
needs a renderer: a `--headless` instance starts one for it. Through the MCP
tools it comes back as an image, on its own or with `sheet=True` after the
build call ([build and see](../scripting/mcp.md#build-and-see)).

## Comparing against a reference

`compare_geometry {golden_path}` (a STEP or BREP) against the active part, or
`{a, b}` bodies or occurrences. Each side is fused first, so overlapping
bodies are not counted twice.

- `metrics: "all"` (default) runs three booleans (common and both cuts) for
  `iou`, `dice`, `precision`, `recall` and the diff volumes, plus plain
  verdicts ("Under-generating: 17.8% of the reference is missing").
- `metrics: "volume"` runs no boolean and returns size, placement and
  topology: `volume_ratio`, the volumes and surfaces, `center_offset`,
  `bbox_iou`, and the face and edge census. The overlap fields are absent,
  not zero — a zero IoU would mean "no overlap at all". The verdict states
  the census without judging it (a STEP round trip splits faces), and never
  claims a shape match. On parts carrying toroidal fillets the booleans cost
  seconds; volume mode costs milliseconds. `missing_path`, `extra_path` and
  `materialize` need the booleans and are refused with it.
- A side whose volume or area is known only to worse than 1e-9 of itself is
  named in `warnings`, with the faces whose estimate did not settle
  ([mass properties](#mass-properties)).
- Volume is a weak oracle: a frustum faked from stacked discs matches a real
  one on bbox, volume and centre of mass. The census separates them
  (`cone:1 plane:2` against `cylinder:6 plane:7`), which is why volume mode
  still returns it.
- `align: true` moves the candidate's centre of mass onto the reference's
  first, so the answer is about shape rather than position (a correct re-draw
  built about its own origin otherwise scores a low IoU against a reference
  placed elsewhere). `center_offset` still reports the shift.
- `missing_path` / `extra_path` export the diff solids as BREP.
  `materialize: true` draws them over the part — missing red, extra green —
  as a renderer overlay that is never pickable, exported or saved and drops
  itself on any edit or tab switch; `clear_geometry_delta` removes it.

`compare_smoke` and `test_measure.cpp` cover both modes.

## How far a body is from a scan

A model built on a scan is checked against it: `compare_scan {scan, body,
tolerance_mm?, box_mm?}` colours nothing and changes nothing; `set_scan_deviation`
shows the same answer as a map; the **Compare to scan** tool on the part
toolbar does both, with the places past the tolerance listed. `scan` is
the feature_id of an Import read as a mesh body, `body` that of any other
body (`src/core/mesh/Deviation.{h,cpp}`, `src/core/ScanCompare.{h,cpp}`).

- **Signed distance, scan to body.** Every vertex of the scan is measured
  to the body's surface through `mesh::Bvh`, positive where the scan stands
  OUTSIDE the body (the object has material the model lacks) and negative
  inside it. The sign is the angle-weighted pseudonormal of the closest
  feature -- a triangle's inside, an edge, a vertex -- which is exact on a
  closed surface; a triangle's own normal speckles at every sharp edge.
- **Facing.** A scan point is measured to the nearest surface whose normal
  is within 72° of the scan's own there (`mesh::FacingSurface`, the best
  fit's). On a thin wall the nearest surface past half the thickness is
  the far side: a 1 mm plate scanned 0.6 mm into it reads -0.6 off its
  top, where the nearest surface, its bottom, would say -0.4 of the wrong
  side.
- **The other direction.** The body's surface, sampled by area
  (`mesh::SampleSurface`), is measured back to the scan where scan surface
  faces the same way and lies under it (within five tolerances or two
  point spacings). `no_scan` is the share of the body's area with none:
  what the scan never saw, and what nothing checked -- the receipt says so
  rather than calling it clean.
- **The tolerance** is `tolerance_mm`, else the scan's own noise
  (`mesh::ScanTolerance`: three times the median stand-off of a vertex from
  its neighbour's plane), never under the body's tessellation chord
  (`floor_mm`; `tolerance_from` is `asked`, `scan_noise` or `chord`). A
  B-Rep is tessellated on a copy at a quarter of the tolerance, never
  coarser than a thousandth of its size, so the floor rarely binds.
- **Hotspots.** The vertices past the tolerance are grouped by distance --
  three point spacings, one sign -- not by shared triangles, so a patch the
  noise breaks up is still one. Each has `at_mm` (its peak), `depth_mm`
  (signed peak), `area_mm2`, `vertices`, `box_mm`, and the body's `face`
  and its `element` there. One under 4 mm² or under twice the tolerance
  deep is `texture`, the rest `feature`. Worst |depth| first, at most 50;
  `hotspot_count` and `feature_count` say how many there are.
- **The reply.** `within` (the share of the scan's area inside the
  tolerance), `mean_mm`, `rms_mm`, `p95_mm` (of |distance|), `min_mm`,
  `max_mm`, `no_scan`, `unmatched` (the scan's area with no body within
  `reach_mm`: a table under it, a fixture), the hotspots, and a `receipt`:
  no feature past the tolerance (pass or fail), and the body the scan
  covers (pass, or unverifiable naming the share it never saw).
- **Off the frame.** Both run as a `deviation` job (`background_jobs`,
  `cancel_background_job {kind: deviation}`) and answer when it lands; a
  cancelled one is refused saying so. Everything is read and refused on the
  frame before the job starts.

### A region of the scan

`box_mm: {min: [x, y, z], max: [x, y, z]}` (world mm) asks about the part
of the scan worth trusting -- a visual hull's band below its tent, a scan
without the table it stood on. Only the scan's vertices inside the box are
measured, totalled and grouped into hotspots, and only the body's surface
inside it is measured back for `no_scan`; every total then describes the
box (`mesh::DeviationOptions::region`). The reply echoes `box_mm` and adds
`box_share`, the share of the scan's area inside it, and the receipt's
claims name the box, the first one's note saying what share that was. On
the map the scan outside the box is grey: not measured. A box that is not
three finite numbers a corner, not `min < max` on every axis, or holds no
vertex of the scan (the refusal says where the scan spans) is refused
before the job starts. Without `box_mm` nothing changes.

### The map

`set_scan_deviation {scan, body, tolerance_mm?}` draws the scan's vertices
by their distance in place of its own render -- and of the body's, which
lies on it and would show through wherever the two meet -- through the
FieldRenderer
that draws FEM fields (`src/render/FieldRenderer.h`, its `diverging` style):
a diverging map centred on zero -- blue inside the body, a light grey on it,
red outside -- grey where no body is within reach. The legend is the
results legend (`DrawFieldLegend`): the bar leads, its ends ± a range of
twice the tolerance or the 99th percentile of the distances when that is
more, rounded up to a 1-2-5 step, the tolerance drawn as two lines across
it; under it the share within; the gear folds the range and Clear. The map
is display only -- never saved -- and goes with any edit of the part, a tab
switch, `{clear: true}` (`{cleared}` says whether one was shown), or the
tool's Clear.

### Compare to scan

The part toolbar's **Compare to scan** (beside Measure; disabled, saying
why, without a mesh body and another body) opens on a selected scan and
body, else the newest scan and the newest other body (a B-Rep before
another scan), the tolerance the scan's noise, and runs at once as a
`deviation` job under the one progress bar. The window reads the share
within, where the tolerance came from, the mean and the range, and the
hotspots: a swatch of each one's colour, its depth, area and face. A row
frames the camera on its patch, looking along the scan's normal there.
Done closes it and keeps the map; Clear and Escape take the map with it.

How it is checked (`tests/test_mesh_deviation.cpp`, every fixture turned
off the axes, every number against the generator's): a box whose model has
its top raised 0.20 mm and its bottom sunk 0.15 mm gives exactly those two
hotspots, -0.20 and +0.15 within the noise, each covering its face and
named as it, and every other face inside the tolerance; a 1 mm plate
scanned 0.6 mm into itself reads -0.6 on its top and +0.6 under it; a scan
of half a bracket gives `no_scan` within 0.05 of the share it never saw; a
scan against the body it was sampled from reads `within` over 0.99 with no
feature; the tolerance's three sources; a block with a 3 mm lump on top,
compared over a box that leaves the lump out, reads no feature, the
`box_share` its faces say and nothing measured outside; a cancel. The
cost is `[slow]`: a
505k-triangle scan against a 341k-triangle body measured 1.6 CPU s, the
budget 4. `scan_align_smoke.py` imports a scan, lays it on a box, fits a
datum, compares (and cancels one), compares over a box (and has the bad
boxes refused), shows and clears the map, and reads the same numbers after
save and reopen; `refused_calls_smoke.py` covers each
refusal changing nothing; the GUI tests
`scan_compare/a_raised_face_and_a_sunk_one_are_the_hotspots` (the
toolbar's defaults, the job, the map and its legend, a row framing its
patch, Done keeping the map, Clear removing it) and
`scan_compare/refuses_without_a_scan`. The recognised mesh's check
([recognising a faceted mesh](../interchange/README.md#recognising-a-faceted-mesh))
and the Cradle's pocket wall (`tests/test_mesh_cradle.cpp`) are stated on
this distance.

## Tolerances and fits

`check_fit`, `set_tolerance`, `list_tolerances`, `stack_up`, `check_fits`
and the print allowance (`set_print_process`, `get_print_process`,
`print_allowance`) are described in [../tolerances/README.md](../tolerances/README.md). Declared clearances
between occurrences (`add_assertion`, `verify_assertions`) are clearance
requirements, and every check here can be one: a requirement holds the
measure and its bound in the project and records evidence of what it
measured ([requirements](../requirements/README.md)).

## Will it print

`check_print` answers for a printed part: on the bed, one piece per solid,
overhangs and bridges against the process, the gap between bodies, the
STL's chords, stacking: every piece on the bed and none printed within
the minimum air over another, and bed_fit: the plate inside the print
profile's bed and, when it states keep-out zones, every piece clear of
them, and slender: no piece standing taller than the limit times the
least width it stands on ([slender](../tolerances/README.md#slender)) —
[../tolerances/README.md#checking-a-print](../tolerances/README.md#checking-a-print).
`export_print_job` then writes the plates as a 3MF the slicer opens with
every piece's settings ([print jobs](../tolerances/README.md#print-jobs)).

## Line of sight

`ray_cast` and `line_of_sight` answer straight-line visibility questions on
the active assembly (`src/core/MeasureSight.{h,cpp}`,
`src/core/MeshCollide.{h,cpp}`):

- **`sight::Scene`** flattens the visible leaves of `assembly::Flatten`
  (mirrored leaves handed from `Flatten`; `reference` bodies and reference
  parts omitted unless explicitly named), warms their cached triangle trees
  (`collide::Mesh` for B-Rep bodies, `mesh::Bvh` for mesh bodies), and places
  their world boxes under a shared BVH so each ray visits only the leaves it
  crosses.
- **Grazes are settled on the B-Rep.** A segment that passes a body within its
  tessellation deflection without crossing it, or crosses within that
  deflection of a face boundary or curved silhouette, is refined against the
  candidate B-Rep faces with `IntCurvesFace_ShapeIntersector` on private
  copies (`refined`). The body's first crossing past the graze that is not
  one still counts: a line through the sliver between a hole's rim and the
  chords that mesh it is cleared by the B-Rep there, and the same body's
  wall further on blocks it. Which faces a graze passes near is looked for
  after the walk, only for the items it entered before the solid hit it
  ends with (`SettleGrazes`): the walk takes a leaf's items in their order,
  not the line's, and searched every item it met, mostly to drop the ones
  behind what blocks the line; on the car's line-of-sight requirements the
  search was the costliest part of a line. An intersector classifies its
  face once, the first time it is asked, and that is most of what a graze
  costs: `sight::FaceIntersectors` keeps them by the face itself (the
  `TopoDS_Face`, held) and lends one to a thread at a time, so a face has
  at most one a thread. The store lives as long as something holds it: one
  evaluation, or the whole of a requirement check, whose rows look at the
  same bodies
  ([settling a graze](#settling-a-graze)).
- **`ray_cast`** takes a single ray `{origin_mm, direction | to_mm, max_mm?,
  all?, ignore?}`, `rays: [...]`, or `origins_mm` with `directions: {sphere:
  n}` (evenly over the unit sphere). Each ray reports `hit`, and when hit,
  `occurrence` (path), `body`, `element` (face name), `point_mm`, and
  `distance_mm` (or `hits[]` in distance order when `all: true`).
- **`line_of_sight`** checks every straight line between regions `from` and
  `to` (`expect: "clear"` or `"blocked"` against `by`, with optional `ignore`
  and `spacing_mm`). Regions may be `{points_mm}`, `{occurrence}`,
  `{occurrence, bodies}`, `{occurrence, faces: [{feature_id, element}]}`, or a
  list union, each with an optional `clip {origin_mm, normal}`. A `by`
  target `{occurrence, bodies?, clip}` takes one plane or a list: only its
  matter on the kept side of every plane blocks, so a cable counts as the
  firewall only for its piece inside the grommet's bore. A line blocks there
  when the stretch of it inside the body's mesh overlaps that region
  (`ClippedMatterEntry`); it is answered on the mesh without graze
  refinement, and a convex face's chords lie inside it, so the mesh never
  blocks a line the true surface lets through. A body named twice in `by`
  with a clip on either is refused. `from` may also
  be `groups: [{name?, points_mm, ignore?}]`, where a group holds when any of
  its points holds against the whole of `to`; its eyes are asked in order
  and those after the first that holds on the meshes alone are not counted
  in `lines` or `refined`, so both are the same on any number of cores. Geometry regions are sampled on
  their tessellation vertices and triangle interiors at `spacing_mm`
  (defaulting from the region's own box); a spacing the caller states is
  the samples' spacing, one sample per cell of that size and facing (the
  normal to half a unit), where every vertex of a finely tessellated part
  -- a driver's limbs, a box's glands -- was once a sample whatever the
  spacing (18 000 off one junction box at 25 mm), counting only samples that face the
  other end and ending a deflection short of the target so a body's own cap
  can hide its face. A sample sits on a chord of its face, up to a
  deflection inside the true surface, so a line leaves it (and arrives at
  it) a deflection out along the face's normal as well as along the line:
  from inside the surface a grazing line to an eye it faces otherwise met
  its own curved face first, and a lens read as hidden by itself
  (`test_sight.cpp`, "A lens's own face never hides it from an eye it
  faces"). Every reference is resolved before the first cast, and a
  region resolving to no surface is refused naming it.
- **Requirement & viewport.** Assembly requirement kind `line_of_sight`
  checks the same measure (default bound `at_most` 0 failing lines/groups,
  canonicalizing occurrence names to stable id chains and supporting
  `motion_study` worst-sample evaluation). Both `line_of_sight` RPCs and
  requirement checks push failing lines onto the viewport overlay
  (`AppendSightOverlay`), drawing blocked lines in red and highlighting the
  blocking occurrences. The overlay is of the model it was answered
  against: an edit to the assembly or to any part since clears it
  (`DropStaleSightOverlay`), so no red line runs through a post that has
  moved. A requirement over a motion study casts its poses on the check's
  worker ([checking is a job](../requirements/README.md#checking-is-a-job);
  `LOBOLE_TEST_SIGHT_EVAL_MS` holds each evaluation, tests only).

### Settling a graze

Where a line crosses a face is `IntCurvesFace_ShapeIntersector`'s answer.
It classifies each crossing of the line and the face's surface at the
tightest tolerance of the face's edges, and one that is out there again at
the loosest, with a classifier it builds for that line alone: beside a panel
of many holes, three quarters of a graze. `FaceLine`
(`src/core/FaceLine.{h,cpp}`) asks the same two questions of two classifiers
it keeps, for a face on a plane, cylinder, cone, sphere or torus, with the
line intersected in closed form by the same `IntCurveSurface_HInter`. A
crossing on the border only at the looser tolerance -- the intersector then
looks for the loose edge it is by -- and any other surface go to the
intersector itself. The crossings are its own to the bit (`test_sight.cpp`
"A line crosses a face where OpenCASCADE says"). With the [faces near a
line](#the-faces-near-a-line) bounded, the Formula Student car's check of
136 rows, 54 of them lines of sight, went from 1900 s of CPU to 870.

### The faces near a line

Which of a body's faces a line passes within the deflection of
(`collide::Mesh::SegmentNearFaces`) is asked for every line at every body it
grazes, and the triangle tree hands it every triangle whose box the line
enters, which beside a long thin triangle is most of them. Two things are
asked before a triangle is measured. One whose face is already listed adds
nothing. And seen along the line a triangle is three points and the line
one: where one edge, carried on as a line, has the whole triangle on its far
side and the line further off than the radius, the triangle is that far from
the line (`EndOnLine`). The bound is slacker than the measure by more than
either rounds, and it is not asked of a triangle seen edge on, so the faces
and their order are those of measuring every triangle
(`test_meshcollide.cpp` compares the two).

## Checking a whole model

`check_model {part?, ground?, deadline_s?, max_items?, run?}` runs the rows
of the [review checklist](review-checklist.md) that need no eyes, on the tab
in front or on the part or assembly `part` names, which is not brought
forward. It answers one list, worst first. It changes nothing. The code is
`src/remote/RemoteCheckModel.cpp`: it calls the checks this page describes,
or the code under them, and decides only what matters most.

**An assembly is checked over its whole tree**: the parts at its ends
against each other, at every level at once; each distinct part once, however
often it is placed; and each placed assembly's own mates, placements and
routes. A reference part is left out. What a solve leaves (a mate's error, a
flexible placement's poses) is not saved, so an assembly that was not in
front since the project opened, or whose parts changed since, is solved here
on a copy (`ui::SlotAssemblyStale`): the answer is the same whether the tab
is in front or not. Its routes are not solved, and `routes` is then
`partial`.

**The severity says what a finding costs.**

- `error`: the model is wrong as it stands. Whatever is measured, made or
  shown from it is wrong too. `ok` is false.
- `warning`: it built, and something is probably not what was meant, or what
  was meant has no answer.
- `note`: worth one look. Sound models have some.

Inside a severity the findings come in the order of this table. What is
upstream comes first, because repairing it often takes the ones below away: a
part that did not build makes clashes and failed requirements of its own.
Within a code the most telling comes first: the deepest clash, the mate
furthest from closing, the smallest gap, the number typed with the most
digits (31.7 equals a variable on purpose far more often than 8 does).

| code | severity | what is wrong |
|---|---|---|
| `feature_failed` | error | a feature did not build; what failed only because of it is counted, not listed |
| `feature_not_built` | error | a heavy feature still builds, or its build was cancelled |
| `expression_failed` | error | a rule's or a tolerance's expression does not evaluate, so its last good value stands |
| `part_missing` | error | a placement names a part that is not in the project |
| `geometry_invalid` | error | a body is not a valid solid, or a mesh body's triangles do not make a surface |
| `placement_failed` | error | an attachment or a flexible placement could not be resolved |
| `mate_unsolved` | error | a mate does not close |
| `joint_apart` | error | the faces a weld, a bond or a clip joins do not meet |
| `route_failed` | error | a hose, pipe or loom does not solve |
| `clash` | error | two parts are in one place, once threads, press fits, ring grips and snap hooks are taken out |
| `motion_clash` | error | a current motion study clashes, or has a sample that does not solve |
| `requirement_failed` | error | a requirement was measured on this model and is not met |
| `feature_warning` | warning | a feature built and says it did little or nothing |
| `floating_part` | warning | a piece touches nothing, is within a millimetre of nothing, and no mate reaches it |
| `not_held` | warning | no joint, screw or seat holds a piece to the ground |
| `hold_refused` | warning | a screw or a mate through a seat holds nothing where it is |
| `route_problem` | warning | a route solves and fails a bend, fit or clearance check |
| `print_problem` | warning | a printed part or plate fails an item of `check_print` |
| `fastener_problem` | warning | a screw is too short, too long, or in no hole |
| `requirement_unmet` | warning | a requirement is stale, unresolved or never checked |
| `source_changed` | warning | a Derived copy or a template instance is behind its source |
| `mass_unknown` | warning | a body has no material, so the total is not a mass |
| `floating_body` | note | a part's own bodies do not touch each other |
| `near_miss` | note | a piece touches nothing and stops within a millimetre of a neighbour |
| `mated_apart` | note | a piece is placed by a mate and is near nothing |
| `loose_tolerance` | note | a vertex or an edge has a tolerance that reaches geometry it does not bound |
| `mass_doubtful` | note | a mass is known, and something about it is not (no printed mass, an old result) |
| `print_position` | note | a printed part is modelled where it is used, off the bed, so how it lies was not judged |
| `literal_dimension` | note | a typed number equals a variable in scope |
| `world_placement` | note | a sketch or a frame is placed in the world where a face of the part lies |

**Like findings are one.** A code's findings on one part, or between the same
two parts, are one with a `count`: eight screws of a kind in one plate are
one fault. A code with more than five such groups, and any note, is one
finding for the whole model. `items` lists the worst `max_items` (10), `more`
says how many were left out. An item carries what the next call needs, and
what a click would: the part's tab id, the feature, the occurrence as an id
or a path of ids, the pair (`a_ref`, `b_ref`), the mate, and the place and
box in the checked tab's frame. `fix` names the next call.

**Every check is in `checks`**, whether it ran or not:

| status | meaning |
|---|---|
| `passed` | it ran and found nothing |
| `found` | it ran, and its findings are in the list |
| `partial` | it ran over part of the model; `why` says what is left |
| `not_checked` | it did not run; `why` says how to run it |
| `not_applicable` | there is nothing here for it to check; `why` says so |
| `could_not_run` | it has no answer; `why` says what it needs. A check that neither ran nor said why reads as this, never as `passed` |

`complete` is false when any is `partial`, `not_checked` or `could_not_run`,
and the receipt is then `unverified` at best. `ok` with `complete` false is
"no error found", not "no error".

**What each check does not say:**

- *Contact.* A pair whose meshes cross or touch is weighed by the exact
  boolean, because a mesh hit alone is nearly always two seated faces. A
  pair the meshes prove apart keeps the meshes' gap, good to both
  deflections, and no exact distance is taken: it costs more than everything
  else here together and changes no finding. A gap smaller than the two
  deflections therefore reads as contact, and only `interference {a, b}`
  tells them apart. Gaps under a millimetre between pieces that do touch
  something are counted in `covered` and not listed, because a running
  clearance is one.
- *Attachment* runs when the tree declares a joint, or `ground` is given
  ([joints and attachment](../assemblies/README.md#joints-and-attachment)).
  Fixed parts that are several separate pieces are refused as
  `could_not_run`: `ground` names the one that stands still.
- *Print* judges a part with a print process as a plate carries it, when a
  plate does (a part whose Derived copies are printed): what lies on the
  plate is what is printed. A part off the bed and on no plate is judged for
  its shells, gaps, chords and flexures only.
- *Requirements* are read as they stand. `check_requirements` measures them.
- *Studies and motion*: a result is read when it is current. Whether a stress
  is acceptable is a requirement's bound, not this call's opinion.

**The slow checks** run when `run` names them, on the tab in front:
`fasteners` (`check_fasteners`, which holds the app while it runs), `motion`
and `studies` (each study with no current result is run by
`run_motion_study` or `run_study`, which keep their results). A client
counts a call with `run` as one that changes something, and a batch refuses
`run` with studies.

**Where the time goes.** The call waits off the frame as a `check_model` job
([long operations](../ui/long-operations.md#checking-a-model)). A part of a
few features answers in well under a second, an assembly of some dozens of
parts in a few seconds, one of a few hundred in about ten, and one of two
thousand placed parts (five hundred distinct) in about three quarters of a
minute: over half of that is contact, then attachment, then geometry,
literals and masses at a few seconds each; features, mates, routes and
requirements are read in well under one. The print checks go by the part,
not the assembly: a second or two, and up to twenty for a part with a
large curved surface to measure gaps across. `deadline_s` (120) stops the
checks on the worker between pieces, never inside one, and what was left is
`partial` or `not_checked`; reading the documents first is not counted (some
fifteen seconds of the largest above).

**Noise.** A sound model gives notes, not errors: `literal_dimension` above
all, because a number can equal a variable by chance (a radius of 0.25 and a
ratio of 0.25). It is one line however many there are.

**What a button needs** is in the answer: each item's tab, feature and
occurrence ids to select, and `at_mm` or its box to frame, in the checked
tab's coordinates; `checks` for the list of what ran; the job's fraction and
cancel.

## Before delivering a model

[review-checklist.md](review-checklist.md) is the pre-delivery list:
`check_model`, then the boxes that need eyes or a number only the designer
knows, with a symptom → cause → fix table. The MCP `modeling-workflow`
prompt points agents at it.

## Query booleans are non-destructive

An OpenCASCADE boolean modifies its arguments. Computing an intersection
computes p-curves, and by default OCC stores them on the input edges
(`BRep_Builder::UpdateEdge`) instead of on a copy. A modelling feature builds on
a copy of its cached operands
([modeling](../modeling/README.md#kernel-calls-build-on-a-copy-of-the-cached-body)).
For a measurement it is a write to the document.

The clash sweeps run pairs on worker threads, and one body appears in many
pairs, so two threads asking "does A touch B?" and "does A touch C?" both
write A's edges. The result is heap corruption, detected later at an unrelated
`malloc` (`malloc(): unaligned tcache chunk`), or only an UNKNOWN pair,
because a corrupted edge makes the next boolean on that shape fail.

Warming caches single-threaded (the rule in `core/Parallel.h`) does not cover
this. That rule is for idempotent lazy fills such as bounds and
triangulations; a boolean writes data specific to the pair.

So every boolean in `src/core/Measure.cpp` is default-constructed and passed
to `BuildQuery`, which calls `SetNonDestructive(Standard_True)`: OCC copies a
sub-shape instead of updating it in place. The two-shape constructor
`BRepAlgoAPI_Cut op(a, b)` builds immediately, so any option set afterwards is
silently ignored; `tests/test_conventions.cpp` fails on that constructor form
in Measure.cpp.

The convention is scoped to Measure.cpp. `core/ElementHistory.cpp` and feature
execution (`core/features/*.cpp`) build destructive booleans, and neither runs
on a worker thread. The exception is a refused body boolean's fuzzy retry
(docs/modeling/README.md#a-refused-boolean-gets-one-fuzzy-retry), which runs
on operands the document still owns and so goes through
`cad::BuildNonDestructive`. A sweep that calls into anything else has to carry the
rule with it. `AssemblyStudy`'s fuse copies its shapes and runs
`BOPAlgo_Builder` non-destructive for the same reason. Anywhere else in `src/`, a boolean that must not write to its inputs is
built with `cad::BuildNonDestructive` (`src/cad/NonDestructiveBoolean.h`),
which sets the flag before the build; a second convention test fails on the
two-shape constructor followed by `SetNonDestructive`, where the flag comes
too late to do anything. A section goes through `cad::BuildSection`, the same
call with [what keeps a section cheap](../performance/README.md#sections).

`tests/sweep_parallel_smoke.py` diffs a one-thread report
(`LOBOLE_SWEEP_THREADS=1`) against an all-thread one byte for byte; it cannot
see this bug class, because the answer is usually still right. ThreadSanitizer
can: `tools/ci-local.sh --tsan`.

## Interference is box-pruned

`interference` and the contact queries reject a pair by bounding box before
any exact boolean: almost every pair in a real assembly is nowhere near its
partner, and an all-pairs sweep is quadratic.

### Threads

A modelled thread is two helicoids of B-spline faces, and an exact
interference of a nut on its pillar cost 1.7 s, the clock's rating nut on
its rod 4.4 s -- held on the main thread, past the watchdog's 3 s. The
profile (`tools/profile.sh`) put two thirds of it in the boolean's
face/face intersections and the rest in the distance pass. Two changes:

- **Surfaces proven apart need no boolean.** Where the caller asks for a
  distance too (the named pair, `contact_report`, `check_print`), the
  meshes bound the pair first: a true distance is at least the
  tessellations' less both deflections, and when that is past the contact
  fuzz the solids overlap only if one is wholly inside the other, which a
  vertex answers. Meshes within their deflections of each other are asked
  again of copies meshed ten times finer, as the distance pass narrows a
  long list. A pair the designed-overlap step reports either way (two
  printed presses, two engaging thread regions, a ring and its groove) is
  always weighed. On the clock's threads: 1.7 s to 0.7 s, 4.4 s to 1.4 s.
  An exact motion study asks the same proof (`Measure::ProvenApart`, without
  the finer copies) of meshes it makes for the purpose
  ([what a check costs](../assemblies/README.md#clash-sweeps-what-a-check-costs)).
- **An exact named pair waits off the frame**
  ([requests that wait](../architecture.md#requests-that-wait)):
  `ParkInspectionRequest` lets the handler resolve the two sides and
  deep-copy their bodies on the main thread, and the boolean and the
  distance run on an `interference` background job; the call answers when
  it lands, and the window and other clients carry on. The sweep (bounded
  by its deadline), mesh mode (milliseconds) and a call inside `batch` or
  with `expect_revision` answer on the frame as before. `contact_smoke`
  watches one run (`LOBOLE_TEST_INTERFERENCE_MS` holds it, tests only).

### A pair the meshes prove apart

A pair whose cached meshes prove every body pair apart (each pair's
tessellations further apart than both deflections and the contact fuzz) is
answered on the frame, with no job: no boolean would run on it, and the job
spent its time tessellating its deep copies again and waiting a frame for
the answer (`MeshesProveApart`, `src/remote/RemoteContact.cpp`). The
proof asks only whether any triangle pair comes within reach
(`collide::WithinTolerance`) and stops at the first, so a pair that is not
apart -- most of what a caller who screens with mesh mode first still asks
exactly -- costs little more than before. The
answer is the same exact one -- the distance pass refines the face pairs the
cached meshes name. Measured on the suspension's first 14 occurrences, 91
named pairs (78 clear, 13 touching): 26.2 s and 78 CPU-s before, 10.9 s and
38 CPU-s after.

### Clearance over a motion study

A clearance requirement in mesh mode reads the smallest gap over every
sample of its motion study, and each sample used to walk both meshes' trees
from scratch and collect the face pairs near the answer, which nobody read.
Now each body pair asks for the distance alone (`collide::Distance`), pruned
from the start at the smallest gap found so far (a sample with nothing
nearer answers no number), and seeded with the triangle pair that was
nearest at the previous sample (`collide::Mesh::TriSeed`): that pair's
distance is one this sample attains, so the walk only looks for something
nearer, and prunes nearly everything at once. The tree walk itself places
the other side's leaf triangles once and skips a triangle pair whose boxes
are no nearer than the bound before the triangle test. Same values, to the
bit; `[collide]` `A seeded, bounded distance is the walk's own`. Measured:
five of the suspension's wheel clearances 115 CPU-s before, 8 after; its
whole `check_requirements` with `recompute` (289 requirements) 970 s before
on a loaded machine (817 s in the car's round), 137 s after, every value the
same. A mesh-mode gap is now the smallest of every body pair's distance less
that pair's own deflections (it was the nearest pair's less its own), the
bound that is safe to gate on when two pairs are meshed differently.

## Positions are double

The model is double ([../conventions.md](../conventions.md#the-model-is-double)):
a face built at 164.8 sits at the double nearest 164.8, and `Measure`
reports it as that, in doubles, like sketch planes and sketch geometry
([../sketching/README.md](../sketching/README.md#plane)). A filter on a
COMPUTED position still wants a tolerance sized to its magnitude, since
arithmetic rounds: a centroid, an intersection or a solved placement is
exact to rounding, not to the decimal a person would write.

## How it is tested

`test_mass_override.cpp` (a mass override is what the body weighs, its
inertia scaled with it and its density the effective one; a density
override; clearing one through the cache; it wins over an occurrence's
material and weighs a body with no material; a part's and an assembly's
centre of mass move to the overridden body; a density continues through a
Boolean set after it and a mass does not; a Derived copy carries its
source's through the snapshot; the round trip and the refusals; a study's
density), `mass_override_smoke` (the RPC, the reports and the BOM, and a
refused call that changes nothing), the `v240-mass-override` golden,
`test_integrate.cpp` (`cad::Integrate` against closed forms: a bar through
a tube's wall and nine of them, a cylinder cut on a slant with its ellipse
as a conic and as a rational B-spline, an extruded 24-span spline loop, a
revolved Bezier profile, a horn torus, a modelled M10 thread and a level-3
Menger sponge; the faces' figures summing to the body's, the fixed rule's
figures kept bit for bit on faces that are not suspect, the two estimates'
agreement on exact faces, and its CPU time against BRepGProp's three
passes; through `CADShape`, the same bodies to their closed forms placed,
placed twice and reversed from one cache entry, the volume's bits the same
whether the area was integrated with it or after, a body with no face in
doubt no dearer than the three passes, 197 unchanged bodies a lookup, and a
tube trimmed by 40 intersection curves within its budget),
`test_section_open.cpp` (open surfaces from a STEP have extents and no
area, a requirement on them is refused, a watertight shell is measured),
`test_measure_extents.cpp` (a box and a mesh of it turned 30 degrees read
their own length, width and angle from the section's extents and their own
sizes from the oriented box, placed by an occurrence's transform too; the
extent along a direction and across it; a round cut's diameter, sampled
inside the circle and the same each time; the refused directions; a
square bar off every axis, a cube turned about Z and a sphere naming where
their axes came from), the headless `measure_smoke` (the same through the
RPCs, and the plane's refusals),
`test_measure.cpp` (enclosed area: four wall bodies ring exactly the
floor, a gap encloses nothing, a plate encloses its bore level and tilted;
the exact distance over a 96-gon shaft in its bore, concentric and off
centre, against BRepExtrema on the whole shapes, `ClearanceBetween`
declining a buried box, and a clash's depth), `test_assembly_queries.cpp`
(a named pair's leaf pairs and `near` on a tree of blocks two levels
deep), `test_meshcollide.cpp` (agreement with the exact boolean
on overlapping, clear and enclosed pairs; deflection scaling; the
placement-keyed cache; a pin in a clearance hole reads clear), and the
headless smokes `measure_smoke`, `contact_smoke` (also: `contact_report`
in mesh mode naming the clashes and distances the exact one does, and an
async run reporting progress while the instance answers `ping`, landing the
synchronous report, and ending `cancelled` when cancelled; a test-only
`LOBOLE_TEST_CONTACT_PAIR_MS` holds each async pair so the run is seen
running on any machine), `compare_smoke`,
`query_smoke`, `strict_inputs_smoke`, `papercuts_smoke`,
`sweep_parallel_smoke` (a one-thread sweep and an all-thread sweep give
byte-identical reports). Edge radius: `test_measure_radius.cpp` (a box's sharp edge reads 0; every
edge rounded 2 reads 2 and 4 reads 4; facing +X within 30 degrees reads
the one rounded front edge's 4 and within 60 the front's sharp edges; a
flat back faces nothing convex; a pin's side reads its radius and the
same cylinder as a hole reads nothing). Containment:
`test_measure_containment.cpp` (a box inside and one flush with a wall
read 0; one 7 out reads 7 and 7 x 12 x 12 mm3, out past a corner reads the
corner's distance, a round pin out of the top reads 3; a volume with no
solid is refused). Both through the RPCs and requirements in
`geometry_requirements_smoke`. Seals: `test_measure_seal.cpp` (a skirt flat on a
shoulder is a ring as wide as it lands, a notch opens it where it is, a
pressed gasket is a ring with its interference, and two that do not touch
are refused); the jar generator states two and fails a notched skirt;
`geometry_requirements_smoke` holds a `seal` requirement on a gasket ring
pressed on a plate and lifted off it (0, with `detail.why`).
Insertion: `test_measure_insertion.cpp` (a D bore forced over a round
pivot to a D that stops short of the end fails at every orientation, a D
run out through the end the part goes on from passes pressed its own
length, a pivot at the running gap under the bore slides through it, a
plain press of its own length passes and the same bore mid-shaft fails by
the shaft it is forced along, a keyway passes a lug only turned half round
and says so, a path whose reach finds a rim's box but not its matter
answers the same kept or not, with a plate under its seat or without) and `insertion_smoke` (the RPC's axis from the joining mate,
a named mate and an explicit axis, the requirement passing and failing,
and the refusals); the clock generator states one on every pressed or
slid pair and fails its first stage-1 escape arbor. Designed overlaps: `test_thread.cpp`,
`test_retaining_rings.cpp`, `test_press_fits.cpp`, `press_fit_smoke`, and
for a snap hook's nose `test_snap_hook.cpp` and `snap_hook_smoke`
([press fits](../tolerances/README.md#tests)). Line of sight: `test_sight.cpp`
(`Segment`, `AnyHit`, lamp behind post with exact shadow angles, holed plate
clear and shield checks, mirrored occurrence, sub-assembly path, graze
refinement on both sides of a tangent cylinder and against each scene's own
faces, a wall behind a grazed hole, groups answering alike on one core and
many, clip plane and own-body cap, and a 20 000 x 100 CPU-time cost check
over 200+ occurrences) and
`sight_smoke.py`. GUI: the `measure/*` and `section/*` cases in the
GUI suite, and the measure parity phase in `remote_smoke`.

## What it does not do yet

- Crop a mesh pair to where it meets before weighing it: the manifold
  intersection takes both meshes whole, so a big scan pays its size for
  every pair it overlaps
  ([mesh bodies in the contact checks](#mesh-bodies-in-the-contact-checks)).
- Read a mesh body in `near` or in an exact-mode measurement (`measure`, a
  `clearance` requirement): `near` measures B-Rep pairs only, and exact mode
  refuses a mesh body by name.

- Prove a separating translation least except where a ball inside the
  overlap shows it: otherwise it is the shortest of the directions tried,
  its growth looked for at the rungs only
  ([how far it has to move](#how-far-it-has-to-move)).

- Bound a mesh's tree nodes by anything tighter than an axis-aligned box.
  A long body lying askew (a frame's diagonal tube) has a box that holds
  most of what stands near it, and its side is strips of its whole length,
  so the distance walk prunes little there: a `measure {mode: mesh}` of a
  tab against a tube 160 mm off is 64 ms
  ([a triangle beyond the other's plane](#a-triangle-beyond-the-others-plane)).
  A caller that only wants to know whether two things are within a
  distance has no way to say so to `measure`; `collide::Distance` takes
  the cut-off (`below`) and prunes at it from the start.
- Check a face with no boundary (natural restriction): it keeps the fixed
  rule's figure even on a B-spline surface.
- Check a face's own area as `list_elements`, `measure`, a section, a
  seal's contact or the print check report it: those still come from
  `BRepGProp::SurfaceProperties`'s fixed rule on the face. A body's total
  area goes through the integrator.
- Carry the uncertainty into an assembly's occurrence rows, the BOM or the
  Properties dock.
- Measure a face, edge or body against a datum, or a datum of an
  occurrence in world space (`frame` places one; `measure` does not yet).
- Pick a raw vertex (corners cover the cases people ask for).
- Say where a cylinder face's axis is: `list_elements` and `measure` give
  its direction and radius, and its centre takes a `distance_kind:
  centres` measure against something else.
- `measure` and `interference` each resolve an occurrence reference (id,
  name or `"Unit/Part"` path) to world-placed bodies with near-identical
  code. They should be one function; interference's version shares a
  prefetched body map with the contact sweep, so merging them is its own
  change with its own test run.
- A face-sourced section on an assembly tab: the face's plane is part-local
  and needs occurrence-aware resolution, so such a cut reports
  `resolved: false` there.
- Exclude components from a section (keep fasteners whole, as drafting
  convention does); the set is derivable — a part whose only feature is one
  Fastener.
- Hatched cut faces (drawings section independently).
- Draft, wall-thickness or curvature analysis beyond the sharpest convex
  radius ([edge radius](#edge-radius)). (A printed part's
  overhangs are measured on the B-Rep by `check_print`,
  [../tolerances/README.md#checking-a-print](../tolerances/README.md#checking-a-print).)
