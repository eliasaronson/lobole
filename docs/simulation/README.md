# Simulation (FEM)

Structural analysis of parts and assemblies: static stress and
displacement, natural frequencies and linear buckling, and on CalculiX
large deformation and snap-through ([nonlinear static](#nonlinear-static))
and contact ([contact](#contact)); and steady heat conduction, with the
thermal expansion it puts into a static study ([thermal](#thermal)). Thin walls are solved as shell
elements ([shell studies](#shell-studies)). Topology optimization is the third
kind of study and has its own page, [../topopt/README.md](../topopt/README.md).

## The model

A **study** (`fem::Study`, `src/core/fem/FemStudy.h`) is not a `Feature`. It
consumes the finished bodies of its subject and produces no geometry, so it
lives in a simulation document
([the simulation document](#the-simulation-document-core),
`SimDocument::GetStudies()`), never on the part or the assembly it analyses,
and never enters their regeneration, rollback or suppression. The list is
read-only: an edit is one undo step on the simulation (`ui::ModifyStudy`,
`ui::SimUndoGuard` → `ReplaceStudy`), which moves the simulation's save
stamp, so it reads unsaved
([versioning](../versioning/README.md#unsaved-changes)); a solve writes the
study's transient fields through `StudyForRun`. Its analysis `type` is
`static`, `modal`, `topology` or `buckling` ([buckling](#buckling)).

A study holds:

- `meshSize` (mm; 0 = auto, the body's bounding-box diagonal / 15) and
  per-face `refinements` (a target element size on one face).
- `converge` (a static or buckling study's): `auto`, `always` or `never`,
  whether a run refines round its peak stress until it settles
  ([a peak that has settled](#a-peak-that-has-settled)).
- `loads`: each a `Fixed` support, a `Pin` support (a rigid pin in a bore
  that holds where the part presses on it, [pin supports](#pin-supports)),
  a `Contact` support (the face rests on the ground or on a rigid
  occurrence, pushed and never pulled, with friction, solved on CalculiX:
  [contact](#contact)),
  a `Roller`, `Held` or `Cylindrical` support (some directions held both
  ways, the rest free:
  [rollers, held directions and cylindrical supports](#rollers-held-directions-and-cylindrical-supports)),
  a `Force` (a total vector in newtons,
  spread as uniform traction over the face), a `Pressure` (MPa along the
  inward normal, positive pushes into the part), a `Torque` (N·mm about an
  axis) or a `Remote` force (newtons acting at a point off the face)
  ([torque and remote loads](#torque-and-remote-loads)), or a `Bearing`
  load (newtons on a bore or a shaft, pressed over the half its direction
  pushes on: [bearing loads](#bearing-loads)), or a screw's `Preload` (an
  assembly study's, anchored on the screw: [bolt preload](#bolt-preload)).
- `gravity` (static and buckling; m/s² in world axes, 0 = off; needs a
  material density) and `numModes` (modal: default 6; buckling: its number
  of factors, default 3).
- `freeFree` (modal only, `free` in the file and on the wire): the part
  with no support at all, its rigid modes labelled
  ([free-free modes](#free-free-modes)).
- `keep`: what its stored result keeps, `surface` (the default) or `full`,
  the interior too ([a full result](#a-full-result)).
- `loadCases` (static and topology): forces and pressures grouped into
  cases, each solved on its own over the same supports
  ([load cases](../topopt/README.md#load-cases)).
- `limits` (a beam study's, and each of its load cases'): the stress its
  members may reach and the factor on their Euler load
  ([what a case allows](#what-a-case-allows)).
- `shapeFrom` (static only): solve a topology study's result instead of
  meshing the body
  ([a static study of the optimised shape](../topopt/README.md#a-static-study-of-the-optimised-shape)).
- `participants` (an assembly subject's, below; a simulation keeps one table
  for its studies, so a study's own is empty there).

Sizes, magnitudes, load-case weights and the topology numbers are
`ExprValue`s ([variables](../variables/README.md#numbers-that-are-expressions)),
so a load can read `bolt_preload * 1.5`; the RPC takes them as
`<field>_expr` (or a string in the number's place). `Study::VisitExprs`
walks them: they are evaluated lazily at mesh/solve time
(`EvaluateStudyExprs`), not during regeneration, a variable's rename
rewrites them and its delete is refused while one reads it
([rename and delete](../variables/README.md#rename-and-delete)).

Every face is an `ElementRef` resolved at mesh time (`fem::ResolveFace`,
the same lookup `ShellFeature` and `Measure` use). A reference whose face no
longer exists is a study error naming the load, never a silent skip. A face
may be given as `{feature_id, element}` or the element name alone; the body
that holds that name is then found, because the name's own prefix is the
feature that created the element, which after a boolean is not the body's
`created_by`.

A force with no direction pushes into the face it was put on
(`fem::DefaultForceDirection`, the negated outward normal). The GUI placement
and `add_load` both call it, so clicking and scripting agree.

### Torque and remote loads

A shaft, a key, a knob or a gear under torque, and a load at a point away
from the face that carries it (a lever's end, a bracket's hole), are loads of
their own rather than forces picked tooth by tooth.

- **Torque** (`magnitude` N·mm, right-handed about the axis): the traction
  `t = (T/J) â × (x − o)`, with `J = ∫ r² dA` the face's polar moment about
  the axis. That is exactly `T` about the axis, and no net force on a face
  symmetric about it. The axis is `axisOrigin` + `axisDirection`; with none,
  the face lends its own, which only a **cylindrical** face has
  (`fem::CylindricalFaceAxis`: the surface's axis through the face's
  middle, signed so its largest component is positive). A torque on any
  other face without an axis is refused, naming what it needs: by
  `add_load` before the study changes, by the panel's click, and by the run
  for a file that carries one (`fem::CompleteLoadGeometry`). An off-axis
  face (one of a knob's flats) carries `T` about the axis plus the force
  that puts its share there; a set of faces symmetric about the axis
  carries no net force.
- **Remote** (`magnitude` N along `direction`, at `point`): the face
  carries the force F at the point p the way an RBE3 spreads it,
  `t(x) = F/A + (I⁻¹ M) × (x − c)` with `M = (p − c) × F` and `I` the face's
  area "inertia" `∫ (|r|² E − r rᵀ) dA` about its centroid `c`: the face's
  share of the force plus the linear traction that carries the moment. A
  remote load without a point is refused, on load and by `add_load`.
  `moment_n_mm` puts a moment beside the force at the point (`M` above
  gains it), so a joint's whole wrench is one load; it is saved as
  `moment_n_mm` (format v285) and refused on any other type.

Both are assembled in `AssembleFaceLoads` (`FemSolverInternal.h`), which the
static solve and topology optimisation share, at the same Gauss points that
integrate `J`, `A`, `c` and `I`, so the totals come back exact. On an
assembly study the axis and point are world coordinates; a face the imprint
splits is solved as ONE face again (`MeshPlannedStudy` gathers a load's
pieces into one `FaceLoad`), so the field is the unsplit face's. A force is
still split by area, which is the same thing for a uniform traction.

The study's input hash covers both through the serialized study
([studies as jobs](#studies-as-jobs)). Tests: `tests/test_fem_loads.cpp`
(`[loads]`): the nodal loads sum to `T` about the axis to 1e-9; a shaft's
end twists by `TL/GJ` and its surface carries `√3·Tr/J`; a torque on a
cylinder's side through `RunStudy` twists the end by `TL/2GJ`; a remote
force's nodal loads are `F` and `(p − c) × F`, and the reactions at the
clamp answer them; the refusals.

### A load from a reaction case

What a mate carries in an assembly's [reaction case](../assemblies/README.md#reaction-cases)
is a part study's load: `add_load {type: mate_reaction, assembly,
reaction_case, mate, side?, face?, case?, region?}` on a static study of a
part the mate joins (the assembly, case and mate each by name or id). It
holds only where to read; at every plan of the study (`RouteOf`,
`src/core/fem/SimStudy.cpp`, through `SimContext::reaction`, which the app
resolves in `ui::ReactionOnPartFor`) the case is solved and the wrench on
the study's part -- its side of the mate, in the part's own coordinates,
the `on_a`/`on_b` of [`mate_reactions`](../assemblies/README.md#mate-reactions) --
becomes:

- on a **solid** study, a [remote load](#torque-and-remote-loads) on the
  mate's connector face (the face its anchor names on that part; `face`
  when the anchor is a Frame, the origin or a pattern, which name none):
  the force at the joint point with its moment;
- on a **beam** study, a force and a moment at the joint point, linked as
  `link: true` links a point: to the member whose body holds the mate's
  face on the part -- a tab welded to one tube lands on that tube even
  near a node where another member's path passes closer (`Anchor::onBody`,
  `src/core/fem/FemBeam.cpp`) -- or, for a mate anchored by a Frame, the
  nearest member. A face on a body that is no member (a plate, a gusset)
  is refused at the run, naming the body's feature.

`side` is needed only when the mate joins two placements of the part.
Everything the run will read is read by `add_load`: a case that does not
solve, a mate that does not touch the part, a mate between two fixed
occurrences or a frame-anchored mate without `face` is refused there, and
the same is refused by the run of a file whose source moved, naming the
load and why. A simulation of an assembly refuses the load: there the
parts' own neighbours carry each joint.

**Staleness, and only then.** The input hash covers the load as expanded,
so the study's key moves with the wrench. Its result also keeps, beside
each subject document's stamp, a digest of every reaction it read (point,
force, moment, face, or why it could not be read) as the stamp of
document 0 (`fem::SimReactionDigest`, `SimStampsFor`;
`SimDocument::StudyResultsStale` asks for it). So a result goes stale when
the assembly's pose, masses, loads or mates move what that mate carries,
and only then: renaming a mate or editing a part the mate does not reach
leaves it current, where keying on the whole assembly would cry wolf.
`load_cases_from_reactions {study, assembly, cases?, occurrence?}` makes
one load case per reaction case, named after it, with a `mate_reaction`
load for every mate of the part (the placement named by `occurrence` when
there are several); a mate between two fixed occurrences is left out and
listed in `skipped`. The supports stay the study's own. A load case of
that name the study has already is refused, unless `join: true`: then it
takes these loads beside its own, answered in `joined` -- one instant
read from two assemblies, a frame's braking from the front axle's case
and the rear's, each assembly placing the frame (fixed) and named alike.
A mate a load of that case already reads is refused, since it would count
twice.

A load case is one instant: every interface of the part in it comes from
one balanced pose. A part loaded where its mechanism loads it hardest
takes [worst cases](../assemblies/README.md#worst-cases) --
`add_worst_reaction_cases` makes one per mate and quantity, at the run's
worst instant for each -- and this then makes a load case of each; the
largest stress is in whichever case it is. At a
[driver speed](../assemblies/README.md#inertia-at-a-driver-speed) the
neighbours' wrenches include what the parts' inertia does to them, but the
part's own inertia is not a body load in its study: like its weight, its
supports take it.

Saved as `mate_reaction` with `assembly`, `reaction_case`, `mate`, `side`
and `face` when given (format v285). Tests:
`tests/reaction_loads_smoke.py` (a bar held at its tip and loaded by its
root mate answers the same stress as a remote load typed in with that
wrench, its support carries the press, it goes stale when the case moves
and not when the mate is renamed, the rerun balances; the same on a beam
study; load cases from reactions; a slider-crank's rod from its worst
cases at speed; a frame under two axles' cases joined into one load case
against the same loads typed in), the readers' refusals in
`tests/test_mate_reactions.cpp`, and in `tests/test_fem_beam.cpp` a tab
by a node landing on the member its body names, the brace whose path is
nearer carrying nothing.

### Bearing loads

A shaft in a bore, or a pin in a lug, does not press its whole face
evenly: it pushes on the half it is pushed towards, hardest where it
pushes straight, and not at all on the far side. A force spread over the
bore pulls the far half too; a `bearing` load (`LoadType::Bearing`)
presses the way the shaft does.

- **On a cylindrical face only**, a bore or a shaft: its axis is the
  face's (`fem::CylindricalFaceAxis`, set by `CompleteLoadGeometry` at the
  run, never saved), and any other face is refused, naming what is
  accepted, by `add_load`, by the Load tool's click and by the run.
- **Its force and direction.** `magnitude` is the total in newtons
  (`force_n` on the wire, with `force_n_expr`) and `direction` the way the
  shaft pushes the face, across the axis: one with more than a thousandth
  of its length along the axis is refused (an axial load is a force on
  the shoulder that takes it), and so is none. The GUI's default is down,
  across the bore's axis; a bore standing vertical has no down across it
  and is refused until a direction is typed.
- **The pressure** (`AssembleFaceLoads`, `FemSolverInternal.h`, beside
  Torque and Remote): at each Gauss point the unit radial direction from
  the axis into the material, `m` (out of a bore's hole, into a shaft),
  carries a normal pressure `p0 cos(theta)` over the half `d` pushes on
  (`cos(theta) = m . d`) and none on the other, plus a trace `q
  sin(theta)` there (`sin(theta) = m . e`, `e` the axis cross `d`): `p0`
  and `q` are solved on the face's Gauss points so the resultant is
  exactly `F` along `d` and nothing across it, which a mesh not quite
  symmetric about `d` would otherwise leave (some 1e-4 of `F`). Its
  moment about the axis is exactly zero (every traction is radial); on a
  whole bore, `p0` is `(4/pi) F / (d t)`, the pin-joint bearing stress. A
  face that does not hold the whole loaded half (`q` over a hundredth of
  `p0`: a bore in pieces, or part of one) is refused at the run, since the
  pressure would not be the cosine asked for.
- **Where it goes.** A static, buckling or topology study's, on a whole
  face (no `region`). A face the assembly's imprint splits is solved as one
  face, as a torque is. On CalculiX it is written as the in-house nodal
  forces (`*CLOAD`), and under large deformation it stays dead: its nodal
  forces are the undeformed bore's.
- **Under a symmetry cut it is refused**, by name: its pressure is scaled
  over the loaded half of the whole bore, which a cut does not leave, and
  the share a half bore should carry is a different load
  ([the symmetry cut](#the-symmetry-cut)).

The Load tool's list holds it (`sim.bearing`, `###tb_sim_bearing`: its
force, and **Custom direction**), the tree names it with its direction,
and the viewport draws an arrow at each sample of the loaded half, as long
as the cosine there. Tests: `tests/test_fem_loads.cpp` (`[bearing]`): the
nodal loads on a shaft sum to `F` along its direction and to nothing
across it to 1e-9, with no moment about the axis and nothing on the far
half, and the refusals; `tests/test_fem_pin.cpp`: the
pin test's lug, clamped and pulled by a bearing load on its bore, its clamp
carrying `F` to 1e-6, no moment about the axis, and the bore's radial
stress where it is pushed straight within 10 % of `(4/pi) F / (d t)`;
the reference case `bearing_lug` ([reference cases](#reference-cases)).

### Free-free modes

A part's own modes, hung on nothing: what a rap test measures, and what a
part on soft mounts does. A modal study with `free: true`
(`Study::freeFree`) has no support, and its stiffness matrix is singular
on its six rigid motions.

- **The rigid modes are set apart.** They are known: the three unit
  translations and the three small rotations about the body's centre of
  mass, made orthonormal in M's inner product. Each is a mode whose
  frequency is its Rayleigh quotient `sqrt(r^T K r / r^T M r) / 2 pi`,
  which a stiffness that leaves rigid motion free makes zero to rounding,
  and is labelled `rigid`. They are not left to the Lanczos iteration,
  which, asked for a six-fold eigenvalue at zero, can miss some of it.
- **The elastic modes, at a negative shift.** `SolveModal` factors `K -
  sigma M` at `sigma = -1e-6 trace(K) / trace(M)`, a millionth of the mean
  diagonal ratio below zero, where it is positive definite and every
  elastic eigenvalue is nearer to it the lower it is (its condition about
  a million times K's own), and the operator projects the rigid motions
  out of each product (`ProjectedShiftInvert` around `SpdShiftInvert`, its
  start vector in the elastic space): what Spectra sees is the elastic
  spectrum alone, and `numModes` of it come back after the six. A body is
  meshed whole: a free study's every solid body is its subject.
- **Effective mass** (every modal study, supported or free): each mode's
  `(phi^T M r)^2 / (phi^T M phi)` along x, y and z (kg), `r` a unit
  translation and `M` the whole consistent mass, held nodes included (the
  base-excitation definition), beside the body's mass (`mass_kg`). Free,
  the rigid modes hold the whole mass along each direction and the
  elastic ones none of it; supported, the modes' sum approaches the mass
  that moves.
- **Refused, never quietly substituted**: `free` on a study that is not
  modal; a free study with any support or load (it is the part hanging
  free; a support is never dropped to make it so); a free study made
  another type, until the same call sets `free: false`; a free study on an
  assembly simulation
  (its participants are held by their neighbours); and, as every modal
  study, under a symmetry cut. A modal study with no support and `free`
  false is refused, its message naming `free: true`.

The study's window has **Free-free: no support** (`###study_free`,
offered while nothing holds it), the Result window lists each mode's
frequency, `rigid` for a rigid one, and its effective mass along x, y, z
as a share of the body's, and the legend's mode list names the rigid ones.
`study_results` carries each body's `modes` {frequency_hz, rigid,
effective_mass_kg, mass_fraction (each direction's effective mass over the
body's mass: the rear wing's 32 Hz flap mode carries 0.004 of the wing
sideways, its 45.6 Hz sway 0.11, which the kilograms alone left to be worked
out)}, `mass_kg`, `effective_mass_fraction` (the modes' sum) and, free,
`rigid_modes`, and at the top `free`; `list_studies` says a modal study's
`free` and every non-topology study's `keep`. Tests: `tests/test_fem_free_modal.cpp` (`[free]`): a 200 x
10 x 10 steel beam free, six rigid modes under a thousandth of its first
elastic frequency, which is the free-free beam's closed form within 3 %,
the rigid modes holding its mass to 1e-6 and the elastic ones none; a
cantilever's first bending mode moving 61.3 % of its mass within 5 %; the
refusals. The reference case `free_beam` ([reference cases](#reference-cases)).

### Pin supports

A part hung on a pin is not clamped: the pin pushes on the side of the bore
the load presses onto, the other side is free to lift away, and the part
turns on it. Clamping the bore (`fixed`) glues it all round, holds the far
side in tension and puts a clamp's edge on the bore's rims. A `pin` support
(`LoadType::Pin`; SolidWorks' *bearing fixture*, Ansys' *cylindrical* or
*compression only* support) holds it the way the pin does.

- **On a cylindrical face only**: a bore, or a shaft in a bearing. Its axis
  is the face's (`fem::CylindricalFaceAxis`, set by `CompleteLoadGeometry`
  at the run). Any other face is refused, naming what is accepted, by
  `add_load`, by the panel's click and by the run. A pin takes a `region`
  like any support ([loads on part of a face](#loads-on-part-of-a-face)).
- **What it holds.** The pin is rigid and does not move. At each node of
  the face it presses on it holds the RADIAL displacement (from the axis),
  and leaves the slides ROUND the axis and ALONG it free: the part turns on
  it without friction. Along the axis the face is held as a whole -- the
  sum of its nodes' axial slides, each weighted by its share of the face's
  area, is tied to zero -- so the part cannot slide off, while each node may
  still slide as the part bends. Held node by node along the axis, a pin
  bent in its seat had its surface stuck where the contact ran and free
  where it ended, and that edge inside the seat was a peak that grew as the
  mesh refined: the woodcutter's handle pin read 21.8 MPa 2.4 mm inside
  its seat, then 33.5 on one refinement. Held as a whole, it reads 18.6
  MPa just outside the seat, where the beam sum is 19.5; a test pin's
  peak off its seat's rim is the beam's to 6 % at 1 mm and 1 % at 0.75,
  where the per-node hold put it inside the seat, 20 % higher at the
  finer mesh (`[pin]`, "a pin pressed in a seat and bent outside it
  ..."). A short sleeve or hub leaned on off its end is no longer held
  from tilting by its surface sticking along the pin: only the pressure
  at its two ends holds the tilt, as on a frictionless pin, and it reads
  more stress there (the woodcutter's crank 4.6 -> 2.8, its left bushing
  4.4 -> 2.3).
  `fixRotation` (`fix_rotation: true`) stops the face turning as a whole
  the same way -- the sum of its nodes' slides round the axis, each
  weighted by its share of the face's area and its radius, is tied to zero
  -- while each node may still slide. On a whole bore that is a pure turn;
  on part of one (a region) it holds some slide across the axis too.
- **Compression only.** The radial direction is signed into the material by
  the face's outward normal, so one rule serves a bore and a shaft: the pin
  may push the part, never pull it. Which facets it pushes on is found by
  iterating linear solves (`SolveWithPins`, `src/core/fem/FemStudy.cpp`):
  every facet in contact first; then a facet whose nodes' radial reactions
  sum to a pull leaves the contact, and one out of it whose nodes move into
  the pin on average comes back, until the set holds still (a lever takes
  three to eight rounds). Decided per facet, not per node, because a tri6
  under a uniform pressure loads its corners not at all, and a varying one
  a little either way. Where that cycles, or has not settled in 30 rounds,
  the set moves **one side at a time**: while any facet pulls, those
  pulling at least half as hard as the worst let go and none comes back;
  once none pulls, every facet the part moves into comes back. A short
  sleeve on a pin leaned on off its end -- pressed at its two ends on
  opposite sides -- threw the one-step set between them for good (the
  woodcutter's bushing, 22 mm off a 6.2 mm sleeve: "did not settle"); one
  side at a time it settles at 1.6 mm, the pin answering the load to 1e-3
  over 6 % of the sleeve (`[pin]`). The rounds
  are capped at 30 plus one per pin facet, else a study error. A facet on
  the contact's edge that flips each round is let go: once the set
  repeats, only the facets every state of the cycle had in contact stay,
  and that is solved once more. An answer whose contact still pulls (more
  than a thousandth of what it pushes) is refused. Each load case finds its
  own contact.
- **In the solver** (`fem::SolveCases` with `fem::Supports`): a node a pin
  holds takes its DOF in its own frame (into the material, round the axis,
  along it; `K' = Tᵀ K T` per element, loads rotated the same way, the
  answer rotated back), so a held direction is eliminated exactly as a
  fixed DOF is, and K stays symmetric positive definite. A tie (`fem::Tie`)
  eliminates its largest entry's DOF in terms of the others. Ties are
  eliminated in order, each written first over the DOF still free (an
  earlier tie's master replaced by its expansion), and its master then
  substituted into every earlier tie that names it: two pins held from
  turning that share nodes -- a bore imported as two half-cylinder faces,
  each pinned -- keep both ties. A shared DOF once lost a term from the
  second tie, or was read as an index of -1 where the first tie still named
  it (`[pin]`, "two ties that share their DOF both hold"). A node is held
  in ONE frame, so two pins whose faces meet must share an axis: a bore
  crossed by a cross-bore, both pinned, read the second pin's holds in the
  first's frame where they meet, and is refused naming both pins.
- **A mechanism is refused, never solved.** Before each solve the held
  directions are tested against the six rigid motions (`FreeRigidMotion`:
  the 6x6 Gram matrix of the rows `[d, (x − c) × d]`, a tie the sum of its
  rows): a rank under six names the free motion. A lever on ONE pin free to
  turn: "free to turn about an axis along … through …: pin N turns freely,
  so the part needs a second support, or fix_rotation on the pin"; two
  pins on one axis the same. A load that lifts the part off its pins (the
  contact shrinks until nothing holds it): "the loads pull it off its pins".
- **What it reports.** Every static result lists what each support carried
  (`FemResults::reactions`, the internal force less the applied load summed
  over the support's nodes, each node counted once): its force on the part
  in newtons, its moment about the frame's origin in N·mm (`moment_n_mm`:
  the part's frame, world on an assembly study), and for a pin the area of
  its face in contact, of the face's. A lever's two pins carry its statics,
  force and moment.
- **What it costs.** Each round is a solve: a pinned study takes as many
  factorizations as rounds, where a clamped one takes one.
- **Not modelled.** Clearance: a pin smaller than its bore presses on a
  narrower arc and raises the bearing stress, which this underestimates.
  And a pin over a LENGTH of shaft (a bushing's sleeve, a band) holds it
  along that length, so it takes moment as a clamp does: two such pins
  share an overhung load as their stiffness says, not by the lever rule
  over their middles. The woodcutter's crank, leaned on outside the left
  bushing, rests on that bushing alone, its moment taken along the sleeve
  (`moment_n_mm` shows it); a bushing with clearance would tilt in its bore
  and let the far one carry its share. The bending moment between the load
  and the near pin is the overhang's either way.
  Friction. A pin on a modal study (a mode has no load to press the part
  onto it), a topology study (it freezes the faces its fixed supports
  hold) or an assembly study (held by fixed faces and rigid contacts) is
  refused, naming why. A pin beside a CalculiX [contact](#contact) is
  refused too: its contact set is found in-house, which cannot hold the
  other ([contact and pins](#contact-and-pins)).
- **The GPU declines it.** The femgpu SpMV applies each element matrix
  relative to its first node's translation, which holds only when every node
  is in x, y, z; a pinned study above the iterative threshold solves on the
  CPU's PCG, and the result's `solver` says "GPU declined: a pin support
  holds nodes in rotated frames, which the GPU solve does not take".

### Rollers, held directions and cylindrical supports

Three supports hold some directions of a face's nodes and leave the rest
free, both ways and with no contact iteration: what a symmetry plane, a
flat a part slides on, a prescribed motion and a bearing seat need.

| type | holds | takes |
|---|---|---|
| `roller` | the face's normal: a flat face's plane normal (a symmetry plane, inclined or not), a cylinder's radius, any other face each node's normal from its facets (a frictionless seat) | nothing |
| `held` | `hold`, any of `x`, `y`, `z` of the world or of the Frame, DatumPlane or DatumAxis `frame` (by id; the RPC also takes its name), each at zero or at `dx_mm`, `dy_mm`, `dz_mm` | the displacements as expressions (`Study::VisitExprs` visits them, so they bind to variables) |
| `cylindrical` | `hold`, any of `radial`, `tangential`, `axial` about its cylindrical face's axis; unlike a pin it holds both ways | nothing |

Each solves on the frames `MakeReduction` (`FemSolver.cpp`) already holds a
pin's nodes in (`HeldNode`): a node's DOF are taken in its frame, the held
ones eliminated, and `FreeRigidMotion` reads them before anything is
factored, so rollers that leave a part free to slide are refused naming the
slide. A prescribed displacement is a held DOF's value: `f - K u_p` over the
elements that touch it is the right-hand side, the expanded answer carries
it, and the reactions read the internal force less the applied load (not
the moved DOF's share), so a held face reports the force it takes to move
it. A modal study takes all three at zero (`SolveModal` on the same
reduction, its mass taken into each node's frame as its stiffness is), and
so does a buckling study's base state.

Where two supports share a node (the edge two symmetry planes meet on) it
is held in the span of both: one frame per node, built by `MergeHolds`
(`FemStudy.cpp`) from every direction any of them holds; a direction one
support holds that the others already fix is checked against them, and a
node held at displacements that disagree is refused, naming both. A node a
fixed support holds stays fixed unless a held support would move it, which
is refused; one on a pin's face is refused (the pin's contact iteration
holds its own nodes).

Refused, naming what is accepted: a held or cylindrical support that holds
nothing, a cylindrical support off a cylinder, a roller with `hold` or a
`frame`, a `frame` that is no datum of the part, a displacement on a
direction not held, a prescribed displacement on a modal, buckling,
nonlinear or contact study (`FrameSupportRefusal`), any of them on a
topology study (which freezes the faces its fixed supports hold) or an
assembly study; `check_study` names each of these with its load and its fix,
as it does a pin's. Each reports its reaction as the other supports do; at
a node two of them share, each takes the part of its reaction along its own
directions (a direction both hold is split between them), so a held face
on the edge of a symmetry plane reports the whole force it takes.

On CalculiX each held node is written in its own frame: a roller on a
plane or a datum-framed held support as one rectangular `*TRANSFORM`, a
cylindrical support or a roller on a cylinder as a cylindrical one, a
curved roller's and a merged node's frame each a transform of its own; the
held directions as `*BOUNDARY`, and a prescribed displacement as a
`*BOUNDARY` with its value inside the step. The toolbar's Roller, Held and
Cylindrical supports place them (Held with its directions ticked,
each displacement typed and its frame chosen first); a roller draws as a
hatch on wheels on each sample of its face, a held direction as an arrow
along it with a bar across its foot. `tests/test_fem_supports.cpp` checks
each by its outcome (a half bar on a roller is the whole bar, a quarter of
Lame's cylinder on rollers is the closed form, an inclined symmetry plane
is its axis-aligned image, a prescribed displacement carries E A delta / L,
a mode survives halving) and the refusals; `test_fem_calculix.cpp` holds
CalculiX to the in-house answer on the same mesh.

### Every piece needs a support

A body is what a part's features left, and that can be several solids that
share no node: three boxes joined by a union that never touched, a pattern
of separate lugs. Meshed, it is one mesh of several pieces, and the check
that the supports stop every rigid motion looks at the mesh as a whole, so
one held piece passed it. The others were free, the stiffness singular, and
the solve said nothing until it gave up: a direct factor failed, and the
iterative solve (above the direct limit, on the CPU or the GPU) ran until it
stalled, many minutes on a big mesh.

A static or buckling study now refuses that body right after meshing,
before any solve (`MeshPlannedStudy`, `src/core/fem/FemStudy.cpp`): `body
'B' is 3 pieces that share no node, and 2 of them join no support (face 6
about (12.0, 0.0, 40.0) mm, 120 mm2 of surface; ...)`, naming each free
piece's faces, where it is (its surface's centroid) and how much surface
it has, with the three ways out: a
support on each piece, the pieces joined into one solid, or the free ones
left out of the part. A piece counts as held when a fixed, roller, held or
cylindrical support, a pin, or a contact touches it (a part held by a
contact alone takes the contact's springs:
[below](#a-part-held-by-a-contact-alone)); a contact partner's own pieces
are not counted. The shell path refuses a shell piece that joins no support
the same way ([shell studies](#shell-studies)), each piece by its faces,
its centroid and its area. Test: "a body of pieces that
share no node needs a support on each" (`tests/test_fem_supports.cpp`).

### A peak on a support's edge

A clamp's edge is a singularity: the stress where a fixed face meets a free
one grows as the mesh is refined, so the study's peak, and the
`factor_of_safety` read from it, can be a property of the mesh at the clamp
rather than of the part. Every static result checks
(`fem::SupportEdgeZones`, `fem::PeakAwayFromEdges`): a support's EDGE is
its rim, the facet edges it shares with boundary facets it does not hold
(a clamp's rim, a bore's rims). A node lies ON that edge when it is within
the support's **reach** of the rim, in millimetres, derived from the
support (`fem::SupportAwayMm`):

- a pin: a quarter of its bore's radius;
- a fixed face: a quarter of its facets' largest extent along their
  principal axes (5 mm for a cantilever's 20 x 2 mm root).

A mesh coarser than that uses at least one element (every node of a tet
that has a rim node), as the rule did before it was a distance. Measured by
elements alone, "away" shrank as the mesh refined and crept toward the
singularity with it: a clamped plate's 40.7 MPa at the auto size became
44.7 at 0.4 mm. Measured by reach it is 40.6, 41.0, 41.2 and 41.3 MPa at
auto, 1.5, 0.75 and 0.4 mm (1.6 % over the four), against 41.25 for
M c / I at 5 mm from the root. The
quarter of the clamped face's SMALLEST side (its 2 mm thickness) was tried
first and crept as before (40.7, 43.2, 44.2): the stress a clamped member
carries changes along it over the size of the section, not of its
thinnest side.

If the peak von Mises node lies in a support's zone, the result carries
`supportEdgePeak`: which support, and the largest von Mises outside every
zone. Each static body keeps its zones (`supportEdgeZone`, saved with the
result), so a field read later is flagged the same way: `study_results`
with `layer_normal` reads the stress across the layers away from the edge
too (`max_across_layers_away_mpa`). `study_results` reports it as
`peak_at_support_edge` {support, type, max_von_mises_away_mpa, away_at,
max_across_layers_away_mpa?, across_layers_away_at?,
factor_of_safety_away, governing?} per body, per case and for the top-level
peak: `factor_of_safety_away` is the governing (smaller) of the factor
against yield and the factor across the layers, and `governing` names
which. The factor of safety's receipt says its peak sits on a support's
edge. The headline number is unchanged; it is no longer silent, and the
convergence check reads the away value instead
([a peak that has settled](#a-peak-that-has-settled)).

A printed PLA lever on two Ø5 mm bores, pushed down at its end (`[pin]`,
"a lever on two pins"), its bores meshed at 1.0 and then 0.5 mm: clamped,
the peak grows with the mesh (11.5, then 12.3 MPa) and is flagged on a
bore's rim; pinned, it is the lever's bending at the second bore and holds
still (11.3, then 11.4 MPa, against M c / I = 10.5).

### Where a factor of safety is read

A factor of safety names its place, so a support's artefact can be told from
a real hot spot without probing for the maximum. Each static body's
`factor_of_safety` comes with `factor_of_safety_at_mm` (its von Mises peak),
and the top level's with `factor_of_safety_at` {at_mm, body, criterion}. A
laminate's `governing` (shell `laminates[i]`, [laminates](#laminates)) says
its `criterion` (`tsai_wu` or `max_stress` for a ply, `core_shear`,
`face_wrinkling`) and `at_mm`, the element where that index peaks, and the
top level carries the study's worst of them as `laminate_governing` {body,
faces, kind, ply, criterion, index, factor_of_safety, at_mm}. A peak on a
support's edge is still flagged as [below](#a-peak-on-a-supports-edge).

### Loads on part of a face

A drum turning on a stretch of an arbor, a rod's small end on the middle of
a wrist pin, a pin held where it is pressed into its bosses: the load is on
PART of a face that is not a face of its own. A load or a support takes
`region` (`fem::LoadRegion`, v183):

- `{normal, from_mm, to_mm}`, a **band**: the face between the planes
  `n·p = from_mm` and `n·p = to_mm` (`n` the unit normal, mm in the part's
  frame); or `{center_mm, radius_mm}`, the face **within a radius** of a
  point.
- It is applied to the face's **mesh facets whose centroids lie in it**
  (`MeshPlannedStudy`): a force's whole `magnitude` spread over them, a
  pressure on them, a support's nodes theirs; a torque or a remote load is
  the field over them. The band's edge falls inside a row of facets, so the
  resultant's place is the mesh's: a finer mesh puts it closer.
- **Refused**: a zero normal, a band whose `to_mm` is not past `from_mm`, a
  radius that is not positive, a key that is neither form (naming both) —
  by `add_load` and on load; a region on an assembly or topology study
  (a topology study freezes whole faces); and at the run, a region that
  holds none of its face's facets, naming the load.
- The generators load a seat this way rather than modelling a step on the
  shaft to make it a face: the clock's barrel arbor, the engine's wrist pin
  (`generators/_lib.py`'s `pin_strength`).

The serialized study carries it, so it is in the input hash. Test:
`tests/test_fem_loads.cpp`, "a pull on half a cantilever's end bends it by
its eccentricity": a pull along the axis on the upper half of the end face
drops the tip by `F (h/4) L² / 2EI`, within 10 %; on the whole face, not at
all; a region off the face is refused, and so is an empty band.

### Units

The solver works in mm–N–MPa (lengths and displacements mm, forces N,
stresses and moduli MPa) with mass in tonnes, so frequencies come out in Hz.
The material library (`src/cad/CADMaterials.h`) stores `youngGPa`, `poisson`,
`yieldMPa`, `interlayerMPa` (a printed material's strength across its
layers, [printed layers](#printed-layers)) and `density` (kg/m³), each 0
when unknown; `describe {area: "materials"}` lists them as `materials` (with the thermal
numbers, `conductivity_w_mk`, `expansion_per_k` and `service_max_c`, and a
bimetal's constants under `bimetal`; a field the library does not know is
left out). A body whose material
has no stiffness is refused ("has no stiffness data"), and so is one with no
Poisson's ratio (the bimetal row, [material data](#material-data)); a modal study or a
gravity load on a material with no density is refused too. The library's
default material has none of these, so an unassigned body cannot be analysed
by accident.

### A study states its own material

A study may carry its own material instead of reading each body's:
`add_study`/`set_study` `material` {`young_gpa`, `poisson`,
`density_kg_m3`?, `yield_mpa`?, `conductivity_w_mk`?, `expansion_per_k`?},
the keys and units `describe`'s `materials` lists, or `null` for each
body's own. It is for a problem that prescribes its constants rather than a
material anyone sells — a benchmark's E = 1.0e7 and nu = 0.3 in its own
units ([reference cases](#reference-cases)), a nu of 0.4999 no library row
has — and it is read by every body of a part study and every meshed and
bonded member of an assembly study, in place of the library row
(`fem::StudyMaterialRow`; one material for the study, not one per body).

Each check a library material passes reads the same row, so a number the
study does not state is refused where the library's missing one would be:
a modal study or gravity needs `density_kg_m3`, a thermal study
`conductivity_w_mk`, a thermal load `expansion_per_k`; without `yield_mpa`
a result has no factor of safety. A plastic study is refused: the study
states no hardening curve. A modulus not above 0, a Poisson's ratio outside
(0, 0.5), a negative number, an unknown key and a missing `young_gpa` or
`poisson` are refused, the study unchanged. It is part of the study's
definition, so of its input hash: a change makes the result stale. The
simulation tab's study settings show it as *Material: From the part /
Custom*; Custom starts from the first body's library material that has
stiffness data, and each field is one undoable edit. Saved in the study
from format v227 (docs/versioning/format.md).

### Results and staleness

Mesh and results are **derived**. They live in a `fem::StudyRuntime` held
by the simulation, stamped with the study's stamp and the subject
documents' stamps at solve time, and are saved with the project beside the
simulation, with the input hash that produced them
([studies as jobs](#studies-as-jobs)). Any later change makes them
**stale**: the panel badges them and `study_results` / `list_studies`
report `stale: true`. Nothing is ever re-solved automatically — meshing and
solving take seconds to minutes and stay an explicit act; an explicit run
whose inputs are unchanged is answered from the stored result. A study
that has never been run carries its setup and no answers; `study_results`
refuses it with "study has not been run".

## Studies as jobs

Every long study -- a motion study, a static, modal or topology solve, a
topology check, a mesh-only run -- runs as a job with an id, and a result is keyed by a hash
of exactly what produced it. This page holds it for all four kinds; the
motion side is also in
[assemblies](../assemblies/README.md#motion-studies).

**A job id.** `BackgroundJob::id` (`src/ui/BackgroundJob.h`) is handed out
by `StartBackgroundJob` from a session counter and never reused. An async
`run_study`, `run_motion_study` or `mesh_study`, and a `check_topology`
that has something to solve, answers `job: <id>` (and `kind`); so does
`check_requirements {async}`, whose job (kind `requirements`) runs studies
of its own ([requirements](../requirements/README.md#checking-is-a-job)),
and `design_sweep {async}`, whose job (kind `design_sweep`) regenerates
copies of the model ([design sweep](../requirements/README.md#design-sweep)).
`study_status {job}` reports a running job (kind, study, label,
fraction, elapsed, cancellable, whether it outlives its client) and, once
it has ended, how: `outcome` done, cancelled or failed, with `error` or
`cancel_reason`; the registry keeps the last 64 ended jobs for that
(`AppState::finishedJobs`). `cancel_study {job}` cancels any study job,
motion included. Both work from any tab. An id that names no study job,
running or ended, is refused naming the ones there are; an ended job is
refused a cancel; a CAM or import job is refused, pointing at
`cancel_background_job`. `background_jobs` lists every job with its id.

**Owned by its client.** The RPC session numbers each connection
(`RemoteServer`, a number never reused, unlike the fd), and the pump sets
`AppState::rpcConnection` around each dispatch. A study job started over
RPC is owned by that connection, and when the connection closes the pump
cancels it (`CancelJobsOwnedBy`, reason "its client disconnected") --
unless the call passed `outlive_client: true`. A synchronous motion run
polls the same thing (`AppState::rpcCallerGone`) between samples and pair
checks, so a client that hangs up mid-run stops it. Jobs the GUI starts,
and CAM passes (cached and paid for), have no owner. A script that starts
an async study and exits without `outlive_client` has stopped its study.

**What cancelling does.** A topology run stops after the iteration it is
on and keeps the best shape so far, marked cancelled. A motion run stops
between samples, or between pair checks, and keeps the leading samples
whose every check landed. A static, modal or mesh job stops at its next
boundary and drops its answer: after the meshing, or within a few
iterations of an iterative solve ([the solver](#the-solver)); a
factorization has no interruption points, so a cancel during one lands
when it ends.

**Results keyed by inputs.** A run computes a 64-bit input hash
(`src/core/InputHash.h`; FNV-1a) over the exact B-Rep of the bodies it reads
(memoized per shape identity), their names, materials and the library's
numbers for them, thread regions and face names, and:

- an FEM study (`fem::StudyInputKey`, `fem::AssemblyStudyInputKey`,
  `src/core/fem/FemInputKey.cpp`): the study as saved with its expressions
  EVALUATED (so a variable feeding a load is an input by its value), its
  name and id aside; on an assembly, each taking-part occurrence as saved
  and its placed bodies; on a simulation, its geometry step
  (`fem::GeometryHash`, the symmetry plane where it is now:
  [the geometry step](#the-geometry-step)) mixed in when there is one;
- a motion study (`motion::InputKey`): the definition (name and id aside,
  the panel's Preview or Validate override included), every occurrence with
  its placement, every mate with its current value -- a run walks from the
  pose the document is in to its first sample, and where that walk begins
  picks a linkage's branch, so a scrub or a drag moves the next run's
  inputs --, relations, configurations and the active one, and the
  assembly's cuts, through every sub-assembly; what the mates and relations
  read of the parts beside their bodies (where the Frames, datums and hole
  patterns a mate stands on are, a cam's profile, a screw's thread); and
  every placed (part, configuration). A `leave_at` is
  the exception: the pose it writes in comes from the result's own samples,
  on the path the result describes, so `ApplyMotionSample` re-keys that
  study's result to the posed assembly's hash (`RekeyAfterLeave`,
  `src/ui/MotionActions.cpp`) -- the next `run_motion_study {leave_at}` is
  reused, the result is not stale, and a project saved there reopens with
  it current. The hash it was run for stays in the session's store, so an
  undo back to that pose is answered too. Another study on the assembly is
  not re-keyed: its start pose did move.

A body's B-Rep is hashed as the project reads it back: written and read
through BinTools (the baked geometry's format), with OCC's bookkeeping
flags set one way, the bytes of BinTools' format 1 (no cached UV points).
Reading is not idempotent -- a plane's frame is rebuilt from its normal
and X direction as it is read, and for some frames the X flips a last
place between two values on every read (the engine's cam pulley has one) --
so the shape is read back until a read repeats an earlier one, and the
smallest digest of that cycle stands for it: the regenerated shape and the
one a reopen reads are one input. Up to 32 reads: most shapes settle in two
or three, but the engine's one-piece camshaft (tapered lobes) drifts for
more than eight, and hashed within eight it opened every requirement over
the engine stale.

Some shapes do not repeat within any count worth paying for. An ellipse's
frame is rebuilt the same way on every read, and the 5 m by 13 mm ellipses
on the FS frame's tubes walk their X direction a last place per read, one
way, for more than 200 reads; a straight 25.9 mm tube drawn at 5 degrees
repeats only after 132. Seventeen of the frame's 97 members reached the
32-read bound, where the member read back stands one read further on, and
the frame's requirement rows opened stale. No bound on the reads makes the
regenerated shape and the one read back one input. So the digest is not
taken from a shape read back from baked geometry at all: the save writes
each body's digest as built beside its bytes (`shape_digest`, under
`shape_digest_scheme`:
[baked geometry](../versioning/README.md#baked-geometry)), and the body
read back carries it (`CADShape::BuiltDigest`), which
`inputhash::ShapeDigest` answers without reading the shape. A blob from
before has none, and its bodies hash from their bytes as before; a save
after the part is rebuilt writes them. A body read back without one is
never saved with its own digest (`CADShape::ReadBack`), which is not the one
it was built with. `tests/test_cope.cpp`, "a tube whose read-back drifts
hashes the same after save and reopen".

A version string leads each hash (`motion/3`, `fem/3`); a change to what a
run computes bumps it. The solver a run picks (GPU or CPU, direct or
iterative) is not an input: every one is held to the same residual. A finished whole run is kept by its hash in the session
(`AppState::motionResultsByInput`, 32; `studyResultsByInput`, 8; a cancelled
or failed run is not kept), and `Start…Run`/`RunMotionNow` ask first: a match
-- the study's own result, or one of the session's -- is installed as the
study's fresh result and nothing starts. The reply says `reused: true`,
every result carries `input_hash`, and `recompute: true` computes anyway
(Shift+Run in the panel, which also says "Reused" when it did). A reuse
answers before the one-run-at-a-time check: it starts nothing.

**Saved with the project.** Every result is written with its hash: a
static, modal or topology result in its simulation, as
`simulations/<folder>/results/<study id>.result.json` and `.result.bin`
([how a simulation is saved](#how-a-simulation-is-saved)), a motion result
beside its study as `motion/<id>-<slug>.result.json` and `.result.bin`. (A
file before v226 kept a part's or an assembly's FEM results as
`studies/<id>-<slug>.result.json` and `.result.bin` -- topology since v33
and its hash since v148, the others v153, the two files v154 -- and an open
moves them into a simulation:
[moving studies](#moving-studies-into-a-simulation).) What is kept is what
the panel and the RPCs read back, and nothing else
([what a saved result keeps](#what-a-saved-result-keeps)). A reopened
project's run of the same inputs is answered from it (`reused: true`), and
a result whose saved hash no longer matches the reopened inputs reads stale
rather than current-because-loaded. The checks:

- a simulation's results need the subject their hash reads, so they read
  stale as they load and the app checks them on open and again after it
  regenerates the parts against the project's variables
  (`ui::AdoptStoredSimResults` → `fem::RestampSimByInputs`, from
  `AdoptProject` and `SyncProjectScope`): that regeneration moves the
  stamps a result was solved against, which made a reopened topology
  result read stale and `check_topology` refuse it;
- an assembly's motion results need the parts their hash reads, so the app
  checks them when the assembly is opened or its tab comes up
  (`ui::AdoptSavedMotionResults`).

**The B-Rep is hashed as geometry**, not as OCC's bookkeeping on it
(`inputhash::ShapeDigest`): the shape as the project reads it back (written
and read through BinTools, the baked geometry's format), its TShapes'
`Modified`, `Checked` and `Free` flags set one way, written as text without
UV points, every `-0` read as `0`. Meshing a face -- Netgen for a study, BRepMesh for
the viewport -- clears its `Checked` flag and its cached UV points, and a
shape read back from the project's baked geometry carries a `+0` where the
regenerated one had a `-0` (a circle's axis); the pan/tilt yoke's envelope,
meshed in place by its topology run and saved meshed, reopened hashing
otherwise, and its 80 s run was paid again on every reopen. A topology run
now meshes a copy, as a static plan does. And reading a direction
normalises it again: a unit vector that came off a rotation reads back a
unit in the last place away (a 6005's chamfer line, `-0.70710678118654746`
saved and `...757` read), so the pan/tilt head's pan and tilt studies, whose
hash reads every bearing, read stale after every reopen until the hash read
the shape as it comes back.

The `[studyjobs]` tests prove the hash moves on each input class -- geometry,
material, mates, a placement, relations, settings, loads, an expression's
value, configurations -- and on nothing else (`tests/test_motion.cpp`,
`tests/test_study_inputs.cpp`); that a result of each kind -- static, modal,
topology, motion -- reopens with its hash, current, its part hashing as it
did, and reads stale once an input moves; that a part meshed in place,
or with a bore, hashes the same after a reopen; and that a motion study on
an assembly with a relation, its bearing parts saved and read back with the
project, reopens current.
`tests/study_jobs_smoke.py`, `fem_async_smoke.py`, `topo_smoke.py` and
`topo_build_smoke.py` drive the ids, cancels, disconnects and reuse over the
RPC; `tests/study_reopen_smoke.py` saves a project with a study of each kind
and a topology check, opens it again, and has each one reused.

**Adopting saved results into a rebuilt project (`adopt_results`).** When a
generator rebuilds a model from nothing into a new project rather than editing
a saved file, `adopt_results {path}` (`ui::AdoptProjectResults`) reads the FEM
and motion results stored in the saved project at `path` (`.lob` directory or
`.json` file) and installs each one whose stored `input_hash` matches the
current input hash of a study in the open project — matched by input hash,
never by study id or name, and solving nothing. Stored results without a match
are ignored, open studies without a match keep whatever result they already
have, and a missing or invalid `path` is refused before any result is
installed; `lobole.stages` invokes it automatically between geometry build and
study execution (`tests/test_sim_storage.cpp`, `tests/refused_calls_smoke.py`).

### What a saved result keeps

A result is reproducible from its inputs, so it is kept small: what a panel
or an RPC reads back from it, at the precision derived data has, and
nothing rebuilt from something else. `fem::KeepWhatIsRead`
(`src/core/fem/FemSolver.h`) cuts a solved runtime down to that, and every
stored result passes through it (`Document::StoreStudyResults`,
`AssemblyDocument::StoreStudyResults`) -- so the result a run leaves in
memory is the one a reopen reads back, value for value.

| kind | kept | left out |
|---|---|---|
| static, modal | the boundary surface: its tri6 triangles and their faces, the nodes they use (and the peak nodes), each of those nodes' displacement, von Mises stress and stress tensor per load case, or its mode shapes; the maxima; the solved mesh's node and tet counts | the tets and every interior node: the contour, the deformed shape, a face's motion (`probe_study`) and the peak markers all read the surface. A study with `keep: full` keeps them too ([a full result](#a-full-result)) |
| topology | the whole tet10 mesh, its boundary, the per-tet density, the summary | -- the iso-surface, the STL export and a static study of the shape cut tets |
| motion | every sample's poses, mate values, clashes and unknown contacts; the pair counts | -- |

**Float, in a binary file.** Fields are float -- derived bulk data is
([the model is double](../conventions.md#the-model-is-double)) -- rounded
when the result is stored, not only when it is written. The arrays go to
`<base>.result.bin` as raw little-endian `f32`, indices as `u16` when every
one fits and `u32` (or `i32`, where a cut's triangle lies on no face, -1)
otherwise; `<base>.result.json` keeps the metadata, `input_hash`, and a
reference {`type`, `offset`, `count`} for each array
(`ResultArrayWriter` / `ResultArrayReader`,
`src/core/io/SerializationInternal.h`). A motion placement is the model's,
so it stays `f64`: each distinct matrix once, and each sample's poses as
indices into them -- an occurrence that holds still through a run is one
matrix. The build links no zstd, so nothing is compressed, a full result
included. A topology
result's density digest, which a static study of the shape keys on, is
taken over the density as float, so a run's digest and a reopened one's
agree.

**Written once.** The bin goes first and the json, which carries
`bin_bytes`, second; a json whose bin is missing or another size (a torn
save, one file copied without the other), or a result that does not read,
drops that result and the study runs again. The open reports it as a
derived drop, never a failed load
([a lossy load](../versioning/README.md#a-lossy-load)). Each file is skipped when its bytes are the ones
on disk, so a save whose result has not changed writes neither and leaves
its modification time alone. An autosave writes no result: its sidecars are
the single-file form, which carries none
([autosave](../versioning/README.md#autosave-and-recovery)). And the
project's history keeps none
([saved results stay out of the history](../versioning/README.md#saved-results-stay-out-of-the-history)).

**What it buys.** The pan/tilt yoke's projects, saved by v153 and again by
v154 (`scratch/pantilt`):

| result | kind | v153 | v154 |
|---|---|---|---|
| yoke, 3 g (151 168 nodes, 3 cases) | static | 52.0 MB | 3.88 MB (13.4x) |
| yoke_solid, 3 g | static | 33.1 MB | 2.20 MB (15.0x) |
| yoke envelope: shape | static of a topology result | 19.2 MB | 1.87 MB (10.3x) |
| yoke envelope: solid | static of a topology result | 22.9 MB | 2.16 MB (10.6x) |
| yoke envelope (67 509 nodes) | topology | 6.69 MB | 2.95 MB (2.3x) |
| pan 360 | motion | 0.60 MB | 0.38 MB (1.6x) |
| tilt 90 | motion | 0.43 MB | 0.09 MB (5.0x) |

`yoke_envelope.lob`'s results went from 135 MB to 13.5 MB and
`yoke_topo.lob`'s from 86 MB to 6.5 MB; the rest of each project -- baked
geometry above all -- is untouched (147.6 MB to 26.2 MB for the envelope's
tree). A topology result keeps its volume and shrinks least; a static one
was nine-tenths interior. Every result reopened as it was saved, current
or stale alike; the two shape studies, current under v153, read stale
once, because their saved hash names the topology result by a digest of
its double density.

`tests/test_study_inputs.cpp` reopens each kind and compares what came back
with what the run stored, keeps a static result to its surface as float
with its peak markers on their nodes, saves an unchanged result twice and
once more after a reopen without touching either file's time, and has an
autosave write no result.

### A full result

A surface is all a panel reads, but not all a person asks: a section
through the part, a stress read inside it, an export to a post-processor.
A study with `keep: full` (`Study::keep`, `KeepMode::Full`; the study's
**Keep: Whole field**) keeps its whole field, and its result
(`StudyRuntime::keepFull`) passes `KeepWhatIsRead` with every node and tet,
the fields rounded to float as ever.

- **Against the mesh it was solved on.** Each body records the stored mesh
  it was solved on (`StudyBodyResult::meshKey`). A save writes that body's
  fields only, `mesh` naming the key (`DocumentIO::SimResultToJson`, when
  the simulation keeps that mesh unchanged: its nodes as the result's at
  a float's precision, its tets and boundary the same), and a reopen reads
  the mesh first and the result against it: nothing is written twice. A
  result whose mesh did not read is dropped with it, reported, and the
  study runs again.
- **A convergence run's refinement** is a mesh of its own, a child of the
  stored one it started from: the body keeps it whole with its result
  (`nodes`, `tets`, `boundary` in the result's own file) and names its
  parent (`parent_mesh`, `StudyBodyResult::parentMeshKey`). It goes with
  its result.
- **Raw, not compressed.** The build links no compressor, so the fields
  are `f32` and the indices `u16`/`u32` as every result's are
  ([what a saved result keeps](#what-a-saved-result-keeps)). A full result
  is larger, and the sizes-on-disk hover and the clear-storage question
  ([clearing stored meshes and results](#clearing-stored-meshes-and-results))
  count it as a save writes it.
- **What it gives.** The reopened result is the run's value for value
  (`tests/test_sim_full_result.cpp`): a section cuts its field through the
  elements (the crinkle cut the mesh view draws, whole elements on the
  kept side, unclipped, so the cut face shows the stress inside rather
  than a hollow skin), `sample_study` answers inside from the element that
  holds the point through its quadratic shape functions (`inside: true`),
  and the VTU export takes the stored result. `keep` is part of the
  study's input, so changing it reads the result stale. A topology result
  keeps its whole mesh already, and `keep` is refused on one.

`tests/sim_loads_results_smoke.py` saves a full result, closes the app,
opens the project in another instance, and has `sample_study` at a point
inside the part answer the same element and the same field, and the export
succeed.

## Meshing

`fem::Mesh` (`src/core/fem/FemMesher.{h,cpp}`) wraps Netgen's C++
`OCCGeometry` interface: it meshes a `TopoDS_Shape` directly, attributes
every surface element to its B-Rep face (the plain C nglib API cannot), and
produces second-order tetrahedra through an explicit `MakeSecondOrder()`, so
midside nodes lie on the true surface. Node order is canonical tet10 (corners
0–3, then edges (0,1)(1,2)(0,2)(0,3)(1,3)(2,3)); boundary triangles are tri6.
Mesh statistics carry node and element counts and the worst normalized tet
quality.

### Curved elements that fold

A midside node projected onto a tight curve -- a small fillet at a mesh
size near its radius -- can fold its element: the Jacobian changes sign
inside it, near the crowded corner, while its corners, its quality metric
and often all four Gauss points look sound. Every integrator weighs a Gauss
point by |det J|, so a folded element would be integrated as if it were
whole. So every mesh is certified (`fem::FoldedTets`,
`src/core/fem/FemMesher.cpp`): the mesh's orientation is the sign most
tets' corner volumes have (Netgen's is negative), and an element is sound
when det J keeps that sign over all of it. det J of a tet10 is a cubic, so
its 20 Bernstein coefficients bound it (they are its values on the
degree-3 lattice, transformed): all of the mesh's sign proves the element;
a lattice value of the other sign (or zero) disproves it, naming where;
otherwise the element is split in eight and each part tried again, to five
levels (Johnen, Remacle and Geuzaine's certification; one still undecided
there has every sample right and det J within about a thousandth of zero
at worst, and is kept).

`fem::Mesh` straightens a folded element -- its midside nodes back to the
middles of its straight edges, its neighbours checked again
(`StraightenFoldedTets`) -- and refuses a mesh with one still folded,
naming the point in millimetres and suggesting a finer size there. A
snap-through run's imperfection seed moves the nodes again, and a seed that
folds an element is refused, asking for a smaller `imperfection_mm`.
`[fem][element]` folds one element by pulling a midside node to a fifth of
its edge, in both orientations.

Netgen is optional. The wrapper is its own static library, `fem_mesher`,
because Netgen's build requirements (the `PARALLEL`/MPI defines and
`-fabi-version=17` the nixpkgs package was built with — a mismatch corrupts
the heap) must not leak into the rest of core. Without Netgen the app builds
and runs, and meshing returns "built without FEM support". Netgen writes
triangulation onto the faces it meshes, so `PlanStudyMesh` / `PlanStudy`
deep-copy each shape on the main thread and the worker meshes the copies;
the document's shape is never written under the renderer.

Netgen meshes as well as gmsh at a comparable node count (worst tet within
±0.1 of gmsh's on five parts; gmsh's default optimiser left slivers on thin
plates), and second-order tets with midside nodes on the true surface bend
right with ONE element through a thin wall: a cantilever plate 60 x 20 x t
at the auto size (4.2 mm), t = 2, 1 and 0.8 mm, has its tip deflection
within 0.9 % and its mid-span bending stress within 0.6 % of a converged
mesh. A flat thin wall needs no special sizing for a static study; a
curved one does: where Netgen holds the curvature and the size sets only
the length along the wall, tets 10-20 walls long made a 1.2 mm tube twice
as stiff as it is ([shell studies](#shell-studies), measured).

**Refinements** (`MeshSettings::faceSizes`, a study's `refinements`) go
through Netgen's shape properties: each sets
`OCCGeometry::GetProperties(face).maxh` before the geometry is built (its
constructor copies each face's properties then), the route Netgen's python
`face.maxh` takes, and Netgen grades that size into the face's edges and
the volume behind it. Any refinement also takes Netgen's `grading` from 0.3
to 0.2. The legacy `OCCGeometry::SetFaceMaxH` array sized the face's own
triangles and nothing else, so a fine face met coarse tets head on. A
steel plate 100 x 40 x 5 with a Ø10 hole in tension, its bore refined at
the auto global size (a converged mesh gives 24.55 MPa there):

| bore refinement | before: worst tet, peak | now: nodes, worst tet, peak |
|---|---|---|
| 0.3 mm | 0.014, **36.79 MPa** (+50 %, a fake) | 55.8 k, 0.188, 24.55 MPa |
| 0.2 mm | "volume meshing failed" | 122 k, 0.381, 24.56 MPa |
| 0.15 mm | fails | 202 k, 0.332, 24.57 MPa |

The properties live in a STATIC table keyed by shape
(`global_shape_property_indices`), shared by every mesh in the process,
and `OCCGeometry::MeshFace` adds an entry for every face it meshes,
refined or not. So `fem::Mesh`:

- holds one mutex from setting the properties until the volume mesh and its
  second order are done: two study jobs meshing at once would otherwise
  write the table together (our faces are deep copies, so their keys never
  collide, but the table is not thread-safe);
- takes its entries out on every way it returns, a failure's and an
  exception's included. Netgen has no remove call, so each entry of ours is
  reset to the default properties and the indexed map is rebuilt without
  our shapes. Otherwise the table grew with every run, held every meshed
  copy alive, and a refinement left on a shape sized its next mesh.
  `fem::NetgenPropertyEntries` counts what is left of a shape, for the
  tests.

A mesh failure is reported as the study error, naming the face when Netgen
says which, and its shortest edge when that is under a micrometre: the usual
cause, and one no picture and no BRepCheck shows: two faces meant to
coincide that miss by a few micrometres leave a zero-area face bounded by
edges that short (the pan/tilt yoke's arm and base did, while sketch planes
were single precision). Cosmetic features are suppressed for the analysis
([the geometry step](#the-geometry-step)), and on an imported part removed
with Delete Face ([modeling](../modeling/README.md#delete-face)).

### The mesh you look at

Mesh is an action whose result is drawn. `mesh_study`, and **Mesh** on the
simulation toolbar, mesh the study's bodies and keep the mesh for the session
(`ui::MeshReport`, `src/ui/MeshReport.h`, by tab and study: its elements and
its [report](#the-mesh-report)). A part meshes off the frame as a `mesh`
job; an assembly study's plan is made of its placed parts on the main
thread, and its mesh with it. A run does not need it: it meshes for itself
as it always did, and the kept mesh is for looking first. A part study
with no loads yet meshes every solid body (`Study::meshOnly`, set by
`PlanSimMesh`), so a mesh can be tried before the loads are placed; an
assembly study still needs its loads to know which participants it solves.

`set_mesh_display {view}` (the window's **Show mesh** combo) draws it in
place of the body, through the [field renderer](#results-display):

- `edges`: every element edge over a plain, lit body. The edges are drawn in
  the fragment shader from each triangle's barycentric coordinate
  (`FieldVertex::edge`), at a width constant on screen, so they are
  anti-aliased and never fight the faces for depth.
- `quality`: coloured by each element's quality, the worse of two numbers
  (`fem::MeasureTet`, `src/core/fem/FemMesher.h`): its **shape**, the corner
  tetrahedron's normalized quality (1 regular, toward 0 a sliver), and its
  **scaled Jacobian**, the least det J over the largest on the degree-3
  lattice the [fold certification](#curved-elements-that-fold) samples (1
  for a straight-sided element, falling as a curved edge crowds a corner, 0
  or less folded). The legend runs 0 to 1 with the low end hot.
- `size`: coloured by the mean length of its six straight edges, in mm,
  which is where a refinement went.

A [section](../inspect/README.md) through a mesh shows whole elements: those
whose middle is on the kept side, uncut (`ui::BuildMeshOverlay`,
`src/ui/SimulationView.cpp`), so the cut face is made of the interior tets
and their colours. The body's flat section cap is hidden under it.

The kept mesh is **stale** once the geometry or the study's mesh settings
(its size, its refinements, an assembly's participants) move; editing a load
leaves it current. A stale mesh is still drawn, says so beside the Mesh
button and in `set_mesh_display`'s reply, and is a row of the
[check](#checking-a-study). On an assembly any study edit marks it, because
the assembly's version is what its plan is keyed on.

A mesh view and a result field are one picture each: showing one switches
the other off.

### The mesh report

`fem::ReportMesh` (`src/core/fem/FemMeshReport.{h,cpp}`) reads a mesh once
and says everything about it at once. `mesh_study` answers it per body as
`report`, and as `findings`, the rows the window lists under **Mesh report**;
a row with a place frames it in the viewport when clicked
(`ui::MeshFindings`, `ui::FrameSimulationPlace`).

| row | what it says |
|---|---|
| volume | the mesh's volume beside the body's, how far apart, and what its curved faces allow |
| worst elements | the twelve worst by quality, worst first, each with its shape, scaled Jacobian, size and where it is |
| one element through | each pair of faces that share no node and are joined by elements whose four corners all lie on the boundary: the wall's thickness and how many elements cross it |
| straightened | how many midside nodes the fold check moved back to their straight edges |
| refinement did not take | a refined face whose element edges average half again what it asked for, or which asked for no less than the study's own size |
| members | on a bonded group: the element faces each pair of members shares, a member that shares none, and nodes that coincide without being shared |
| estimate | what the mesh was [estimated](#the-mesh-estimate) to be before Netgen started and after its surface, beside what was made, and the instance's memory; a warning past 40 % of it |

A wall one element through is information, not an error: a tet10 bends
right one through (above), and a contact or a stress gradient through the
wall wants more. An unshared seam is an error in all but name: it looks
bonded and carries nothing.

**A mesh fills its shape, or it is refused.** `fem::Mesh` integrates the
mesh's volume exactly (det J of a tet10 is a cubic; `fem::MeshVolume` uses
the degree-3 rule on a tetrahedron) and compares it with the B-Rep's. The
tolerance is derived from the mesh's own deflection
(`fem::MeshVolumeSlack`): each boundary triangle's area times the sag of its
midside nodes off their chords, which is the volume a faceted mesh of the
same nodes would miss; plus the uncertainty
[the face-by-face integrator](../inspect/README.md#the-face-by-face-integrator)
states for the B-Rep's own volume, and a hundred-thousandth of the volume
for rounding. A flat-faced body therefore has to match to a part in a
hundred thousand, and a tube at the automatic size sits well inside its
slack. Past it the mesh is refused, with both volumes and which way it is
off: the mesher left a region empty or dropped a solid, and an answer on it
would be an answer about another part. It is measured before any folded
element is straightened, which moves the boundary off the surface.

### The mesh estimate

A study whose mesh, or whose solve, needs more than the instance has was
killed by the machine's OOM killer with nothing said first. Every study
mesh goes through `fem::MeshWithinMemory`
(`src/core/fem/FemMeshEstimate.{h,cpp}`), which estimates the mesh before
Netgen is handed the shape and again between Netgen's surface and volume
phases, and refuses it past 80 % of the memory the instance has
(`fem::kMeshRefuseShare`): the mesh's own peak, or on a run that solves
statically in-house the solve's, whichever is larger.

**What sets the count, measured.** Netgen meshes a wall thinner than its
element size ONE element through, with flat tets, not tets the wall's size:
a 60 x 60 x 0.5 mm plate at a 10 mm size is 683 tets. So a sheet's count
goes as its area over the size squared, and a thin wall alone is cheap at a
coarse size. What holds the size down whatever `mesh_size` says is
curvature: Netgen keeps an element on a curved face to about 1 /
(curvature x 2) (its `curvaturesafety`), grading by 0.3 a millimetre from
there. A carbon front wing (2.2 L of 1.1-1.8 mm skin over 1.25 m², spline
airfoils with tight leading edges) made 275-310 k surface triangles at a
40, 20 and 10 mm size alike, and 517 k tets at 20 mm: 1.36 GB and 133 s to
mesh. Its static solve was what did not fit: the in-house assembly took
30 KB an element (900 triplets and Eigen's transposed copy of them), 16 GB
for that wing. Built in place
([the stiffness assembly](#the-stiffness-assembly)) it takes 5-6 KB an
element on the CPU and 7-8.5 KB on the GPU, and the wing solves as a solid
on the GPU inside an 8 GB instance: 534 k tets (1.0 M nodes) at 20 mm,
fixed at its endplates, the instance's peak 4.1 GB -- the mesh's, which
the solve stayed under -- and 760 s with the mesh.

**The estimate** (`fem::EstimateFromWalls`, `src/core/fem/FemMesher.cpp`)
gives each face its share of the volume by area and the size there -- the
mesh size, a refinement, and the curvature's size sampled on a 12 x 12 grid
over the face (`fem::MeasureWalls`, graded within the face as Netgen grades)
-- and counts the cells of that share, one layer through its wall at least:

    cells = sum_f (A_f / S) V / (h^2 min(h, t_f))

at 7 tets a cell where the wall is no thicker than h (one layer of flat
tets) and 4 where it is filled. t_f is the wall under the face: one ray
from a point well inside it along its inward normal
(`directedit::WallsUnder`, the ray
[a Shell's wall](../modeling/README.md#a-shells-wall) default is measured
with), 2V/S where none was measured. After the surface phase the same sum
is taken over the triangles Netgen made, each one's own edge for h, at 6.6
a thin cell. Bytes are 3 KB a tet of a thin wall while meshing (2.1-3.0 KB
measured past 10 k tets) and 0.9 KB a tet of a filled one (830 B
measured), blended by the body's share of each, and 8.5 KB a tet for a
static in-house solve (`fem::kStaticSolveBytesPerTet`: the GPU's, which
bounds the CPU's 6 KB). Fitted on plates,
tubes and sealed box skins, walls 0.5-10 mm, sizes one wall to twenty, and
a 10 mm plate meshed at a half to an eighth of its wall (the table is at
the constants, and `[mesh-calibrate]` prints it): Netgen's count sits
within 1.3x of both estimates past a thousand tets, and the wing's 517 k
against 562 k before and 673 k after the surface. Under a thousand tets the faces
and edges set the count, not the size (a floor of 20 a face). The tests
hold a subset within 1.5x and the peak bytes within 2
(`tests/test_fem_mesh_estimate.cpp`).

**The static solve is checked again before it assembles**, against the
same limit, with the mesh's real element count (`SolveCases`): the
estimate before the mesh is the cheap one, and the run's is exact. A mesh
made by `mesh_study` alone is estimated without the solve
(`StudyPlan::meshOnly`).

**The memory the instance has** is `fem::AvailableMemoryBytes`
(`src/core/fem/Calculix.{h,cpp}`): the lower of the machine's
`MemAvailable` and, for every cgroup the process is in from its own up to
the root (`/proc/self/cgroup`'s unified line, then
`/sys/fs/cgroup/<path>/memory.max` or `memory.high`), the limit less what
the cgroup uses (`memory.current` less its `inactive_file`, the cache the
kernel takes back before it kills). An instance under
`systemd-run --user --scope -p MemoryMax=8G` -- how agents run one -- sees
its 8 GB, not the machine's free memory. The solve's own refusals
(`BucklingMemoryEstimate`, the CalculiX estimates) read the same number.

**The refusal** names the estimate (the mesh's bytes, and the solve's when
one follows), the limit and what sets the count: for a wall thinner than
the mesh size, the body's mean wall (2V/S), its sheet area (half its
surface), and its thinnest measured wall with the face it was measured
under; then either its curved faces, when they hold the elements finer
than the mesh size (more than twice what the size alone gives), or the
mesh size. A wall that thin is a shell's to model, and the message names
the call that models it so (`set_sim_geometry {shells}`: [shell
studies](#shell-studies)), whose bodies the estimate does not read. Where
it is reported:

- `mesh_study` and `run_study` fail with it, the body named, before any
  memory is spent (the pre-estimate) or after the surface only (the second);
- `check_study` lists it per body as `mesh_memory` (its backstop, once the
  planner accepts the study);
- `study_status` of a `mesh_study {async}` run carries `estimate {tets,
  bytes}` while it meshes;
- the mesh report's `estimate` keeps both estimates and the instance's
  memory beside the counts made (`FemMesh::Stats::estimate`,
  `surfaceEstimate`; not saved with a stored mesh), and its `estimate`
  finding turns to a warning past 40 % (`fem::kMeshWarnShare`). Every mesh
  also logs `fem mesh: estimated N tets (M from the surface), made K`, so
  the fit can be audited from any run's log.

`fem::NetgenRuns` counts the shapes handed to Netgen, so a test sees that a
refused mesh never reached it (`tests/test_fem_mesh_estimate.cpp`).

### A memory refusal

Every guard that refuses a run on memory -- the mesh estimate (before
Netgen and after its surface), the static assembly (`SolveCases`, its
element count), the direct factor of a static solve
(`BucklingMemoryEstimate` of its free DOF), the modal factor
(`ModalSolveBytes`), a buckling or snap-through solve, a shell model's
factor, and each CalculiX run -- says so in its sentence as before, and
records the refusal as a `fem::MemoryRefusal` (`src/core/fem/FemMemory.h`):
which guard (`stage`), the free DOF or the elements it counted, the bytes it
estimated and the bytes it held them against. `fem::MemoryRefusalIn(error)`
finds the record an error carries, however many layers put the body or the
step in front of it, so nothing downstream reads the words:

- every RPC that fails with one (`run_study`, `mesh_study`, a topology run,
  a requirement that solves) carries the diagnostic code
  **`insufficient_memory`**, with `memory` {stage, need_bytes,
  available_bytes, machine, dofs?, elements?}, and `study_status` of a
  failed job `refused_on_memory`
  ([structured errors](../scripting/rpc.md#structured-errors)); the SDK
  raises it as `lobole.InsufficientMemory`;
- the log says it as one record, `fem memory refusal: {json}`;
- `check_study`'s `mesh_memory` finding is recorded as the refusal its run
  would meet;
- a test skips on it rather than failing, within a ceiling it states
  ([testing](../ui/testing.md#a-run-refused-on-memory)); the test binary
  hooks every guard for it (`fem::SetMemoryRefusalHook`), and a refusal
  against a figure the caller gave (`availableBytes`) is marked as not the
  machine's (`machine` false), since that is the guard under test.

The GPU's setup of an iterative static solve is declined on memory, not
refused (`fem::DeclineForMemory`, stage `gpu_setup`): the CPU then solves,
so nothing is recorded against the run, and only the hook is told.

The refusal is right, and stays: a run past the free memory takes the
machine with it. Its estimate is what a caller holds against its model --
a run refused for a model that grew is a different thing from one refused
because four builds left the machine 0.08 GB.

**`LOBOLE_AVAILABLE_MEMORY_MB`** makes `fem::AvailableMemoryBytes` read
that many megabytes instead of the machine's figure, for a test that
forces the guards (`tests/test_fem_memory_refusal.cpp`); a value that is
not a positive number is said on stderr and ignored. A caller that sets
`availableBytes` on its options is not affected.
`LOBOLE_MEMORY_ESTIMATES=1` prints every guard's estimate, refused or not,
on stderr.

## Checking a study

A run stops at its first refusal, so a setup with three things wrong took
three runs to hear of them. `check_study` (read-only) returns every problem
a run would refuse, at once, each with the call that fixes it; the window
shows the same list under **Run** (`ui::CachedStudyCheck`, cached against the
study's text and the document's version), each row framing the face or the
body it is about and carrying its fix in its tooltip. A `material` problem
is not repeated there: the window flags it above, with the combo that sets
it.

`fem::CheckStudy` (`src/core/fem/FemCheck.{h,cpp}`) reads the rules
`PlanStudy` reads and collects instead of stopping:

| code | the problem | the fix it offers |
|---|---|---|
| `no_loads` | the study has nothing on it | `add_load {type: fixed}` |
| `no_support` | a loaded body has no support (a thermal one, nowhere for its heat to go) | `add_load {type: fixed}` on that body |
| `material` | a body's material has no modulus, or no density where a modal study or gravity needs one | `set_material` |
| `anchor`, `refinement_anchor` | a load's or a refinement's face is gone | `remove_load`, `remove_refinement` |
| `load_geometry` | a torque with no axis on a face that is not a cylinder, a remote load with no point, a pin on a flat face or on a modal study | `remove_load`, then `add_load` with what it lacked |
| `region` | a load's [region](#loads-on-part-of-a-face) holds no facet of its face | `remove_load`, then a region that reaches it |
| `load_cases`, `setup`, `expression` | what `ValidateLoadCases`, `ContactRefusal`, `ThermalRefusal` and the expression pass refuse | `set_study` |
| `stale_mesh` | the [kept mesh](#the-mesh-you-look-at) is no longer the study's | `mesh_study` |
| `solver` | the study solves on CalculiX and no ccx is found | `set_study {solver: in_house}` where one exists |
| `mesh_memory` | a body's mesh, or its static solve, is [estimated](#the-mesh-estimate) past 80 % of the memory this instance has | -- (the message names the wall and the size that set it) |
| `plan` | what the planner refuses that is not itemised above | -- |

`fix.params` is the call to make, with `null` where the caller chooses (a
face, a material) and `fix.note` saying what goes there. A `region` is found
only once a mesh is kept and current, because only a mesh shows it. When
nothing itemised is wrong the RPC runs `PlanStudy` on a copy as a backstop,
so `ok: true` means the planner accepts the study; the window's list leaves
that to Run, since the planner copies every body's shape. On an **assembly**
study everything the assembly planner refuses is one `plan` row (its first
refusal), beside `no_loads`, `stale_mesh` and `solver`: a study beside a
neighbour is the assembly planner's, which
[the one planner](#the-simulation-document-core) routes it to. What
a run refuses only after meshing and assembling (a free rigid motion, a pin
that lifts off) is not here.

### The balance

A static reply carries `reaction_total` {`force_n`}, the resultant of every
support's reaction, and after a run in this session `applied_total`
{`force_n`}, the resultant of everything applied (the assembled load
vector's sum: forces, pressures, gravity), per load case in `cases`. They
cancel when the study is in balance, so that check is one read. The applied
total is not stored with a result (`FemResults::appliedN`), so a reopened
one has its reactions only.

## A peak that has settled

A peak at a hole or a fillet read at the auto size is about 5 % low (the
plate above: 23.41 MPa against 24.55; a 26 -> 20 bar's r 2 shoulder: 19.83
against 20.83), and shrinking the GLOBAL size does not find it: Netgen's
curvature sizing already sets the size there, so steps of 5, 3, 2, 1.5 and
1 mm moved the plate's peak under 2 % each while it stayed low, and it
arrived only at 0.75 mm over the whole part (353 k nodes, 40 s). Refining
the face the peak is on converges in two steps at 3.5-11 k nodes in a few
seconds. So a static run refines where its peak is
(`fem::SolveConverged`, `src/core/fem/FemStudy.cpp`):

1. Take the governing peaks of each body, the worst over its load cases:
   von Mises, and for a printed material (one with an interlayer strength)
   the stress across the layers along the run's `layer_normal`, or without
   one the largest principal stress, which bounds it in every direction. A
   peak that lies on a support's edge is a singularity and never settles,
   so its away value is used instead
   ([a peak on a support's edge](#a-peak-on-a-supports-edge)).
2. Find the B-Rep face each peak node lies on: of the faces its facets
   belong to, the smallest (the bore rather than the flat it meets); an
   interior node takes the nearest boundary node's. Every boundary node
   within 90 % of the peak (off the support edges, for an away value) adds
   its face too: a bar with two shoulder fillets peaks on both alike, and
   refining one only moved the peak to its twin, which read as settled
   (0.7 % on one step, 3.7 % low).
3. Halve that face's element size, starting from the size its elements have
   now (the mean edge length of its facets), and re-mesh and re-solve. A
   shell body's face is often its whole wall, so on a shell the size is
   halved round the peak's nodes instead (`MeshSettings::pointSizes`): at
   every node within two of the present elements of each (the size there
   the mean edge of the facets round the peak node; a point alone refined
   one ring, and a clamped rim crept 2-5 % a step), Netgen grading it out,
   and the face is reported as refined at the smallest size.
4. Stop when every governing peak moves by less than 2 %, or after four
   refinements.

The refinements belong to the run: they are never written into the study.
A study's `converge` says when it runs, and `run_study {converge}`
overrides it for one run; any other value is refused, naming the three:

- `auto` (the default) runs it while the first solve took less than the
  `converge_auto_s` preference (10 s by default; Preferences > Simulation,
  `set_settings`), and keeps refining while each step does: a step costs at
  least what the last one did, so one after a step that took longer is not
  started, and the result says `stopped: "time"` with the time that step
  took.
- `always` runs it whatever it costs.
- `never` skips it, and the result says the peak was not checked, so a peak
  never checked does not look like one that was.

Taking the run's own time needs no estimate: the study that just ran is the
measurement. The mode and the layer normal are inputs (`fem::RunInputKey`),
so a run with them is not answered from a stored result without.
`study_results` (and a synchronous `run_study`) reports `convergence`
{status: converged | not converged | not checked, converged, stopped?
(time | steps | failed), stopped_seconds?, why?, reason?, last_change_pct,
layer_normal?, steps [{refined [{body, face, size_mm}], nodes, seconds,
peaks [{body, quantity, away_from_support_edge, mpa}]}]}, saved with the
result. The factor of safety's receipt says whether its peak converged, and
a requirement read from an unsettled peak (the loop ran out, stopped for
time, or never ran) is judged on the value it has and carries
`not_converged` with the reason, listed again under its own heading
([requirements](../requirements/README.md#evidence)). The Simulation panel has a
Converge peak combo on a static study and a line under its result.

Measured, `always` at the auto size:

| part | refinements | nodes at the end | peak | converged | handbook |
|---|---|---|---|---|---|
| hole plate | 2 | 11.7 k | 23.41 -> 24.62 MPa | 24.55 | 24.22 (Heywood) |
| shoulder fillet | 2 | 17.7 k | 19.83 -> 20.78 MPa | 20.83 | 20.48 (Peterson, ±3-5 %) |

5-7 s each. It also catches the kind of fake a bad mesh made: a peak
that jumps 50 % on one step and back on the next does not converge, and is
flagged.

What it costs: each step re-meshes and re-solves every body of the study,
on the study's own solver: a CalculiX study runs ccx once a step.
On the hole and the fillet that is a few seconds a step. A pin-supported
study solves on the CPU (the GPU declines a pin) once per contact round,
and a shaft is often ONE cylindrical face under its pins and its loads, so
halving that face refines the whole shaft: the woodcutter's camshaft
crank end took 9 s at its generator's 2 mm and 9 minutes at 1 mm. That is
why the default is `auto`: it reports such a study unconverged with its
reason instead of making every run wait.

The woodcutter's leaned-on pin studies (a 35 N lean on a Ø6.2 handle
pin, a 6.2 mm crank and a Ø9 shaft) show both ends of it, with
`converge_auto_s` at 300 s. The crank settles in three steps (its von
Mises away from its pins 10.98, 10.51, 10.41 MPa; 233 s). The handle pin
does not: its peak away from the seat's rim moves 20.6 to 28.6 MPa on the
first refinement and the next step is not started (383 s), and the
camshaft's crank end fails its first refinement (its pins' contact does
not settle). The peaks they chase are not a support's rim: a
compression-only pin's contact ends inside its band (the pin's at 2.3 mm
from the crank's inner face, the shaft's inside the bushing), and the
camshaft's hand load is a band that runs to the shaft's end, where its
across-layers peak sits (a factor of 7.5, 4.3 and 3.9 across the layers
meshed at a quarter, a sixth and an eighth of the shaft's diameter).
Neither edge is a support's, so neither is read
away, and the result says "not converged" with the step it stopped at. A static
study of a topology result solves the result's own tets, which cannot be
refined, and reports "not checked" with that reason.

## Buckling

A part that fails by buckling passes a static study with a comfortable
factor of safety: a slender strut, a thin printed wall, a rib, a web or a
tube looks finished. A **buckling** study (`type: buckling`,
`fem::AnalysisType::Buckling`) answers by what factor the loads can grow
before the part loses stability, and in what shape. It is solved in-house,
with no outside dependency; [CalculiX](#calculix) is its test oracle and a
second answer on request.

### The method

`fem::SolvePreparedStudy` (`src/core/fem/FemStudy.cpp`), for each body:

1. **The base state** is the study's linear static solve at factor 1, on
   whichever solver a static study of its size would use (direct, PCG or
   GPU). A pin's contact set is the one the
   [pin iteration](#pin-supports) settles on, then held bilaterally: linear
   theory scales the load without turning it, so the set holds at every
   factor, and the result's `notes` say so. Gravity is part of the load set
   and is scaled with the rest, and the notes say that too.
2. **The geometric stiffness** K_G (`fem::SolveBuckling`,
   `src/core/fem/FemSolver.cpp`) is assembled from the base state's stress:
   at each of a tet10's four Gauss points, with stress tensor σ, each pair of
   nodes adds ∫ ∇N_a · σ · ∇N_b dV to the 3×3 identity block. CalculiX's C3D10
   uses the same rule, so the same mesh gives the same matrix. A held DOF
   leaves K_G exactly as it leaves K: both are scattered through one
   reduction of the supports (the pins' frames and ties included).
3. **The eigenproblem** −K_G φ = μ K φ is solved for the largest |μ|, with
   λ = 1/μ: K is the B matrix (positive definite once held) and K_G may be
   indefinite, which Spectra's `SymGEigsSolver` in Cholesky mode takes as it
   is (`Spectra::SparseCholesky`, a `SimplicialLLT` of K's lower triangle).
   The largest positive μ give the smallest positive factors, which govern;
   a negative one is the factor under the reversed load. When every factor
   found is negative, the largest algebraic μ is looked for on its own; when
   there is none either, the body answers `buckling_factor: null` with the
   reason ("nothing in this load buckles"), never a number picked for it.

`num_modes` is the number of factors and defaults to 3
(`fem::kBucklingFactorsDefault`): a symmetric section has two equal first
modes. `load_cases` are refused on a buckling study, by `set_study`, the run
and the file reader: a factor scales one load set, so each way the part is
loaded is a study of its own.

**Memory.** The direct factor of K is the limit, and it fills in faster than
the DOF count grows. `fem::BucklingMemoryEstimate` is calibrated from measured
runs (the steel column at 5 to 1.35 mm, peak resident memory over the
process's start: 5.7k DOF 45 MB, 31k 186 MB, 66k 423 MB, 143k 1.17 GB, 205k
2.01 GB; the hidden `[buckling-calibrate]` case prints them): 1.1 × (60 MB +
39 B × DOF^1.45), above every measured run. A run it says will not fit is
refused before anything is solved, naming both numbers: "a buckling solve of
N degrees of freedom would need about X GB, and Y GB is free". A modal
study's shift-invert factors K - σM, a factor of the same pattern, at any
size, and is refused on that factor's OWN size: the fill-reducing ordering
and the elimination tree are computed first (`analyzePattern`, no values),
which counts the factor's non-zeros exactly, and `fem::ModalSolveBytes`
adds what is held beside it -- K permuted for the factor and the Lanczos
basis -- before a value is factored ("a modal solve of N degrees of
freedom would need about X GB (its factor has F non-zeros), and Y GB is
free"). The factor is what dominates: the FS car's rear wing (a 1.5 m
CFRP wing as solid tet10, 694 590 free DOF at a 60 mm mesh_size, its thin
sections setting the size) peaks 3.61 GB, 0.82 GB of it the meshed study
before the solve, 2.25 GB the factor's 187.6 M non-zeros, 0.30 GB K's
permuted copy, 0.10 GB M: 2.79 GB over the meshed study, which
`ModalSolveBytes` counts as 2.73 GB and asks a tenth more of (3.0 GB). The buckling
calibration it was refused on before read the same run as 13.1 GB (the
car's generator met 9.3 GB on its own mesh), so a modal study that fits in
8 GB was refused as needing more. A smaller factor than AMD's would need a nested-dissection
ordering (METIS), which the build does not carry. So is a static study's direct solve,
which only a caller that raises the iterative threshold gets near ("a
direct solve of N degrees of freedom ..."): a factor that will not fit is
never left to the OOM killer.

### What the result says

Each body gets `buckling_factors` (every factor found, signed, ascending by
magnitude), `buckling_factor` (the smallest positive one) and its mode shapes,
stored as modal ones are (`ModeShape::factor` beside `frequencyHz`) and shown
with the legend's **Mode** and deformation (the Result window lists the
factors). The base state's peak von Mises and
displacement come beside them (`base_state`).

**The governing number.** Elastic buckling alone over-promises in three ways,
and each correction is derived from the part (`ReadBuckling`,
`src/core/fem/FemStudy.cpp`):

- **Imperfection.** A curved wall buckles at a fraction of its linear load.
  The knockdown is NASA SP-8007's, γ = 1 − 0.901 (1 − e^(−φ)) with
  φ = √(R/t)/16, where R is the radius of curvature of the cylindrical,
  conical (r / cos α) or spherical B-Rep face the first mode's motion peaks
  on, and t is the wall there, measured through the mesh along the inward
  normal: of the nodes inside one face moving at least nine tenths of the
  peak, the thinnest wall. A wall with R/t of at least 10 (thin-shell
  theory's bound, and where SP-8007's tests begin) is a shell of its kind;
  anything thicker is a `member` and a flat face is `flat`, both with γ = 1:
  plates and struts are not imperfection-sensitive the way shells are, and
  the interaction below covers what imperfection does to a stocky strut.
  `knockdown` {value, class, face, radius_mm, wall_mm}.
- **Yield.** `yield_factor` = yield ÷ the base state's peak von Mises (each
  node against the weakest material of the tets that use it). For a printed
  material also `interlayer_factor` = interlayer strength ÷ the peak tension:
  the largest principal stress, which bounds the stress across the layers in
  every direction, or with `layer_normal` the stress across them
  (`interlayer_from`).
- **Interaction.** A member near the transition between yielding and
  buckling fails below both. The factor that governs is Rankine–Gordon's,
  1/λ_gov = 1/(γ λ_b) + 1/λ_yield, with λ_yield the smaller of the yield and
  interlayer factors: `governing_factor`, with its three inputs beside it.
  With no positive buckling factor it is λ_yield; with no strength, γ λ_b.

`factor_of_safety` on a buckling study is its governing factor, and so is
the requirement quantity `buckling_factor` (`study_result`, used with
`at_least`), which carries the `not_converged` warning a static peak does.
A sweep lists it as not swept, as it does every study requirement.

**Honesty flags**, the counterpart of the
[support-edge flag](#a-peak-on-a-supports-edge):

- `mode_at_load_edge` {load, type, face}: the first mode's peak motion lies
  at a support's or a load face's edge (within that face's reach, as the
  support-edge flag measures it), and the mode is local there -- every node
  moving half the peak or more lies within twice that reach of the peak and
  within a quarter of the part's size. That is crippling where the load
  enters, not member buckling. A column's free end moves most too, but its
  whole length moves with it, so a column is not flagged.
- `through_thickness`: the first mode bends a wall with one element through
  it (`wall_layers`, round(wall / element size) where the motion peaks). It
  is a warning, not a refinement, because measured it reads close: below.
- **Base-state convergence** follows the study's `converge`, as a static
  study's does ([a peak that has settled](#a-peak-that-has-settled)): its
  peaks are the base state's, each refinement re-solves the buckling too,
  and `convergence` is reported the same way.

The receipt's claim is "governing buckling factor >= 1", basis `predicted`,
oracle `in_house/buckle` (`calculix/buckle` on CalculiX). Its note says that
linear buckling is an upper bound the knockdown and the interaction correct,
and that snap-through -- an arch or a curved wall loaded across its curve --
needs a nonlinear run: a static study with `nonlinear {large_deformation:
true, snap_through: true}` ([nonlinear static](#nonlinear-static)).

### Solver choice

`auto` and `in_house` solve buckling here. `calculix` solves the base state
as a static CalculiX study does (the answer checked against our K), then runs
a second deck: `fem::WriteDeck` with a `*BUCKLE` step for `num_modes` factors
(accuracy 1e-10, where ccx's default is 1 %), under the base state's
supports and contact set (`fem::BucklingOnCalculix`). The factors and each
mode's shape are read from the `.dat` (`fem::ReadDatBuckling`; ccx prints the
modes there as well as in the `.frd`, to seven digits), and the same keys are
reported with oracle `calculix/buckle`. `export_study_inp` on a buckling study
writes that deck.

### Measured

**Closed forms** (`tests/test_fem_buckling.cpp`, `[buckling]`, in-house, so
they run where ccx is absent):

| case | answer | closed form |
|---|---|---|
| the fixed–free 10×10×200 column made 10×20: strong over weak axis | 3.968 | 4 (I ratio; shear takes the rest) |
| wide cantilever plate, 60×20×1, 2 mm, 4 479 nodes | 70.679 | Et³/12(1−ν²) per width: 71.175 (−0.70 %) |
| thin cylinder, R/t 25, capped, 2 mm, 33 283 nodes | 767.53; knockdown 0.758 (`cylinder`, the bore's R 24.5 over a 0.98 mm wall) | classical Et/(R√(3(1−ν²))): 798.58 (−3.9 %); SP-8007 at that R/t, exactly |
| stocky strut, 10×10×131.4 at 10 kN (its Euler load its squash load) | buckling 2.499, yield 1.891, governing 1.077 | Rankine–Gordon, to 1e-12 |
| pure tension | `null`, "nothing in this load buckles" | |

Euler's fixed-free column is a [reference case](reference-cases.md) (`euler_column`), its numbers there.

**Through the thickness**, measured before anything was built on it: the
60×20×1 mm plate's first factor at one element through the wall and at two
(a refinement on both faces sized to half the wall; the hidden
`[buckling-measure]` case, `LOBOLE_MEASURE="b L size refine; ..."`). Measured
at E 200 GPa and scaled to the library's 210: a buckling factor of one
material under a force is proportional to E, which the plate's 2 mm row
re-measured bears out (70.679 against 67.313 × 1.05 = 70.679).

| mesh | elements through | nodes | factor | against two layers |
|---|---|---|---|---|
| 3 mm | 1 | 2 173 | 71.067 | +1.33 % |
| 2 mm | 1 | 4 479 | 70.679 | +0.77 % |
| 1.5 mm | 1 | 7 630 | 70.498 | +0.51 % |
| 1 mm | 1 | 17 108 | 70.373 | +0.33 % |
| 2 mm, faces at 0.7 | 1 | 33 073 | 70.236 | +0.14 % |
| 2 mm, faces at 0.5 | 2 | 97 399 | 70.140 | |

One layer is within 2 % of two at every size, and what moves it is the
in-plane size, not the layers (one layer with faces at 0.7 mm is 0.14 % from
two), while two layers cost 22 times the nodes and 450 times the time. So a
buckling study does not refine through the wall: the `through_thickness`
warning is the only consequence.

**Against CalculiX on the same mesh** (`tests/test_fem_calculix.cpp`,
`[buckling][calculix]`, solver `auto` against solver `calculix`; the first
three factors):

| study | nodes | in-house | ccx 2.23 | worst rel. diff. |
|---|---|---|---|---|
| column, clamped, pushed and weighed | 2 458 | 10.8054, 10.8571, 88.0762 | 10.80542, 10.85713, 88.07624 | 1.6e-7 |
| bracket on a pin held from turning | 2 775 | 21.1862, 187.484, 371.669 | 21.18623, 187.4843, 371.6691 | 1.9e-7 |
| shaft under a torque and a remote load | 4 254 | 51.3885, 51.5817, 309.615 | 51.38854, 51.5817, 309.6146 | 1.1e-7 |
| steel column bonded to aluminium (assembly) | 2 936 | 6.28721, 6.28840, 80.6135 | 6.287206, 6.288397, 80.61352 | 7.4e-8 |

The same element and rule are used on both sides, so this measures K_G and
the eigensolve, not the physics; the agreement is the seven digits ccx
prints.

**Cost**: the column at 1.28 mm, 216 921 DOF (Netgen's nearest to 240k),
three factors, mesh to modes: 177 s of CPU on a P-core and 602 s pinned to an
E-core, peak 2.12 GB against an estimate of 2.41 GB. The `[slow]` cost check
bounds it at twice the E-core's, 1200 s. A direct factor of a tet10 mesh is
what it costs: a static study that size solves iteratively in a fraction of
it, and the eigensolve cannot.

Tests: `tests/test_fem_buckling.cpp` (the closed forms, the refusals -- load
cases, a run over the memory free -- and the result's round trip),
`tests/test_fem_calculix.cpp` (the cross-check), `tests/buckling_smoke.py`
(a column through the RPCs alone: the study, a `buckling_factor`
requirement unchecked then checked, the factor, the receipt),
`refused_calls_smoke` (load cases on a buckling study, an unknown analysis
type).

## The solver

`src/core/fem/FemSolver.{h,cpp}` and `FemSolverInternal.h` (the element math
shared with topology optimization), namespace `fem`, GUI-free. Gated
`HAVE_FEM_SOLVER` on Eigen and `HAVE_SPECTRA` on Spectra (modal and
buckling).

- **Static** (`fem::Solve`, or `fem::SolveCases` for several load cases on
  one K): tet10 isotropic elasticity, 4-point Gauss rule, a sparse K built
  in place ([the stiffness assembly](#the-stiffness-assembly)), fixed nodes
  eliminated (all three DOF), consistent nodal loads from face tractions
  (equal splitting is visibly wrong on tet10). Every answer is held to
  `‖Ku − F‖ ≤ 1e-6 ‖F‖`, recomputed on K whichever solver produced it
  (applied element by element after a GPU solve, which assembles none): an
  LDLT factorization can report success on a singular K.
  - **An under-constrained model** is refused before any solver is asked,
    from its supports (`fem::FreeRigidMotion`: each held direction against
    the six rigid motions), naming the motion they leave free -- "free to
    turn about an axis along (1, 0, 0) through ...". A failed iterative
    solve is never read as a singular K: a slow one is not a singular one.
  - Supports beyond fixed nodes (a pin's) hold nodes in their own frames
    ([pin supports](#pin-supports)); each support's reaction is the
    internal force less the load over its nodes.
  - **The linear solver** is chosen by K's size
    (`SolveOptions`, `src/core/fem/FemSolveOptions.h`). Up to
    `kIterativeAboveDofs` (20k) free DOF it is `SimplicialLDLT`, one factor
    for every load case. Above it, a direct factor of a tet10 mesh fills in
    steeply, so each case is solved iteratively, however many cases a study
    has -- the count never buys a factor:
    - On the GPU when the build has it and a hardware device exists, under
      topology's rules (`LOBOLE_TOPO_GPU`, the preferred device): the same
      mixed-precision refinement
      ([../topopt/README.md](../topopt/README.md#the-gpu-solver)), from a
      cold start, through `TopoLinearSolver::SetupDomains` (each tet its
      domain's material) and `SolveStrict` (to 1e-7, or not an answer).
    - A GPU that is lost mid-solve (`VK_ERROR_DEVICE_LOST`) fails the
      run, "the GPU was lost during the solve; run it again", rather than
      starting over on the CPU
      ([../topopt/README.md](../topopt/README.md#the-gpu-solver)).
    - A GPU offered and not used says why, as it happens: the log line
      `fem: solving on the CPU, not the GPU: ...`, a running job's
      `gpu_declined` in `study_status` (too little device memory, or the
      GPU solve gave up), and the result's `solver`, `...; GPU declined:
      ...`. A CPU solve of a big mesh takes minutes, and a caller polling
      the job learned the reason only once it had finished.
    - Otherwise, or when the GPU declines or falls short, on the CPU:
      preconditioned conjugate gradients with an incomplete-Cholesky
      preconditioner, in the factor's order
      ([the stiffness assembly](#the-stiffness-assembly)), to 1e-8,
      written out so it can be cancelled and judged by what CG minimises (`fem::internal::Pcg`). Its progress is
      the potential energy, which every step lowers; the residual's 2-norm
      is not monotone, and on a 60 x 20 x 2 plate clamped at one end and
      meshed at 0.4 mm (890k DOF) it climbs to 19 times |F| in the first
      thousand iterations of a solve that converges in 3 103. (A stall
      test on the residual -- no tenth gained in 2000 -- refused that
      plate as "insufficiently constrained".) It fails, as a solver
      failure naming the residual and the iterations, when 2000 iterations
      lower the energy by less than fp64 can tell from rounding ("stopped
      gaining") at a residual above the 1e-6 every answer is held to, when
      a step is not finite ("broke down"), or at `max(10000, DOF/4)`
      iterations ("did not converge"). A stall at or under 1e-6 is the
      floor of what fp64 can gain on an answer the acceptance already
      takes, and is used.
    - A case the GPU falls short on is finished on the CPU from where the
      GPU got to (a start worse than zero is dropped), and the rest of the
      cases on the CPU. The result's `solver` names the CPU with `GPU
      declined: <why>`, and if the CPU fails too its error ends "the GPU
      solve before it: <why>". Its iterate is already at the floor of
      what fp64 CG can gain on: on the tea alarm's 0.5 mm clip (106k DOF)
      2000 CPU iterations from a GPU iterate at 6e-7 changed the energy in
      its 17th digit and left the residual, computed afresh, anywhere from
      6e-7 to 2.3e-6 (CG's updated residual drifts from the true one as it
      iterates), which is how the clip was refused one run in a dozen. A
      CPU solve of the same study from zero ends at a true residual of
      7.6e-7, against a rounding floor (eps |K| |u| / |F|) of 1.7e-7.
    - A thin wall meshed coarser than its thickness is solved with the
      coarse space's share of each correction in fp64
      ([../topopt/README.md](../topopt/README.md#mixed-precision-refinement)).
      Before that, a wing with 3 mm endplates (one flat tet through, 1M
      DOF) loaded sideways at an endplate's corner ran 26k inner iterations
      over 20 minutes without converging; it now solves in 10 refinement
      steps, 335 inner iterations, 18 s.
    - A solve that is not getting anywhere is handed over rather than left
      to run (`gpu::RefineHandover`): three steps running each worth under
      5 % of their length (the energy-optimal step `alpha`; a working inner
      solve gives ~1) read "its fp32 inner solve diverged", and 25 steps
      without a tenfold fall of the best residual "stagnated at a relative
      residual of ...". Each is the `GPU declined: <why>` the result names;
      each step still lowered the energy, which the stall rule below counts
      as progress.
    - So the GPU's refinement must not stop early. It stops after three
      steps in a row that neither lower the energy by more than 1e-13 of it
      nor halve the best residual (`gpu::RefineStall`). The energy alone
      is not enough: near the answer a step's gain goes as the square of
      the residual, and on a slender part it is under 1e-13 of the energy
      at a residual of 1e-4, while each step still cuts the residual
      tenfold. Judged on the energy alone, the clip's solve stopped at 6e-7
      in a third of runs, and an 80 x 10 x 0.5 mm strip's in half.
    - The GPU's own arithmetic is not reproducible run to run (its SpMV
      scatters each element's product with an fp32 `atomicAdd`, in
      whatever order the device schedules it):
      the same plate's maximum displacement differs in the tenth digit
      between runs, and its inner iterations by one or two in 230. A solve
      near the edge of what the GPU reaches can therefore fall short in one
      run of several; it then finishes on the CPU as above rather than
      failing the study.
    - A synchronous `run_study` makes the same choice as a job: both offer
      the GPU (`OfferGpuSolver`). A synchronous run once went straight to
      the CPU.
  - **Measured** on a 100 x 20 x 20 beam, CPU only: 33.5k DOF, LDLT 4.9 s
    and PCG 1.7 s; 202k DOF, 423 s against 26 s. A printed gear's sun at
    111k tets (512k DOF), meshing included: PCG 120 s, the GPU 31 s. At 47k
    tets, which LDLT took 15 minutes and 9 GB to factor, the GPU took 11 s.
  - `study_status.solver` names the solver a running job chose once its
    mesh said how big K is -- absent before, while it meshes and assembles
    (it once named the direct solver there, and a run that ran out of
    memory while meshing read as a factorisation) -- and `study_status.iterations` its iterations
    so far (the GPU's inner iterations over its refinement steps, then the
    CPU's); the stored result names the one that ran, with `GPU declined:
    <why>` when a GPU was offered and not used. The log says it as it
    happens (`fem: solving on the CPU, not the GPU: <why>`, and `fem: the
    GPU solve gave no answer (<why>); finishing on the CPU`), since a run
    stopped before it ends has no result to say it in. Stresses are evaluated at each
  element's nodes and averaged to the mesh nodes weighted by element volume,
  over the elements of one material ([stress where materials
  meet](#stress-where-materials-meet)); von Mises per node, and the maxima
  with their locations.
- **Modal** (`fem::SolveModal`): `K φ = ω² M φ` with a consistent mass
  matrix, lowest `numModes` by Spectra shift-invert. Supported, K is
  positive definite (a free-free study factors at a negative shift with its
  rigid modes set apart: [free-free modes](#free-free-modes)): only the lower triangle is assembled (the only
  half Spectra reads) and `(K − σM)⁻¹` is factorized with `SimplicialLDLT`
  behind `SpdShiftInvert` rather than Spectra's stock `SparseLU` path, which
  would store an L and a U for a symmetric matrix. Mode shapes are normalized
  to max |u| = 1.
- **Several materials in one mesh**: both solvers take one `Material` per
  mesh domain (`FemMesh::tetDomain`), which is what a bonded assembly group
  needs.

### The stiffness assembly

K is built in place, never from triplets (`src/core/fem/FemSolver.cpp`).
900 Eigen triplets an element, and the transposed copy `setFromTriplets`
makes of them, were ~30 KB an element at the assembly's peak against a K of
about 4; Eigen's incomplete Cholesky then copied K twice more and kept a
`std::list` node for every entry of its factor. That ran an 8 GB instance
out of memory on a 517 k-element wing.

- **The pattern first** (`ReducedPattern`): the free DOF of every two nodes
  one element shares (zeros among them, as the triplets kept them), from
  the mesh's node adjacency, plus every pair a tied element's expansion
  names; counted, then filled, both passes threaded over node blocks.
- **Then the values** (`AddElements`): element matrices computed in
  parallel chunks, then each column block, in parallel, adds its own
  entries element by element in element order -- the order
  `setFromTriplets` summed them in, so K is the triplets' matrix to the bit
  (`tests/test_fem_pin.cpp`, with frames, a prescribed direction, two ties
  sharing a DOF and the lower triangle). The modal and buckling solves
  build their K (and -K_G) the same way.
- **A direct solve or an answer from elsewhere** takes K whole. **A CPU
  iterative solve** takes its lower triangle in the order its
  preconditioner wants (`BuildOrderedLower`): Eigen's AMD on K's pattern
  alone, a byte an entry, which is the order `IncompleteCholesky` would
  have taken from K; K is built lower and moved into that order, PCG runs
  in it, and the factor is Eigen's algorithm step for step on flat arrays
  (`IcFactor`), with no copy of K of its own. Its answers agree with the
  old path's to the solver's tolerance (the same displacements to ten
  digits on a clamped slab, 1148 iterations where it took 1162).
- **A GPU solve assembles no K.** The device's fp32 element matrices are
  written straight into its buffer, and the multigrid's coarse blocks read
  them an element at a time; the host keeps its fp64 element matrices for
  the residual. The residual every answer is held to is then applied
  element by element (`ApplyElements`), threaded. A GPU that gives a case
  up is freed before the CPU's system is built.

Peak bytes over what was resident before the solve, an element: ~5.3 KB on
the CPU and 7-8.4 KB on the GPU, from 30 KB on either; 2.8x faster on the
CPU at 83 k elements and 1.9x on the GPU at 192 k (the table, with the
cases, is at `fem::kCpuStaticSolveBytesPerTet`, `src/core/fem/FemMesher.h`;
`[solve-calibrate]` and `[gpu-solve-calibrate]` print it).
`fem::kStaticSolveBytesPerTet`, the larger, is what a run is estimated at
before it starts ([the mesh estimate](#the-mesh-estimate)); the solve checks
again with the path it takes, and a GPU setup that will not fit leaves the
CPU's to try.

### Stress where materials meet

At a bonded interface the displacement is continuous and the stress is not:
two layers pulled together share a strain, and each carries its own E
times it. A node on the interface belongs to elements of both, so it has
one average per material (domains of equal materials are one); averaging
across them gave a von Mises that was neither material's, which a factor
of safety then read against one yield. Each material keeps its own average
there; the node's `vonMises` and `stress` show the higher of them (the
peak, the plot and the principal and across-layer fields read that), and
`FemResults::factorOfSafety` reads every one against its own material's
yield: the least yield / von Mises over every node and material, with
`fosAt`. That is the static `factor_of_safety` (a body's, a case's, the
top level's) and a buckling result's `yield_factor`; a lower stress in a
weaker material can govern. One material: the same number as yield over
the peak. A result saved before v219 has no stored factor and reads yield
over the peak as it did. `[fem][materials]`: two layers, E 200 and 70 GPa,
pulled along their bond -- the bond's von Mises is the stiff layer's to
1e-6, and the factor the soft layer's own.

Per-part bodies are independent: a part study meshes and solves each body it
references separately, with no contact between them, and `study_results`
reports one entry per body. Only bodies that carry a load or refinement are
meshed; each needs a support ("has loads but no fixed support" is checked
before any meshing, and a rigid motion its supports leave free before any
factorization). A free-free modal study meshes every solid body and holds
none ([free-free modes](#free-free-modes)).

`study_results` for a static study reports `max_von_mises_mpa` and
`max_displacement_mm` (`{value, at, body}`), the per-body breakdown with
each support's `reactions`, and a factor of safety against the material's
yield strength when one is known, flagged when its peak sits on a
support's edge ([a peak on a support's edge](#a-peak-on-a-supports-edge)).
With load cases the top level is the worst over them and `cases` lists each
one's maxima and factor of safety. The
factor travels with a receipt whose basis is *predicted*, and which is
unverifiable when the result is stale or no body has a yield strength.

### Threads

`RunStudy` is `PlanStudy` (main thread: expressions, face resolution,
validation, shape copies) + `MeshPlannedStudy` + `SolvePreparedStudy`
(plain data, safe on a worker). `run_study {async: true}` and the Run button
mesh and solve off the frame as a background job; `mesh_study {async: true}`
meshes only. Each is a job with an id
([studies as jobs](#studies-as-jobs)); a cancel stops a static or modal job
at its next boundary (after the meshing, inside an iterative solve; a
factorization has no interruption points) and drops its answer. One study run at a time. A
finished job stores its result into the document it ran on even if another
tab is active.

### Probing a face

**Stress.** `probe_study` also reports the von Mises stress ON the face
(`fem::FaceStressOf`): `von_mises_max_mpa`, the largest nodal value over the
face's boundary triangles, at `von_mises_max_at_mm`, and
`von_mises_mean_mpa`, the area-weighted mean of the field the triangles
interpolate. A study's global maximum often sits in a sharp re-entrant
corner, where it grows as the mesh is refined -- a property of the mesh, not
the part. The stress a designer wants is at a tooth root, a fillet, a bore's
edge, and a face is where to read it. A requirement holds it with
`study_probe {quantity: von_mises_max | von_mises_mean}`
([measures](../requirements/README.md#measures)). Tests: `[probe]` in
`tests/test_fem_loads.cpp` (a cantilever's clamped face reads `Mc/I`; the
free end reads less than the global peak).

**Motion.** The maxima say how far the worst node moved, somewhere on the part. A
mechanism asks a different question: what did the face that carries
something do? A bearing seat moves its bearing, and the bearing its shaft,
as one body, so `probe_study {id, face, at?}` fits the face's nodes with a
small-displacement rigid motion (`fem::FitFaceMotion`):
`u(p) = translation + rotation × (p − centroid)`, least squares, each node
weighted by the area of the boundary triangles it stands for. It reports the
translation (mm), the rotation vector (radians), and the RMS of what the
fit leaves, which is the face's own distortion. Given `at` (a point in
part coordinates), it carries the motion there: where a rigid thing held by
the face goes.

The pan/tilt head's yoke is the use it was built for
(`generators/pantilt/yoke_loads.py`): the camera is not in the study, so
the lens's deflection is the two bearing bores' translations (the shaft's
line), the ledge's motion carried to the worm's axis (the wheel's turn), and
the lens's lever from the tilt axis.

A study with load cases is probed in one, `case` (its name or index; the
first when omitted). It refuses a stale result (a face named now may not
be the face that was meshed), and modal or topology ones.

**On an assembly study** the mesh is the imprinted fuse, whose faces are
not the parts', so the face is named with its `occurrence`: the part's
face, placed, and the solved mesh's facets that lie on it (all six nodes
within a millionth of the mesh's size of it, and never under 1e-4 mm: the
placement's float rounding). An imprint that split the face is read as one
face again (`fem::FitFaceMotion` and `fem::FaceStressOf` take several mesh
faces). Answers are in world coordinates. An assembly study without
`occurrence`, a part study with one, and a face on no meshed surface are
refused. The tea alarm's strip check reads its bonded strip's free end
this way (`generators/tea_alarm/ta_fem.py`).

**Plastic results.** On a [plastic](#plasticity) result the probe adds the
face's equivalent plastic strain (`plastic_strain_max`, its place, and
`plastic_strain_mean`) and its rigid motion once the load is off
(`residual_translation_mm`, `residual_rotation_rad`): what a span's outer
fibre yielded and how far an end is left turned, where the global peak
sits in a corner.

Tests: `[probe]` in `tests/test_fem.cpp` (a rigid motion recovered
exactly; a cantilever's end face turning by the tip slope, P L² / 2EI).

### Printed layers

A printed part is not isotropic where it breaks. Its stiffness across the
layers is within 10-20 % of along them (Bambu PLA Basic's datasheet: 2.16
against 2.68 GPa), but its strength is not: Prusament PLA's datasheet gives
an interlayer adhesion of 17 ± 3 MPa against a tensile yield of 51 printed
flat. So the study stays isotropic and the allowables carry the direction.

- **The tensor is kept.** A static result keeps each node's whole stress
  (`FemResults::stress`, Voigt order, float like every field; v172), not
  just its von Mises. Everything below is read from it, after the solve.
- **The largest principal stress.** `study_results` reports
  `max_principal_mpa` {value, at, body} and `probe_study` `principal_max_mpa`
  (at, mean): the largest TENSILE principal stress, which a brittle material
  breaks on. Von Mises is symmetric in tension and compression, so it reads
  a beam's compressed side as hard as its stretched one; it stays the yield
  check (`factor_of_safety`).
- **The stress across the layers.** `layer_normal` [x, y, z] on
  `study_results` or `probe_study` is the build direction in the part's
  frame. They add the largest normal stress on the layer planes, `n·σ·n`
  (`max_across_layers_mpa`, `across_layers_max_mpa`), and `study_results`
  `interlayer_factor_of_safety` against the material's `interlayerMPa`
  (pla 17, petg 18 MPa, both Prusament's datasheets; describe's `materials`
  lists every material's numbers). The direction is a question, not a
  stored field: the stress does not depend on how the part was printed, only
  which allowable applies does, so one solve answers every orientation.
  Refused on a non-static study, an assembly study (its parts are each
  printed their own way), a study whose bodies have no interlayer strength,
  and a result saved before v172.

`generators/hook/` is the use it was built for: one solve of a wall hook,
read for a flat print and an upright one, each with a predicted breaking
load to test on a luggage scale. Tests: `[stress]` in `tests/test_fem.cpp`
(known tensors; a cantilever's top fibre reads `Mc/I` in tension along the
beam and nothing across it, its bottom no tension), the round trip in
`tests/test_study_inputs.cpp`, the RPCs and their refusals in
`tests/fem_smoke.py`.

**A printed pin.** `generators/_lib.py`'s `pin_strength(d, part, face,
load_n, direction, seat, layer_normal, region=…)` is the hook's pattern for
a pin: one static study of the pin's part as printed, held at its seat and
loaded on its face (each optionally a [region](#loads-on-part-of-a-face)),
read with `layer_normal`; it returns `interlayer_factor_of_safety` and the
stresses for a receipt, and a factor under 2, across the layers or
against the yield, stops the run. The Strandbeest's crank pins, handle,
joint pins and frame pivots (under its legs' statics), the clock's barrel
arbor and the engine's wrist pin state theirs in their receipts.


### Strain

A part that is meant to bend (a snap hook, a flexure clip) is deflection
controlled: the catch sets how far it bends, and what breaks it is the
strain at its root, not a load. So a static result reads strain beside
stress.

- **Where it comes from.** The stored stress through the body's isotropic
  compliance, `ε = ((1 + ν) σ − ν tr(σ) I) / E`
  (`fem::MaxPrincipalStrain`, `NormalStrain`). That is exact for a linear
  solve of one material, needs nothing saved that was not saved already,
  and so reads every result since v172. Strain and stress share their
  principal axes, so the largest principal strain lies along the largest
  principal stress.
- **What is reported**, in percent. `study_results`:
  `max_principal_strain_pct` {value, at, body} and per body, the largest
  TENSILE principal strain; with `layer_normal`,
  `max_across_layers_strain_pct`, the strain along the build direction.
  `probe_study`: `principal_strain_max_pct`, `_max_at_mm` and `_mean_pct`
  on the face, and with `layer_normal` the `across_layers_strain_*` three.
- **What it is judged against.** A material's `yield_strain_pct` with
  `yield_strain_source` (describe's `materials`): PLA 2.9 and PETG 5.1,
  Prusament's datasheets, elongation at yield printed flat. It is not
  yield / E (PLA: 2.1 %), because a polymer's curve bends over before it
  yields. A material without one (a metal, TPU) lists neither key. These
  are datasheet numbers; no printed coupon has confirmed them here.
- **What a linear study can say with it.** At a given deflection the strain
  depends on the geometry alone, so a study loaded where the catch is and
  scaled to the undercut gives the root strain whatever the modulus is.
  The FORCE at that deflection is read at the initial modulus, so near
  yield it is an upper bound.
- **Where there is none.** A plastic result (its stress is no longer its
  strain through E; `plastic_strain_max` is the strain past yield), a
  large-deformation result, a mesh that joins several materials (the stress
  kept where they meet does not say which one it is in,
  [above](#stress-where-materials-meet)) and a result without its tensor.
  `study_results` then leaves the fields out and `probe_study` says why in
  `strain_unavailable`; a requirement on the strain is refused with that
  reason. In a heated study the strain is the mechanical one: the thermal
  expansion is not in the stress, so it is not in this either.

A requirement holds it: `study_probe` with `quantity: principal_strain_max`
([requirements](../requirements/README.md#measures)). Tests:
`[stress]` in `tests/test_fem.cpp` (known tensors against the compliance by
hand; a cantilever's top fibre reads `Mc/(EI)` and its bottom the Poisson
widening), the RPCs and a requirement held at its bound in
`tests/fem_smoke.py`.

## Reference cases

The solvers are run against published benchmarks and closed forms, each a
directory of `tests/fem_reference/`: `case.py` builds the part and the
study through the RPC (so a case tests the pipeline a user drives, mesher
and supports included) and `expected.json` holds, per quantity, its `kind`
(`theory` or `benchmark`), its `source` (document, test, section), the
`value` and `unit`, a relative `tolerance` (or, for a rate, a `minimum`)
and the written `reason` for it: the mesh it was judged at and what the
element can and cannot resolve. A target in another unit system than the
library's material is a `scale` with its `scale_reason` (FV32's density).

- A reference is a published value, never a number from running another
  solver. CalculiX runs the same study where a case asks
  (`"calculix": true`, or `"only"` for a contact and a plastic study,
  which solve nowhere else) and is held to the same tolerance: a
  cross-check reported beside the reference. Where CalculiX's element is
  not the one the closed form is exact for (a beam study's B32R, a
  brick expansion, against a Timoshenko beam exact at its nodes), a
  quantity states its own `calculix_tolerance` with its
  `calculix_reason`; one CalculiX does not answer is `"calculix": false`
  with its reason (shown n/a), and a miss with a known cause there is a
  `calculix_known_failure` ([a beam study on
  CalculiX](#a-beam-study-on-calculix)).
- **A value is accepted once it has met its reference, and may not move
  after that.** `accepted.json` beside each `expected.json` holds the last
  blessed run of each solver: every quantity at full precision, the mesh of
  each study (nodes, elements), the solver it named, and ccx's version. A
  tolerance is what the physics allows (0.5-8 %); a value that stays inside
  it and moves by more than its solver's own noise fails the run as `DRIFT`,
  naming the quantity, both values and whether the mesh moved with it (the
  mesher is then the cause). The noise is 2.5e-7 on a direct factor (two
  runs agree to 5e-14, and a result keeps its fields in single precision,
  where a value at a rounding boundary moves by 1.2e-7),
  1e-5 on an iterative solve (its stopping residual, carried into a
  stress), 2e-5 on CalculiX (it prints six or seven digits). Known failures
  are frozen too. A run on another solver, or another ccx, than the
  accepted one fails and says to bless after the change; without ccx its
  column is not compared. A quantity that measures wider would state its
  own `drift` (`calculix_drift`) with a `drift_reason`; none does.
  `fem_reference.py bless [--case ID]` prints old -> new for what moved and
  writes it, leaving what did not as it was, and with every case writes the
  page; it refuses while a quantity misses its tolerance, a known failure
  passes or ccx is not found. The commit that blesses says why the numbers moved.
- A tolerance is never widened to pass. A miss with a known cause is a
  `known_failure`, which stays on the page; a known failure that starts
  passing fails the run until its entry is removed.
- `lame_rate` is the convergence-rate case: Lame's cylinder at 4, 2 and
  1 mm, its error falling every halving at a rate of at least 1.5. Lame
  rather than a cantilever, because a beam theory is not the solid's exact
  answer (the clamp's Poisson hold is in one and not the other), so a
  cantilever's error against it stops falling at the modelling error and
  its rate means nothing. `lame_tpu` asks the near-incompressible question
  at nu 0.48. With `LOBOLE_TEST_PLANT_GAUSS_WEIGHT` set the static solve
  weighs one of a tet10's four Gauss points 1.25 times, and
  `fem_reference.py run --planted` passes only when every case that says
  `"planted": "fails"` (those two, LE10 and LE11) fails under it.
- MacNeal and Harder's straight beam and thick-walled cylinder
  (`mh_beam`, `mh_cylinder`) prescribe their own constants (E 1.0e7 and
  nu 0.30; E 1000 and nu up to 0.4999) in units of their own, so the
  study states its material
  ([a study states its own material](#a-study-states-its-own-material))
  and the case's lengths are read as mm and its E as MPa: the answers are
  the paper's numbers. The beam's twist is a known failure: the solid
  converges to Saint-Venant's torsion, 6 % over the published value.
- NAFEMS's linear elastic set: LE1 and FV32 beside LE2 (its membrane load
  case), LE3, LE5, LE6 and LE7 as shells, LE10 with its line support as a
  band one element high, and LE11, whose temperature is a
  [`field_c`](#the-thermal-load-on-a-static-study). The TNSB is not free to
  read, so each case's geometry, constants, supports and target were
  checked against published restatements of it (the Abaqus Benchmarks
  Guide 4.2 for all seven, the HOOPS Solve benchmark report for all but
  LE7, Altair's OptiStruct verification problem 0020 for LE2's membrane
  load case) and, where one exists, against the closed form it came from:
  LE2's 60 MPa is p R / t, LE6's 0.802 MPa Morley's 0.0191 q L², which also
  says its pressure is 0.7 kPa where one restatement prints 7.0, and LE7's
  25.86 MPa the thin shell's 25.854. LE7 is a benchmark of axisymmetric
  shell elements whose pressure acts on the mid-surface, so it is solved as
  a shell: as a solid, the pressure on the inner face of a wall 1/40 of the
  radius thick carries 2.5 % less along the axis.
- `free_beam` is a steel beam with no support (`free: true`): its six rigid
  modes labelled and its first bending frequency against the free-free
  beam's closed form ([free-free modes](#free-free-modes)); in-house only,
  CalculiX not being given a solid's modal study. `bearing_lug` is the pin test's
  lug clamped and pulled by a bearing load on its bore: the radial stress
  where it is pushed straight against the cosine pressure's peak `(4/pi) F
  / (d t)` and the clamp's reaction against the force, in-house and on
  CalculiX, which takes the bearing load as its nodal forces
  ([bearing loads](#bearing-loads)).

`tools/fem_reference.py run` runs every case on one headless instance and
`--write-page` writes [the page](reference-cases.md): per case the source,
the target, what each solver got, the error, the tolerance and its reason,
the known failures and what was left out. It is committed, and the suite's
`--check-page` fails when the committed page differs from its run (the
CalculiX column is compared only where ccx is found). The suite has a
ctest configuration of its own, outside the headless suite:
`tools/ctest -C fem_reference -L fem_reference` (`fem_reference` and
`fem_reference_planted`); `tools/merge-branch.sh --full` runs it when a
merge touches the FEM code, the material library, the simulation RPC or
the cases, and `--release` always. `fem_reference.py check`
(`fem_reference_table`, in the headless suite, seconds) checks every
`expected.json`, and that the procedure table in
`src/core/fem/FemReferenceCases.h` names exactly the cases that say they
verify it, and that every `accepted.json` holds a value inside its
tolerance; `fem_reference_selftest` judges the accepted runs with one
quantity moved by twice its noise, another mesh, another solver and a miss,
and fails unless each is reported: a study's receipt carries `verified_by` {`procedure`, `cases`,
`page`} from it (`static tet10: le1, le10, le11, kirsch, lame_rate, lame_tpu, bar,
cantilever, mh_beam, mh_cylinder, bearing_lug`), so an answer says what it rests on. `sample_study` reads the
fields at a point, which is where a benchmark's target is read.

## CalculiX

A static study can be solved on CalculiX (`ccx`) instead of in-house:
`set_study {solver: calculix}`, or the panel's **Solver** combo. It is the
same study -- the same Netgen mesh, loads, supports and materials, the same
results and checks -- answered by a second, independent program. The code is
`src/core/fem/Calculix.{h,cpp}`. A [buckling](#buckling) study solves there
too, as its cross-check, and a static study solved past linear -- large
deformation, snap-through -- solves only there
([nonlinear static](#nonlinear-static)), as does a study with a
[contact](#contact) and one past yield ([plasticity](#plasticity)). A
[thermal](#thermal) study is solved in-house with CalculiX's `*HEAT
TRANSFER` as its cross-check, as buckling is, and a thermal load reaches
every CalculiX path as `*EXPANSION` and `*TEMPERATURE`.

### The solver choice

A study's `solver` is `auto`, `in_house` or `calculix` (`fem::Solver`;
absent from the file when `auto`, v204). `auto` and `in_house` solve every
linear analysis in-house; a [nonlinear](#nonlinear-static) study, or one
with a [contact](#contact), on `auto` solves on CalculiX
(`fem::EffectiveSolver`), and on `in_house` is refused. `calculix` solves a **static** (a [beam study](#a-beam-study-on-calculix) too), **buckling** or **thermal** study, and a
shell model's modes ([a shell study on CalculiX](#a-shell-study-on-calculix)):
on a topology study it is refused (`fem::SolverRefusal`) by
`set_study`, by the panel, by the file reader and by the run, and on a
solid's modal study by the run, never quietly solved in-house. That run
refuses it before looking for a ccx (`CalculixRunFor`), so a solid's modes
are never answered with how to install a program that would not be given
them. The panel's **Solver** combo is shown where CalculiX can solve the
study (a modal one only in a shell model) or where the study is set to it
already: a switch to modal keeps a study's CalculiX, and Run refuses it in
the window (`sim/calculix_is_chosen_and_refused_visibly`). The
serialized study carries the key, so the input hash moves with it only when it
is not `auto`: every result saved before keeps its hash.

### Finding ccx

`fem::FindCalculix` looks, in order:

1. the `calculix_path` setting (Preferences > Simulation, which shows the
   version found);
2. `LOBOLE_CCX`;
3. a `ccx` shipped beside the app (`<prefix>/lib/lobole/ccx`, or `ccx.exe`
   beside `lobole.exe`). The GUI AppImage (`usr/lib/lobole/ccx`, Ubuntu's
   2.21) and the Flatpak (`/app/lib/lobole/ccx`, 2.23 built in it) carry
   one there; the `.deb`, the AUR package and Nix leave it to the
   distribution, and on Windows the user installs it
   ([packaging](../packaging/README.md#the-bundled-calculix));
4. `ccx` on PATH.

It runs `ccx -v` once per path, size and modification time, reads "This is
Version 2.NN", and refuses anything older than 2.21, the oldest version the
suites run (Ubuntu 24.04's; the Nix shell has 2.23). A path the setting or
`LOBOLE_CCX` names is the one asked for: when it is not a ccx it is refused by
name, never passed over for the next. `ping`'s `features.calculix` is `{path,
version}` of the ccx a study would run now, or null. With none, `run_study`
is refused before anything starts, in one sentence naming every way to get
one: `sudo apt install calculix-ccx`, Nix's `calculix-ccx`, the dhondt.de
Windows zip, or the setting. Opening a project and reading a saved CalculiX
result never need ccx; a run whose inputs match a stored result is answered
from it, as any run is.

### The deck

The bridge reuses everything up to the solve, so a load means exactly what it
means in-house: `PlanStudy` on the main thread, `MeshPlannedStudy` on the
worker, and the `StudyJobBody` it makes. `fem::WriteDeck` writes, per body
and load case:

| ours | `.inp` |
|---|---|
| nodes (mm), tet10 | `*NODE`; `*ELEMENT, TYPE=C3D10`, one ELSET per `tetDomain` (an assembly's bonded members). The node order is ours; a tet Netgen orients negatively has its corners 1 and 2 swapped, with their midsides |
| material per domain | `*MATERIAL` / `*ELASTIC` (MPa) / `*DENSITY` (t/mm³) / `*SOLID SECTION` |
| force, pressure, torque, remote load, bearing load, region, gravity | the nodal forces the in-house solve applies (`fem::NodalForces`: the same Gauss rules), as `*CLOAD`; every load kind and `region` maps identically |
| fixed (and a rigid participant's clamp) | `*BOUNDARY n, 1, 3` |
| pin: a node held radially in its own frame | the pin's nodes in a cylindrical `*TRANSFORM` about its axis, the held directions as `*BOUNDARY` in it, and those nodes' loads given in it |
| a pin's face held along its axis, and `fix_rotation` (each a `fem::Tie`, `sum c_i u_i = 0`) | up to three terms one `*EQUATION`; a longer tie a chain of them through nodes of the deck's own (no element's) holding its running sums, `c_i u_i + s_(i-1) - s_i = 0` with the first and last sums zero, each eliminating its own `u_i`. One equation over a pin's every node made ccx couple each of its nodes' elements to all the others: a snap-through arch on two pins took 1059 s, against 217 s as a chain |
| output | `*NODE PRINT, GLOBAL=YES` U to the `.dat`, and `*NODE FILE` U to the `.frd` for a person to look at |

A pin pushes and never pulls, so which of its facets it holds is found by the
in-house iteration (`SolveWithPins`) on the same loads, and that contact set is
held in the deck (`fem::StaticSupportsOf`). A node on two pins' faces is
refused: one node has one frame. `export_study_inp {id, path, body?, case?}`
writes the deck a study would run, meshing it there and needing no ccx (one
deck per body and per load case; `NotInBatch`).

### Running it

- **The job** is the study's own (`StartSimStudyRun`, or the synchronous
  `run_study`): the worker meshes, then for each body and case writes the deck
  and runs `ccx -i job` through `proc::PipedChild` with its working directory
  set (`proc::ChildOptions`).
- **The run directory** is `$XDG_CACHE_HOME/lobole/calculix/<pid>-<n>/`, never
  inside the project. It is removed when the run succeeds or is cancelled,
  and kept and named in the refusal when it fails. A run sweeps the
  directories of processes that are no longer running, on Windows as on
  Linux.
- **Threads.** `OMP_NUM_THREADS`, `CCX_NPROC_STIFFNESS` and
  `CCX_NPROC_RESULTS` are the machine's worker count;
  `CCX_NPROC_EQUATION_SOLVER` is 1. SPOOLES's multithreaded factorisation
  races: Ubuntu's ccx 2.21, the one the AppImage carries, answered a
  1572-node bar wrongly about once in a hundred runs on a contended machine
  (up to 70 % of its largest displacement off, which the residual rule
  refused as `|K u - f| / |f| = 0.007`), and never with the solver on one
  thread. The nixpkgs ccx factors on one core whatever it is told.
- **Cancel.** `cancel_study`, or the starting connection closing, kills the
  process within 20 ms; its directory goes with it. On Windows too: the
  child is a `CreateProcessW` process that is polled, not waited for
  ([packaging](../packaging/README.md#windows)).
- **Deadline.** `run_study {timeout_s}` kills ccx past it and refuses the run,
  naming the limit. It is refused on an in-house study. Without it a run goes
  until it is done or cancelled.
- **Memory.** SPOOLES factorises in core, and an out-of-memory host takes the
  agent with it, so a run whose estimate exceeds the memory the instance
  has ([its cgroup's, under one](#the-mesh-estimate)) is refused
  before ccx starts, naming both numbers. `study_status` reports
  `memory_estimate_bytes` once the mesh is made. The estimate
  (`fem::CalculixStaticMemoryEstimate`) is 55 MB + 166 B × DOF^1.3: a
  direct factor of a 3D mesh fills in faster than the DOF count grows. It was
  fitted to ccx 2.23's peak resident memory on a 10 × 10 × 200 steel column
  meshed by our pipeline (the hidden `[calculix-calibrate]` case prints
  them), and bounds every run from above:

  | mesh | DOF | ccx peak | estimate | ccx time |
  |---|---|---|---|---|
  | 5 mm | 5 658 | 57 MB | 68 MB | 0.2 s |
  | 3.5 mm | 16 029 | 62 MB | 104 MB | 0.6 s |
  | 2.5 mm | 30 321 | 116 MB | 166 MB | 1.3 s |
  | 1.8 mm | 65 577 | 272 MB | 358 MB | 2.6 s |
  | 1.4 mm | 196 821 | 1.18 GB | 1.32 GB | 15.7 s |
  | 1.2 mm | 240 717 | 1.48 GB | 1.70 GB | 20.0 s |
- **Errors.** A ccx that writes an `*ERROR` line, or exits non-zero, is
  refused with its first `*ERROR` line verbatim (else its last output) and the
  run directory.

### Reading the answer back

Only U is read, from the `.dat`: ccx prints it with seven significant digits
(`E13.6`; the `.frd` has six). `SolveCases` takes it as a given answer
(`SolveOptions::given`) and holds it to the in-house rule against our own
assembled K -- same element, same Gauss rule, the supports in the same frames:
`‖Ku − f‖ ≤ 1e-6 ‖f‖`, plus the floor the printed precision puts under an
exact answer, `‖|K| |u|‖ · 5e-7 / ‖f‖`. That floor is wide: seven digits
are rounding noise of high frequency, which K amplifies, and an exact answer
printed so leaves `‖Ku − f‖ / ‖f‖` of 1e-4 to 1 (measured below), so the norm
alone could not tell a wrong deck from rounding. The check that can is the
**energy balance**, `|u · (Ku − f)| ≤ 1e-6 |u · f|` plus `4 (p |u| · |f| +
p² Σ K_ii u_i²)` over `|u · f|`, p = 5e-7: rounding δ moves it by `δ · f +
δ · K δ`, first order in the precision plus a second-order term (a sum of
independent roundings, whose cross terms average out, so its size is the
diagonal's), and a deck
that differs from the study moves it first order in the difference. The
second-order term is what a soft part shows: a 0.5 mm bent sheet stores
little energy for how stiff its elements are, and the exact in-house answer
rounded to ccx's seven digits read 8e-6 against the first-order floor of
2e-6 alone -- which is how the tea alarm's clip was refused on CalculiX,
whose answer was right (its energy residual 4.2e-5 is inside the floor
now, and its tip moves the in-house 3.083 mm). The same rounding is in the
stress recomputed from U: on that bent sheet the peak von Mises from ccx's
U reads 4.6e-4 off the in-house one, where a chunky part agrees to 1e-6. A deck whose material is 0.1 % stiffer than the
study's is still refused by it (`[calculix]`). A direction the study holds that the answer
moves is refused too. Then stresses, reactions, the support-edge flag,
the largest principal stress, printed layers and probes are computed by the
code an in-house answer goes through. A deck that differs from the study (a
load lost, a wrong frame, a material swapped) fails this check rather than
reading as an answer.

### Results and receipts

- `study_results` names `solver` ("calculix 2.23"; the result saves it, so a
  reopened one still says so), and `calculix` {`residual`, `residual_floor`,
  `energy_residual`} for a run this session made.
- A CalculiX answer is a **second, independent answer, not a stronger one.**
  Its factor of safety's receipt keeps basis `predicted`, with oracle
  `calculix/static` and the version. When the session holds an in-house result
  of the same study (its input hash with `solver: auto`), `study_results` adds
  `in_house_agreement` {`max_displacement_rel`, `max_von_mises_rel`}: reported
  beside the answer, never folded into the claim. It is a same-mesh
  comparison: under `converge` each run refines until its peak settles or
  its time runs out, so a slower ccx can stop a step earlier, and two runs
  that ended on different meshes report `not_compared` with both node
  counts rather than a difference that is the mesh's.

**Measured** (`[calculix]`, the nixpkgs ccx 2.23, each study meshed once and
solved both ways):

| study | nodes | peak displacement, rel. diff. | peak von Mises, rel. diff. | ‖Ku − f‖/‖f‖ | energy |
|---|---|---|---|---|---|
| column, clamped, pushed sideways and weighed | 10 204 | 2.6e-7 | 2.0e-7 | 1.2 | 1.1e-6 |
| lug on a pin held from turning (a tie) | 8 316 | 6.8e-11 | 2.9e-7 | 1.9e-3 | 8.0e-9 |
| lever on two free pins | 8 316 | 2.3e-7 | 1.8e-6 | 4.0e-3 | 2.9e-8 |
| shaft under a torque and a remote load | 5 835 | 1.4e-8 | 2.3e-7 | 1.3e-3 | 2.9e-9 |
| a pull on part of a face (`region`) | 5 947 | 2.8e-7 | 2.2e-8 | 2.6e-3 | 9.6e-9 |
| steel bonded to aluminium (assembly) | 2 353 | 1.1e-7 | 4.1e-8 | 8.1e-5 | 5.5e-9 |
| a hand-made mesh, no Netgen | 525 | 5.7e-8 | 2.1e-7 | 4.0e-3 | 1.1e-8 |

The agreement is the precision ccx prints at; the column's norm residual
exceeds `‖f‖` because its load (100 N sideways and its weight) is small
against the internal forces the rounding disturbs.

Tests: `tests/test_fem_calculix.cpp` (`[calculix]`): the same-mesh agreement
above; a hand-made mesh with no Netgen (which runs on every CI image);
refusals with a stand-in ccx (a shell script) -- none found, its `*ERROR`
line and kept directory, `timeout_s`, cancel leaving no process and no
directory, the memory estimate, an answer that does not solve our K; the
`.dat` reader; the result's `solver` round trip. `tests/calculix_static_smoke.py`
drives it over the RPCs alone, gated on `ping`'s `features.calculix`, and runs
ccx on the exported deck; `refused_calls_smoke` holds the refusals to
changing nothing.

## Nonlinear static

A part that bends a long way, or a curved wall loaded across its curve, is
not answered by a linear study: the first stiffens or softens as it moves,
and the second snaps through below its linear buckling factor, which linear
buckling cannot see. A static study takes `nonlinear` (`fem::Nonlinear`,
`src/core/fem/FemStudy.h`) and is then solved on [CalculiX](#calculix)
(`fem::NonlinearOnCalculix`, `src/core/fem/Calculix.cpp`); `auto` picks it
and `in_house` is refused, since the in-house solver is linear.

`set_study {nonlinear: {large_deformation?, plasticity?, increments?,
snap_through?, imperfection_mm?, deflection_limit_mm?}}` (null for linear;
[plasticity](#plasticity) has its own section); the panel has **Large
deformation**, **Plasticity** and **Snap-through (peak load)** checkboxes
under **Converge peak**. Refused, by `set_study`, the panel, the file reader
and the run (`fem::NonlinearRefusal`): without `large_deformation: true` or
`plasticity: true` (or a contact), on any analysis but static, with `solver: in_house`, with load cases (a nonlinear
answer is not a sum of cases, and a snap-through run scales one load set),
an unknown key, `increments` under 1, a seed or limit without
`snap_through`, a negative seed, a limit that is not positive, and
`converge: always` on a snap-through run.

### Large deformation

`*STEP, NLGEOM` and `*STATIC`, the load stepped up from 0 to the study's,
the step's largest increment its load over `increments` (default 10;
`fem::kNonlinearIncrements`). Each increment is solved on the part as it has
deformed. The loads (`WriteDeck` with `DeckNonlinear`):

- a **force**, a **bearing** load and **gravity** keep their direction
  (dead loads): the nodal forces the in-house solve applies, as `*CLOAD`,
  scaled by the step (a bearing load's are the undeformed bore's:
  [bearing loads](#bearing-loads));
- a **pressure** follows its face as it turns: `*DLOAD P<n>` on each
  loaded facet's tet face (a boundary tri6 maps to the face S1-S4 of the
  tet that has its corners, in the order the deck writes them);
- a **torque** or **remote** load is a reference node at its axis origin or
  point carrying the force and moment its in-house traction sums to (so
  the two are statically the same), spread over its face by
  `*COUPLING`/`*DISTRIBUTING`;
- a **pin** is held where the in-house solve of the same load presses on
  it, as a [buckling](#buckling) study holds it, and the notes say so.

The answer's stress is the Cauchy stress of the deformed part
(`fem::LargeDeformationFields`): the Green-Lagrange strain from U through
the St Venant-Kirchhoff law ccx's linear elastic material is under NLGEOM,
pushed forward, averaged to the nodes as the linear recovery is. The factor
of safety is yield over its peak, with the receipt saying it was a
large-deformation solve.

A run that stops converging before its load (ccx's "increment size smaller
than minimum", or "solution seems to diverge") is **refused** with the
fraction of the load it reached, ccx's words, and the hint that the part
may lose its stiffness there (a snap-through run reports that peak) or the
load steps too far; nothing is stored. A converged increment that **jumps**
to another branch -- far more compliant than the increment before and the
one after, kSnapJumpRatio (4) times each -- is a snap on the way: the run
goes on to its load, and the result carries `snapped` {from_factor,
to_factor} and a warning that the fields are of the branch it landed on.

### Snap-through

`snap_through: true` asks for the load factor the part stops carrying more
at. The run:

1. solves the study's load linearly and its first [buckling](#buckling)
   mode in-house (the buckling memory estimate refuses one that will not
   fit), and refuses a load that buckles nothing, which has no mode to seed;
2. seeds the shape with that mode scaled to `imperfection_mm`, by default
   a tenth of the wall the mode bends (`wall_mm`, measured as the knockdown
   measures it; a thousandth of the part's size where none is measured). A
   stated 0 is the perfect shape;
3. steps every load up together, under load control, to a cap of twice the
   linear factor, stopping at the first of:
   - **limit_point**: the solve stops converging where the part's
     stiffness has run out (the last increment's compliance at least four
     times the first's -- otherwise it is refused as non-convergence). The
     peak lies between the last converged factor and that plus the
     smallest increment ccx tried (1e-5 of the cap at the least);
   - **snap**: a converged increment jumped to another branch, as above;
   - **deflection_limit**: the motion passed `deflection_limit_mm`, by
     default a tenth of the part's bounding-box diagonal. An elastic column
     does not peak -- its load rises slowly past the Euler load on the
     elastica -- so for a stable path this is the answer: the factor at
     which the part has moved that far, interpolated.
4. A snap or a deflection limit is bracketed again: the run repeats with
   that increment cut in ten and goes on past it to the cap, so a candidate
   the finer increments do not bear out lets the run continue (at most four
   ccx runs). The cap reached with none of these is `peak_at: none` with the
   reason.

ccx 2.23 has **no arc-length method**: `*STATIC, RIKS` is read as a plain
`*STATIC` with "parameter not recognized", so the path past a peak is not
followed. Load control past a limit point either stops converging (the
limit point) or converges on the far branch in one increment (the snap,
which is why the jump test exists: a shallow arch at eps 3 jumped its crown
from 1.7 to 6.5 mm in one increment, past its limit, and converged).

The result's `nonlinear` per body: `linear_factor`, `imperfection_mm`,
`deflection_limit_mm`, `max_factor`, `peak_at`, `peak_factor`,
`peak_bracket`, and `first_yield_factor` (the factor the peak von Mises
first reaches yield at on the path, each increment's Cauchy stress against
the weakest material at the node). The study's `factor_of_safety` is the
governing factor, the peak or the first yield when that comes first, and
its receipt claims "peak load factor >= 1", oracle `calculix/nonlinear`,
basis `predicted`. Its fields are of the increment at the peak.

`converge` (a peak that has settled): a large-deformation study refines
round its stress peak as a static one does, a ccx run a step. A
snap-through run's answer is a load factor, which refining round a stress
peak does not settle: `auto` reports it not checked with that reason, and
`always` is refused.

### The run

- **Progress.** The watcher reads the `.sta` every 200 ms; the load reached
  over the load the run goes to is `study_status`'s `load_fraction` and
  the job's bar.
- **Increments.** Each increment's U and the supports' RF are read from
  the `.dat` as ccx writes them (it flushes per increment), a whole block
  at a time; a run is stopped (killed) as soon as an event says it has
  what it needs.
- **Equilibrium.** ccx's residual criterion is tightened from its 0.5 % of
  the mean force to `kNonlinearResidual` (1e-6: on a shallow arch to its
  snap that took 98 Newton iterations where the default took 103). At the
  factor reported the supports' total reaction is checked against the load
  applied there -- the dead loads scaled, a pressure integrated on the
  deformed faces, each reference node's force: `equilibrium` {residual_criterion,
  imbalance, tolerance}, the imbalance over the load carried. Past
  `kNonlinearBalance` (1e-3) the answer is refused as a deck that differs
  from its study. Measured imbalances are 1e-9 to 1e-8.
- **Memory.** Refused as a static run is, before ccx starts, naming both
  numbers (`fem::CalculixNonlinearMemoryEstimate`): a tenth over the static
  estimate. Measured on the 10 x 10 x 200 column's large-deformation deck
  (a 2 kN sideways pull, ten increments; the hidden
  `[calculix-nl-calibrate]` case), the nonlinear peak is 1.02-1.10 times
  the linear one, which the static estimate bounds by as little as 7 %:

  | mesh | DOF | ccx peak | estimate | ccx time |
  |---|---|---|---|---|
  | 5 mm | 5 658 | 58 MB | 74 MB | 4.1 s |
  | 3.5 mm | 16 029 | 68 MB | 114 MB | 16.8 s |
  | 2.5 mm | 30 321 | 124 MB | 183 MB | 40 s |
  | 1.8 mm | 65 577 | 290 MB | 394 MB | 109 s |
  | 1.4 mm | 196 821 | 1.24 GB | 1.45 GB | 667 s |
  | 1.2 mm | 240 717 | 1.55 GB | 1.87 GB | 921 s |

  Time is what grows: ten increments of a few Newton iterations each, a
  SPOOLES factor every iteration on one core, cost 20 to 46 times the
  linear run's.
- `export_study_inp` writes a large-deformation study's deck; a
  snap-through one's is refused, since its seed and cap are found when it
  runs.

A tet whose curved midside nodes turn its Jacobian negative (Netgen's
sliver with all four corners on a cylinder's surface, seen on a 12 mm shaft
at 3 mm) is refused by ccx, linear or not ("nonpositive jacobian"), where
the in-house solver integrates |det J| and does not notice; another mesh
size meshes it without one.

### Measured

`tests/test_fem_calculix.cpp` (`[nonlinear]`, ccx 2.23):

| case | answer | closed form |
|---|---|---|
| the elastica: a 5 x 5 x 100 steel cantilever, a dead tip load at PL²/EI = 1, 2.5 mm, 1 911 nodes, 10 increments, 5 s | tip 0.30089 L along the load, 0.05619 L back | Bisshopp-Drucker 0.30172 (-0.27 %), 0.05643 (-0.44 %); linear 1/3 |
| a shallow circular arch between pins, 200 x 4 x 4 mm, eps 4 (rise 4.475), a uniform pressure on its crown, 4 mm, 7 484 nodes, 146 s (`[slow]`) | limit point at 0.49443 [0.49443, 0.49449] | shallow-arch theory's 0.49471 (-0.06 %); linear buckling 1.0832 |
| a 10 x 10 x 200 column, 1 kN, seeded 1 mm, 5 mm, 1 911 nodes, 15 s (`[slow]`) | deflection limit (20 mm) at 10.328, 4.48 % below | linear 10.812; Southwell's 1 - a/delta: 5 % |
| the same, seeded 0.1 mm, 20 s | 10.789, 0.21 % below | 0.5 % |
| a PETG arch latch over the RPCs (`generators/tea_alarm`), 60 between pins, 1.2 x 1.2, eps 4, at 0.9 mm | limit point at 0.9985 of the closed form's load (-0.15 %); no yield on the way; at eps 1.5 no limit point, the run ends at its deflection limit | shallow-arch theory, as below |
| a shaft under a torque, a remote load and a pressure, a thousandth of a working load, 3 854 nodes | 9.5e-5 of the peak motion from the linear in-house answer; von Mises 5e-6 | the linear answer |

The arch's closed form is Timoshenko and Gere's (sec. 7.6) for a sinusoidal
pin-ended arch, its first harmonic: a circle of rise e is the sine of rise
32e/pi³, a uniform load q its harmonic 4q/pi, and with r = h/sqrt(12) and
eps = e1/r the limit is at xi² = (eps² - 4)/3, symmetric below
eps = sqrt(22). The arch's linear stiffness is 4.5 % under that theory's
(the pins' bearing compliance, measured at 8 mm wide), so a closer match
than that is partly luck; the test holds it to 5 %. The arch snaps at 46 %
of its linear buckling factor.

Tests: those, plus the refusals (each `NonlinearRefusal` case; a run with a
stand-in ccx that converges 40 % of the load and stops, refused with that
fraction and nothing stored), the result's round trip, and the memory
calibration (hidden, `[calculix-nl-calibrate]`); `tests/nonlinear_smoke.py`
over the RPCs (a column's large-deformation deck and run with its progress,
then its snap-through peak below the linear factor and its receipt);
`refused_calls_smoke` (in-house, an unknown key, no large_deformation,
modal, load cases, converge always on a snap, a run that stops converging).

## Contact

A part that rests on something -- a block on a floor, a ball on a plate --
is held only where it presses: rock it and one edge comes away. A `fixed`
support glues the face and holds it in tension; a contact holds it the way
the floor does, pushing and never pulling, with friction or without. A
contact is nonlinear by nature (which part of the face carries the load
depends on the load), so a study with one solves on [CalculiX](#calculix)
only, through the [nonlinear](#nonlinear-static) path: `auto` picks it,
`in_house` is refused. The code is `src/core/fem/Calculix.cpp` (the deck
and the run), `FemStudy.cpp` (the part study's ground, the mesh) and
`AssemblyStudy.cpp` (the pairs on an assembly).

### Two kinds

- **A contact support** (`LoadType::Contact`; `add_load {type: contact,
  friction?}`, the panel's **Contact** tool, an assembly row's **Rest on
  it**). It is a support: it holds the part, its row in `reactions` is what
  it carried.
  - On a part study, or on a face of the meshed occurrence of an assembly
    study, the face rests on **the ground**: the plane a flat face lies on.
    A curved face is refused, naming the assembly route. The ground is a
    box on the face's outer side (`fem::GroundUnder`), reaching past the
    face by a quarter of its larger side on every side and as deep, meshed
    at that size, every node fixed: it is rigid, so its mesh has only to
    hold the plane, which any mesh of a flat face does.
  - On an assembly study with `contact_with` a rigid participant, the
    meshed occurrence rests **on that occurrence**, where their faces face
    each other. Its bodies are meshed twice as coarse as the meshed body
    (`kRigidCoarsen`), their contact faces at the body's own size so a
    curved partner keeps the shape of the face it meets, every node fixed.
- **A contact participant** (role `contact`, with `friction`): meshed apart
  from the meshed occurrence, in its own material, and in contact with it
  where their faces face each other -- two parts that touch, press, slide
  and lift off. Loads, supports and refinements go on its faces as on the
  meshed one's (`occurrence` names it). Its mesh joins the body's as
  domains of its own, sharing no node, so the result reports one body, as
  a bonded group does. This lifts the one-meshed-occurrence rule, for
  CalculiX studies only. A contact participant is in contact with one body
  of the meshed occurrence and nothing else (not another participant, not
  a rigid one); a contact beside bonded participants is refused, because
  the bonded group is meshed as one fused shape whose contacts are not
  looked for.

`friction` is the coefficient (unitless, 0 or more; 0 and the default is
frictionless). Refused, by `add_load`, `set_study`, the panel, the file
reader and the run (`fem::ContactRefusal`): in-house, on any analysis but
static, with load cases (where a contact closes depends on the whole load,
so its answer is not a sum of cases), with `snap_through` (the seed is an
in-house buckling mode, and the in-house solver cannot hold a contact),
with `converge: always` (below), beside a pin (below), on a study of a
topology shape, with a `region`, and with a friction below 0.

### Which faces

Two faces are a pair when they come within 5 % of the smaller body's
bounding-box diagonal of each other (`kContactClearanceFraction`) and face
each other there: their outward normals more than 60 degrees opposed at
the nearest points (`kContactFacing`). The whole of each face is paired,
so a contact that closes beyond where the parts first touch is held. The
assembly's fuse is not what finds them: it imprints the faces two parts
SHARE, and a ball on a plate touches at a point, a roller along a line --
they share none. The facing test keeps a block standing on a plate from
pairing its sides, which meet the plate along an edge without facing it.

### The deck

The nonlinear deck ([the run](#the-run)) with, per pair:

- `*CONTACT PAIR, TYPE=SURFACE TO SURFACE`: face-to-face penalty contact,
  the body's facets the slave surface, the partner's the master; a rigid
  partner's nodes and tets written after the mesh's, `*BOUNDARY` on all of
  them.
- `*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR` with the slope (the
  penalty, pressure per overclosure) `K = 5 E / h` (`fem::ContactPenalty`,
  `kContactPenalty`): `E` the softer side's modulus, `h` the mean edge of
  the body's contact facets. An overclosure is then a fifth of what the
  same pressure strains one element by, a compliance at the contact that
  shrinks with the mesh. ccx's own default is for node-to-face contact
  only -- 50 times the first material's modulus whatever the element,
  which reads as per millimetre and so is bound to the units -- and
  face-to-face contact has none; its manual's range is 5 to 50 times the
  modulus. Measured on the Hertz case below (the ball on a rigid flat, its
  cap at a/6), the soft end is the closest:

  | penalty | contact radius | peak pressure | ccx run |
  |---|---|---|---|
  | 5 E / h | +0.94 % | +1.70 % | 153 s |
  | 15 E / h | -1.64 % | +3.36 % | 169 s |
  | 50 E / h | -3.26 % | +4.04 % | 199 s |

  The stiffer the penalty, the more the pressure gathers on the
  integration points that close first. The kern case below reads the
  same at every one of them (-0.04 %).
- `*FRICTION` with `friction` and the stick slope `K / 100`
  (`kStickSlopeRatio`), ccx's manual's advice ("about 100 times smaller
  than the spring constant"; its default, the first modulus over 2, is
  again unit-bound). A frictionless pair writes none.
- Without `large_deformation` the steps are plain `*STATIC` (no NLGEOM)
  and every load is the nodal forces the in-house solve applies; with it,
  the large-deformation deck. The default `increments` is 10.
- `*CONTACT PRINT` each increment: each pair's statistics (CF: the force
  and moment on the body's side, the area in contact, the normal and shear
  force) and the pressure at every contact integration point (CSTR).
- A run with a contact does not look for snaps: a contact closing or
  opening changes the stiffness by design.

### A part held by a contact alone

A part whose only support is a contact -- a ball on a plate, a block on
the floor -- has nothing holding it until its contact closes. A ball
touching at a point closes nothing in the first iteration and falls
through its partner under its first increment of load (measured: 2.2 m on
the Hertz case below, its contact never found). Every node of such a part
(a part of the mesh with no fixed node and no pin) takes springs to the
ground in each direction:

- **settling springs** (`fem::SettleSprings`) through the first step, the
  first tenth of the load (or the first increment, when that is less): all
  together they would move the part a tenth of the mean edge of the body's
  contact facets under the whole load of that step (`kSettleMotion`), so
  its contact closes and takes the load as it does. They are removed
  (`*MODEL CHANGE, TYPE=ELEMENT, REMOVE`) for the rest of the load.
- **weak springs** all through, holding what a frictionless contact leaves
  free with nothing pushing it there: a block on a frictionless floor under
  a load straight down is free to slide, and nothing makes it. Summed over
  the part's nodes they are `kStabilization` (1e-5) of the part's OWN
  stiffness under its load (`fem::WeakSprings`): the mesh clamped where its
  contacts can close (each pair's facets in it) and loaded as the case
  loads it, solved in-house, `k = F² / (f · u)` with F the nodal loads'
  summed magnitude. A case whose only load is thermal is measured under a
  uniform body force instead (a load's scale cancels in k).

What the weak springs carry at the factor reported, over the load, is the
result's `stabilization`, and it is part of the equilibrium check. Past
`kNonlinearBalance` (1e-3) the answer is refused: the springs are holding
a part nothing else holds -- a frictionless contact under a sideways load
-- and the refusal names friction or another support as the way out.
The springs were once `1e-6 E L` (`L` the bounding-box diagonal), set by
the modulus and the part's size, and a thin spring part is far softer than
that: a 0.5 mm stainless clip held by its contact alone moves 3 mm under
0.76 N, the springs gave 11 N/mm, and they carried 62 % of its grip; a
1 mm steel strip on two feet (`[contact]`, about 57 N/mm against 12.7)
was refused the same way, the springs carrying 7.8 %, and carries 4.5e-5
now. Scaled from the part's own stiffness they carry
a share of the order of kStabilization whatever the part, and a part
pushed along a frictionless floor is still refused, the springs carrying
the push (`[contact]`).

### What a contact reports

Per body, `contacts` (`StudyBodyResult::ContactResult`, saved with the
result): for each pair, its support's load id or its participant's
occurrence, the partner's name ("ground" or the occurrence), the friction
and penalty, the area of its faces on the body's side and how much of it
is closed (ccx's area in contact; the rest is open), the force and moment
(about the frame's origin) the partner exerts on that side, its normal and
shear parts, and the pressure: the largest at any contact integration
point, and the mean over the closed area. A contact support's `reactions`
row carries the same force and moment and its closed area of its face's.
The equilibrium check counts each rigid partner's reaction, so a contact
that lost load fails it. The fields are the small-deformation stress
(`fem::SmallDeformationFields`) without `large_deformation`, the Cauchy
stress with it. The panel lists each contact's closed area, force and
peak pressure.

### Converging on a contact

`converge` ([a peak that has settled](#a-peak-that-has-settled)) refines
the faces a stress peak lies on, one ccx run a step, and a contact's peak lies on a contact face, whose partner is meshed apart
from it: refining one side of a contact and not the other does not settle
it. `auto` reports it not checked with that reason, and `always` is
refused.

### Contact and pins

A [pin](#pin-supports) is the in-house solver's one compression-only
contact: a rigid pin on a bore's axis, frictionless, never meshed, its
contact set found by iterating linear solves (`SolveWithPins`). A CalculiX
contact is the general case -- a flat face on the ground, any face on a
rigid occurrence or a meshed one, with friction -- solved by ccx's penalty
method. They do not mix: a pin's contact set is found in-house, which
cannot hold a contact as well, so a study with both is refused. A pin
stays the support for a part on a pin in a linear in-house study, and the
base state a buckling study holds.

### Measured

`tests/test_fem_calculix.cpp` (`[contact]`, ccx 2.23):

| case | answer | closed form |
|---|---|---|
| a 20 x 20 x 40 steel block on a frictionless ground, 4 kN down e = b/4 off its axis (a remote load), 4 mm, 3.4 s | 277.7 mm² closed, peak 26.4 MPa, resultant at 4.99761 mm | past the kern (b/6) it lifts off; e = 5 (-0.05 %). A rigid block on a Winkler bed would close 3 (b/2 - e) b = 300 mm² |
| a steel ball, R 10, on a rigid flat (a rigid occurrence), 30.8 kN for a = R/10, its cap refined to a/6, 11 371 nodes, 10 increments, 153 s (`[slow]`) | contact radius 1.0094 mm, peak pressure 14 941 MPa | Hertz: a = 1 mm (+0.94 %), p0 = 14 691 MPa (+1.7 %) |
| a 20 x 20 x 30 steel block, a contact participant (friction 0.2), standing on a clamped aluminium slab, 3 kN down 3 mm off its axis, 5 mm, 2 197 nodes, 3.4 s | 2 999.97 N at 2.99969 mm; 399.4 mm² of the block's 400 closed | statics: P at e (-0.010 %) |

The block inside its kern (e = b/12) is a [reference case](reference-cases.md) (`contact_block`), its numbers there.

The weak springs carried 6e-6 to 1.9e-5 of the load in each (3e-6 to 6e-6
when they were `1e-6 E L`), and 4.5e-5 on the 1 mm bridge, which `1e-6 E
L` refused at 7.8 %. Two meshed parts
converge with the mesh as any contact does, and refining a face refines
all of it: a steel ball on a steel block, the ball's cap and the block's
whole top refined to a/2.5, read the radius 15 % short (18 278 nodes, 453
s, at a penalty of 50 E / h), where the rigid flat needs no refining at
all.

The kern case is exact for a frictionless floor: a prism under a linear
end traction keeps its sections plane, its base presses everywhere with
the linear pressure while e <= b/6, and the penalty, uniform over the
face, keeps it linear. Past the kern the base lifts, and statics alone
puts the floor's resultant on the load's line.

## Plasticity

A part loaded past its yield does not fail there: the yield spreads, the
part carries more by it, and it stays bent once the load is off. A linear
study reports a factor of safety under 1 and stops. `nonlinear.plasticity:
true` (`fem::Nonlinear::plasticity`) solves the study past yield, on
[CalculiX](#calculix), through the [nonlinear](#nonlinear-static) path:
`auto` picks it and `in_house` is refused. On its own it is solved at small
deformation (plain `*STATIC`); with `large_deformation` under NLGEOM, and
with a [contact](#contact) beside it. The panel has a **Plasticity**
checkbox under **Large deformation**.

### Hardening curves

Each material runs along its own hardening curve
(`CADMaterials::MaterialProperties::hardening`, `fem::Material::hardening`):
the von Mises stress against the equivalent plastic strain, from (yield, 0),
written as `*PLASTIC` (isotropic hardening, ccx's default). A curve is in
the library only where a source is cited beside it:

| material | curve | source |
|---|---|---|
| `steel` (structural, f_y 250 MPa, E 210 GPa) | linear hardening, the stress-strain slope E/100 past f_y (in plastic strain H = E/99 = 2121.2 MPa), to 5 % plastic strain: (250, 0), (356.06, 0.05) | EN 1993-1-5:2006 Annex C.6(2), Figure C.2 c), "elastic-plastic with linear strain hardening"; the 5 % is C.8(1) Note 1's recommended principal strain limit |

Every other material has none, and a plastic study on it is **refused** --
by the run, before anything is meshed (`fem::HardeningRefusal`), naming the
material and the ones that have a curve -- never run perfectly plastic,
which carries no load past yield that the part does carry, nor on a guessed
slope. Stainless steel (EN 1993-1-4's Ramberg-Osgood model) and the
aluminium alloys (EN 1999-1-1 Annex E) have published curves that are not
cited here yet. The printed plastics (PLA, PETG, TPU) get none: their
datasheets give a yield and a break and nothing between, so a plastic study
of a printed part is refused with "has no hardening curve".

Past the end of its curve CalculiX holds the stress at the last point. A
result whose plastic strain passes it (`strain_limit`, the smallest last
strain of the body's curves) is warned: there it is the data's
extrapolation, not the material's -- and for steel it is past the 5 %
limit EN 1993-1-5 C.8 puts on a plated structure anyway.

The study's input hash takes each body's curve when, and only when, the
study is plastic, so every other study kept its hash when steel gained one.

### Reading the answer

With plastic strain in it, the stress cannot be recomputed from U, as the
elastic answers' is ([reading the answer back](#reading-the-answer-back),
the [large-deformation](#large-deformation) Cauchy stress): it depends on
the path. The deck prints CalculiX's own at every Gauss point of the body,
each increment (`*EL PRINT, ELSET=EBODY` S, PEEQ: the Cauchy stress, and the
equivalent plastic strain), and `fem::IntegrationPointFields` carries it to
the nodes: each tet's four points (ccx's C3D10 rule is our `kTetGauss`,
point k nearest written corner k, mapped back through a swapped tet's
corners; ccx prints xz before yz) fitted with the linear field through
them, read at its corners and midsides, and averaged by element volume as
the linear recovery is. A tet10's elastic stress is linear, so below yield
this is the elastic stress of the same U, which `[plasticity]` holds to
(3.8e-4 of the peak, the rounding of the U read back at seven digits). The
plastic strain is read the same way, never below 0.

### Unloading

A run that reaches its load takes it off again in one more step
(`*CLOAD, OP=NEW` and `*DLOAD, OP=NEW`, ramped down over as long as it took
to put on; supports and contacts stay). The displacement at its end is what
the yield left: `residual_displacement`, saved with the result. A run whose
unloading stops converging is refused (the deformation it leaves is not
known); a snap-through run is not unloaded.

### Collapse

ccx 2.23 has no arc-length method, so the path past a peak is not followed
([snap-through](#snap-through)). Under load control a part that runs out of
stiffness stops converging; when its last increment is at least four times
as compliant as its first, as a [snap-through](#snap-through) run's limit
point is, a plastic run reports it as its answer rather than refusing it:
the part **collapsed** at that factor, between it and the smallest
increment ccx tried beyond (`collapse_bracket`). The fields are of the last
converged increment, where a mechanism is forming and the plastic strain is
unbounded. Nothing is unloaded. The study's `factor_of_safety` is then the
collapse factor, its receipt claims "collapse load factor >= 1" (oracle
`calculix/nonlinear`, basis predicted). To find a collapse load above the
working load, load the study past it: the run answers the fraction.

A plastic run that carries its load keeps yield over the peak von Mises as
its factor of safety (under 1 once it yields, and how far under says how
far past yield the peak is); `max_plastic_strain` says how much it yielded,
and is a requirement quantity of `study_result`
([requirements](../requirements/README.md)).

Does a hardening steel ever report a collapse? At small deformation, no:
the tea alarm's bracket (`generators/tea_alarm/ta_cases.py`, library steel,
an upright between thickened ends under a uniform moment F a and F along
it) reaches 1.25 times its M_p load and is unloaded. With
`large_deformation` the same bracket collapses at 0.695 of that load: the
upright bends toward its load, which lengthens its arm faster than the
hardening (H = E/99) stiffens it, so the path peaks. A collapse under
NLGEOM is the geometry's as much as the material's.

`first_yield_factor` is the whole body's first yield: on that bracket the
span's ends, where it meets its thickened base and head, yield at 0.459 of
the load, 11 % before the span's own 0.516. The span's plastic strain and
its end's residual turn are read with `probe_study` on the span's faces
([probing a face](#probing-a-face)): +2.1 % and −4.0 % against the
bilinear section's moment-curvature under the library's curve.

`converge`: a plastic run's stress is held down by the yield where it
concentrates, and the plastic strain that concentrates there is not
refined round: `auto` reports it not checked with that reason, and
`always` is refused.

Refused, by `set_study`, the panel, the file reader and the run, where
`nonlinear` is (`fem::NonlinearRefusal`): `in_house`, any analysis but
static, load cases (a plastic answer depends on its path, not a sum of
cases), and with `converge: always`; and by the run, a material without a
hardening curve.

### What a plastic result reports

Per body, `max_plastic_strain`, `max_residual_displacement_mm` (absent on a
collapse), and in `nonlinear` `plasticity` {`unloaded`, `strain_limit`,
`collapsed`, `collapse_bracket`?}; `first_yield_factor` is where the path
first yielded (from ccx's own stress), and is not warned of as an elastic
run's is. The top level has `max_plastic_strain` and
`max_residual_displacement_mm` {value, at, body}, and `nonlinear` {kind:
plasticity, collapse_factor?, collapse_bracket?, body?}. The panel shows
the peak plastic strain, what is left once unloaded, and a collapse.

### Measured

`tests/test_fem_calculix.cpp` (`[plasticity]`, ccx 2.23):

| case | answer | closed form |
|---|---|---|
| a 10 x 10 x 40 steel bar on a frictionless ground, pressed to 300 MPa, 5 mm, 610 nodes, 6 increments, 3.4 s | plastic strain 0.023557 to 0.023570 at every node, von Mises 299.968 to 299.998; unloaded, 0.94255 mm shorter and 0.117819 mm wider | (300 - 250) / H = 0.023571 (-6e-4 at the least); L eps_p = 0.94286 (-3.3e-4), b eps_p / 2 = 0.117857 (-3.2e-4) |
| a 6 x 8 x 60 steel cantilever under its yield, 3 mm, 1 313 nodes, 0.7 s | ccx's stress, carried to the nodes, within 3.8e-4 of the peak of the elastic stress of the same U; peak von Mises the same to 1e-5; nothing left once unloaded | the elastic answer |
| a 10 x 10 x 60 bar, clamped, bent by 1.25 M_p through a head twice its section, the curve stated flat, 3.4 mm, 2 516 nodes, 17.5 s (`[slow]`) | collapses at 0.80803 [0.80803, 0.80804] of it: M = 63 128 N mm, the hinge mid-bar | M_p = f_y b h^2 / 4 = 62 500 N mm (+1.0 %; +0.42 % at 2.5 mm, 6 670 nodes, 70 s) |

The bar is exact but for the weak springs that hold a part on a contact
alone ([a part held by a contact alone](#a-part-held-by-a-contact-alone)):
plastic flow shortens it by nearly a millimetre, and the springs carried
8.8e-5 of the load there, a few hundredths of an MPa near the base and so
about 1e-5 of plastic strain on a hardening modulus of 2121 MPa.

The collapse case's closed form is for perfect plasticity, so the test
states the curve flat on its plan; the library's steel hardens, and at
small deformation has no collapse. How the moment goes in decides what is
measured:

- a tip force on a clamped cantilever collapses 13.4 % high at L = 10 h
  (2.5 mm; 16.7 % at 5 mm) and 6.4 % at 30 h: its moment peaks at the
  clamp, whose face holds the section from spreading across its width --
  towards plane strain, whose yield is 2/sqrt(3) = 1.155 times -- so the
  hinge forms where the moment is lower;
- a moment put in as the linear traction of pure bending on the bar's own
  end face collapses at that face, 17 % low: the dead traction there
  passes f_y from 2/3 M_p on, which no stress field of a perfectly plastic
  material can carry;
- the same moment through a head twice the bar's width and depth leaves
  the bar's middle the weakest place, uniform in moment, and collapses at
  M_p.

## Thermal

Nothing in a part knew a temperature: a part beside a motor, a hot end, a
resistor or a sunlit window was designed blind to how hot it gets, to what
heat does to it, and -- for a printed part -- to where it stops being a
part (PLA softens in the mid-50s °C, long before a stress fails it). A
**thermal** study (`fem::AnalysisType::Thermal`, `type: thermal`) solves
steady conduction; a static study's **thermal load** expands the part under
a temperature; and the material library carries the numbers both read, each
cited. The code is `src/core/fem/FemThermal.{h,cpp}`.

### The thermal study

Steady conduction is linear, `K_T T = Q`: the scalar Laplace problem on the
tet10 mesh a static study makes, assembled with the same element and Gauss
rules (`K_T` at the four tet points, a film's `h N Nᵀ` and a flux's `q N`
at the three triangle points), and solved in-house on the solvers
`SolveCases` uses -- `SimplicialLDLT` below `kIterativeAboveDofs` free
nodes, the incomplete-Cholesky PCG above (`fem::SolveHeat`). It meshes every
body that carries a thermal load and takes the study's `mesh_size`,
`refinements`, `converge` and `solver`. A part study's only: an assembly
study does not solve heat yet ([not done](#not-done)).

Four load types (`fem::LoadType`), each refused on any other analysis, and
every structural load refused on a thermal study, naming the types that
belong (`fem::ThermalRefusal`):

| type | on | keys | in the solve |
|---|---|---|---|
| `temperature` | a face | `temperature_c` | held: the face's nodes eliminated, as a fixed support's DOF are |
| `heat_flux` | a face | `power_w` (the total, spread uniformly, as a force is) or `flux_w_m2`, exactly one | `∫ q N dA`, into the part when positive |
| `convection` | a face | `film_w_m2k`, `ambient_c` | `∫ h N Nᵀ dA` into `K_T`, `∫ h T∞ N dA` into `Q` |
| `heat_generation` | a body (`body`, its name) | `power_w` (the body's total) | `∫ (P/V) N dV` |

All but `heat_generation` take `region`. The solver stays mm–N–s with power
in mW: a conductivity in W/(m·K) is the same number in mW/(mm·K), a flux or
film coefficient per m² is ×1e-3 per mm², and watts ×1e3, converted once
where a load is meshed (`MeshPlannedStudy`).

**No literal defaults.** A held temperature, a film coefficient and an
ambient are not derivable from the part, so none has one: `add_load`
refuses without them, and the panel's tools start empty and refuse visibly
until a value is typed. The refusal for a missing film coefficient quotes
Incropera's Table 1.1 (free convection in gases 2–25 W/(m²·K), forced
25–250, liquids higher) so the caller can choose.

**Refused** by `add_load`, `set_study`, the panel, the file reader and the
run, each naming what is accepted: an unknown type or key; a temperature
below −273.15 °C; a film coefficient that is not positive; both or neither
of `power_w` and `flux_w_m2`; a convection without `film_w_m2k` or
`ambient_c`; load cases, gravity, `nonlinear`, `shape_from` or
`thermal_load` on a thermal study. At the run, before meshing: a body whose
heat has nowhere to go (no `temperature` and no `convection`, which leaves
`K_T` singular), and a body whose material has no conductivity, naming the
materials that have one (`fem::ThermalMaterialRefusal`). Two held faces that
meet at different temperatures are refused when meshed: the temperature
cannot jump at an edge.

### What a thermal result says

Per body (`StudyBodyResult::Thermal`, saved with the result):

- **The field.** `FemResults::temperature` (°C) and `heatFlux` (`−k ∇T`,
  W/m², per node, averaged by element volume as the stress is), kept on the
  boundary surface as float by `KeepWhatIsRead`.
- **Heat through each load** (`flows`, W, signed out of the part): a held
  face's from `K_T T − Q` at its nodes, each node counted once; a
  convecting face's `∫ h (T − T∞) dA` at the same Gauss points; a flux face
  and a source their applied power, exactly. ccx's own `RFL` totals are not
  used: a set's total includes its own nodal heat load, so it is not the
  heat through the face.
- **The balance** {in_w, out_w, imbalance_w}: in-house held to 1e-6 of the
  throughput (`kHeatBalance`), a CalculiX answer within that plus the floor
  its printed precision puts under it. Past it the answer is refused.
- **Peaks.** `max_temperature_c` and `min_temperature_c` {value, at},
  `max_heat_flux_w_m2`; against the material's service temperature,
  `temperature_margin_k` = `serviceMaxC` − the body's peak (the hottest node
  of each material's domain against its own limit; absent where none has a
  limit), with its basis.
- **A settled peak.** The [converge loop](#a-peak-that-has-settled) runs on
  the peak temperature **rise**, the peak over the lowest held or ambient
  temperature: a 2 % change in °C is an offset's artefact. The face refined
  is the peak node's (an interior peak, a source's, takes its nearest
  boundary face). Heat flux peaks at a re-entrant edge, which never
  settles, so it is reported and not chased.
- **Warnings.** A printed material's conductivity is its bulk resin's (air
  between roads and layers makes a printed part conduct less), so its hot
  spots run hotter than predicted and its gradients steeper; a body past
  its service temperature.

The receipt claims "peak temperature below the material's service
temperature", oracle `in_house/heat` (`calculix/heat` on CalculiX), basis
predicted. `study_result` takes two requirement quantities:
`max_temperature` (°C) and `temperature_margin` (K), read from a thermal
study and refused on any other, the margin refused where no body has a
service limit; both carry `not_converged` the way a stress peak does
([requirements](../requirements/README.md)). A printed part beside a heat
source is then one thermal study and `temperature_margin at_least 10`.

### The thermal load on a static study

`set_study {thermal_load: {from_study, stress_free_c?} | {uniform_c,
stress_free_c} | {field_c, stress_free_c} | null}` (`fem::ThermalLoad`). The thermal strain is
`α (T − T₀) [1 1 1 0 0 0]`, `T₀` the stress-free temperature; its load
vector is `∫ Bᵀ D ε_th dV` at the four Gauss points with `T` interpolated by
the tet10 shape functions (ccx does the same), and the stress is
`D (B u − ε_th)` (`SolveOptions::thermal`, `fem::NodalTemperature`). The
large- and small-deformation recoveries of a nonlinear answer subtract the
same strain.

- **`from_study` re-solves the heat on the static study's own mesh**, from
  the thermal study's loads, rather than interpolating a stored field onto
  another mesh: the conduction solve costs a fraction of the elastic one,
  every refinement and converge step gets the temperature that belongs to
  it, and the input hash takes the thermal study's definition, never its
  result, so there is no digest to go stale. The thermal study must load
  the same bodies, refused otherwise, naming both sets.
- **`field_c` is a temperature that depends on where you are** (vNEXT): the
  text of an expression of `x_mm`, `y_mm` and `z_mm`, a node's coordinates
  in the part's frame, and of the document's variables, in degrees C
  (`20 + 0.5*z_mm`). It is read at every node of the mesh
  (`fem::ThermalLoadAtNodes`) and interpolated as a heat solve's answer is.
  The text is what is saved; it and the values of the variables it reads are
  in the input hash, a rename reaches it, and a variable it reads cannot be
  deleted. Refused, before the study changes, naming it: text that does not
  parse, a name that is neither a coordinate nor a variable, and a document
  variable called `x_mm`, `y_mm` or `z_mm`, which either reading would fit.
  Refused at the run, naming the node: a value that is not finite or lies
  below absolute zero. A part study's only: an assembly has no one frame.
  The study panel's thermal load offers it as **Field**.
- **`stress_free_c`** defaults, with `from_study`, to the thermal study's
  ambient when every convection in it shares one: the part was at ambient
  before it was heated. Otherwise it is required and refused without, as
  `uniform_c` and `field_c` always require it.
- **Every case** of a study with load cases carries it, as gravity does.
  Refused on modal, topology, buckling and thermal studies, with a
  snap-through run (its seed is an in-house buckling mode), beside a
  contact participant, and on a body whose material has no expansion
  coefficient. A contact *support* takes it: the grounds hold the part,
  and ccx carries the temperature through the contact run.
- **On CalculiX** the temperature comes from ccx's own heat run on the same
  mesh (held to `K_T` as below), written into the static deck as
  `*EXPANSION, ZERO=T₀`, `*INITIAL CONDITIONS, TYPE=TEMPERATURE` at `T₀`
  (the rigid partners' nodes too), and `*TEMPERATURE` per node in each
  step. A nonlinear step ramps it with the load; a plastic run's unloading
  step returns it to `T₀` (`*TEMPERATURE, OP=NEW`), so the residual
  deformation is what heating and cooling left. The linear answer's
  residual check is unchanged: `f` is ours, thermal part included.
- **The result** reports `temperature` {min_c, max_c, stress_free_c,
  from_study?}, keeps the temperature field for `set_result_display
  {field: temperature}`, and warns, per body, when its peak is above its
  material's `serviceMaxC`: the stiffness and strength it was solved with
  are room temperature's and do not hold there.

The input hash takes a body's conductivity, expansion, service limit and
bulk flag only when the study is thermal or carries a thermal load
(`HashThermal`), so every other study keeps its hash.

### A thermal load on an assembly

A bimetal is two metals that expand differently, bonded: one material per
layer, heated together. A part study meshes each body on its own, so two
touching bodies in a part are not bonded; an [assembly study](#assembly-studies)
bonds occurrences into one conforming mesh, each member its own material
by domain. So a static assembly study takes a **uniform** thermal load,
`set_study {thermal_load: {uniform_c, stress_free_c}}`, and each meshed or
bonded member expands by its own material's coefficient: the per-domain
materials already reach the solver (`matOf(ti).expansionPerK` in
`FemSolver.cpp`), and the CalculiX deck writes `*EXPANSION` per domain.
It works in-house and on CalculiX, on one meshed occurrence or a bonded
group, beside rigid supports, and with `nonlinear` as on a part.

Refused (`fem::AssemblyThermalRefusal`, then `fem::ThermalRefusal`, by
`set_study`, the planner and the panel), each naming why:

- a thermal study, or a thermal study's load, on an assembly: an assembly
  study does not solve heat yet ([not done](#not-done));
- `from_study`: it would re-solve a heat the assembly cannot;
- beside a contact participant, and on a buckling, modal or topology
  study, as on a part;
- a member whose material has no expansion coefficient, naming the member
  and the materials that have one.

The input hash takes each participant's expansion only under a thermal load
(`HashThermal`, as on a part). The panel's **Thermal load** combo shows
None and Uniform on an assembly study.

**The strip check.** A library `steel` layer under a C26000 `brass` one,
each 0.5 × 5 × 40 mm, bonded, clamped across one end and heated from 20 to
100 °C. Timoshenko's curvature (S. Timoshenko, "Analysis of bi-metal
thermostats", J. Opt. Soc. Am. 11, 233–255, 1925)

    1/ρ = 6 (α₂ − α₁) ΔT (1 + m)² / ( h [3 (1 + m)² + (1 + m n)(m² + 1/(m n))] )

with m = 1 and n = 210/110.3 is 8.4143e-4 /mm, a tip rotation L/ρ =
0.033657 rad and a drop L²/2ρ = 0.67315 mm:

| case | answer | closed form |
|---|---|---|
| a hand-made two-domain mesh (80 × 5 × 2 tet10 hexes, 8 855 nodes), `[thermal]` | curvature between x = 10 and 30: 8.4467e-4 /mm; tip rotation 0.034317 rad, drop 0.69790 mm | +0.38 %; +1.96 %, +3.68 % |
| the same, both layers steel | the end grows 0.038687 mm, turns 1.1e-5 rad | α ΔT L = 0.038400 (+0.75 %, the clamp's Poisson hold); a thousandth of the pair's turn (the structured mesh's asymmetry) |
| the bonded assembly at 0.5 mm (Netgen, 19 294 nodes), `[thermal][calculix]` | tip rotation 0.034296 rad, drop 0.69718 mm, in-house and on CalculiX on the same mesh (displacement within 6.7e-8, von Mises 9.8e-8) | +1.90 %, +3.57 % |
| the same over the RPCs (`generators/tea_alarm`), the end read by `probe_study` | tip rotation 0.034261 rad, drop 0.69700 mm; CalculiX within 5.8e-8 | +1.79 %, +3.54 % |

Away from the clamp the strip curves as the closed form says (+0.38 %). The
clamp holds both layers' ends across the width and the thickness, and the
root turns a little more than the free span (the clamp's own end effect
over about a thickness): +1.9 % on the tip's rotation, +3.6 % on its drop,
at L/b = 8. The tests hold the free span's curvature to 1 %, the rotation
to 2 % and the drop to 4 %.

### Material data

`CADMaterials::MaterialProperties` carries `conductivityWmK`,
`expansionPerK`, `bulkConductivity`, and `serviceMaxC` with `serviceBasis`;
`fem::Material` carries them all. 0 (NaN for the service limit) is unknown,
and a thermal study or thermal load on a material without its number is
refused by name, listing the materials that have it. Each value is cited
beside it in `src/cad/CADMaterials.cpp`:

| material | conductivity W/(m·K) | expansion 1/K | source |
|---|---|---|---|
| `steel` | 53.33 (at 20 °C) | 12e-6 | EN 1993-1-2:2005 §3.4.1.3(1), λ = 54 − 3.33e-2 θ; EN 1993-1-1:2005 §3.2.6(1) |
| `stainless_steel` (1.4301) | 15 | 16e-6 (20–100 °C) | SCI P413, *Design Manual for Structural Stainless Steel*, 4th ed. (2017), Table 2.7 (EN 10088-1 itself was not read) |
| `brass` (C26000 cartridge brass) | 121.2 (at 20 °C) | 19.2e-6 (20–300 °C) | Wieland Concast, *C26000* datasheet, "Physical properties provided by CDA" |
| `bimetal_kanthal_94s` | 12 | none (a bimetal is two; its motion is its specific curvature's) | Kanthal, *Thermostatic Bimetal Handbook*, catalogue 3-A-1-3, the KANTHAL 94S page (p. 40) |
| `aluminum_6061_t6`, `aluminum_6082_t6` | 191.4 (at 20 °C) | 23e-6 | EN 1999-1-2:2007 §3.3.1.3(1), λ = 0.07 θ + 190 for 3xxx and 6xxx (read in the English column of its Ukrainian adoption, DSTU-N B EN 1999-1-2:2010; the 2023 edition was not checked); EN 1999-1-1 §3.2.5 (as SCIA's EN 1999-1-1 training manual quotes it) |
| `pla` (bulk) | 0.130 (amorphous, 25 °C) | none | NatureWorks, *Engineering Properties of Ingeo Biopolymer* (NWPD001_080311). NatureWorks publishes no measured expansion coefficient (its Moldflow report's 8.5e-5 is marked a generic estimate), so a thermal load on PLA is refused |
| `petg` (bulk) | 0.21 | 5.1e-5 (−30 to 40 °C) | Eastman, *Eastar copolyester 6763 technical information* (MBS-80Q 2/12), Table 2 (ASTM C177, ASTM D696) |
| `aluminum_7075_t6` | 130 (the low end of 130–160 across tempers) | 23.4e-6 (20–100 °C) | BIKAR-METALLE, *Aluminium ::: EN AW-7075* datasheet (rev. 2025-05-23) |
| `titanium` (CP Grade 2, annealed) | 16.4 | 8.6e-6 (0–100 °C) | ASM Aerospace Specification Metals, *Titanium Grade 2* datasheet (MatWeb data) |
| `titanium_6al4v` (Ti-6Al-4V, Grade 5 annealed) | 6.7 | 8.6e-6 (20–100 °C) | ASM Aerospace Specification Metals, *Titanium Ti-6Al-4V (Grade 5), Annealed* datasheet (MatWeb data) |
| `polycarbonate` (bulk) | 0.1947 | 6.75e-5 | Covestro (Sheffield Plastics), *Makrolon GP sheet* typical properties (2011): 1.35 BTU·in/(hr·ft²·°F), ASTM C177; 3.75e-5 per °F, ASTM D696 |

Copper, bronze, the other plastics and the woods have none
until one is cited (wood conducts differently along and across the grain,
which an isotropic study cannot hold). Specific heat is not added: it is
transient's.

**Generic `aluminum` left the library.** Its conductivity runs from 120 to
237 W/(m·K) across alloys and its yield from under 100 MPa to over 500, so
no one value is right; the graded rows say which alloy a part is. A
document naming it is refused at load, naming the grades (no migration:
there are no users yet). Every generator, fixture, golden and test that
used it names `aluminum_6061_t6`; sheet metal's and the tube rules'
aluminium row is 6061-T6 too, its sheet bend radius carried over unsourced
([known bugs](../known-bugs.md#sheet-metal-6061-t6s-bend-radius-is-unsourced)).

**The re-cited elastic rows.** Each value is cited beside it, as the thermal
ones are:

| row | values | source |
|---|---|---|
| `stainless_steel` (1.4301) | E 200 GPa, ν 0.3 (G 76.9 GPa); f_y 230 MPa (cold-rolled strip, t ≤ 8 mm; f_u 540); 7 900 kg/m³ | SCI P413 (2017): §2.3.1; Table 2.2; Table 2.7. It was 193 GPa, 215 MPa and 8 000 kg/m³, uncited |
| `brass` (C26000) | E 110.3 GPa (16 000 ksi), G 41.37 GPa (6 000 ksi), so ν = E/2G − 1 = 0.333; 8 530 kg/m³; **no yield** | Wieland Concast, *C26000*. Its yields are ASTM B927 rod's only (H01 205 to H04 345 MPa under ½"), a temper and a product form, so the row keeps none and a factor of safety on brass is not given. It was 100 GPa, 0.34 and 200 MPa, uncited |
| `bimetal_kanthal_94s` (new) | E 190 GPa at 20 °C, **no ν**; 8 100 kg/m³; specific curvature k 17.8e-6 /K ± 4 %, specific deflection a 9.5e-6 /K, linear from 0 to 200 °C (`describe` lists them under `bimetal`) | Kanthal, *Thermostatic Bimetal Handbook*, p. 40 and the type table (pp. 17–18) |

Kanthal publishes no Poisson's ratio and no layer data, so the bimetal row
is for the strip's mass, conductivity and stiffness: a structural study of
a body of it is **refused**, naming the missing ratio
(`CADMaterials::ElasticDataRefusal`, by every study planner), and a strip's
motion is read from the maker's constants, not a layer model. A thermal
study of it runs.

The library's `steel` row takes its modulus and Poisson's ratio from the
clause it cites for its expansion, EN 1993-1-1:2005 §3.2.6(1): E = 210 000
N/mm², ν = 0.3.

**Printed plastics are bulk values, and the result says so** (above). No
measured printed-specimen value is substituted for a cited one.

**Service temperature.** `serviceMaxC` is where a material stops holding
its room-temperature stiffness and strength; for an amorphous plastic,
where it softens. PLA and PETG take their datasheet's heat deflection
temperature at 0.45 MPa (ISO 75; 0.45 MPa is method B's stress): Prusament
PLA 55 °C (TDS v1.1, 27-07-2022) and Prusament PETG 68 °C (TDS v1.1,
16-02-2022), the documents their interlayer strength cites. Both sheets
give the same value at 1.80 MPa, which is implausible for PETG (Eastman's
resin reads 70 and 64 °C); the 0.45 MPa figures are taken as the maker
states them. Metals get none: their reduction factors start well above
where the printed parts fail (EN 1993-1-2's yield factor is 1.0 to 400 °C).

### On CalculiX

`solver: calculix` solves a thermal study on ccx as a second answer
(`fem::HeatOnCalculix`): the deck (`fem::WriteHeatDeck`) carries the mesh,
`*CONDUCTIVITY` per domain, the held nodes as `*BOUNDARY` on DOF 11, our
nodal heat (`fem::HeatNodalLoads`) as `*CFLUX`, each convecting facet a
`*FILM` on its tet's face (F1–F4, the map a follower pressure uses), and
one `*HEAT TRANSFER, STEADY STATE` step (`1., 1.`, without which ccx warns)
printing NT to the `.dat`. NT is read back (`fem::ReadDatTemperatures`) and
held to our `K_T` and `Q` the way a displacement is held to K: a held node
it moves, `‖K_T T − Q‖ / ‖Q‖` above 1e-6 plus its precision's floor, an
energy balance off by more, or a heat balance off past its floor, is
refused. The floor is wide here (temperatures are printed to seven digits
of an offset, and `K_T` cancels the offset), so it is the heat balance
that refuses a deck a tenth of a percent off in conductivity. Flows,
fluxes and peaks are then computed by the in-house code. The memory
estimate `fem::CalculixHeatMemoryEstimate` (55 MB + 45.7 B × nodes^1.39) is
fitted to two measured ccx 2.23 runs (a 100 × 20 × 20 bar held at its ends:
44 541 nodes, 187 MB; 337 881 nodes, 2.29 GB), and a run past
the instance's memory is refused as a static one is. `export_study_inp` writes the
heat deck of a thermal study, and a thermally loaded static study's deck
with its temperatures (a `from_study` field solved in-house for it).

Thermal **buckling** is not solved: ccx refuses temperature in a linear
`*BUCKLE` step ("temperature loading is not allowed in a linear buckling
step; perform a static step"), so its cross-check needs a preloaded
perturbation step this bridge does not write, and `thermal_load` on a
buckling study is refused ([not done](#not-done)).

### Measured

In-house, `tests/test_fem_thermal.cpp` (`[thermal]`), hand-made meshes
unless named (a 100 × 10 × 10 bar at 5 mm, k = 50 W/(m·K), 1 025 nodes):

| case | answer | closed form |
|---|---|---|
| held at 100 and 20 °C | T linear and both ends' heat k A ΔT / L to 1e-9 | 4.000 W |
| heated through its volume, 0.01 mW/mm³, ends at 20 °C | T = 20 + q x (L − x) / 2k to 1e-9 at every node | q L² / 8k |
| 0.5 mW/mm² into one end, the other at 20 °C | T to 1e-9 | T₀ + q L / k |
| a fin: base 100 °C, other faces 25 W/(m²·K) to 20 °C | 65.8516 °C mid-length, 55.6129 at the tip, 5.0637 W through the base | 1-D fin with a convecting tip: 65.8552 (−0.005 %), 55.6094 (+0.006 %), 5.0663 W (−0.05 %) |
| a PLA rod (Netgen, R 10, 40 long) making 0.5 W, cooled at 25 W/(m²·K) to 20 °C, converge always | 35.6085 °C at its axis, settled in two steps | 20 + q R²/4k + q R/2h = 35.6094 (−0.003 %) |
| the bar clamped along its axis (symmetry planes across), 100 K | σxx −240 MPa to 1e-9, σyy and σzz under 1e-9 of it; the end carries σ A | −E α ΔT |
| a 30 mm cube held on every face, 50 K | every normal stress to 1e-9 | −E α ΔT / (1 − 2ν) |
| the bar free, held statically determinately, 50 K across its depth | no stress (under 1e-6 MPa); the ends' axial motions differ across the depth by κ L h to 1e-9 | κ = α ΔT / h |

The pipe wall (bore at 100 °C, outside cooled to 20 °C) is a [reference case](reference-cases.md) (`thermal_pipe`), its numbers there.

The Netgen bar of `from_study` (ends held at 100 and 20 °C, both clamped in
all three directions) carries 10 442 N at its ends, against E α (T̄ − T₀) A =
10 080 N for a bar free across its axis: the clamped faces hold its Poisson
spread.

CalculiX 2.23 on the same mesh, `tests/test_fem_calculix.cpp`
(`[thermal][calculix]`):

| case | nodes | agreement |
|---|---|---|
| the fin above, with a 0.5 W flux into its tip and 1 W made through it | 1 025 | temperatures within 7.3e-8, every flow within 6.7e-7 of the throughput; ‖K_T T − Q‖/‖Q‖ 9.6e-7 (floor 3.1e-5), energy 1.6e-8 |
| a thermal study of the Netgen bar, solver auto and calculix | 849 | temperatures within 1.9e-7, flows within 1.6e-7 (4.266720 against 4.266719 W) |
| the static study clamped under that study's temperature | 849 | peak displacement 3.1e-7, peak von Mises 2.7e-8; residual 2.9e-6 (floor 2.3e-5), energy 6.4e-9 |
| a 10 × 10 × 40 steel bar between two frictionless grounds, heated 200 K past yield (plasticity) and cooled | 610 | plastic strain 0.0011200 to 0.0011216 against 0.0011204; cooled, 0.044831 mm shorter against L εp = 0.044815 (+3.5e-4) |
| a heat deck whose conductivity is 0.1 % off its study's | 1 025 | refused (the heat balance) |

The plastic bar's closed form is `(α ΔT − f_y/E − 2 f_y/(k_p L)) / (1 + H/E
+ 2H/(k_p L))`: the grounds are penalty contacts, each end overclosing by
σ/k_p, which the bar's length gives back. Without that compliance in series
the textbook `(α ΔT − f_y/E)/(1 + H/E)` reads 7 % high.

### The GUI

**Add study** has **Thermal**, and a study's **Analysis** combo too. On a
thermal study the toolbar's tools are **Temperature** and **Convection**
(film and ambient) among the supports, and **Heat flux** (a total in W, or
per area) and **Heat source** (click a face of the body that makes it)
among the loads, each with its fields empty until typed and
refusing the click, visibly and with nothing placed, until then; the
results list each body's peak and lowest temperature, its peak flux, its
margin (red when negative, the basis on hover), the heat through each load
and the balance, and the display offers **Temperature** and **Heat flux**,
the legend in °C or W/m² over the field's range. A static study has
**Thermal load**: none, uniform, or one of the part's thermal studies, with
the stress-free temperature seeded where it is derived; its display gains
**Temperature** when it has one.

## Assembly studies

A study of an assembly (a simulation whose subject is an assembly) names
**occurrences**, each in one role (`fem::Participant`, top-level
occurrences; a sub-assembly takes part whole). The roles are the
simulation's, one table for its studies
([the simulation document](#the-simulation-document-core)):

| role | cost | meaning |
|---|---|---|
| `meshed` | mesh + solve | the part being analysed; exactly one per study (a `contact` participant is solved beside it) |
| `bonded` | mesh + solve | meshed too, and glued to the meshed part where they touch, with its own material |
| `rigid` | one boolean | a support; its contact patch can be clamped |
| `contact` | mesh + solve | meshed apart from the meshed part, in its own material, and in contact with it where their faces face each other; solved on CalculiX ([contact](#contact)) |
| `ignored` | nothing | not in the analysis (also: any occurrence not listed) |

Left out and rigid bracket the truth: a neighbour left out is a lower bound
on stiffness, the same neighbour rigid is an upper bound, and bonded lies
between them. `study_results` carries the role table so a reader knows which
bound each neighbour holds.

Every anchor on an assembly study names its occurrence (`occurrence` on a
load or refinement). A fixed support may instead anchor on a **contact**
(`add_load {type: fixed, contact_with}`): the patch where a rigid participant
touches the meshed group. That patch exists in neither part, so it is
re-derived every time the study meshes, and a clamp on a rigid support that
touches nothing meshed is refused by name. Being rigid does not clamp
anything by itself; the clamp is a load. A contact support may anchor on a
rigid participant the same way (`add_load {type: contact, contact_with}`):
the meshed part rests on it, pushed and never pulled
([contact](#contact)).

How it is built (`src/core/fem/AssemblyStudy.cpp`, `fem::PlanAssemblyStudy`):

- **The imprint never touches a part.** Placed bodies are copied, and one
  general fuse (`BOPAlgo_Builder`) runs over the copies with
  `SetNonDestructive` — an OpenCASCADE boolean writes to its arguments. A
  split written into a part would reach its drawings, CAM and exports.
- **The fuse is fuzzy** (`SetFuzzyValue(1e-3)` mm). Placed parts meet only as
  exactly as their placements were solved — a loop closes to 1e-5 mm, a
  rotation rounds, a placement typed by hand is off by what was typed — so
  faces that should coincide can sit apart; a strict boolean finds nothing
  between them and the assembly meshes as loose pieces, which looks exactly
  like a working study.
- **A bonded group is one conforming mesh.** The fuse imprints the shared
  faces and keeps each solid, and Netgen meshes a shared face once, so the
  tets on both sides share its nodes and load crosses the joint without
  constraint equations. An unfused compound of the same solids meshes as
  separate components with every interface node doubled. The members'
  imprinted solids go into one compound whose faces are indexed the way the
  mesher indexes them (`TopExp::MapShapes`). Which mesh domain is which member
  is decided by classifying tet centroids against the members, not by
  trusting the mesher's numbering. The group reports as one body.
- **Bonding is declared, not inferred.** T-nuts, drivers and press fits are
  not glue, and fusing a line-to-line fit produces slivers that fail to mesh.
- **Refusals before meshing**: not exactly one meshed occurrence; a meshed,
  bonded, contact or rigid pair that interpenetrates (checked with
  `interference`; `ignored` is the way out); a bonded member sharing no face
  with the group; a contact anchor whose support does not touch; a contact
  participant that faces no face of the meshed part, or faces two of its
  bodies; a contact beside bonded participants.
- Anchors on split faces are mapped onto the imprinted faces; a force's total
  is divided among them by area.

Assembly results are stale against the assembly's stamp **and** every
placed part's (`StudyRuntime::solvedPartVersions`, the simulation's subject
stamps). An edit to a study is one undo snapshot of its simulation, which
shares the results and meshes with the document, so a snapshot does not
copy meshes. Topology optimization is refused beside a neighbour.

### Interface forces

A linear static solve of a bonded group keeps, per load case, the force
and moment carried across every interface between two members
(`FemResults::interfaces`, `fem::InterfaceForces` in
src/core/fem/FemSolver.cpp; saved as the result's `interfaces`, v282).
For each pair of occurrences whose meshes share nodes it is the force on
the higher id's member from the lower's (N) and its moment about the
world origin (N mm): the internal forces K_e u_e of one side's elements
summed at the nodes the two share, averaged with minus the other side's,
which agree to the solve's residual. A member of several bodies is one
side. Nothing else reads a bonded joint's load -- the mesh is one piece,
so no reaction is there to report -- and it is what a bolt group across
that interface carries
([loads from a study](../parts/README.md#loads-from-a-study)). It is not
kept for a nonlinear, contact or thermally loaded solve, whose element
forces are not K u, nor for modal and buckling studies; a result solved
before v282 has none, and `interfacesRead` tells that apart from a
group whose members touch nowhere. Linear and isothermal, the two sides
agree; the test pulls two bonded plates apart and reads the whole pull
across their interface (tests/test_bolt_loads.cpp).

### Bolt preload

A placed screw can carry its preload into an assembly study: `add_load
{type: preload, fastener, preload_n?}` (`fem::LoadType::Preload`, anchored
on the screw's occurrence, no face). `preload_n` (N, or `preload_n_expr`)
states the tension; left out, the load's magnitude is 0 and the preload is
the screw's own tightening as the bolt check derives it
([what a bolt carries](../parts/README.md#what-a-bolt-carries): a stated
preload, a torque with its friction by VDI 2230, or 0.75 of the proof
load). A preload holds in every load case, as a support does.

**The screw is not meshed.** `ui::PreloadedBoltOf` (src/ui/BoltLoads.cpp)
reads the joint `check_fasteners` derives -- the layers on the axis, the
washers, the nut or the tapped part -- as a `fem::PreloadedBolt`: the plane
and radius its head bears on (a washer's outside where there is one), the
same under its nut, or the bore of a tapped part over the engaged length,
its stiffness k_b (Shigley eq. 8-17) and its preload. The mesh's boundary
facets on those faces are found after meshing (`MeshPlannedStudy`), and
the bolt is a spring of k_b between them whose initial shortening makes
its tension exactly F_i with nothing else loading the joint.

**The solve does not change K** (`fem::SolveBoltedCases`,
src/core/fem/FemSolver.cpp). Each case x_k, a zero case (to take gravity
and prescribed displacements off the rest), and a unit clamp y_j per bolt
(equal and opposite uniform tractions on its two facet sets, c_j their
nodal vector) are solved on one factorisation, or one iterative or GPU
solve each. With H = C^T Y, the joint's flexibility between the bearing
faces, and D = diag(k_b), the tensions are T = F_i - (D^-1 + H)^-1 C^T x_k
and the answer u = x_k + Y T -- exact for a spring bolt (Woodbury). The
case is then handed to `SolveCases` as a given answer against the case's
loads plus the bolts' forces (`fem::BoltClamp`), so the residual
|Ku - f| <= 1e-6 |f| is checked as every answer's is, and stresses,
reactions and interface forces come from u by the one path. Each case's
result keeps `bolts` {load, screw, preload_n, force_n, stiffness_n_mm,
member_stiffness_n_mm} (v295); the member stiffness is 1/H_jj, the clamped
parts' own between the bearing faces, and `study_results` adds the joint
constant k_b / (k_b + k_m) per screw.

**The clamp is bonded.** Below separation a preloaded joint is linear and
a bonded interface is that joint; past it a bond pulls the parts together
where the joint has opened. So the parts the screw clamps are `meshed` or
`bonded`, the bolt check says when a case has opened the joint
(separation fails), and what the model cannot honour is refused
(`fem::PreloadRefusal`, the planner), naming it: a part study, a beam, a
modal, buckling or topology study, a CalculiX solve, a contact anywhere in
the study, nonlinear, a thermal load, a topology result's shape; a screw,
nut or washer that takes part; a head or nut bearing on a part that is not
meshed or bonded; a countersunk head (it bears on a cone); a screw that
clamps nothing; a preload of 0 N or less stated, a load case named, a face,
or the same screw twice. `add_load` checks all of it before the study
changes.

**The bolt check reads it.** `check_fasteners {loads: {study, case?}}` on
a study that preloads the screw takes its tension F_b from the study for
`tension` and `combined`, and the clamp F_m (the least across its
interfaces, the interface force's pull negated) for `separation` -- value
F_i - F_m against F_i, which is (1 - C) P in Shigley's terms -- and `slip`;
the axial load is F_b - F_m, and `study_joint_constant` (F_b - F_i) / P
stands beside Shigley's `joint_constant`. A screw the study does not
preload, crossing an interface a preloaded one crosses, is unchecked:
that interface's force carries the other's clamp.

In the GUI a preload is a row among the study's loads (`Preload  <screw>`,
its tension or *its tightening*), added from a screw's row in the
simulation tree (*Preload in this study*, greyed with the reason where it
cannot be); its settings are *From its tightening* or a tension in N.

**The mesh must resolve the rings.** The facets a head or nut presses
are picked by their centroids, so a mesh coarse beside the ring's width
(2 mm for an M8 in a 9 mm hole) presses the wrong area. The facets'
area against the ring's, pi (R^2 - r^2) with r the innermost corner they
reach, is held to 20 %, and a coarser mesh is refused, asking for a
refinement on each bore (`RingCover` in src/core/fem/FemStudy.cpp).

Measured with an M8 8.8 and its nut through two 10 mm steel plates
(tests/test_bolt_loads.cpp, the plates bonded):

- preload alone, 60 mm square plates held by the lower one's end face:
  F_i = 15 921 N, the screw holds F_i to 1e-6, the support reacts
  nothing, the interface carries F_i to 1 %, and the mean axial stress at
  the top face's nodes inside the bearing ring is -212 MPa against the
  hand -F_i / (pi/4 (d_w^2 - d_h^2)) = -230 MPa (8 %; held to 15 %);
- 20 mm square plates pulled apart along the axis with 4 kN (up on the
  upper one's top, down on the lower one's bottom, so the support reacts
  nothing): the clamp is F_b - P across the interface to 1 %; the solve's
  k_m is 1.45e6 N/mm against the frustum's 2.01e6 (the plates are narrower
  than its cone; held to 35 %), so C = k_b / (k_b + k_m) = 0.21; the
  screw takes 0.084 P, a load introduction factor n = 0.40 -- the pull is
  spread over the plates' faces, most of it outside the rings -- the same
  on a 2 mm and a 1.5 mm mesh. That is the number a frustum and an assumed
  n cannot give. A pull that also bends the joint (the lower plate held at
  a far end) read n = 0.40 and 0.65 on those two meshes: the share is then
  a small difference of a large deflection, and needs a finer mesh;
- the bolt check reads F_b, F_m and (F_b - F_i) / (F_b - F_m) off the
  study.

A bonded interface wider than the screw's cone carries a pull far from the
screw as glue, where the real joint opens at its edges: the separation row
reads the net clamp, not where the interface is locally in tension, so on
wide flanges a passing separation row does not show that their edges stay
shut (the stress across the interface does).

## The simulation document (core)

`fem::SimDocument` (`src/core/fem/SimDocument.{h,cpp}`) is where studies
live: a document of its own,
saved and opened ([how](#how-a-simulation-is-saved)) as a tab of its own,
whose subject is a part or an assembly. Simulation mode is a simulation tab
in front ([the simulation tab](#the-simulation-tab)), the RPCs act on a
simulation ([simulations](../scripting/rpc.md#simulations)), and a file
whose studies were saved on its part or assembly has them moved into
simulations when it opens ([moving studies](#moving-studies-into-a-simulation)).
A part (`Document`) and an assembly (`AssemblyDocument`) hold no studies:
from v226 their files carry none, and one that does is refused.

It holds a **subject** (a part or an assembly by stable project-document id,
and one configuration, 0 = the active one: a reference, never a copy), the
**roles** table on an assembly subject (`fem::Participant`, now on the
document rather than on each study), the document's **mesh** (a size and
refinements), its **geometry step** ([the geometry
step](#the-geometry-step)) and the **studies**, with the ids studies have
today. What a
study is planned as is `SimDocument::Effective`: the document's mesh size
where the study sets none, the document's refinements before its own, the
document's roles.

- **Staleness is per study.** Each study has its own revision, so editing
  one leaves the others' results current; the subject, the roles, the
  mesh and the geometry step are every study's input. A result is also stale when a subject
  document it was solved against (`StudyRuntime::solvedPartVersions`) has
  moved.
- **Results and meshes are shared with undo snapshots**: a copy of the
  document is a snapshot and points at the same store. `ClearStorage()`
  drops every stored mesh and result, and the studies stay.
- **Expressions** go through the one hook (`SimDocument::VisitExprs`, each
  study's `Study::VisitExprs`, the mesh size and refinements, the roles'
  sizes): `RenameReferences` renames a variable in all of them, and
  `FindParameterReferences` names who reads one, so a delete can be refused.

**One planner** (`src/core/fem/SimStudy.{h,cpp}`): `fem::PlanSimStudy` and
`fem::SimStudyInputKey` take a `fem::SimContext` (the subject resolved by
the caller: the part, or the assembly with its placed bodies and each
occurrence's part; the symbols; the subject stamps). A part subject is
planned as today's part study (`PlanStudy`). An assembly whose one meshed
participant has no rigid, bonded or contact neighbour is the same problem,
and is planned as that part's study, so pins, the frame supports, thermal
studies and loads on part of a face work there, and the part and the part as
a one-participant assembly hash the same. It takes that path only when the
occurrence shows a part, at the part's own frame and in the part's own
material; otherwise, and beside a neighbour, the assembly planner builds it
and what that planner does not build is refused, saying why it took that
path. `fem::RunSimStudy` plans, solves and stores the answer stamped with
its input hash (`fem::StoreSimStudyResult`, which an async caller uses too).

- **A study that reads another reads it from the simulation.** A static
  study cut from a topology result (`shape_from`) and a `thermal_load
  {from_study}` read the other study through `fem::StudySiblings`
  (`FemSolver.h`): the part planners (`PlanStudy`, `StudyInputKey`,
  `RunInputKey`, `PrepareStudy`, `RunStudy`, `CheckStudy`) read the
  simulation's studies, results and staleness there, and none when they
  are handed none (a study that names one is then refused). Each sibling is routed as the study
  itself is, so the same studies plan, refuse and hash alike on the part
  and on its simulation. A shape study is stale when the result it was cut
  from is stale or another (`SimDocument::StudyResultsStale`), takes none
  of the document's refinements (it meshes nothing), and is restamped after
  its source (`RestampSimByInputs`). Beside a neighbour neither is built:
  a topology result is one part's, and an assembly study does not solve
  heat.
- **A topology study runs on the part it plans as** (`RunTopology`;
  `fem::PrepareSimTopology` for a run off the frame), meshing for itself,
  and is refused beside a neighbour, naming it: it optimises one part.
- **Meshing alone** is `fem::MeshSimStudy`, or its thread-boundary split
  `PlanSimMesh` / `MeshSimPlanned` / `StoreSimMesh`: exactly the meshes a
  run would solve on, each body's mesh and report handed back and every
  mesh made stored under its key, so the run that follows meshes nothing.
- **Checking** is `fem::CheckSimStudy`: `CheckStudy` on the routed part
  study, or, beside a neighbour, the assembly check (no loads, a topology
  study, the assembly planner's refusal), and a refusal of the route itself
  as a `plan` problem.

### One mesh, shared

Every planned body carries a **mesh key** (`fem::MeshKey`: the shape's
digest, `inputhash::ShapeDigestOf`, and every mesher setting) and the
document's stored mesh under it, which the run solves on instead of meshing
again (`StudyBodyPlan::stored`); a mesh the run does make comes back in
`StudyJobInput::madeMeshes` and is stored, and the result lists the keys it
solved on (`StudyRuntime::meshKeys`). So two studies with the same effective
settings mesh once, a study with a mesh size of its own meshes separately,
an edit to a load never re-meshes, and an edit to the subject moves the key.
A convergence step's refinement is a mesh of its own and is not stored as
the document's; a full result keeps it with the result, a child of the
mesh it started from ([a full result](#a-full-result)). A
study on the document's mesh (`SimDocument::SharesMesh`) sets the document's
mesh keys (`DocumentMeshKeys`) to the ones it solved on, which a save keeps
even when no result reads it. A result that solved nothing (no bodies) is
not saved, so it keeps no mesh either (`KeptMeshKeys`), and a saved result
read back without its bodies is damage, dropped at the read naming its
file: kept, it held its mesh through the first save, which wrote no result
for it, and the second save pruned the mesh -- two saves differed
(`tests/test_sim_storage.cpp`, "A result with no bodies is dropped at the
read: two saves agree").

The mesh is the simulation's setting: its size (`SimMesh::size`, 0 = auto)
is set by `set_simulation {mesh_size_mm}` or the Size of the tree's one
**Mesh** row (`###sim_mesh`, under the subject), which stands for every
study that sets no size or refinement of its own and shows its mesh
through the active study when that is one of them. A study with a size of
its own (`set_study {mesh_size}`, the study's settings) or a refinement
meshes apart and has a Mesh row of its own under it
([panels.md](../ui/panels.md#simulation-tab-the-model-panel)).

### The simulation tab

A simulation tab (`DocKind::Simulation`, glyph `ICON_FA_GAUGE_HIGH`) IS
simulation mode: the mode is on exactly while one is in front
(`ResetActiveTabUiState` turns it on with the tab). The **Simulation**
button of a part or an assembly (`part.simulation`, `assembly.simulation`:
`ui::EnterSimulation`) opens that subject's first simulation, making one
named "<subject> simulation" with a static study where there is none. It is
left as any tab is -- another tab, or the subject row's **Open** in its tree
(`ExitSimulation`, which `exit_simulation` calls too) -- and Escape only
disarms a tool or puts the tool window away. Its window
([panels.md](../ui/panels.md#simulation-tab-the-model-panel)) is the tree of
what the simulation holds in the Model dock, focused when the tab comes in
front (`ui::DrawSimTree`, `src/ui/SimTree.cpp`: the subject, an assembly's
participants with their roles, the simulation's mesh, the Geometry group,
each study with its own mesh where it meshes apart, its supports, loads,
cases, kept faces, keep-outs and result), the
toolbar holding every tool
([the simulation toolbar](../ui/panels.md#the-simulation-toolbar): add a
study, suppress, symmetry and refine, mesh, the supports and the loads, check, run, the result's verbs,
clear storage; the keymap's `simulation` context), and the shared tool
window showing the armed tool or the row in focus
([the tool window](../ui/panels.md#simulation-the-tool-window)). It runs
on its own document (`ui::StudyHostOf` is the simulation, its subject read
through `GeometryPart` and `Assembly`). On an assembly subject the roles are
the document's, set from a participant's row (`ui::SetSimParticipantRole`;
`ModifyStudy` still hands an edit the document's table and keeps it there),
and a picked face names the occurrence it is on (`ui::SimBodyOccurrence`). A
material is set on the part's own tab, its command stack, from the
material check. The viewport draws its subject's bodies, read from the
subject's tab whether it is in front or not -- a part's own bodies, or an
assembly's leaf parts placed in it, without derived ghosts
(`ui::SimSubjectBodies`, cached on `ui::SimRenderVersion`, which moves with
the subject's stamp and, on an assembly, every part's).
`ui::OpenSimulationFor` switches to a part's or an assembly's first
simulation, or makes one; `ui::SimulationSlotFor` finds or makes one
behind the tab in front (what `add_study` over RPC does), and
`ui::AppendSimulation` adds another behind it (`add_simulation`: a second
simulation of one subject is how its studies get a different participant
table, since one simulation's studies share one).

A new study is named by its kind, numbered past the names the simulation
already has ("Static 1", "Modal 2": `fem::SimDocument::AddStudy`), whether
the toolbar, the Simulation button or an unnamed `add_study` makes it.

### Clearing stored meshes and results

**Clear stored meshes and results** (`sim.clear_storage`, the toolbar's
broom, `ui::ClearSimStorage`) drops every stored result and mesh of the
simulation in front (`SimDocument::ClearStorage`) and the session's
pictures of them (its mesh reports, the field or mesh on show); the studies
stay, and each is meshed and solved again on its next run. It asks first,
counting what goes and what it takes on disk, and is not undone: what it drops is derived, and the
results and meshes are shared with the undo snapshots, so an undo could
not bring them back. The simulation reads unsaved, and the next save takes
their files away. Disabled, saying so, when nothing is stored.
`clear_sim_storage {simulation?}` does the same over RPC, to a simulation
in front or behind (the picture on show is cleared only for the one in
front), and answers how many results and meshes went.

Its undo is a snapshot stack, the job's pattern (`ui::SimHistory`): a
snapshot shares the results and meshes, `ui::SimUndoGuard` records one step
for an edit under it (the version or `simEdits` moved, `MarkSimEdited` for
an edit through `StudyForRun`), and a restore moves the version past the
current one, so an undo never reads as saved.

### Running a simulation's study

The app runs a simulation's studies as it runs a part's
(`src/ui/SimRunActions.{h,cpp}`), **keyed by the simulation tab's slot id**:
a run started with another tab in front lands in that simulation, and is
dropped, said in the log, when the tab is gone. The toolbar's Run and
`run_study` run through these. A run's, a mesh's and a topology run's
status are keyed by the simulation and the study
(`GetStudyRunStatus(state, study, simSlot)`), since study ids are unique
only within a document.

- `ui::SimContextFor(state, sim)` resolves the subject from the project now:
  a part subject in the simulation's configuration (0 the live part), or an
  assembly subject flattened once for the context, each top-level
  occurrence's bodies placed in it (`placedBodies`) and its part with the
  occurrence's placement (`partOf`; attachments are already in the poses,
  explode and motion offsets are display only). Its `subjectStamps` are the
  subject's and, on an assembly, every sub-assembly's and part's it places
  (`ui::SimStampOf`: a part's `PartStamp`, an assembly's version), so an
  edit to any of them reads a result stale (`ui::SimStudyStale`).
- `RunSimStudyAndCache` solves on the frame with CalculiX where the study
  asks for it, the GPU offered, a JobStart's convergence and the caller's
  cancel (`fem::RunSimStudy`'s overload with options); `StartSimStudyRun`
  and `StartSimTopologyRun` plan on the frame and solve on a worker, storing
  the meshes the solve made (`fem::StoreSimMadeMeshes`) and the result when
  it lands. `ReuseSimStudyResult` answers from the study's own result or the
  session's for the same input hash (`SimStudyInputHash`: a run's
  convergence override and layer normal are inputs), and every run
  remembers its answer, as a part's does.
- `MeshSimStudyNow` and `StartSimMeshRun` mesh alone, storing the meshes on
  the simulation and keeping the report under `{simulation slot, study}`,
  checked against `SimMeshKeyNow` (the effective mesh settings and the
  subject's stamps). `CheckSimStudyNow` is `fem::CheckSimStudy` against
  that mesh while it is current, plus the solver check.
- `ui::StudyHostOf` on a simulation tab is the simulation (`host.sim`, its
  subject assembly for occurrence names); `ModifyStudy` and `AddStudyOn`
  edit it under `SimUndoGuard`.
- `ui::SimSlotUndoGuard(state, simSlotId)` records an edit on a simulation
  that is not in front onto that slot's history (in front it is a
  `SimUndoGuard`), comparing content by default, so an edit through
  `StudyForRun` is caught; the step is undone when its tab is in front.
- `ui::SimBodyOccurrence(state, i)` is the top-level occurrence the i-th of
  the tab's viewport bodies (`SimSubjectBodies`) belongs to, for picking on
  an assembly subject.

### How a simulation is saved

A project lists a simulation in `project.json` as a document of `type:
"simulation"` (v223), stored under `simulations/<folder>/` beside `parts/`,
`assemblies/`, `drawings/` and `jobs/`. It is a tab (v225): listed in tab
order, `active` may name it, and it may carry a tab `folder`. A project
written before listed them after every tab with `active` counting tabs
only, which is the same index. The tab is a `ui::PartSlot` of kind
`DocKind::Simulation` (its document in `sim`, live in `AppState::sim` while
it is in front), added by `ui::AddSimulation` and renamed, duplicated and
deleted as any tab is; a duplicate is `SimDocument::Clone`, a store of its
own, since a copy shares the original's. Autosave writes its sidecar under
`simulations/`, the document alone without its stored results and meshes
(`DocumentIO::SaveSimulationBody`: both are derived, and a big mesh is tens
of megabytes), and a recovery reads it back. The document itself is `DocumentIO::SaveSimulation` /
`LoadSimulation` (`src/core/io/SerializeSimulation.{h,cpp}`), `kind:
"simulation"`, in two forms:

| form | layout |
|---|---|
| directory (`simulations/<folder>/`, or any `.lob` path) | `index.json`: `subject` {`kind`, `document`, `configuration`?, `name`}, `roles` (an assembly's participants table, as a study's `participants` were written), `mesh` {`size`, `size_expr`?, `refinements`?}, `geometry`? {`suppressed`?, `symmetry`?} (v228, [the geometry step](#the-geometry-step)), `studies` (as a part's are written, ids kept), `mesh_keys`?; `results/<study id>.result.{json,bin}`; `meshes/<key>.mesh.{json,bin}` |
| single file | the same `index.json` body with `results` [{`study`, ...}] and `meshes` inline, their bytes base64 under `data` |

- **Every mesh the document keeps is saved** (`SimDocument::KeptMeshKeys`:
  the document's mesh and each stored result's, `StudyRuntime::meshKeys`,
  saved with the result as `mesh_keys`). A stored mesh keeps its node
  positions as `f64`, since it is solved on again, not only drawn; its
  tets, boundary triangles with their faces, domains and mesh report ride
  in the `.mesh.bin`. `ClearStorage()` takes the meshes and results out of
  the next save, and their files go with it. A re-save of an unchanged mesh
  writes nothing (the atomic writer skips identical bytes), and the mesh
  files stay out of the project's history as results do
  (`*.mesh.json`, `*.mesh.bin`;
  [saved results stay out of the history](../versioning/README.md#saved-results-stay-out-of-the-history)).
- **Refused, naming what is accepted**: an unknown key, an unknown subject
  kind or participant role, a `document` that is not an id, roles on a part
  subject, an occurrence listed twice in the roles, a mesh size below 0, a
  study that does not read (a load case named twice, a participant listed
  twice, a held direction named twice among them), a version before
  simulations.
- **Dropped and reported** (a derived file, never a reason to refuse the
  document): a result or mesh that does not read, whose halves disagree, a
  mesh whose name is not its key, a result of a study the document does not
  have. The study then runs, and meshes, again.
- **Reopened, a result is stale until the subject is handed to it**:
  `fem::RestampSimByInputs(sim, ctx)` (`SimStudy.h`) stamps current every
  result whose study's input hash (`SimStudyInputKey`) is the one it was
  solved at, against the subject's stamps now; a run of it then solves on
  the stored mesh without meshing (`RunSimStudy`'s `meshesMade` is 0). The
  app calls it on open and after the project's variables regenerate the
  parts (`ui::AdoptStoredSimResults`).

Its goldens are `tests/golden/simulation/` (`test_golden.cpp`'s corpus and
writer fixpoint, `format_version_gate`), and the reader fuzz has a
`simulation` and a `simulation-dir` family
([reader fuzzing](../versioning/README.md#reader-fuzzing)).

### Moving studies into a simulation

`src/core/fem/SimMigration.{h,cpp}` moves the studies a part or an
assembly file kept before v226 into simulation documents, and **an open
does it** (`ui::MoveStudiesIntoSimulations`, from `AdoptProject` and the
single-part open), as does every other path that reads a part file in over
the one in front: a restored checkpoint, a one-document recovery sidecar
(`ui::AdoptPartFile`) and a project's part sidecars laid over it
(`ui::RecoverProject`); without it those studies would be gone at the next
save. The reader keeps such a file's studies, and in the
directory form their saved results, as read (`fem::OldStudies`, on the
document until `Document::TakeOldStudies` / `AssemblyDocument::
TakeOldStudies` hands them over; nothing else reads them and the document
never writes them). Each simulation is a tab added behind the one in front,
and the project still reads as saved. `ui::AdoptStoredSimResults` then
restamps each simulation's results by their inputs
(`fem::RestampSimByInputs`), so a result whose study and subject are
unchanged reads current. A save after it writes the simulations, and the
part and the assembly with no studies (an old `studies/` directory is
emptied). A
study a simulation of its subject already holds is not moved twice (a
recovery over a part file saved before its studies moved). A part with a
simulation is two documents, so it saves as a `.lob`: the single-file
`.json` form, which holds one document, refuses it.

- `fem::SimulationsFromPart(old, id, name)`: every study the part kept in
  one simulation of it, in its active configuration ("Bracket
  simulation").
- `fem::SimulationsFromAssembly(old, id, name)`: one simulation per
  distinct participants table, since roles live on the document. Two
  tables are the same when they list the same occurrences in the same
  roles, sizes and friction, in any order; the studies that agree share
  one, numbered from 2 past the first ("Frame simulation 2"), and each
  study's own table is cleared (`Effective` gives it the document's).
- **Ids are kept**, the study's and its loads', so a requirement's
  `{document, study}` still names it: `fem::SimulationHoldingStudy` finds
  the simulation whose subject is that document and that holds the study.
- **A study's own mesh size and refinements stay on the study**, as its
  overrides, and the document's mesh is left at auto: each study is planned
  as it was, so its input hash is the one its saved result was solved at.
  Each saved result moves with its study and is current again once
  `RestampSimByInputs` finds it so. One the one planner hashes differently
  (an assembly of one meshed participant, now planned as the part) reads
  stale once and is solved again when asked.

### The geometry step

The geometry the analysis sees is the simulation's (`fem::SimGeometry`,
`SimDocument::Geometry`, `src/core/fem/SimGeometry.{h,cpp}`): its subject
with some features **suppressed for the analysis** and cut on a **symmetry
plane**. The subject itself is never changed. It is every study's input:
`SetGeometry` reads every result stale, `fem::GeometryHash` (with the plane
where it is now) joins each study's input hash (`SimStudyInputKey`) and the
mesh key (`SimMeshKeyNow`), and an empty step hashes as before, so a
simulation without one keeps its results. It is set by `set_sim_geometry`
and the toolbar's **Suppress**, **Symmetry**, **Refine** and **Shell**
([which faces, and how thick](#which-faces-and-how-thick)), before Mesh
([the simulation toolbar](../ui/panels.md#the-simulation-toolbar)), listed in
the tree's Geometry group, and saved with the simulation (`geometry`,
v228: [how a simulation is saved](#how-a-simulation-is-saved)). What
setting one would make a study refuse that it does not refuse now is
refused when it is set, changing nothing (`fem::SimGeometryRefusal`).

- **Suppress for analysis.** `geometry.suppressed` lists features of the
  subject, each `{feature}` on a part's simulation and `{document, feature}`
  on an assembly's (the part it is in). The analysis part is the subject
  regenerated without them (`fem::AnalysisPart`: a `CopyWithGeometry` of the
  part that adopts its regeneration cache, so what comes before the first
  suppressed feature is not built again), kept between plans by the
  subject's instance, version and the set suppressed
  (`fem::AnalysisPartCache`, `AppState::simAnalysisParts`). Suppressing what
  another feature reads, so that it fails where it built before, or what
  leaves no body, is refused naming them. A plate's fastener holes are the
  case it is for: with them out a 160 x 60 x 6 plate with six 4 mm holes
  meshes, at the automatic size, to 538 elements against 6764 with them
  (`tests/test_sim_geometry.cpp` holds it under a fifth).
- **Faces through the suppressed features.** A study is read on the
  analysis part with its faces' names translated (`fem::StudyForAnalysis`):
  the `;M<tag>` step a suppressed cut added to a face it went through is
  taken out, so a load on a holed top face is on the whole top face there.
  A load, a refinement, a kept face or the symmetry plane on a face a
  suppressed feature MADE (a hole's bore, a fillet's face), or on a piece of
  a face one split, is refused naming the feature: by the plan, the check
  and the run, and by `add_load`, `add_refinement` and a click with a load
  tool, which place nothing.
- **On an assembly** the suppression is a part study's: it applies where
  the study is planned as its one meshed participant's part
  ([the one planner](#the-simulation-document-core)), and beside a rigid,
  bonded or contact neighbour it is refused by name, since the assembly
  planner places each part's bodies as they are. A symmetry cut is a part
  simulation's and refused on an assembly's.

#### The symmetry cut

`geometry.symmetry` is a plane, a datum plane of the part (`datum`) or a
flat face (`face`), the analysis shape is cut on
(`fem::CutPlanOnSymmetry`, after the plan): each planned body is cut with a
box past it on the far side (a non-destructive boolean), the side the
plane's normal points to is kept (a datum's normal, a face's outward one;
`flip` keeps the other), and a roller holds every face the cut made
(`Load::symmetryCut`; its rim is no support's edge, so
[the support-edge check](#a-peak-on-a-supports-edge) leaves it out). Each
load's face is mapped onto what is left of it through the boolean's
history: a force is a total, so a face the plane cuts keeps the share of it
its kept area carries and one wholly past the plane takes none; a pressure,
a support and a refinement follow their face's pieces. A thermal study is
cut too, with no roller (no heat crosses the plane), its heat flux and heat
source totals halved with their area and volume. The answer is the half
model's: the same peak stress and deflection as the whole, half the
reactions (the roller reports as support 0). An 80 x 10 x 10 steel
cantilever cut on its middle deflects within 0.01 % and peaks within 0.4 %
of the whole bar, on 1458 elements against 2965, and its clamp carries
half the force (the test holds 1 % and 3 %).
A result is drawn with its mirror image on request (`set_result_display
{mirror}`, the legend's **Mirrored half**: each boundary triangle again,
reflected with its displacement).

Refused, naming why: a modal or buckling study (a half model finds only the
modes symmetric about the plane; a free-free one with them), a topology
study, a torque, a remote load, a pin or a contact (none is its own mirror
image once cut), a bearing load (its pressure is scaled over the loaded
half of the whole bore: [bearing loads](#bearing-loads)), a load on
part of a face, a static study of a topology shape, a bonded group, a
thermal load from a thermal study, a plane that leaves nothing, and one
that does not halve a body's volume to half a percent: the part is not
symmetric about it.

#### The geometry check

`check_sim_geometry {study?}` (and the Geometry group's window, and the
Suppress tool's) lists what in a study's analysis shape, before the cut, is
smaller than the element size it will be meshed at
(`fem::CheckSimGeometry`, `fem::CheckBodyGeometry`): an edge shorter than
the element at it (the smallest of its faces' refinements, else the
study's size, else the automatic one), a face narrower than it (four times
its area over its perimeter: a strip's twice its width, a disc's its
diameter), and two faces that share no vertex closer than it, a wall the
mesh has one element through (`through: material`) or a slot it bridges
(`air`); faces past 600 are not compared for gaps, and the answer says so.
Each names the feature that made it (`topo::DecodeElementName`), and
`suppressible` is false for the body's own first solid: what to suppress or
refine before meshing. What lies wholly on the far side of a symmetry plane
is left out. The window groups the findings by feature, each with
**Suppress** beside it and a click that frames the smallest.

## Results display

`FieldRenderer` (`src/render/FieldRenderer.{h,cpp}`) has its own pipeline and
vertex format `FieldVertex {position, displacement, scalar, edge}`: the
boundary triangles of the solved mesh, warped in the vertex shader by a
push-constant deformation scale (so the slider needs no re-upload) and
coloured through an analytic Turbo colormap. It shares the scene's clip
planes, so a section cuts a stress plot like everything else. While a field
is shown it stands in for the solved body (or every solved occurrence of an
assembly study). It also draws [the mesh](#the-mesh-you-look-at)
(`FieldStyle`: element edges, a plain lit body, the colour map reversed),
and, outside a study, a scan's deviation map on a diverging map
(`FieldStyle::diverging`; [the map](../inspect/README.md#the-map)), whose
legend is this one: its bar diverging about zero, the tolerance drawn
across it, its gear the map's range and Clear.

**Fields.** A field is one value per node, derived from what the result
keeps and never stored (`fem::NodalField`, `src/core/fem/FemFields.{h,cpp}`):
the viewport, its legend and the [VTU export](#vtu-export) read the same
function.

| field | unit | from |
|---|---|---|
| `von_mises`, `displacement` | MPa, mm | the result's own |
| `principal_max`, `principal_mid`, `principal_min` | MPa, tension positive | the stress tensor's eigenvalues in closed form (`fem::Principals`): the largest is what a brittle material breaks on, the smallest the hardest compression |
| `factor_of_safety` | -- | yield over von Mises, the solve's own (`FemResults::nodeFactorOfSafety`): where materials meet each is read against its own yield ([stress where materials meet](#stress-where-materials-meet)), so the field's least value is the result's `factor_of_safety`; a result read from disk, or a CalculiX one, reads the body's yield |
| `across_layers` | MPa | the normal stress along the build direction ([printed layers](#printed-layers)) |
| `interlayer_factor` | -- | the material's interlayer strength over the tension across the layers |
| `plastic_strain` | -- | a [plastic](#plasticity) result's equivalent plastic strain |
| `contact_pressure` | MPa | a [contact](#contact) run's pressure at each node, the largest of the slave faces it touches (CalculiX prints it per face) |
| `temperature`, `heat_flux` | degrees C, W/m² | a [thermal](#thermal) result's |

A modal or buckling study shows its mode shapes and a topology study its
shape or density, as before. A field the study's kind does not have is not
offered; one its result does not hold is listed greyed with the reason, and
`set_result_display` refuses it with the same words (`ui::FieldRefusal`): a
result with no stress tensor, a material with no yield or interlayer
strength, a stress across layers on an assembly (its parts are each printed
their own way), a bonded group's factor on a result read from disk (it
keeps the least factor, not the field: run it again to draw it). The build
direction is a question asked of the result, not a study input, so it is a
display setting (`layer_normal`, **Layers** behind the legend's gear), and the
RPC refuses the layer fields without it. The contact pressure field is a
run's: a stored result keeps each contact's peak, not the field.

**The legend** (`##FieldLegend`, in the viewport's lower-left corner) is
the result's one piece of chrome that stays, shown whenever the study in
front has a result. The bar leads and the controls fold. Its face is what
is read: a title that is the field picker (`###result_field`, "von Mises
(MPa)" with its arrow, a combo drawn as a title until it is hovered), the
mode (a modal result's frequency, a buckling one's load factor;
`###result_mode`) or the load case (`###result_case`) under it where the
result has more than one, the study and its analysis in one dim line (two
studies of one part draw alike), the bar with its quarter ticks, and where
its ends are. The gear on the title row (`###result_more`) opens the rest
in a popover beside the legend: the deformation (`###deform`), the build
direction of a layered field, a topology shape's threshold, the range with
**Above yield**, and the toggles together, the markers and on a half model
its mirror image ([the symmetry cut](#the-symmetry-cut)). It folds on a
click away or Esc. What is set there away from its default is said on the
face in one dim line under the captions ("deformed ×200 · range to 23.8 ·
mirrored", `ui::FieldLegendSummary`), so a clamped or mirrored picture is
never one that reads as the whole field. A result with none of those (a
topology density) has no gear. The legend is as wide as what it reads
(title, bar, captions), and the bar its full height. The bar is drawn from
the record the overlay last built (`ui::ShownField`,
`src/ui/SimulationView.h`), so it describes the picture that is on screen
and nothing else. The same legend draws [the mesh](#the-mesh-you-look-at)
coloured by quality or size: its title is then plain text and it has no
picker and no gear (the mesh's own **Show mesh** puts it away).

- **What the bar spans.** A magnitude runs from zero to its maximum, a
  signed field (a principal stress, the stress across layers, a
  temperature) from its least value, and a factor from its least value to
  four times it, its low end the hot one: a factor has no upper bound where
  the stress is zero, and every node past four times the governing one
  takes the top colour, the top tick reading "and above" (`23.5+`). Only a
  range the user set has an off-scale colour at a factor's safe end.
- **The range clamp.** `range_min` and `range_max` (the **Range**
  fields behind the legend's gear, in the field's unit; empty is the field's own) replace an end of
  the bar. Values past the hot end take pink and values past the other end
  grey (a factor's hot end is its low one, so what is safer than its bar
  reads grey), and the bar shows each as a cap at that end, so a clamped
  picture cannot be read as the whole field. **Above yield**
  (`range_max: "yield"`) tops the range of a stress at the least yield
  strength of the solved bodies: what is over it has yielded. A range
  belongs to its field and is cleared when the field changes.
- **Markers.** A magenta cross at the field's maximum and a pale blue one at
  its minimum, each tagged with its value, both warped with the deformation;
  under the bar, where each is in millimetres and on which body. Where the
  two ends are close on screen the minimum's tag is pushed below the
  maximum's. A factor is marked at its least value only (its greatest is
  wherever the stress is nearly zero). `markers: false` (the **Max and min
  markers** box) leaves the caption of the hot end.
- **Out of the way.** The legend sits on a backdrop of its own, the unit
  once in its title and not on the ticks. While a mesh or a result is on
  show the loads' labels are hidden, except the load whose row is selected
  in the window (click it; again to let it go): the picture is the subject
  then, and the setup's labels covered it.

`set_result_display` colours the raster viewport, which is what `screenshot`
captures. `render_still` renders the model, not the field.

### VTU export

`export_study_result {id, path, case?}` (the toolbar's **Export VTU**)
writes a solved study for an outside post-processor (`fem::VtuText`,
`src/core/fem/FemVtu.{h,cpp}`): one VTK unstructured grid of
`VTK_QUADRATIC_TETRA` cells, every body a block of the same piece, with
point data `displacement`, `von_mises`, `stress` (the symmetric tensor as XX
YY ZZ XY YZ XZ, which is the result's own order), and where the result
holds them `plastic_strain`, `temperature`, `heat_flux` and each mode as
`mode_<k>`; cell data `body`, `domain`, and a topology result's `density`.
The arrays are ASCII (floats as the shortest text that reads back), and the
file is written atomically to `path`, never returned inline.

A [beam study](#beam-studies) writes its frame (`fem::BeamVtuText`): the
model's nodes as points, each element a `VTK_LINE` (`cell_type` says so),
point data `displacement` (mm) and `rotation` (rad, world axes), cell data
`member` (its index in the model's members), `axial_n` (the signed axial
force, + tension, at the element's larger end), `combined_mpa` and
`fibre_mpa` (the larger of its two ends'). A beam result is the session's
(it is not saved), so a reopened one is run first.

VTK wants a tetrahedron right-handed, and Netgen's are left-handed
([curved elements that fold](#curved-elements-that-fold)), so a tet whose
corner volume is negative is written with corners 1 and 2 exchanged and its
midside nodes following their edges (`kVtkTet10Negative`); VTK's midside
order is otherwise ours.

It writes the **whole** result, which a [stored result](#what-a-saved-result-keeps)
is not unless its study keeps `full`: a full result is whole as it is
stored, after a reopen too ([a full result](#a-full-result)); otherwise the
session remembers the last eight results by input hash as they
were solved (`AppState::studyResultsByInput`), and the export reads the one
behind the study's stored result (`ui::FullStudyResult`). A surface result
reopened from disk has its boundary surface only and is refused, saying to
run again (`run_study {recompute: true}`) or to keep the whole field;
nothing is written.

Boundary conditions are drawn in the viewport (`src/ui/StudyPanel.cpp`):
each BC face is tinted through the mesh renderer's face highlight in its
family's colour; a force is one resultant arrow at the face; a pressure is a
field of arrows over the face, each along its own triangle's inward normal,
on a grid spaced from the view-scaled glyph length; a fixed face gets anchor
hatches; gravity is one arrow from the centre of mass of the meshed set,
drawn in the see-through channel because that point is inside the solid.
Labels with value and unit sit at the glyphs and can be switched off; over
a mesh or a result only the selected load's is drawn
([results display](#results-display)). On an
assembly study a rigid support is drawn as a ghost with its contact faces
tinted as a fixture, and bonded seams in the bond colour.

## GUI

- A part's or an assembly's **Simulation** button (`part.simulation`,
  `assembly.simulation`) opens its simulation tab
  ([the simulation tab](#the-simulation-tab)); the Model dock lists the
  studies, one row per study with its state (solved, stale, failed, not
  run, solving) and Delete in the row menu. The selected study is edited,
  run and read in the floating **Simulation** window.
- On an assembly's simulation the window holds a participants table with a
  role per row, **Clamp here** and **Rest on it** (a [contact](#contact)
  support on it) on rigid rows, and a **Friction** field on contact rows.
- A static study's window has a **Solver** combo (Auto, In-house,
  CalculiX with the version found, or "not found"): CalculiX stays choosable
  without ccx, and Run then refuses in the window's red text with how to
  install it ([CalculiX](#calculix)).
- In the window: analysis type, the study's own mesh size (0: the
  simulation's), **Keep** (Surface or Whole field: [a full
  result](#a-full-result)), a modal study's **Free-free: no support**
  ([free-free modes](#free-free-modes)), material check, gravity (a
  checkbox that sets world-down 9.81 m/s²), and **Boundary conditions**: arm
  Fixed, Force, Pressure, Torque, Remote, Bearing, and on a static study Pin or
  Contact, and click a face (a pin beside an assembly's neighbour is the
  planner's refusal); magnitude and an
  optional custom direction apply to the next placement. **Torque** takes
  "Torque (N·mm)" and an **Axis**: "From the face (cylinder)", or the choices
  a Revolve's axis offers (X/Y/Z, datum axes, construction lines, custom).
  With no axis chosen a click on a cylinder takes its axis, and a click on
  any other face is refused in the panel's red line and places nothing. An
  untyped torque seeds from the part's weight times the clicked face's
  radius. **Remote** takes "Force (N)", a direction and "At (mm)"; an
  untyped point is the clicked face's centroid pushed out along its normal
  by a tenth of the body's bounding diagonal, and the point stays editable
  in the load row's menu. **Bearing** takes "Force (N)" and **Custom
  direction** (unticked: down across the bore's axis); a click on a face
  that is not a cylinder is refused in the red line and places nothing
  ([bearing loads](#bearing-loads)). A torque is drawn as a circular arrow about its
  axis, a remote load as an arrow at its point with thin lines to the face.
  **Pin** takes "Hold it from turning" (unticked: free to turn); a click on
  a face that is not a cylinder is refused in the red line and places
  nothing; a pin is tinted and hatched as a support, its row saying "free
  to turn" or "held from turning". **Contact** takes "Friction (μ)"; a
  click on a face that is not flat is refused in the red line and places
  nothing, and on a flat one it places a contact support on the ground,
  hatched as a support, its row saying "on the ground, friction 0.25". A
  solved contact study lists each contact's closed area, normal and shear
  force and peak pressure, and what its stabilization carried
  ([contact](#contact)). A magnitude typed as an expression (`load_n`)
  is shown, in its row and its viewport label, as what it evaluates to now:
  a study's stored values are evaluated only at its run
  (`StudyHost::Shown`). A placed force can be dragged in the
  viewport to change its magnitude, from the value it shows (one undo step
  on release). Run shows the
  shared progress bar, and under it the [check](#checking-a-study): every
  problem a run would refuse, as rows. Results: mesh size, max von Mises,
  max displacement and each load case's peaks, the reactions and the
  convergence, the probes, for modal the natural frequencies (each mode's
  effective mass, a free study's rigid ones named), for
  buckling the **Buckling factors** with the governing factor, the
  knockdown and its class, the yield and interlayer factors, and the flags
  as text (the mode or case on show is marked). What is shown is the
  legend's ([results display](#results-display)): its title is the field
  combo, the mode or the case is under it, and its gear opens the
  deformation, the **Range** fields with **Above yield**, the markers and
  on a half model **Mirrored half**;
  **Export VTU...** is the toolbar's ([VTU export](#vtu-export)).
- The Mesh row's window: its size (the simulation's, or the study's own
  where it meshes apart), and the toolbar's **Mesh**, which meshes and draws the elements
  ([the mesh you look at](#the-mesh-you-look-at)), what came out ("41 820
  elements, worst 0.31", and "stale" once it is), **Show mesh** (Hidden,
  Edges, Quality, Size), and **Mesh report**, folded, whose rows frame
  their place when clicked ([the mesh report](#the-mesh-report)).
- **Probes** (a solved static part study): arm **Probe**, hover a face to
  read its max and mean von Mises at the cursor, click to pin it. Each pin
  is a row, "<face>  max 2.1  mean 1.4 MPa" in the case shown, with a small
  marker at the face's peak in the viewport; its menu has Remove and **Add
  requirement**, a `study_probe` requirement on that face's peak, bounded
  at most the body's material yield (at most today's value without one).
  Pins are panel state; the requirement is what is saved.
- Clicking an occurrence other than the meshed one on an assembly study is
  refused in the panel.

## RPCs

All in `src/remote/RemoteSimulation.cpp` (`SimulationMethods` table). They
act on a simulation: `simulation` names one, else the simulation tab in
front, else the active part's or assembly's one simulation (several are
refused, naming them), which `add_study` makes behind the tab in front when
there is none; only the display calls switch tabs
([simulations](../scripting/rpc.md#simulations)).
A drawing or job tab is refused, naming where studies live. Pins, the frame
supports, a thermal study's loads and a load's `region` are not refused for
being on an assembly: the planner judges them, so a lone participant takes
them. A verb that acts on a study takes `id` (or `study`); a
verb that names a study for context (`add_load`, `add_refinement`,
`set_result_display`) takes `study`; `add_refinement` without one refines
the simulation's mesh.

| method | what it does |
|---|---|
| `list_simulations {subject?}` | every simulation (or one part's or assembly's): its subject, configuration, `mesh_size_mm`, an assembly's participants, its studies (each `shares_mesh`), what it keeps `stored`, its `geometry` (what is suppressed, the symmetry plane), and whether it is in front |
| `add_simulation {subject?, name?, configuration?, mesh_size_mm?, participants?}` | another simulation, behind the tab in front, with no study; refused in a batch (it makes a tab) |
| `set_simulation {configuration?, mesh_size_mm?, mesh_size_mm_expr?, participants?}` | what its studies share: the subject's configuration (a part's; an assembly simulation takes 0), the mesh's size, an assembly's role table; one undo step, and every result it reaches reads stale |
| `clear_sim_storage` | [clearing stored meshes and results](#clearing-stored-meshes-and-results); not undone, refused in a batch |
| `set_sim_geometry {suppress?, unsuppress?, part?, symmetry?, flip?}` | [the geometry step](#the-geometry-step): features (ids or names; on an assembly's simulation of `part`) out of the analysis or back, the symmetry plane `{datum}` or `{face}` (null removes it) and its side; one undo step, refused changing nothing where a study would then refuse; answers `geometry` as `list_simulations` does |
| `check_sim_geometry {study?}` | read-only: [the geometry check](#the-geometry-check), each finding {kind: edge \| face \| gap, size_mm, element_size_mm, element?, feature?, suppressible, through?, at_mm} |
| `add_study {type?, name?}` | `type`: static \| modal \| topology \| buckling \| thermal (`kind` accepted; thermal a part study's) |
| `remove_study`, `list_studies` | list reports type, mesh size, loads, `has_results`, `stale`, participants |
| `set_study` | `solver` (auto \| in_house \| calculix: [CalculiX](#calculix)), `mesh_size`, `type`, `converge` (a static or buckling study's: auto \| always \| never, [a peak that has settled](#a-peak-that-has-settled)), `gravity` [x,y,z] m/s², `num_modes` (a modal study's frequencies or a buckling study's factors: refused on another unless the same call sets the type, which is applied first), `participants` (the simulation's, one table for its studies: the reply's `participants_shared_with` names the other studies it changed, and `add_simulation` makes a simulation for another table; a `contact` one takes `friction`: [contact](#contact)), `free` (a modal study's: [free-free modes](#free-free-modes)), `keep` (surface \| full: [a full result](#a-full-result)), `load_cases`, `shape_from`, `nonlinear` (a static study's, solved on CalculiX: [nonlinear static](#nonlinear-static)), `thermal_load` (a static study's: [thermal](#the-thermal-load-on-a-static-study); on an assembly, uniform only: [a thermal load on an assembly](#a-thermal-load-on-an-assembly)), and `volume_fraction`, `filter_radius`, `max_iterations` (a topology study's, refused the same way, naming `type: topology`) |
| `add_load {study, type, face \| contact_with, occurrence?, magnitude?, direction?, case?, region?, fix_rotation?, friction?}` | returns the load id; `type` contact is a compression-only support on the ground under a flat face, or on a rigid participant (`contact_with`), with `friction` ([contact](#contact)); `type` torque takes `torque_nmm` and `axis_origin_mm` + `axis_dir` (omitted on a cylinder), remote takes `force_n`, `direction?` and `point_mm` ([torque and remote loads](#torque-and-remote-loads)); bearing takes `force_n` and `direction` across its cylindrical face's axis ([bearing loads](#bearing-loads)); pin takes a cylindrical face and `fix_rotation?`, on a static part study ([pin supports](#pin-supports)); `region` puts it on part of its face ([loads on part of a face](#loads-on-part-of-a-face)); a thermal study's `temperature` {face, temperature_c}, `heat_flux` {face, power_w \| flux_w_m2}, `convection` {face, film_w_m2k, ambient_c} and `heat_generation` {body, power_w} ([thermal](#thermal)) |
| `remove_load {study, id}` | by load id |
| `add_refinement {study?, face, size, occurrence?}`, `remove_refinement {study?, face}` | local element size, mm: a study's own (it meshes apart), or with no `study` the simulation's mesh's (the toolbar's Refine); one a face, so a face refined already takes the size given (a file refining one face twice is refused); a face a suppressed feature made is refused |
| `mesh_study {id, async?}` | meshes and keeps the mesh: per body nodes, elements, worst quality and `report`, and `findings` ([the mesh report](#the-mesh-report)); refused when the mesh does not fill its body |
| `set_mesh_display {study?, view}` | `view`: off \| edges \| quality \| size ([the mesh you look at](#the-mesh-you-look-at)) |
| `check_study {id}` | read-only: `ok` and `problems`, each {code, message, load_id?, body?, face?, fix?} ([checking a study](#checking-a-study)) |
| `run_study {id, async?, recompute?, outlive_client?, timeout_s?, converge?, layer_normal?}` | mesh + solve, and on a static study settle its peak ([a peak that has settled](#a-peak-that-has-settled)): `converge` overrides the study's for this run, `layer_normal` is the build direction whose across-layers peak a printed part's check settles; returns the `study_results` summary when synchronous, `job` (its id) when async; unchanged inputs answer `reused: true` from the stored result ([studies as jobs](#studies-as-jobs)); `timeout_s` bounds a CalculiX run ([CalculiX](#calculix)); a nonlinear run that stops converging is refused with the load it reached ([nonlinear static](#nonlinear-static)) |
| `export_study_inp {id, path, body?, case?}` | the CalculiX deck a static, buckling or thermal study would run (a thermal study's heat deck, a thermally loaded static study's with its temperatures: [thermal](#on-calculix)), meshed now, no ccx needed ([the deck](#the-deck)); a large-deformation study's NLGEOM deck, a snap-through one's refused ([nonlinear static](#nonlinear-static)) |
| `study_status {id \| job}`, `cancel_study {id \| job}` | progress of an async job, or by `job` any study job's (motion included) and how it ended -- a nonlinear run's `load_fraction` ([the run](#the-run)); cancel stops it |
| `study_results {id, layer_normal?}` | static: maxima, the largest principal stress, per-body, each support's `reactions`, `reaction_total` and a run's `applied_total` ([the balance](#the-balance)), factor of safety, `peak_at_support_edge` ([a peak on a support's edge](#a-peak-on-a-supports-edge)), `convergence` ([a peak that has settled](#a-peak-that-has-settled)), the `solver` that ran (on CalculiX also its residual and the agreement with an in-house run: [results and receipts](#results-and-receipts)); with `layer_normal`, the stress across those layers, its factor of safety and its away value `max_across_layers_away_mpa` ([printed layers](#printed-layers)); modal: `bodies[i].frequencies_hz` and `bodies[i].modes` (each `frequency_hz`, `rigid`, `effective_mass_kg`, `mass_fraction`), `mass_kg`, `effective_mass_fraction`, on a free study `rigid_modes`, and at the top `free` ([free-free modes](#free-free-modes)); buckling: per body `buckling_factors`, `buckling_factor`, `knockdown`, `yield_factor`, `interlayer_factor`, `governing_factor`, the flags, and at the top `governing_factor` = `factor_of_safety` ([buckling](#buckling)); nonlinear: per body `nonlinear` (the path, the equilibrium check, a snap-through run's peak) and at the top `nonlinear` {kind, peak_factor, governing_factor}, a snap-through run's `factor_of_safety` its governing factor ([nonlinear static](#nonlinear-static)); a contact: per body `contacts` (each pair's closed and open area, pressure and force) and `nonlinear.stabilization` ([contact](#contact)); thermal: the peaks (null when the study solved no body), `flows`, `balance`, `temperature_margin_k`, and a static study's `temperature` under a thermal load ([thermal](#what-a-thermal-result-says)); a beam study's probes `nodes`, `rotation` and `members` ([beam studies](#beam-studies)) are refused on any other study, a topology one included, naming `model: beam` |
| `probe_study {id, face, occurrence?, at?, case?, layer_normal?}` | the face's von Mises and largest principal stress, max (and where) and mean, and with `layer_normal` the stress across the layers; how it moved, as a rigid body; carried to `at`; on a plastic result its plastic strain and residual motion; on an assembly study the face of `occurrence` ([#probing-a-face](#probing-a-face)) |
| `enter_simulation {study?}`, `exit_simulation` | the simulation's tab in front in simulation mode (made, with a study, on a part with none), and back to its subject |
| `set_result_display {study?, field, deform_scale?, mode?, case?, threshold?, range_min?, range_max?, layer_normal?, markers?, mirror?}` | `field`: one of [the fields](#results-display), or shape \| density \| none; `mode`: a modal or buckling study's mode shape; `case`: which load case a static study shows; the legend's range clamp and markers; `mirror` a half model's mirror image ([the symmetry cut](#the-symmetry-cut)) |
| `export_study_result {id, path, case?}` | the whole result as a `.vtu` of quadratic tetrahedra ([VTU export](#vtu-export)) |
| `check_topology {study, threshold?, recompute?, outlive_client?}` | a topology result's shape and solid design domain, statically, per case, as a job ([the topopt page](../topopt/README.md#a-static-study-of-the-optimised-shape)) |

## Tests

The three longest -- `tests/nonlinear_smoke.py` and the CalculiX cases for
the bimetal strip and the lug on a pin -- carry `heavy_fem`: the fast lane
leaves them out, and a merge runs them when it touches the FEM
([the area suites](../ui/testing.md#the-area-suites)).

- `tests/test_study_inputs.cpp` (`[studyjobs]`): the input hash moves on
  each input class and on nothing else; a saved topology result, and a
  result of each kind, reopens in its simulation with its hash, current
  against the reopened part, and stale when saved against other inputs; a
  shape whose reads flip a plane's frame hashes as itself read back.
  `tests/test_sim_project.cpp`: a simulation's autosave writes no result.
- `tests/study_jobs_smoke.py`: job ids, a job cancelled with its
  connection and one that outlives it, a cancel by id, an unknown id
  refused, a hung-up synchronous run stopping, reuse, `leave_at` in one
  solve, and every later `leave_at` reused while a real edit runs again.
- `tests/test_fem.cpp` (`[fem]`): element-level checks (tet10 stiffness and
  stress without a mesher), mesher cases, and analytic benchmarks — uniaxial
  bar σ = F/A, cantilever deflection against Euler–Bernoulli, a Lamé
  thick-wall cylinder, modal f₁ against beam theory, self-weight deflection. It asserts physics with tolerances and
  never golden meshes, because Netgen output is not bit-stable across
  versions. Also: a mesh spans two solids only when they share the face; the
  assembly cases (clamped nodes on the interface only, the refusals by name,
  a bonded pair with two materials and an answer softer than the rigid
  one). A study's undo, staleness against its subject documents and shared
  store are the simulation's: `tests/test_sim_document.cpp` and
  `tests/test_sim_project.cpp` (`[simdoc]`).
- `tests/test_fem_pin.cpp` (`[pin]`): a pinned lug's reaction answers the
  pull, on about half its bore, its bearing stress against
  (4/π) F/(d t) and the hole's sides against the net section F/((w − d) t);
  a lever on two pins whose reactions, force and moment, are its statics,
  its clamped peak
  growing with the mesh and flagged while the pinned one holds (`[slow]`);
  a cantilever's clamp-edge peak flagged and a hole's peak not; the
  refusals (a flat face, one free pin, two on one axis, a load that lifts
  the part off, modal and topology); the iterative solve against the
  direct one, and the GPU declining.
- `tests/test_fem_converge.cpp` (`[converge]`, `[mesher]`): Netgen's
  property table left empty after a mesh, a failed one included, a shape
  refined then meshed plain giving the plain mesh, and two meshes at once
  each giving its own; the hole plate's bore refined to 0.3, 0.2 and 0.15
  mm meshing with no tet worse than 0.1 and reading 24.55 MPa within 1 %
  (`[slow]`); the hole and the fillet converging within 1 % of their
  converged values and their handbooks' tolerance in at most three
  refinements; `never` not checked and `auto` stopping for time; a clamped
  cantilever settling away from its clamp; the clamp's away value within 3
  % across auto, 1.5 and 0.75 mm (`[slow]`); a support's reach; the stress
  across layers read away from a clamp, before and after the result is cut
  to its surface.
- `tests/test_fem_buckling.cpp` (`[buckling]`): Euler's column and its
  strong axis, a wide plate's stiffness, a thin cylinder's classical load
  and its SP-8007 knockdown (`[slow]`), Rankine-Gordon on a stocky strut, a
  pull that buckles nothing, the refusals, the saved result's round trip,
  and the 217k-DOF cost check (`[slow]`); `tests/buckling_smoke.py` over
  the RPCs ([buckling](#buckling)).
- `tests/test_fem_calculix.cpp` (`[contact]`): a block on the ground
  lifting off only past its kern, a steel ball on a rigid flat against
  Hertz (`[slow]`), a block standing on a slab as a contact participant,
  the refusals, the ground under a flat face only, and the contact rows'
  round trip; `tests/nonlinear_smoke.py` (a column standing on the ground
  over the RPCs), `refused_calls_smoke`, and the GUI's
  `sim/a_contact_rests_a_flat_face_only` ([contact](#contact)).
- `tests/test_fem_calculix.cpp` (`[plasticity]`): a bar past yield, under
  its yield the elastic stress, a bar's collapse at M_p (`[slow]`), the
  refusals and the result's round trip; `tests/nonlinear_smoke.py` (a column
  pulled past yield over the RPCs, its requirement, PLA refused) and
  `refused_calls_smoke` ([plasticity](#plasticity)).
- `tests/test_fem_thermal.cpp` (`[thermal]`): the closed forms above, the
  refusals, the iterative solve against the direct one, the library's
  cited numbers, a rod's peak settling, the result's round trip, and a
  static study under a thermal study's temperature with its input hash,
  and a 228k-node study's CPU time, bounded at twice the 99 s it took on an
  E-core (`[slow]`); a steel/brass strip on a hand-made two-domain mesh
  against Timoshenko and its steel/steel control, and the re-cited
  stainless, brass and bimetal rows with the bimetal's refusal
  (`[materials]`);
  `tests/test_fem_calculix.cpp` (`[thermal][calculix]`) the same-mesh
  agreement above, and the bonded steel/brass strip in an assembly against
  Timoshenko, in-house and on CalculiX; `tests/test_fem.cpp`
  (`[assembly][thermal]`) a uniform thermal load taken on a bonded pair
  and a rigid-supported part, and the assembly's refusals (a member
  without expansion, a thermal study, `from_study`, beside a contact
  participant, a modal study, a bimetal member); `tests/thermal_smoke.py` over the RPCs (a PLA block's
  peak and margin, its requirement, a static study under its temperature,
  the field shown, and with ccx the study and its exported deck);
  `refused_calls_smoke`; and the GUI's `sim` cases ([thermal](#thermal)).
- `tests/test_fem_calculix.cpp` (`[nonlinear]`): the elastica, a shallow
  arch's snap, a seeded column's approach to its linear factor (`[slow]`
  both), a small load against the linear answer, the refusals and the
  result's round trip; `tests/nonlinear_smoke.py` over the RPCs
  ([nonlinear static](#nonlinear-static)).
- `tests/test_fem_mesh_report.cpp` (`[meshreport]`, `[check]`): an
  element's measures on a regular, a curved and a folded tet; a two-solid
  mesh that shares its interface and one that only touches; a box's mesh
  matching its volume, a tube's within its slack and each refused with a
  hole planted; a plate's wall one element through and a refinement that
  asked for nothing; `check_study` returning every planted problem at once,
  each with its fix, read-only, empty for a study that runs, and a region
  off its face found once there is a mesh.
- `tests/test_fem_fields.cpp` (`[fields]`, `[vtu]`): the principal stresses
  of known tensors, of a pulled bar (F/A and nothing) and of a pressurised
  cylinder at its bore against Lame (`[slow]`); the factors against their
  allowables, unbounded where there is no tension; every refusal; and the
  cylinder's export read back with a parser of its own -- counts, arrays,
  the values at a node, every cell right-handed with each midside node at
  its edge, and on the bore's chords the node on the surface.
- `tests/sim_mesh_smoke.py` over the RPCs: the kept mesh and its report, a
  load edit leaving it current and a mesh size marking it, three planted
  problems in one `check_study` reply and none once each fix is made, the
  totals cancelling, every field and its refusals, the range clamp, the
  export and its refusal on a reopened result; `tests/sim_view_smoke.py`
  (`pygui`) on the pictures: element edges, the quality colours, a section
  made of whole elements, the over colour under a clamp and the markers.
- `tests/fem_smoke.py`, `tests/fem_async_smoke.py`: the RPC surface
  headless, including an assembly tab; the async one also a reused run, a
  job's status by id and a cancel by id. Both skip (exit 77) on a build without
  Netgen, which is how the stock-Ubuntu CI jobs build; run them locally.
- GUI (`src/app/guitests/GuiTestsSimulation.cpp`, category `sim`): force
  direction and arrow placement, pressure as a field, face tints, gravity at
  the centre of mass, a static run against beam theory, the assembly study
  window and its clamp, the list-row editor; a torque on a cylinder, a
  torque refused on a flat face and placed with an axis, a remote load's
  default point, a pin refused on a flat face and placed on a cylinder, a
  probe pinned and made a requirement; the mesh made, drawn, coloured and
  its worst element framed from its row; the check listing a missing
  support beside Run; a field chosen, clamped, topped at yield, marked and
  exported.
- `tests/rpc_gate_smoke.py` checks the study verbs are accepted on an
  assembly tab.
- Bearing loads, free-free modes and full results: `tests/test_fem_loads.cpp` and
  `tests/test_fem_pin.cpp` (`[bearing]`, [bearing loads](#bearing-loads)),
  `tests/test_fem_free_modal.cpp` (`[free]`,
  [free-free modes](#free-free-modes)), `tests/test_sim_full_result.cpp`
  (`[keepfull]`, [a full result](#a-full-result)), the golden
  `v229-free-modal-bearing-keep`, `tests/sim_loads_results_smoke.py`
  over the RPCs (every refusal changing nothing, the full result through a
  save, a closed app and a new instance), and the GUI's
  `sim/the_load_tool_places_a_bearing_load`,
  `sim/a_free_study_names_its_rigid_modes` and
  `sim/a_full_result_is_cut_through_its_elements`.
- The geometry step ([the geometry step](#the-geometry-step)):
  `tests/test_sim_geometry.cpp` (`[simgeom]`) -- a plate's fastener holes
  suppressed meshing under a fifth of the elements while the part keeps them,
  a load on a bore refused naming the feature and a load on the
  holed top face read whole, a suppression that breaks the part refused,
  the input hash moving and coming back, the half cantilever against the
  whole through the run, the cut's refusals, the check naming
  the bores with their feature, the lone-participant assembly taking the
  suppression and one beside a neighbour refusing it, and the format's
  round trip and refusals; `tests/sim_geometry_smoke.py` over the RPCs, every
  refusal changing nothing; the GUI's `sim/the_toolbar_suppresses_a_feature`,
  `sim/the_geometry_step_cuts_a_half_model` and
  `sim/the_legend_holds_the_result_controls` (the folded legend, its
  gear's popover driving the result, the face's summary, the sizes on
  disk).

## Beam studies

A tube frame built with the tube system ([../tube/README.md](../tube/README.md))
is a space frame of welded beams, and a beam study models it as one:
`add_study {model: beam}` (`set_study model` changes it), a static study of
the part's tube members (`src/core/fem/FemBeam.{h,cpp}`,
`FemBeamStudy.{h,cpp}`; the RPC halves in `src/remote/RemoteBeam.cpp`). A
coped multi-body frame solved as tet10 solids is one unconnected body per
member; fused, its peaks are the joints' singularities. A beam model
answers the frame's stiffness and each member's forces.

### The model is built from the design

- **Members**: every body whose provenance is a Pipe on a bent path
  (`tube::MemberBodies`, the walk the cut list makes), with that Pipe's OD
  and wall, along its DESIGN path, sampled so a bend's chords sag under a
  hundredth of the OD. A mirrored or patterned copy runs on that path moved
  as the copy was, and is a member of its own named by its body
  ([where a copy runs](../tube/README.md#where-a-copy-runs)). A body whose
  path the part cannot say (a Split's piece, two Pipes in one solid, a tube
  a Derived brought in) refuses the study, the load and the sizing by name,
  as a member left out or solved elsewhere is a wrong frame. Any other body (a tab, a gusset, a panel) is not modelled and
  is listed in `frame.not_modelled`: leaving it out is a lower bound on
  stiffness.
- **Joints** are the frame's joint graph
  ([the joint graph](../tube/README.md#the-joint-graph)): the Copes state
  which members meet, the joint is the closest approach of the two paths,
  and an end no Cope names joins the nearest path within one OD. A member's
  stretch past its end joints (a mitred end drawn long) is not modelled.
- Where the paths meet (within a hundredth of the smaller OD) the two
  members share a node; where they miss (a gap joint, a support landing off
  its node) the two nodes are tied by an exact **rigid link**: the slave's
  six DOF are eliminated through the master's, `u_s = u_m + theta_m x d`,
  rather than a stiff beam that costs conditioning and is not rigid. A
  joint reports its `eccentricity_mm` and whether it is `linked`.

### The element and the solve

Two-node 3D **Timoshenko** beams, 12 DOF, the thin- or thick-walled
circular section from OD and wall (A, I, J = 2I, Cowper's shear
coefficient for a hollow circle), exact at the nodes for a prismatic member
under end loads; a circular section has no preferred orientation, so a beam
takes no "which way is y". Gravity is a consistent line load (q L / 2 and
the fixed-end moments q L^2 / 12 at each end). The solve is direct,
`SimplicialLDLT` on the CPU, every case on one factor (`solver: cpu (beam,
SimplicialLDLT)`); the GPU solver is a tet10 SpMV and is never offered. A
free rigid motion (a frame pinned on one line is free to turn about it) is
refused before the solve, naming the axis, and so is a residual over 1e-6.
A beam study is solved on the call, in milliseconds (an `async` run
answers with the result). Its result is NOT saved with the project, by
design: it is cheaper to solve than to read back, and a saved field would
be a second copy of what the model rebuilds. A reopened project's beam
study has no result (`has_results` false, `study_results` refused "study
has not been run") until it is run; a requirement on it runs it.

### Supports and loads at points

A beam study's loads are anchored at points, never faces, since a frame's
loads arrive at pickups, belt anchors and a hoop's top. `point_mm` (the
part's frame; each coordinate a number or an expression of the variables,
so a pickup variable moves the load with it) resolves to the nearest point
of the nearest member's path, which becomes a node. A point farther than
one OD from every path is refused unless `link: true`, which puts a node at
the point tied to that nearest point by a rigid link (a tab, exact).
`joint: [member, member]` names a joint instead.

- Supports: `fixed` (six DOF), `pinned` (three translations), `held {hold:
  [x, y, z, rx, ry, rz]}`, world axes, at zero. Two supports tied into one
  rigid group are refused.
- Loads: `force {force_n}`, `moment {moment_nmm}`, gravity (`set_study
  gravity`), and `couple {points_mm, torque_nmm, axis_origin_mm, axis_dir,
  direction?}`: equal forces at the points summing to the torque about the
  axis, each square to the axis and its lever, or, with `direction`, each
  along it signed by its lever (a frame twisted through vertical wheel
  loads). Load cases group them as on a solid study. A `mate_reaction`
  load ([a load from a reaction case](#a-load-from-a-reaction-case)) is a
  force and a moment at its mate's joint point.
- A face load type (pressure, torque, bearing, ...) on a beam study and a
  point, joint, link, `pinned`, `moment` or `couple` on a solid study are
  refused, naming what the model takes; modal and buckling beam studies are
  refused (the element would need its consistent mass and geometric
  stiffness).

### A spread load

`spread {point_mm, force_n, moment_nmm?, points_mm, link?}`: the force
and moment acting at `point_mm` carried to the points by forces alone, the
least-norm share -- their sum the force, their moments about the point the
moment -- as a bolt group shares a load (a battery box's inertia over its
mounting bolts). Each point lands on the frame as a point load does
(`link` for one off the paths), and the point takes expressions of the
variables, so a moved mount moves it. `fem::beam::SpreadForces`
(`src/core/fem/FemBeam.cpp`) solves `A f = [F; M]` by a complete
orthogonal decomposition, using the nodes the points landed on; a moment
the points cannot carry (one point, or all on the line the moment turns
about) is refused with what is left, never dropped. Saved as `spread` with
`point_mm` (`point_mm_expr`), `force_n` and `moment_n_mm` (format v285).
Tests: `tests/test_fem_beam.cpp` (the share generators/fs_ev's
`bolt_group` computes with numpy for five bolts, and with a moment the
sum and moment), `tests/reaction_loads_smoke.py` (the support carries its
force and moment).

### Supports per load case

A beam study's support may name a load case (`add_load {type: fixed, ...,
case}`), and then holds in that case only; one naming none holds in every
case. A car frame's cases -- each held at other wheels, each its own
gravity -- are then one study. The cases are grouped by the supports that
hold them and each group is solved on one factorisation
(`SolveByGroups`, `src/core/fem/FemBeamStudy.cpp`), in-house and on
CalculiX alike, the answers put back in the study's case order; a case's
`reactions` are its own supports'. A case no support holds, or whose
supports leave a rigid motion, is refused naming the case, and a support
naming a case the study does not have is refused naming its cases. A
solid study's supports still hold in every case (its stiffness is
factored once, and a support naming a case is refused, saying a beam
study's may). The support's `case` is the key every load already has, so
the format did not move: a build before this refuses such a study when it
runs or checks it, never solves it with the support held everywhere.

### Beam stresses

Per element end, the section forces in its own axes. A member's combined
stress is the largest von Mises over its section's outer surface
(`fem::beam::SectionVonMises`): at each degree round the tube, the axial
stress N/A and the bending stress there, (My z - Mz y)/I, with the torsion
T c/J and the transverse shear's thin-wall flow there (2V/A at the neutral
axis, zero at the extreme fibre), sqrt(sigma^2 + 3 tau^2). Bending and its
own shear peak a quarter turn apart, so the section's largest is the
fibre's bending or the neutral axis's shear, not their sum; torsion and
shear do add on one side. `fibre_stress_mpa` is the extreme fibre's alone,
sqrt((N/A + M c/I)^2 + 3 (T c/J)^2), what an Euler-Bernoulli frame model
reports: the two agree away from a load, and next to a large point load the
shear makes the combined the larger (on the FS frame's main hoop under the
SES top load, 263 MPa against 172 at the fibre). A member's factor of
safety is its material's yield (the study's own material when it states
one) over its combined stress.

`axial_n` is the axial force's largest magnitude along a member;
`axial_max_n` and `axial_min_n` are the same force SIGNED, tension positive:
the most tensile and the most compressive anywhere along it (a member in
compression throughout has both below 0; under gravity N varies along it).
`axial_min_n` below 0 is the compression an Euler check reads
(`fem::beam::MemberPeaks`, from each element end's `axialSigned`).
`study_results {members: [names]}` answers some members only, each a body
or a Pipe name (an unknown one refused naming them): their rows, each
case's maxima and the receipt's least factor of safety over them, with
`members_asked`; the top-level `max_von_mises` stays the whole frame's
(`tests/beam_study_smoke.py`).

`strain_energy_mj` is the work stored in the member: its axial, bending,
torsion and shear energies over its elements, each element's moments the
parabola its end moments and shears give (`fem::beam::ElementEnergyMJ`). The
members' sum is the work the loads do, half of each load times its motion
(`Beam: the members' strain energy is the work the loads do`).

### What a case allows

`set_study` gives a beam study, and each of its `load_cases` over it, what
its members are held to: `allowable_mpa`, the combined stress a member may
reach (default each member's own yield), and `buckling_safety_factor`, how
many times its compression a member's Euler load must be (default 1). Both
take an expression (`allowable_mpa_expr`), and 0 gives the inherited one
back. A frame's rule cases can then be judged at a welded yield and its
driving cases at the tube's over a factor in one project, and the rows, the
requirements and [the sizing](#sizing-the-members) read one number. A solid
study that states either is refused, and so is a study made solid while it
does.

Each case answers the two it was held to, and each member row how much of
them it uses, at or under 1 holding:

- `stress_ratio`: the combined stress over the allowable; null when none is
  stated and the material has no yield.
- `buckling_ratio`: the largest compression (`axial_min_n`) times the
  factor, over Euler's load pi^2 E I / L^2 of the member's section, pinned at
  both ends over `buckling_length_mm`, its longest stretch between two
  joints or a joint and its end (a load's or a support's point braces
  nothing). 0 for a member never compressed. Null for a bent member, which
  Euler's load does not describe (`fem::beam::EulerLoadN`, `RatiosOf`).

The frame's own buckling modes, and a compressed member's bending grown by
its axial force, are in neither ratio (`not_checked`). A `study_result`
requirement bounds each ([the kinds](../requirements/README.md)); the
worst member's `buckling_ratio` names the bent members it could not judge
in its detail's `not_judged` (`test_answer_readback.cpp`: until that key
was in the detail's struct, every such row was refused as "`not_judged` is
not a field").

### Sizing the members

`size_members {studies, ladders?, groups?, stiffness?, max_rounds?, apply?}`
finds the tube sizes a frame needs from stocked ones. Each round solves every
study and steps each member whose worst ratio is over 1 one size up its
ladder, until everything holds or nothing can step
(`fem::beam::SizeMembers`, `src/core/fem/FemBeamSizing.cpp`). The rule is
monotone: a member never steps down, so the search starts from the sizes the
Pipes have, and a frame is sized from the smallest sizes its members may
take.

- **Studies** may be of several parts: a frame, and the part holding only the
  members a rule counts. A member's name in two of them is one tube. Each is
  an in-house beam study; a CalculiX one is refused, an external program run
  again each round.
- **Ladders** are stocked designations ([tube sizes](../tube/README.md)) of
  the body's material, each larger than the one before in area and in second
  moment. Unnamed members climb every stocked size above theirs that their
  tightest bend takes. A ladder of the present size alone holds a member at
  it. A Pipe sized by an expression is refused unless its ladder is that, for
  a step up would overwrite the expression.
- **Groups** are sized together, as a left and right pair is. A Pipe and its
  mirrored and patterned copies are one group by nature, one size on one
  Pipe; each copy is judged where it stands, and the worst of them steps the
  group.
- **Relief.** When only members at the top of their ladders are over, the
  neighbour at one of their joints that stores the most strain energy in that
  case steps, as a stiffer neighbour takes load from them.
- **Stiffness** names requirements (`torsional_stiffness` at least,
  `max_displacement` or `displacement_at` at most), so the target is stated
  once. With every member holding and one unmet, each round steps the group
  that stores the most strain energy, in the case that governs, per gram it
  would weigh at its next size: to first order the work a load does falls by
  U dA/A' when a member storing U goes from area A to A' = A + dA, for a mass
  that grows by rho L dA.

The search changes sizes in the beam model alone: the paths, joints and
loads are the design's, so no round rebuilds a Pipe. It is a job
(`size_members`), cancelled between rounds. Without `apply` the document is
unchanged.

`feasible: false` is an answer, not a best effort: `over` names each member,
study and case still above 1 and whether its ladder has anything left
(`at_top`), `stopped_by` says what ended it, and `apply` then changes
nothing, saying why (`not_applied`). `apply: true` on a feasible one sets
every Pipe in every part as one undo step and solves the studies again on
the rebuilt parts; if something does not hold there, the edit is taken back.
`groups` gives each group's size before and after and the step that set it,
`rounds` every step, `parts` the mass node to node, and `not_judged` the bent
members in compression that no ratio judged.

Tests: `[sizing]` (a three-member frame whose section forces are statics
against a hand walk of its ladder, a strut against Euler, a pair, a short
ladder, relief, a stiffness target, a cancel) and
`tests/size_members_smoke.py` (the same through the app on two parts: applied,
solved again, undone, cancelled).

On the Formula Student frame (two parts, five studies, 14 cases) a search of
three rounds takes 0.2 s, and applying it 5 s, nearly all of it the changed
Pipes and their copes rebuilt.

### The result drawn on the tubes

A beam study's result is drawn on the members' own surfaces, through the
same `FieldRenderer` a solid study's contour uses (`BuildBeamOverlay`,
`src/ui/SimulationView.cpp`; the tube bodies' own render hidden while it
shows). Each member's tessellation is refined until no edge is longer than
half its OD (a straight tube's triangles otherwise run its whole length,
and the field varies along it), and each vertex is mapped to the arc length
of its foot on the member's path (`fem::beam::SampleSurface`). Its value is
interpolated along the member between the element ends; its displacement is
the centreline's -- along the element linearly, across it the cubic the end
rotations give -- plus the section's rotation, interpolated between the
ends, applied to its offset from the axis. A vertex past the modelled span
(a mitred end drawn long) takes the span end's.

The fields (`fem::ResultField`, the legend's picker and `set_result_display
{field}` alike): `combined_stress` (the largest von Mises over the section),
`fibre_stress`, `bending_stress`, `axial_stress` (N/A) and `axial_force`
(N), both SIGNED with tension positive, and `displacement` and
`factor_of_safety` (each member's yield over its combined stress), which a
solid study has too. A solid study's other fields are listed greyed on a
beam study with why, and refused by `set_result_display`, naming the beam
fields; a beam field on a solid study is refused the same way. `range_max
"yield"` tops `combined_stress` and `fibre_stress` at the least yield of
the members. `export_study_result` refuses a beam study: it has no solid
mesh for a VTU ([not done](#not-done)). Tests: `[beam]` (a surface point's
value and displacement against the element's), the GUI's
`sim/beam_study_on_a_frame`.

### A beam study in the panel

The study's **Model** combo (Solid, Beam (tube frame)) makes a study a beam
one; a model the study cannot become is listed greyed with why (a beam
study is static and a part's, and a load that does not belong on it must go
first). On a beam study the **Fixed**, **Held** and **Force** tools place
by clicking a tube (`SimulationApplyToBeam`): the point of the nearest
member's path under the click becomes the load's `point_mm`, or its
`joint` when the click lands within one OD of a joint. A force pushes into
the tube where it was clicked (from the surface point to the axis) unless
a direction is given. The other tools are refused on a beam study, saying
that pinned, moment and couple are placed over the RPC.

### A beam study on CalculiX

`set_study {solver: calculix}` (or the panel's Solver combo) solves a beam
study on CalculiX as its second, independent program
(`fem::BeamOnCalculix`, `src/core/fem/Calculix.cpp`), one ccx run per case,
on the call as the in-house beams are (about 0.4 s for the FS frame):

- **The deck** (`fem::WriteBeamDeck`): each element of the model as
  `B32R` beams with `*BEAM SECTION, SECTION=PIPE` (outer radius, wall; ccx
  takes a pipe on the reduced-integration element only), oriented in the
  element's own axes (`fem::beam::ElementAxes`). An element is cut into
  B32Rs of at most 4 OD, with one of 1 OD at each end when it is longer
  than 3 OD (`kCalculixBeamLengthOds`, `kCalculixBeamEndOds`). A rigid
  link is a B32R a thousand times the stiffest member's modulus on a solid
  section (ccx refuses a rigid MPC on a beam's nodes, and a rotation in an
  `*EQUATION` does not reach the beam), a link of no length the same node.
  Supports are `*BOUNDARY` on their nodes' six degrees of freedom, point
  loads `*CLOAD`, gravity `*DLOAD GRAV` on every member with its
  `*DENSITY`.
- **The answer.** ccx expands each B32R into C3D20R bricks round its
  section, so its answer is a second program's, not a closed form. The
  translations of the model's nodes are read from the `.dat`; each
  element's section forces from the `.frd` (`*EL FILE, SECTION FORCES`) at
  the middle node of the B32R in its middle, carried to both ends by the
  element's own equilibrium (dF/ds = -q, dM/ds = -t x F). Read next to a
  joint -- where ccx ties the expanded sections into a rigid knot -- they
  missed the joint's balance by up to a third of the load on a portal
  frame's corners, and the FS frame's peak stresses by 30 to 50 %; read in
  the middle they are statics. ccx prints no rotation for a beam node, so
  the rotations are the in-house element's answer to ccx's translations
  (each free rotation solved with every translation held where ccx put
  it), and each support's reaction is what balances the section forces and
  the loads at its node (`fem::beam::CompleteGiven`). Stresses, peaks and
  the drawing are then read as for the in-house answer.
- **Beside it**, the in-house solve of the same model:
  `in_house_agreement` {`max_displacement_rel`, `max_von_mises_rel`} in
  `study_results`, as a solid study reports it.

**Measured.** The beam reference cases run on it ([reference
cases](#reference-cases), `"calculix": true`): the cantilever's tip
-0.49 %, the portal's sway -0.35 %, the L-frame's offset tip -1.75 %, the
ring's pinch -2.85 % (a quantity's own `calculix_tolerance`, 4 %, with its
`calculix_reason`) and the clamp's stress exact to the `.frd`'s six
digits. Two are not CalculiX's to answer: the twist (a rotation is the
in-house element's, so it is `calculix: false`), and the stretch, a
`calculix_known_failure`: a B32R's expanded pipe is softer in tension the
shorter it is (0.8 % at 4 OD, 1.9 % at 2, 5.8 % at 1, 26 % at 1/2, a tube
pulled with uniform B32Rs), and the 1 OD ends make the 800 mm tube 4.6 %
soft. On the FS frame (`scratch/fs_ev/frame.lob`) the four studies' peak
displacements agree with the in-house ones to 2 to 9 %, and the torsion,
cornering and bump studies' peak stresses to 1.5 %, on the same member;
the braking study's peak sits at a joint whose element is shorter than
3 OD, where the reading cannot clear the knot, and misses it by 28 %.
Tests: `[calculix][beam]` (a cantilever in four cases and an eccentric L
against the in-house beams, each end's section forces and the reactions),
`tests/beam_study_smoke.py` (the box frame's torsional stiffness on both
programs within 5 %).

### What the result says

Each body gets `buckling_factors` (every factor found, signed, ascending by
magnitude), `buckling_factor` (the smallest positive one) and its mode shapes,
stored as modal ones are (`ModeShape::factor` beside `frequencyHz`) and shown
with the legend's **Mode** and deformation (the Result window lists the
factors). The base state's peak von Mises and
displacement come beside them (`base_state`).

**The governing number.** Elastic buckling alone over-promises in three ways,
and each correction is derived from the part (`ReadBuckling`,
`src/core/fem/FemStudy.cpp`):

- **Imperfection.** A curved wall buckles at a fraction of its linear load.
  The knockdown is NASA SP-8007's, γ = 1 − 0.901 (1 − e^(−φ)) with
  φ = √(R/t)/16, where R is the radius of curvature of the cylindrical,
  conical (r / cos α) or spherical B-Rep face the first mode's motion peaks
  on, and t is the wall there, measured through the mesh along the inward
  normal: of the nodes inside one face moving at least nine tenths of the
  peak, the thinnest wall. A wall with R/t of at least 10 (thin-shell
  theory's bound, and where SP-8007's tests begin) is a shell of its kind;
  anything thicker is a `member` and a flat face is `flat`, both with γ = 1:
  plates and struts are not imperfection-sensitive the way shells are, and
  the interaction below covers what imperfection does to a stocky strut.
  `knockdown` {value, class, face, radius_mm, wall_mm}.
- **Yield.** `yield_factor` = yield ÷ the base state's peak von Mises (each
  node against the weakest material of the tets that use it). For a printed
  material also `interlayer_factor` = interlayer strength ÷ the peak tension:
  the largest principal stress, which bounds the stress across the layers in
  every direction, or with `layer_normal` the stress across them
  (`interlayer_from`).
- **Interaction.** A member near the transition between yielding and
  buckling fails below both. The factor that governs is Rankine–Gordon's,
  1/λ_gov = 1/(γ λ_b) + 1/λ_yield, with λ_yield the smaller of the yield and
  interlayer factors: `governing_factor`, with its three inputs beside it.
  With no positive buckling factor it is λ_yield; with no strength, γ λ_b.

`factor_of_safety` on a buckling study is its governing factor, and so is
the requirement quantity `buckling_factor` (`study_result`, used with
`at_least`), which carries the `not_converged` warning a static peak does.
A sweep lists it as not swept, as it does every study requirement.

**Honesty flags**, the counterpart of the
[support-edge flag](#a-peak-on-a-supports-edge):

- `mode_at_load_edge` {load, type, face}: the first mode's peak motion lies
  at a support's or a load face's edge (within that face's reach, as the
  support-edge flag measures it), and the mode is local there -- every node
  moving half the peak or more lies within twice that reach of the peak and
  within a quarter of the part's size. That is crippling where the load
  enters, not member buckling. A column's free end moves most too, but its
  whole length moves with it, so a column is not flagged.
- `through_thickness`: the first mode bends a wall with one element through
  it (`wall_layers`, round(wall / element size) where the motion peaks). It
  is a warning, not a refinement, because measured it reads close: below.
- **Base-state convergence** follows the study's `converge`, as a static
  study's does ([a peak that has settled](#a-peak-that-has-settled)): its
  peaks are the base state's, each refinement re-solves the buckling too,
  and `convergence` is reported the same way.

The receipt's claim is "governing buckling factor >= 1", basis `predicted`,
oracle `in_house/buckle` (`calculix/buckle` on CalculiX). Its note says that
linear buckling is an upper bound the knockdown and the interaction correct,
and that snap-through -- an arch or a curved wall loaded across its curve --
needs a nonlinear run: a static study with `nonlinear {large_deformation:
true, snap_through: true}` ([nonlinear static](#nonlinear-static)).

### Solver choice

`auto` and `in_house` solve buckling here. `calculix` solves the base state
as a static CalculiX study does (the answer checked against our K), then runs
a second deck: `fem::WriteDeck` with a `*BUCKLE` step for `num_modes` factors
(accuracy 1e-10, where ccx's default is 1 %), under the base state's
supports and contact set (`fem::BucklingOnCalculix`). The factors and each
mode's shape are read from the `.dat` (`fem::ReadDatBuckling`; ccx prints the
modes there as well as in the `.frd`, to seven digits), and the same keys are
reported with oracle `calculix/buckle`. `export_study_inp` on a buckling study
writes that deck.

### Measured

**Closed forms** (`tests/test_fem_buckling.cpp`, `[buckling]`, in-house, so
they run where ccx is absent):

| case | answer | closed form |
|---|---|---|
| the fixed–free 10×10×200 column made 10×20: strong over weak axis | 3.968 | 4 (I ratio; shear takes the rest) |
| wide cantilever plate, 60×20×1, 2 mm, 4 479 nodes | 70.679 | Et³/12(1−ν²) per width: 71.175 (−0.70 %) |
| thin cylinder, R/t 25, capped, 2 mm, 33 283 nodes | 767.53; knockdown 0.758 (`cylinder`, the bore's R 24.5 over a 0.98 mm wall) | classical Et/(R√(3(1−ν²))): 798.58 (−3.9 %); SP-8007 at that R/t, exactly |
| stocky strut, 10×10×131.4 at 10 kN (its Euler load its squash load) | buckling 2.499, yield 1.891, governing 1.077 | Rankine–Gordon, to 1e-12 |
| pure tension | `null`, "nothing in this load buckles" | |

Euler's fixed-free column is a [reference case](reference-cases.md) (`euler_column`), its numbers there.

**Through the thickness**, measured before anything was built on it: the
60×20×1 mm plate's first factor at one element through the wall and at two
(a refinement on both faces sized to half the wall; the hidden
`[buckling-measure]` case, `LOBOLE_MEASURE="b L size refine; ..."`). Measured
at E 200 GPa and scaled to the library's 210: a buckling factor of one
material under a force is proportional to E, which the plate's 2 mm row
re-measured bears out (70.679 against 67.313 × 1.05 = 70.679).

| mesh | elements through | nodes | factor | against two layers |
|---|---|---|---|---|
| 3 mm | 1 | 2 173 | 71.067 | +1.33 % |
| 2 mm | 1 | 4 479 | 70.679 | +0.77 % |
| 1.5 mm | 1 | 7 630 | 70.498 | +0.51 % |
| 1 mm | 1 | 17 108 | 70.373 | +0.33 % |
| 2 mm, faces at 0.7 | 1 | 33 073 | 70.236 | +0.14 % |
| 2 mm, faces at 0.5 | 2 | 97 399 | 70.140 | |

One layer is within 2 % of two at every size, and what moves it is the
in-plane size, not the layers (one layer with faces at 0.7 mm is 0.14 % from
two), while two layers cost 22 times the nodes and 450 times the time. So a
buckling study does not refine through the wall: the `through_thickness`
warning is the only consequence.

**Against CalculiX on the same mesh** (`tests/test_fem_calculix.cpp`,
`[buckling][calculix]`, solver `auto` against solver `calculix`; the first
three factors):

| study | nodes | in-house | ccx 2.23 | worst rel. diff. |
|---|---|---|---|---|
| column, clamped, pushed and weighed | 2 458 | 10.8054, 10.8571, 88.0762 | 10.80542, 10.85713, 88.07624 | 1.6e-7 |
| bracket on a pin held from turning | 2 775 | 21.1862, 187.484, 371.669 | 21.18623, 187.4843, 371.6691 | 1.9e-7 |
| shaft under a torque and a remote load | 4 254 | 51.3885, 51.5817, 309.615 | 51.38854, 51.5817, 309.6146 | 1.1e-7 |
| steel column bonded to aluminium (assembly) | 2 936 | 6.28721, 6.28840, 80.6135 | 6.287206, 6.288397, 80.61352 | 7.4e-8 |

The same element and rule are used on both sides, so this measures K_G and
the eigensolve, not the physics; the agreement is the seven digits ccx
prints.

**Cost**: the column at 1.28 mm, 216 921 DOF (Netgen's nearest to 240k),
three factors, mesh to modes: 177 s of CPU on a P-core and 602 s pinned to an
E-core, peak 2.12 GB against an estimate of 2.41 GB. The `[slow]` cost check
bounds it at twice the E-core's, 1200 s. A direct factor of a tet10 mesh is
what it costs: a static study that size solves iteratively in a fraction of
it, and the eigensolve cannot.

Tests: `tests/test_fem_buckling.cpp` (the closed forms, the refusals -- load
cases, a run over the memory free -- and the result's round trip),
`tests/test_fem_calculix.cpp` (the cross-check), `tests/buckling_smoke.py`
(a column through the RPCs alone: the study, a `buckling_factor`
requirement unchecked then checked, the factor, the receipt),
`refused_calls_smoke` (load cases on a buckling study, an unknown analysis
type).


## Shell studies

A thin wall -- a sheet-metal part, a shelled housing, a wing's skin -- is a
shell's to model: its mid-surface with a thickness, six DOF a node. As tets
a thin curved skin is a big solid model (Netgen holds its elements to a
curved face's curvature whatever the size: [the mesh
estimate](#the-mesh-estimate)), solved one or two elements through at its
worst conditioning. What is a shell is the simulation's
[geometry step](#the-geometry-step): an idealisation of the subject, never
a change to it, which every static and modal study of the simulation
takes.

### Which faces, and how thick

`set_sim_geometry {shells: [...]}` replaces the simulation's list (`[]` or
null clears it); each entry is a `fem::ShellRegion`
(`src/core/fem/SimDocument.h`): `faces`, the faces of ONE side of the wall
(element names or `{feature_id, element}`), or `body` alone, that body's
largest face and every face joined to it smoothly; `smooth: true` grows
each listed face the same way; `thickness_mm` (+`_expr`). The toolbar's
**Shell** (`###tb_sim_shell`) adds one entry per face clicked, `{faces:
[it], smooth: true}`, its wall the one typed in its window
(`###sim_shell_wall`) or, left at 0, measured; refused, naming why, as
the call is, and listed in the tree's Geometry group (`###sim_shell_<i>`:
its face, the wall or "measured"). A result with a shell body in it puts a
**Surface** control in the legend's popover (`###result_shell_surface`,
the worse of top and bottom, top, mid-surface or bottom), as
`set_result_display {surface}` does. Resolved by
`fem::ResolveShells` (`src/core/fem/FemShellStudy.{h,cpp}`):

- **Smoothly joined** is across an edge where the two faces' outward
  normals are within 5 degrees at its middle, over a wall within a tenth of
  the seed face's. A round where a pylon or a rib meets a skin is tangent to
  the skin too, and lies over a filled root; the wall test stops the flood
  there. A sheet-metal part's one side -- panels and the bends between them
  -- is one flood.
- **The wall** is stated, or a sheet-metal part's gauge, or each face's
  own: measured across it, from each point of an 11 x 11 grid over its
  parameters that the face holds along its inward normal to where the line
  leaves the solid, the median of those weighed by the face's area at each
  point (`WallsAcross`). One ray from the face's middle, as [a Shell's
  wall](../modeling/README.md#a-shells-wall) default reads it, read a
  wing's 1.2 mm main skin as 3.0 mm and a flap's as 47 mm, wherever its
  middle was over a filled root; an unweighed 7 x 7 median read it as
  1.27, because the skin's parameter crowds its trailing edge and three of
  the seven columns lay over the filled trailing 15 % -- a shell 11 %
  stiff. A stated wall more than a tenth off the one measured under a face
  is refused, naming the face and what was measured.
- **Both sides of one wall** picked -- two faces each the other's far
  side, where most of each face's lines leave the solid -- is refused,
  naming both: the wall would be two coincident sheets, twice as stiff as
  the part (a pylon's two sides each picked made an 8 mm plate 16).
- **What the faces model** is the sum of each face's area times its wall,
  against the body's volume (both from [the face-by-face
  integrator](../inspect/README.md#the-face-by-face-integrator): BRepGProp's
  fixed rule read the wing's 2.23 L as 1.6). Under half the body is refused ("over half
  the body is not a wall of them"). Below 95 % the note says what share of
  the material is not in the model, that it stiffens nothing, and that the
  deflections are an upper bound -- many times the part's where that
  material carries the load. The resolved shell also measures the solid
  under the picked faces thicker than their walls, from the lines the
  walls are measured with: each face's `over_fill` (the share of its area
  over solid more than half again its wall) and `filled_volume_mm3` (that
  fill past the walls: a filled trailing edge, a root). Every face of the body that is neither
  picked nor within one and a half walls (their mean by area) of a picked
  face (the wall's other
  side and its rims are) is listed as **left out**, with its element name,
  the feature that made it and its area: a web inside a skin, a rib, a
  solid fill. So is every face that joins a picked one smoothly and is not
  picked (`continues`): the wall goes on there and the model stops. Where
  the solid fills between two walls' open edges (a skin's two sides at a
  filled trailing edge, its rounds not picked) the model ties them
  ([joins](#the-model)); anywhere else a section the part closes is open
  in the model, and twists under a load the closed one carries in
  torsion. `list_simulations` answers each shell with what it resolves
  to now (`resolved`: body, faces and walls with each one's `over_fill`,
  the volumes and `filled_volume_mm3`, `left_out` and a note), and so does
  every result's body (`shell`, without the fill). That measure is exact
  and costs seconds on a wing's skin, so the last answers are kept by the
  part's instance and version and the geometry step: a listing of a part
  and step that did not change measures nothing. What is left out does
  not stiffen the model, so its stiffness is a lower bound. An entry with
  `fill: true` models that fill as tets in the same body ([a fill in the
  same body](#a-fill-in-the-same-body)).
- `check_study` does not estimate a shell body's tets (no `mesh_memory`)
  and says what a shell refuses instead.
- Several entries may name one body, each its own faces and wall or
  layup ([thick-to-thin junctions](#thick-to-thin-junctions)); a part
  simulation's only (refused on an assembly's, and in its file). The faces
  resolve on the analysis part as a load's do, so a suppressed feature's
  face is refused as a load on it is.

### The model

A body with a shell is meshed as shells, all of it (`fem::MeshShellBody`).
Netgen's surface phase alone meshes the picked faces as one compound
(`fem::MeshShellFaces`, `src/core/fem/FemMesher.cpp`, first order, the
study's size and refinements), its points merged where two faces meet so
the triangles conform across their shared edges. Each face's triangles are
turned to its outward normal, each node's normal is its triangles' mean,
and the node moves half its wall in along it: the mid-surface. Its top is
the side the faces were picked on.

**Joins.** Two picked faces that share a B-Rep edge share the mesh's nodes
there: a sheet's bends, and a skin meeting an endplate along the loop the
fusion cut in the endplate. Two walls the solid joins where the picked
faces do not meet are **tied**: a node on the mesh's free edges is
carried, as on a rigid link (`shell::Tie`, below), by the nearest
node of another wall within three walls (their mean) and an edge length,
when the solid holds the line between them and the mesh's own way between
them is more than four times as long (else they are one wall's, round a
corner). That closes a skin's section at a filled trailing edge, whose
rounds and blunt face are rims of neither side -- without it every
element of a wing was an open C in the shell and closed in the part --
and joins a web or a rib whose foot is on the far side of a skin (a T:
the skin's inner face is not meshed), and a plate's patch inside a
cavity to the rest of the plate across the skin that cuts it (an
endplate behind an element's hollow). A held node is never tied. Every
piece of the mesh must reach a support, or the model is refused naming
the faces of the piece that does not (a face that meets the rest only at
a corner, or not at all). A thin wall that meets a much thicker one
square to it is tied over the thick one's footprint
([a thick wall on a thin one](#a-thick-wall-on-a-thin-one)). A fill is left
out unless the entry asks for it as tets ([a fill in the same
body](#a-fill-in-the-same-body)).

### The element

A flat three-node triangle (`fem::shell`, `src/core/fem/FemShell.{h,cpp}`):

- **Bending and shear**: a Reissner-Mindlin plate, linear deflection and
  rotations, its transverse shear tied at the edge midpoints as MITC3 ties
  it (Lee & Bathe 2004: the covariant shear constant along each edge), and
  stabilised as Lyly, Stenberg and Vihinen stabilise it, the shear
  stiffness scaled by t^2 / (t^2 + 0.1 h^2) (h the longest edge), so a thin
  plate converges instead of locking. Mindlin rather than Kirchhoff because
  a sandwich's core shear is transverse shear.
- **Membrane**: Allman's triangle with drilling rotations, the quadratic
  field whose midside displacements the corner rotations set; a penalty
  0.1 G t A on the corners' mean drilling rotation less the membrane's own
  holds the one motion Allman's leaves free and ties a corner's drilling
  rotation to what a neighbour out of the plane bends with. Measured on the
  twisted beam (all warped facets): 14 % flexible at 1e-3, within 0.7 %
  from 0.1; flat plates, the roof, the cylinder and the hemisphere move
  under 0.3 % from 1e-3 to 1. An edge load's share of the midside goes to
  the drilling rotations, so a strip in tension is exact.
- **The section** is its A, B, D and S matrices and its mass per area
  (`shell::Section`; an isotropic plate's 5/6 shear factor), so a laminate's
  ABD is a section like any other.
- **Stresses** are each element's at its centroid, at the top, the
  mid-surface and the bottom (the strain at z = +-t/2 through the plane
  stress stiffness), averaged to the nodes by area as world tensors.

### The solve

A tied node (`shell::Tie`) has no DOF of its own: its six are its
master's carried, u_s = u_m + theta_m x (x_s - x_m) and theta_s = theta_m,
each element touching it assembled as T^T K T and a load on it moved to
the master with its moment, so a tie adds no stiffness to choose and no
conditioning to lose. A slave tied twice, a master that is a slave, and a
held slave are refused.

Direct, on the CPU (`shell::SolveStatic`, `shell::SolveModes`): a shell
mesh is two-dimensional, so a factor fills in as n log n, and a thin
shell's conditioning goes as (L/t)^2, which is what CG is worst at. Nodes
are ordered by AMD on the node graph, each node's free DOF together, K's
lower triangle built in place from that pattern (no triplets), and its
LDLT factor's non-zeros counted exactly from the elimination tree before
the factor is made (`FactorNonZeros`): 12 bytes a non-zero, refused past
`fem::kMeshRefuseShare` of the instance's memory, saying how big and what
fits. Every case solves on the one factor with up to three steps of
iterative refinement, held to |K u - f| <= 1e-6 |f|. The GPU path is a tet10
matrix-free product and is never offered (`solver: cpu (shell, Eigen
SimplicialLDLT)`). A rigid motion the supports leave free is refused before
anything is assembled, named as the beam's is ("free to turn about an axis
along (1, 0, 0) through ...").

### Supports and loads

The study's own, on faces, each reaching the shell where the face is:

- a picked face, its own triangles;
- a rim, a face that meets a picked face along an edge, the nodes on that
  edge and no others, and the element edges between them. It once took
  every node whose mid-surface point lay within half the wall of it, which
  on elements shorter than half a thick wall held several rows and clamped
  a simply supported end: a 200 x 20 x 12 steel strip held at its rims read
  0.029 mm at mid-span on 8 mm elements and 0.016 on 4 mm against
  Timoshenko's 0.0695; holding the rim alone it reads 0.06937 and 0.06939
  (`[shells]`, `shell study: a rim support holds the rim's own nodes`);
- any other face -- the wall's other side -- the shell nodes whose
  mid-surface point lies within its half wall of it, and the triangles all
  of whose nodes do;
- a load on part of a face (`region`), what of that is in the region (read
  where the faces were picked).

A load that reaches none of the shell is refused, and the refusal says which
face it was tested against, which of the rules above it was tested by, and
how far the nearest shell node (in its region) has its mid-surface from that
face against the wall there -- a fixed patch on a bolt boss a wall proud of
the skin reads differently from one on the wrong part (`[shells]`, `A shell
support that reaches nothing says how far it missed`).

`fixed` holds all six DOF, `held` its world x, y, z translations (no
frame, no prescribed motion), and `roller` on a flat face square to a world
axis is a symmetry plane: the motion along the axis and the turns about the
other two held. `force` spreads its total by area over the triangles it
reaches, or by length over a rim's edges, or acts at a point ([a force at
a point](#a-force-at-a-point)); `pressure` pushes into its face
(a picked face's from the top, the other side's from the bottom; a rim's
over the rim's area along its edge); gravity is the section's mass. Each
support's reaction is the nodal internal force less the load over its
nodes, with its moment. Refused, naming what is accepted
(`fem::ShellStudyRefusal`): a buckling, thermal or topology study, a
free-free one, a nonlinear or thermally loaded one, and any other
load (torque, remote, bearing, pin, contact, a held support in a datum's
frame or with a motion); a shell body in a bonded group, beside a contact,
or under a symmetry cut (a roller on the cut face is the shell's way).

### A force at a point

`add_load force {face, point_mm, magnitude, direction}`: the force acts at
that point of the wall the face names (`Load::point`, saved: v286) -- a
pinch, a bolt's pull on a skin, MacNeal and Harder's point loads. It lands
on the element of that wall nearest the point (`MeshShellBody`): its
mid-surface's nearest point, the force split onto the element's corners by
that point's area coordinates (a node's own at a node), the consistent load
of a linear element. A point further from the mid-surface than half the wall
(0.55 of it, and a twentieth of the element for the facets' sag) is refused, saying how far
it is and what the wall is there; a region beside a point is refused at
`add_load` and in a file. On a body solved as tets it is refused at the
run (`MeshPlannedStudy`): a point on a solid is a singularity whose peak the
mesh sets, and a face or a region carries it there.

**Measured** through the RPC, as reference cases ([reference
cases](reference-cases.md)): MacNeal and Harder's pinched cylinder with
diaphragms, an eighth at 6 mm (`shell_pinched_cylinder`), 1.8377e-5 against
1.8248e-5 (+0.71 %; CalculiX's S6 1.8722e-5, +2.60 %), and the pinched
hemisphere with an 18 degree hole, a quarter at 0.4 mm (`shell_hemisphere`),
0.093339 against 0.094 (-0.70 %; CalculiX 0.093263, -0.78 %). The
hemisphere is held up and down at one point of its equator, as the paper
holds it, on a vertex the model puts there (two fused eighths): held over
the two or three nodes a small region finds it read 0.0116, an eighth of
the answer, since holding the equator's slope there stops the inextensional
mode that carries the load.

### What the result says

The body's mesh is the picked faces' triangles where they were picked
(tri6 with straight midsides, no tets), so the field is drawn on the part,
probed and sampled as a solid's surface is. Its fields are the
mid-surface's motion and, at each node, `vonMises` and `stress` the worse
of the two surfaces, beside `stressTop` and `stressBottom`
(`FemResults`, saved: v247). `study_results` gives each shell body a
`shell` block: `elements`, `nodes`, `faces` with their walls, the volumes,
`left_out` and its note, and `surfaces` {top, mid, bottom: the peak von
Mises and where}. `set_result_display {surface: worst|top|mid|bottom}`
picks the surface every stress field and the factor of safety read
(`FieldInputs::surface`), and `sample_study {surface}` the one a point's
stress is of. The receipt's `verified_by` names `static shell`
or `modal shell`. The convergence check refines a shell round its peak
([a peak that has settled](#a-peak-that-has-settled)); the peak of a force
at a point is a singularity (a point load's moment grows as the log of the
mesh), which the check reports as not settled (`stopped: "steps"`; the
clamped plate's last step still moved it 17 %). A clamped square plate's
rim peak settles in four steps from 6 mm, 1.6 % on the last, at 26.67 MPa
against Timoshenko's 27.36 (-2.5 %).

### Laminates

A shell region states `layup` instead of `thickness_mm` (`fem::Layup`,
`src/core/fem/SimDocument.h`): a carbon or glass skin as its ply stack.

    layup: {reference_direction: [x, y, z],
            materials: {NAME: {e1_gpa, e2_gpa, g12_gpa, nu12, g13_gpa,
                               g23_gpa, density_kg_m3,
                               xt_mpa?, xc_mpa?, yt_mpa?, yc_mpa?, s12_mpa?}},
            plies: [{material: NAME, thickness_mm, angle_deg}, ...]}

The library has no orthotropic rows (its carbon is a quasi-isotropic
plate), so a ply's constants are stated, as a study states its own
material; its strengths come all five or none. Plies run bottom (the
wall's far side) to top (the picked side); each fibre angle is measured
from the reference direction projected onto the surface, positive about
the picked side's normal. Refused, naming what is accepted
(`fem::LayupRefusal`, `DocumentIO::LayupFromJson`): an unknown key, a ply
naming a material the layup does not state, a modulus, density or
thickness not positive, a nu12 that leaves the ply unstable (nu12^2 E2/E1
>= 1), strengths not all five, `thickness_mm` beside a layup, a total more
than a tenth off the wall measured under a face, and a reference direction
within 6 degrees of an element's normal (named where: it gives the plies
no direction there).

**The section** (`shell::Section::Laminate`, `src/core/fem/FemShell.cpp`)
is classical laminate theory: each ply's plane-stress stiffness Q turned by
its angle (Q-bar = T^T Q T, T taking an engineering strain into the ply's
axes), summed through the thickness from the mid-surface into A, B and D,
and the transverse shear S 5/6 of the plies' own (G13, G23 turned). Each
element builds its own: the plies turned by their angle plus the angle the
reference direction makes with the element's first edge. An unsymmetric
layup's B couples membrane and bending as the element already does. The
section's mass per area is the plies'; a laminate node has no yield to read,
so its factor of safety is left out and its failure indices stand for it
(the plies', and a sandwich core's: [a core's strength](#a-cores-strength)),
the laminate's `governing` one read as a factor of safety.

**Per ply**, at its bottom and its top in every element, the strain from
the element's membrane strain and curvature, turned into the ply's axes,
through the ply's own Q: sigma1 (along the fibre), sigma2 (across it),
tau12. A ply that states its strengths gets two failure indices: the max
stress criterion's largest ratio and its mode (fibre_tension,
fibre_compression, matrix_tension, matrix_compression, shear), and Tsai-Wu
(Tsai & Wu 1971, F12 = -1/2 sqrt(F11 F22)) as the inverse of its strength
ratio -- the root of F(R sigma) = 1 -- so both read 1 at failure and scale
with the load. `study_results`' shell block lists each laminate: its faces,
reference direction, thickness, mass per area, and each ply with its
peaks (`sigma1_mpa {max, min}`, `sigma2_mpa`, `tau12_max_mpa`, `failure
{max_stress, mode, tsai_wu, and where each peaks}`, or null with no
strengths), and the `governing` ply. Saved with the result. The surface
stresses drawn are the outer plies' in the element's axes.

**Measured** (`[shells]`, `laminate: ...`): a [0/90/90/0] square plate
of Reddy's material (E1/E2 25, G12 = G13 = E2/2, G23 = E2/5, nu12 0.25)
simply supported under a uniform pressure, against the Navier series of
first-order shear deformation theory:

| a/h | mesh | support | w | bottom ply sigma1 |
|---|---|---|---|---|
| 100 | 32 a side | the edges' rotations free | +0.85 % | -0.46 % |
| 100 | 64 a side | SS-1 (tangential rotation held) | +0.17 % | -0.15 % |
| 10 | 32 a side | free | +1.68 % | +0.86 % |
| 10 | 64 a side | SS-1 | +0.09 % | -0.13 % |

The same plate and layup turned 30 degrees in its plane, its reference
direction with it, gives the same numbers. Through the RPC on Netgen's mesh
it is the `shell_laminate` reference case: at 4 mm elements, rims held,
w +0.60 %, the bottom ply's sigma1 -0.55 % and its Tsai-Wu index +0.14 %. Not done:
interlaminar stresses, progressive failure, and drawing a ply's index on
the part. A sandwich's core is a ply marked `core` ([sandwich
cores](#sandwich-cores), [its strength](#a-cores-strength)).

### Sandwich cores

A ply marked `core: true` in a layup is a sandwich's core: a honeycomb or
a foam between two faces, stated as a ply with its own G13 and G23 (and
tiny in-plane moduli). The section's transverse shear is then the core's,
S = G_c d^2 / c over the lever d between the faces' centroids and the
core's thickness c (its G turned by its angle), and the faces' 5/6 shear
is left out (Allen, *Analysis and Design of Structural Sandwich Panels*,
1969): a 5/6 rule over every ply makes a sandwich near-rigid in shear,
where its core is what bends it under a point load. A layup has one core,
with a ply either side of it, and is refused otherwise
(`fem::LayupRefusal`). Saved as the ply's `core`.

**Measured** (`[shells]`, `laminate: a sandwich's core shear against
Allen's beam`): a 200 x 20 cantilever strip of two 0.5 mm faces on a
10 mm core of G 30 MPa, its tip load's deflection against Allen's
P L^3 / 3D + P L / S within 2 %, the shear term a third of it; the same
layup unmarked misses most of that third.

### A core's strength

A honeycomb core fails in shear, or its faces wrinkle, long before a face
ply's Tsai-Wu index says so, so a core reads two indices of its own. Its
material states what they need:

    core: {..., tau_l_mpa, tau_w_mpa}   a honeycomb: its shear strengths
                                        along the ribbon (the ply's 1
                                        axis, L) and across it (W)
    core: {..., tau_mpa}                a foam: one
    core: {..., e3_gpa}                 its flatwise modulus (wrinkling)

Refused, naming what is accepted (`fem::LayupRefusal`,
`DocumentIO::LayupFromJson`): `tau_l_mpa` without `tau_w_mpa` (or the
other way), `tau_mpa` beside them, a strength or modulus not positive,
and any of them on a material no core ply names (they would be read
nowhere). Saved with the material (v259).

- **Core shear** (Allen, *Analysis and Design of Structural Sandwich
  Panels*, 1969): the core carries the section's transverse shear force
  Q (N/mm, the element's) as a stress Q / d over the lever d between the
  faces' centroids, turned into the core's axes: tau_L along its 1 axis,
  tau_W across it. Its index is sqrt((tau_L/F_L)^2 + (tau_W/F_W)^2), 1 at
  failure and scaling with the load; a foam's F_L = F_W.
- **Face wrinkling** (Hoff and Mautner, 1945): a face ply pressed along
  either of its axes wrinkles at 0.5 (E_f E_c G_c)^(1/3), E_f its modulus
  along that axis, E_c the core's flatwise modulus and G_c the core's
  transverse shear modulus in that direction (G13 cos^2 + G23 sin^2 of the
  angle from the core's 1 axis). The index is the ply's compressive stress
  over it, at the ply's bottom and top in every element: each face ply on
  its own modulus, which for a face of several plies is the ply's rather
  than the face's.
- A core that does not state its strength, or its flatwise modulus, is not
  read as one of zero: `study_results`' laminate carries `core` {ply,
  lever_mm, tau_l_max_mpa, tau_w_max_mpa, shear_index, shear_index_at_mm,
  wrinkling {index, ply, at_mm}}, the index null with a note saying what to
  state; the shear stresses are reported either way.
- **The governing failure** of a laminate is the largest of its plies'
  indices (Tsai-Wu or max stress), the core's shear and the faces'
  wrinkling: `governing` {kind: ply | core_shear | face_wrinkling, ply,
  index, factor_of_safety = 1 / index}.
- The result keeps the core ply (`core`) and each case's peaks
  (`sandwich`, `fem::SandwichPeak`) with the laminate (v259).

**Measured** (`[shells]`, `sandwich: core shear and face wrinkling in
three-point bending`): a 300 x 20 strip of two 0.5 mm faces (60 GPa) on a
10 mm core (G 30 MPa, E_c 100 MPa), simply supported with a line load at
mid-span. The core fails in shear at 2 tau b d (each half carries P/2) and
the top face wrinkles at the load where M = P L / 4 at its outer fibre
reaches Hoff and Mautner's stress; the model's indices name both loads
within 3 %, the ribbon along the span reading tau_L's strength and across
it tau_W's. Through the RPC on Netgen's mesh it is the `shell_sandwich`
reference case: the same strip under a uniform pressure, the core's index
at the supports (+0.92 %) and the face's at mid-span (-0.05 %), at 8 mm
elements, and -0.64 % and -0.01 % at 3 mm: a support on a rim face holds
the rim's own row of nodes ([supports and loads](#supports-and-loads)), so
a thick sandwich held at its rim reads the same on elements shorter than
its wall.

### Laid-up mass

A laminate says what its skin WEIGHS as well as how it bends, and the bill
of materials reads it: a body a part simulation's shells lay up (a layup
on any of its faces) is weighed, in that part's BOM row, as laid up --
each picked face's area times its laminate's mass per area (the plies'
density times thickness; an isotropic face's own wall times the body's
density), plus the body's volume the faces do not model at the body's
density (`fem::LaidUpMasses`). A sandwich skin modelled as a 10 mm solid
of CFRP weighs its two skins and its core, not 10 mm of CFRP. The row
says so in `laid_up` {bodies, simulation}. A body with a `mass_g`
override keeps it; a simulation whose shells no longer resolve leaves the
body solid, with a warning naming why; two simulations laying one body up
to different masses keep the first, with a warning. The simulation's
configuration must be the row's. `mass_properties` (a part's, by `part`
or in front, and an assembly's total), a requirement's mass and the BOM
read the one number (`ui::LaidUpOf`, handed to `Measure::MassOfBodies`):
the body's row says `mass_source: laid_up` and `laid_up` {simulation,
solid_mass_g}, the total names the bodies in `laid_up`. Its centre of
mass and inertia are the solid's scaled to the laid-up mass (the mass
spread as the volume is), which is not exactly where a skin's mass sits.
A design sweep's point still weighs the solid: it re-builds the part
without its simulations (`laid_up_mass_smoke`).

### Thick-to-thin junctions

Several shell regions may name one body: zones of one skin, each its own
faces and its own wall or layup (a spar cap's extra plies, a doubler, a
thicker flange). The regions of a body resolve together
(`fem::ResolveShells` merges them: one `ResolvedShell` a body, its
`regions`), so the volume check, the left-out faces and the ties are the
body's; a face named in two regions is refused, naming both.

**Where two walls meet.** Each face takes its own wall: its region's
stated one, its layup's total, or the wall measured under it. Two picked
faces that share a B-Rep edge share Netgen's nodes there, and the first
round moved each such node in by the MEAN of its faces' walls, so the row
of elements either side of a step was tilted between the two mid-surfaces:
a flush-sided step from 4 to 2 mm had its 1 mm offset taken up by one
element's slope, mesh-dependent. Now a node shared by faces whose walls
differ by more than 1 % is split (`MeshShellBody`): a copy on each wall's
own mid-surface (half that wall in from the picked side along that wall's
own normal), the thickest wall's the node itself, every other copy tied to
it as a rigid link (`shell::Tie`), so the offset between the mid-surfaces
is carried exactly, and a load through one wall's mid-surface bends the
other by its eccentricity. A node held, or already in a tie, keeps the
mean. The drawn node shows the copy whose surfaces are more stressed (the
thin side's, as a rule). The result's shell block says how many nodes
were split (`junction_nodes`).

Two picked faces that do not share an edge but face each other across the
solid -- the stepped side of a plate, whose riser is a rim of neither --
were already tied by the free-edge ties ([the model](#the-model)), node to
nearest node between the two mid-surfaces: the same rigid offset.

**Measured** (the `shell_step` reference case): a 400 x 20 mm steel
strip, 2 mm thick for 200 mm and 1 mm beyond, flush on top, clamped at its
thick end and pulled 100 N along its axis through the thin part's
mid-surface, which the step's offset turns into a bending moment P e on
the thick part:

| model | 2.5 mm elements | 10 mm |
|---|---|---|
| the top faces (sharing an edge), nodes split and tied | -0.26 % | -0.37 % |
| the same at the walls' mean (the first round) | +0.87 % | +5.6 % |
| the stepped underside (free-edge ties across the riser) | -0.91 % | -3.2 % |

against beam theory's M L1 (L1/2 + L2)/(E I1); pushed across its tip,
-0.62 % (an offset changes nothing there).

A flush side that is ONE face over two walls is not a junction the model
can see: the wall under it is the median of what is measured across it,
and its `over_fill` says how much of it lies over solid half again
thicker. Pick the stepped side, or the faces of each zone.

### A thick wall on a thin one

A wall that stands on another, its foot on the far side of the skin (a
pylon on a skin, a web on a flange), is joined by the free-edge ties
above: each node of its open edge carried by the nearest node of the
skin. Where the standing wall is much the thicker (over 1.2 times, the
two nearly square), that ties the skin along one line under the middle of
a foot that is solid all the way across, and the skin bends under the
whole foot: the answer is the line moment's, and it softens as the mesh
refines. So every node of the thin wall within the thick one's footprint
-- along the foot's line, no further past its ends than half an element,
within half the thin wall of its mid-surface, inside the thick wall's
half-thickness of the line -- is tied to the nearer end of the
foot's nearest segment (`fem::MeshShellBody`), and the skin is held
straight under the foot as the solid holds it. The result's shell block
says how many nodes were tied that way (`foot_nodes`).

**Measured** (the `shell_pylon` reference case: an 8 mm steel pylon 60
tall on a 1.2 mm skin 200 long, clamped at its ends, plane strain, 10 N
at the top), the top's motion against beam theory with the foot rigid,
0.29524 mm:

| tie | 4 mm elements | 2 mm | 1 mm |
|---|---|---|---|
| over the footprint | +5.8 % | +3.1 % | +1.3 % |
| node to nearest node along the foot's line (before) | +16 % | +18 % | -- |
| tet10 of the whole body | -0.1 % | +2.0 % | -- |

The footprint tie converges on the rigid foot's answer; the line tie on
the line moment's (0.3465, a foot of no width).

### A fill in the same body

`fill: true` on a shell entry models what the walls leave of the body --
a root block under a junction, a filled trailing edge -- as tet10 in the
same model (`fem::ResolveShells`, `FillOf`): each picked face is given a
slab its wall thick (1.2 walls, into the body), the body is cut by them,
and what is left past a wall's cube is the fill (refused when nothing is,
or the cut fails). The fill is meshed by the solid mesher at the study's
size and joined to the shell exactly as [a tied solid
body](#a-shell-tied-to-a-solid) is: each tet10 node on a face the cut made
against a slab is carried by the nearest shell node. A load on a face the
fill owns goes to the fill; a support there holds the fill's nodes. The
display mesh draws the fill's faces on the body's beside the shell's
triangles, and the result's stresses read each node's own element. The
plan's and the result's shell blocks say what was modelled
(`fill_volume_mm3`; `fill` {volume_mm3, tets, tied_nodes}), and the note
counts the fill in the share the model holds: a filled body's
stiffness stops being a lower bound by the fill's share. A fill is
in-house only (refused on CalculiX, as a tied solid is).

**Measured** (the `shell_fill` reference case: `shell_pylon`'s T with a
20 x 3 mm root round the pylon's foot, 1 mm elements), the top's motion:

| model | top, mm | against |
|---|---|---|
| fill left out (`over_fill` on the skin, 2.8 k of 30.2 k mm^3 not modelled: 92 %) | 0.3022 | foot rigid only, 0.29497: +2.5 % |
| `fill: true` (2208 mm^3, 11.8 k tets, 5034 nodes tied: 99 %) | 0.2330 | root rigid, 0.22844: +2.0 % |
| tet10 of the whole body, 4 / 2 mm | 0.2302 / 0.2345 | |

The fill takes 23 % off the deflection, and the filled shell model meets
the whole body's tet10 at 2 mm to 0.6 %.

### A shell tied to a solid

`tie: [BODY, ...]` on a shell region: solid bodies of the part (touching
bodies of a part are not bonded otherwise) solved with the shell in one
static or modal system (`fem::SolveTiedShell`, `src/core/fem/FemShellStudy.cpp`) --
a panel bonded to a machined bracket, a skin on a solid root. Each tied
body is planned and meshed as any solid (tet10, its own supports and face
loads), and is planned because it is tied: a study that solves the shell
solves every solid it ties, and one that solves a tied solid its shell, though
no load or support of its own names them (`StudySiblings::tieGroups`) and joins the shell's model (`shell::Model::solid`: its nodes three
DOF each, their rotations not numbered; tet10 elements; gravity
consistent over each straight tet). Every node of its surface within a
fiftieth of the shell's thickest wall of the shell body's B-Rep (where the
two bodies touch: the plate's rim on a block's face, a skin's far side on
a bracket's flange) is tied to the nearest shell node -- that node's master
when it is a slave -- as a rigid link, u_s = u_m + theta_m x (x_s - x_m):
the shell's rotation reaches the solid as forces across the footprint, so
the joint carries the shell's moment. Tied by its translations alone, a
plate standing on a block would be a hinge. A solid node held by a support
is not tied. Each side's result carries `tied` {body, solid_nodes}; the
solid's fields are its own (nodal stress averaged by element volume, its
reactions), the shell's as before.

A **modal** study solves the same system with its mass: the tied solids'
tet10 consistent mass (the four-point rule the solid modal solve uses)
beside the shell's, through the same ties, so a bracket's mass rings with
the panel it holds. Each solid's result is its mode shapes at its own
nodes, the frequencies the system's. **Measured** (`[shells]`, `shell: a
tied solid's mass rings with the shell`): a cantilever strip carrying a
heavy tet10 tied to its tip against Rayleigh's beam with a tip mass,
within 2 %.

Refused: a buckling study, a tied body that is a shell, not in
the part, tied by two shells, in a bonded group or beside a contact, a pin
or contact on it, a held support in a frame of its own, and a tie that
touches nothing ("none of its surface touches"). A shell tied to a solid,
or a solid tied to a shell, needs no support of its own as long as one of
them is held (`StudySiblings::heldThroughTie`), at planning and at meshing
alike; the solve names a motion they leave free. Measured (`[shells]`, `A
solid tied to a shell is solved because it is tied`): a held shell plate and
a solid bracket tied to its far end, loaded on the plate and then on the
bracket alone, the plate's support carrying all of it.

The factor is the shell's direct one over both; a tet10 block fills in
faster than a shell, so the memory refusal ([the solve](#the-solve)) comes
sooner on a big solid.

**Measured** (the `shell_solid_t` reference case): a 100 x 20 x 2 mm steel
plate standing on its rim on a 40 x 20 x 20 mm steel block, the block fixed
on its underside, 10 N across the plate's top: the tied model 1.2048 mm at
2 mm elements (17 k nodes, 27 s); the same part as one solid body in tet10
1.1890, 1.1949 and 1.1961 mm at 2, 1 and 0.7 mm (229 k tets, 30 s) -- the
tied model +0.73 % over the finest -- and a built-in Timoshenko beam
1.1908 (the block's turn at the root is the difference).

### A shell study on CalculiX

`solver: calculix` runs a static or modal shell study on ccx as a second
answer (`fem::ShellOnCalculix`, `fem::ShellModesOnCalculix`,
`src/core/fem/Calculix.cpp`), as a solid's runs
([CalculiX](#calculix)): the model -- the mesh, the sections, the holds
and the loads -- is the one the in-house solve takes, written as a deck.

- **The element is S6**, not S3: each triangle with a node at the middle
  of each edge (shared with its neighbour, on the straight edge), its
  normal turned to the model's top, one ELSET and `*SHELL SECTION` a
  section. The model's nodes are the mid-surface already, so no `OFFSET`.
  ccx expands a shell into a layer of solid elements, and S3's wedges lock
  in bending: a simply supported square plate 16 across read 11 % of
  Timoshenko's deflection on S3 and 0.15 % under it on S6.
- **The loads** are worked out as the S6 takes them and written as
  `*CLOAD`: a pressure and gravity a third of the element's to each
  midside node, an edge load a sixth to each corner and two thirds to its
  middle, a force at a node on the node. So the reaction at a held node is
  what ccx prints (`RF`) less the load the deck put there; a held midside
  node's goes half to each corner.
- **The holds**: a midside node holds what both its corners hold. ccx holds
  a shell node's rotation through a mean rotation MPC, which holds no
  drilling rotation (about the normal) unless all three are held (its
  manual, 6.2.14), and a rotation held about a world axis with the normal
  in it holds the element's in-plane shear instead: a pinched cylinder's
  symmetry planes held so read a fifth of its deflection. So a node holding
  two of its rotations (a roller, a symmetry plane) holds the one that lies
  across its normal -- about the line across both the normal and the free
  axis, the edge's own where the wall meets the plane square -- in a
  `*TRANSFORM` of its own whose other axes carry its held translations, its
  load turned into that frame. One rotation held about an axis near the
  normal is refused.
- **What is read back**: each corner's translation and each held node's
  reaction, printed in world axes (`GLOBAL=YES`). ccx prints no rotation of
  a shell node, so the rotations are this element's answer to ccx's
  translations (`shell::Options::given`: each free rotation solved with
  every translation held where ccx put it), and the stresses and a clamp's
  moments are read from them as for the in-house answer. The reactions'
  forces are ccx's. The result's solver is ccx's (`calculix 2.23`), and
  its `in_house_agreement` says how far the in-house shell's answer is.
- **A laminate** is `*SHELL SECTION, COMPOSITE`: each ply its own
  material (`*ELASTIC, TYPE=ENGINEERING CONSTANTS`, E3 = E2, nu13 = nu23
  = nu12) and its own `*ORIENTATION`, the fibre the section's reference
  direction projected on the element and turned by the ply's angle about
  its normal -- one ELSET a section and projected direction. ccx expands
  the plies through the thickness; the plies' stresses and the failure
  indices are read from this element's rotations as for any shell.
- **A modal study** is a `*FREQUENCY` step: the frequencies and the
  effective masses are ccx's (its `.dat`), each mode's translations ccx's
  scaled to the largest 1 and its rotations this element's to them, as a
  static answer's are. A section with no density is refused.
- **Refused**, naming in_house (`fem::ShellCalculixRefusal`, and
  `PlanSimShells` before anything is meshed): a sandwich's core (an
  expanded shell would read it through its thickness, which the section
  does not state), a tie -- walls of different thickness meeting, two
  walls the solid joins -- a tied solid and a fill, a moment at a node,
  and a solid's modal study. A tie stays refused because an expanded
  shell node's rotation exists only in ccx's own mean-rotation MPC: an
  `*EQUATION` on its rotational DOF, with or without the drilling one,
  read the strip it tied as -5e7 mm, and a `*RIGID BODY` is refused on a
  shell node. The memory a run takes is estimated from its expanded DOF
  (nine an S6 node) and refused past what is free, as a solid's is.

**Measured** (`[calculix][shells]`, structured meshes, the in-house
element beside it): the simply supported plate 16 across 0.0040668 (ours
0.0040607, Timoshenko 0.00406); MacNeal and Harder's pinched cylinder, an
eighth 32 across, 1.8404e-5 (ours 1.7998e-5, published 1.8248e-5), and
hemisphere, a quarter 32 across, 0.092708 (ours 0.092713, published
0.094). Through the RPC, the `shell_plate` and `shell_roof` reference
cases' CalculiX column: the plate simply supported -0.35 % and clamped
-1.06 %, the roof -0.12 %. A laminate: `shell_laminate`'s [0/90/90/0]
plate -0.41 % in deflection (ours +0.60 %) and -1.5 % in the bottom ply's
fibre stress; a strip of one ply at 0, 90 and 30 degrees, clamped and
pushed at its tip, within 0.8 % of the in-house laminate, the 30-degree
one twisting the same way by 1 % more (`[calculix][shells]`), which a
square cross-ply plate cannot tell from its fibres turned the wrong way.
A modal study: `shell_modal`'s strip 84.24 Hz (ours 84.10,
Euler-Bernoulli 83.55), its first mode's effective mass 61.09 % (ours
61.15 %).

### Coarse tet10 on a thin wall

A thin wall a static, modal or buckling study meshes as tet10 one element
through, its elements long against the wall and its curvature, reads too
stiff and does not say so (measured below: a 1.2 mm tube at R 20,
10-20 mm elements, half as soft as it is). After each solid body's solve,
`fem::CoarseWalls` (`src/core/fem/FemMeshReport.cpp`) finds the faces a
tet crosses alone (all four corners on the boundary, on two faces that do
not touch) and measures each: the wall (the median, over those tets, of
the least offset of a corner on the other face along the face's normal),
each triangle's longest edge h and its largest angle to the triangles
beside it on the face (h / R where it is curved), and h^2 / (R t) weighed
by area -- the parameter a curved quadratic element's membrane locking
goes as. Past 1 (`fem::kCoarseWallMeasure`) the face is reported:
the study's result body carries `coarse_walls` (saved), and every answer,
`run_study`'s own response as `study_results`', gets `coarse_walls` [{body,
face, element, wall_mm, element_mm, radius_mm, measure,
trusted_element_mm: sqrt(R t), at_mm}] and a warning naming the face, the
size that would be trusted and the call that models the wall as a shell.

The threshold from the tube (`[meshreport]`, the docs' tube meshed by
Netgen): 3.7 at 20 mm elements (where tet10 read 0.0076 mm against the
shell's and the converged tet10's 0.0144: -48 %), 0.60 at 4 mm (-1 %).
A flat wall one element through measures 0 (a 200 x 60 x 1 plate at
20 mm): one tet10 through bends right ([meshing](#meshing)).

### Measured

**On structured meshes** (`tests/test_fem_shell.cpp`, `[shells]`, the
element alone):

| case | mesh | answer | reference |
|---|---|---|---|
| square plate, simply supported (a/t 100) | 8, 16, 32 a side | -2.26, +0.02, +0.47 % | 0.00406 q a^4/D (Timoshenko) |
| the same, clamped | 8, 16, 32 | -3.95, -0.47, +0.38 % | 0.00126 |
| the simply supported plate at a/t 10 000 | 16 | -0.15 % | (no locking) |
| Scordelis-Lo roof, a quarter | 8, 16, 24 | -2.63, -1.01, -0.68 % | 0.3024 (MacNeal & Harder) |
| pinched cylinder, an eighth | 16, 32 | -6.58, -1.37 % | 1.8248e-5 |
| pinched hemisphere, a quarter | 16, 32 | -12.95, -1.37 % | 0.094 |
| twisted beam, in-plane / out-of-plane | 48 x 4 | +0.02 / -0.69 % | 5.424e-3 / 1.754e-3 |
| cantilever strip, nu 0 | 80 x 8 | bending exact, stretch exact, in-plane -1 % (the clamp holds the root's warping) | beam theory |
| its first frequency | 40 x 4 | -0.01 % | Blevins |

**Through the RPC on Netgen's meshes** ([reference cases](reference-cases.md),
`static shell` and `modal shell`): the square plate simply supported
(`held`) and clamped at 4 mm (+0.31 %, +0.19 %), the Scordelis-Lo roof's
half at 1.5 mm (-0.97 %), the pinched cylinder's eighth at 6 mm (+0.71 %)
and the pinched hemisphere's quarter at 0.4 mm (-0.70 %), both under forces
at points ([a force at a point](#a-force-at-a-point)), and a 100 x 10 x 1
steel strip's first frequency
(+0.65 % over Euler-Bernoulli, the clamp's hold of its Poisson curvature).

**Against tet10 on the same part**: a 2 mm steel L-bracket made as sheet
metal (60 x 40 base, a 40 mm wall), clamped at the base's far rim and
pushed 50 N at the wall's top (`tests/shell_study_smoke.py`), at 2 mm
elements: the shell's deflection 1.404 mm against the solid's 1.417
(-0.89 %). The solid's peak von Mises (108 MPa) is a corner of its clamp,
the shell's (85 MPa) a nodal average of element centroids.

**Tied sections and T-junctions against tet10** (`[shells]`, the study's
own mesh and solve): a wedge tube, 1 mm walls, its trailing 4 mm filled to
a 2 mm blunt face, cantilevered and pushed off its section's middle: tied
0.313 mm against tet10's 0.301 at 1.5 mm (+4.1 %), untied (an open C)
0.661. A T-beam, a 1.5 mm web on a 1 mm flange's far side: 0.1282 against
0.1278 (+0.3 %); untied, the flange is a piece of its own and does not
move.

**Coarse tet10 on a thin curved wall is stiff.** A 20 mm radius tube, 1.2
mm wall, 200 long, its ends clamped and pushed 50 N over a 15 mm patch:
the shell 0.0147 mm at 2 and at 1 mm; tet10 0.0076 at 20 and 10 mm (the
same 1.8 k tets: Netgen holds a curved face to its curvature, so the size
there sets only the length along the tube, here 10-20 times the wall),
0.0143 at 4, 0.0144 at 2, 1.2 and 0.6 (512 k tets). A flat plate at 20 mm
is right one tet through ([meshing](#meshing)); a curved one at that
length is half as soft as it should be, and does not say so. One element
of the FS wing's main element, 120 long, its ends clamped (1.2 mm skin, its
trailing 15 % filled): tet10 0.150, 0.161 and 0.162 mm at 8, 5 and 3 mm,
the shell 0.1665 at 2.5 (+2.9 %).

**The FS front wing** (`scratch/fs_ev/aero.lob`'s "Front wing", the fused
skin, endplates and pylons; the stays are bodies of their own and in
neither model), its T 8.3 loads (200 N down over a 225 cm^2 patch at the
main element's and a flap's mid-span, 50 N at the flap's trailing edge
and at the endplate's corner) and its pylon feet fixed, in an instance
under `MemoryMax=8G`. The first shell model said 10.3 mm on the main
element and 230 on the flap against tet10's 4.27 and 41.8 at 20 mm. What
was measured, in order:

- *Its sections were open.* The shell mesh's free edges ran the whole
  span along every trailing edge: the skins stopped at the rounds and the
  blunt face between them, rims of neither side, so each element was a C.
  Closing them (now the ties) took the flap from 221 to 112 mm.
- *Each pylon was modelled twice*: both its sides were picked (the
  modelled volume read 101 % of the body), two coincident 8 mm sheets.
  Now refused.
- *The skins' wall read 1.27 mm for 1.2* (the unweighed median above).
- *Each pylon hung on the lower skin by a 35 mm junction*: its rib inside
  the element's hollow, a face on the skin's far side, was left out.
  Picked and tied, one element segment on its pylon went from 26.3 mm to
  14.7 at 5 mm, 16.1 at 2.5 and 17.9 at 1.5, against tet10's 16.43 at 2
  and 1.5 mm: a thick wall on a thin one meets it along a line, which
  softens with the mesh, where the solid spreads it over the plate's
  width.
- *The endplates had holes*: their patches inside each element's hollow
  are faces of their own, left out. Picked (tied across the skin that
  cuts them) the flap went from 123 to 78.9 mm.

With all of that -- the skins and their trailing-edge rounds, the
endplates with their patches, one side of each pylon and its rib (25
faces, 1.95 of the body's 2.23 L), 170 k triangles, 511 k DOF, a 1.38 GB
factor, 2.5 k nodes tied (3 s), 70 s a case -- the shell says 12.4 mm on
the main element, 78.4 on the flap, 23.3 at the flap's trailing edge and
7.75 at the endplate. tet10 at 8 mm (514 k tets, 290 s and 370 s) says
7.95 and 51.3, at 20 mm 4.27 and 41.8, and is still rising (the element
above: +8 % from 8 to 5 mm): the shell is about a third softer than the
part, not five times. What it still leaves out is 13 % of the material,
which the result's note says: the trailing fills (the skin's `over_fill`
0.28, 0.40 L of fill under its faces), the pylons' roots in them, and
the flaps' free-end caps (picked, they left the factor singular: not yet
diagnosed). It is not the wing's answer to a few percent; it is an upper
bound, and the note says so.

Tests: `tests/test_fem_shell.cpp` (`[shells]`: the element's rigid modes,
a tie as a rigid link, and the structured benchmarks above; a Netgen plate
clamped on its rims with a pressure on either side, and pulled in its
plane, through the study's own mesh and solve; the tied wedge tube and the
T-beam against tet10, `[slow]`), `tests/shell_study_smoke.py` (the bracket
through the RPCs: the sheet's side resolved, shell against tet10, the
result reopened, the refusals, both sides of a wall), the `shell_plate`, `shell_roof` and
`shell_modal` reference cases (all three also on CalculiX, and
`[calculix][shells]` the S6 deck's own, a laminate's included), the point forces in
`shell_study_smoke.py`, the `shell_pinched_cylinder` and
`shell_hemisphere` reference cases and the golden
`tests/golden/simulation/v286-shell-point-force.json`, and the golden
`tests/golden/simulation/v247-shell-geometry.json`; laminates, junctions
and ties: `[shells]`'s `laminate: ...` cases (CLT, the indices, the Navier
plate), the `shell_laminate`, `shell_step`, `shell_solid_t` and
`shell_pylon` reference cases and the golden
`tests/golden/simulation/v252-shell-layup.json`; a fill: the `shell_fill`
reference case and the golden
`tests/golden/simulation/v290-shell-fill.json`; a
sandwich's core: `[shells]`'s `sandwich: ...` and `laminate: a core's ...`
cases, the `shell_sandwich` reference case and the golden
`tests/golden/simulation/v259-sandwich-core-strength.json`; the
coarse-wall measure: `[meshreport]` (the tube and a flat plate).

## Not done

- Fatigue.
- Thermal ([thermal](#thermal)) leaves out: transient heat, radiation,
  heat across a contact, temperature-dependent properties, a heated modal
  study, a thermal study on an assembly (so a temperature field across
  bodies or occurrences: an assembly takes a uniform thermal load only,
  [a thermal load on an assembly](#a-thermal-load-on-an-assembly)), and
  thermal buckling (a clamped part's
  critical temperature rise: ccx takes no temperature in a linear buckling
  step, so its cross-check needs a preloaded perturbation step the deck
  does not write). Conductivity, expansion and service temperature for
  every material without a cited source (copper, the woods, the
  other plastics), and an expansion coefficient for PLA.
- Hardening curves for any material but steel ([plasticity](#plasticity)):
  a plastic study on one is refused until a cited curve is in the library.
  Kinematic hardening (a part loaded back and forth).
- Contact between two contact participants, between a contact participant
  and a rigid occurrence, beside bonded participants, a curved face on the
  ground (it rests on a rigid occurrence instead), and an interference fit
  (parts that overlap are refused).
- The path past a peak: ccx 2.23 has no arc-length method (`*STATIC, RIKS`
  is read as a plain `*STATIC`, with a warning), so a snap-through run
  reports the peak and not the branch after it.
- A free-free study on an assembly simulation, and a free-free study's
  rigid modes found per connected piece of one body's mesh (six are
  sought for each body; a body meshed in several pieces is not split).
- A bearing load under a symmetry cut, on part of a face, or following a
  bore as it deforms under large deformation (it is a dead load there).
- On a shell model ([shell studies](#shell-studies)): a sandwich core's
  shear STRESS against its strength (its stiffness is built:
  [sandwich cores](#sandwich-cores)), interlaminar
  stresses, progressive ply failure and a ply's index drawn on the part
  ([laminates](#laminates)); a wall joined to another inside that one's
  face (a web, a rib: left out and listed); a tie that bonds part of the touching area, or a shell beside a
  bonded assembly neighbour or a contact; buckling and the CalculiX-only
  kinds; on CalculiX, ties, a tied solid or a fill and a sandwich's core
  ([a shell study on CalculiX](#a-shell-study-on-calculix)); torque
  loads. Adaptive refinement over the whole field (the convergence check
  refines only the faces its peaks lie on). On a beam
  study ([beam studies](#beam-studies)): modal and buckling, a tube cut by a
  Split or brought in by a Derived (refused by name), a bent
  tube's flexibility and thinning, a requirement over a member subset (a
  `study_result` names one `member`, or all), a design sweep, a beam study
  on an assembly; in the panel, the
  pinned, moment and couple tools (several picks for a couple) and a held
  support's rotations; and on CalculiX, a reading of the section forces that clears a joint's knot
  on an element shorter than 3 OD, a B32R pipe that is not soft in tension
  when short, a beam deck from `export_study_inp`, and the run off the
  frame (it blocks the call, about 0.4 s on the FS frame).
- Suppressing a feature for the analysis on an assembly study beside a
  neighbour, and a symmetry cut on an assembly
  ([the geometry step](#the-geometry-step)); a cut of a modal, buckling or
  topology study, or one with a torque, a remote load, a bearing load, a pin
  or a contact.
- Per-participant mesh size on a bonded member applies to its faces only; the
  study's global size still governs the interior.
- A surface result (the default) has no interior to export or cut after a
  reopen; `keep: full` keeps it ([a full result](#a-full-result)). A full
  result is not compressed (no compressor is linked). On an
  assembly, an asynchronous Mesh, a check that itemises, and a bonded
  group's factor field once it is read back from disk. An assembly
  simulation's configuration: it analyses the assembly as it stands.
- A binary or compressed VTU: the export is ASCII.
