# Relations

A relation couples mates' degrees of freedom — two; three for a
[relation with two inputs](#relations-with-two-inputs); or, for an
epicyclic train, several. Mates alone give each gear of a pair its own free rotation
on a carrier; a relation makes turning one turn the other. Tooth contact is not simulated — once module and centre
distance match, the ratio is the kinematic model — and a wrong ratio or phase
shows up as teeth overlapping in the clash checks, which is the static test
that stands in for contact.

Code: `Relation` in `src/core/Occurrence.h` (and `Table2DValue` in
`src/core/Occurrence.cpp`); `PropagateRelations`,
`RelationValue` and the residual check in `src/core/AssemblySolve.cpp`; the
derivation from teeth and the checks before a relation is made
(`DeriveFromTeeth`, `RelationProblem`) in `src/core/AssemblyRelations.cpp`;
the directed kinds and `DriveCycle` there too; the loop row in
`src/core/AssemblyLoopSolve.cpp`; `add_relation` /
`set_relation` in `src/remote/RemoteAssembly.cpp`; the panel rows and the
Add relation window in `src/ui/OccurrencePanel.cpp`. Tests:
`tests/test_assembly_relations.cpp`, `tests/assembly_relations_smoke.py`,
the `assembly` GUI tests named `*relation*`.

Either side may be a mate inside a
[flexible sub-assembly](README.md#flexible-sub-assemblies) placement, named
`{path, mate}` (`add_relation {a_path, b_path}`): an engine's chain drives
its pump's own camshaft mate. Freewheels and clicks cannot, since their
history would be per-placement state, and neither can a contact relation,
whose cam and follower are occurrences of this assembly.

## Kinds

A relation names mate `a` and mate `b` by id and the DOF on each (`rotation`
or `offset`). Most kinds are one equation:

    dof_b = ratio · dof_a + phase

| kind | dof_a → dof_b | ratio |
|---|---|---|
| `gear` | rotation → rotation | `−teeth_a / teeth_b` (meshing gears counter-rotate); with `internal`, `+teeth_a / teeth_b` (a gear meshing inside a ring turns the same way) |
| `chain` | rotation → rotation | `+teeth_a / teeth_b` (a chain or belt keeps the sense) |
| `rack` | rotation → offset | the pinion's `pitch_radius`, mm per radian |
| `screw` | one cylindrical mate's rotation → its own offset (a = b) | `pitch / 2π`; or from a Thread feature (`thread_part`, `thread_feature`), re-read on every solve: a table designation's pitch or a custom thread's own (a printed thread is a custom one), negative for a left-hand thread |
| `linear` | offset → offset, or rotation → rotation; across kinds with a unit ([Linear](#linear)) | a bare `ratio` (mm per mm, deg per deg), or `ratio_mm_per_deg` / `ratio_deg_per_mm` |
| `cam` | rotation → offset or rotation | none: a lift table |
| `freewheel` | rotation → rotation | a bare `ratio`, plus `drives` and `lead` |
| `click` | one mate's rotation (a = b) | none: a one-way hold |
| `worm` | the worm's rotation → the wheel's, on crossed axes | `±starts / teeth`, the sign from the hand and the geometry ([Worm](#worm)) |
| `linear_n` | Σ coefficient · dof = constant, over two or more mates | none: a coefficient per term ([below](#relations-over-several-mates)) |
| `epicyclic` | sun, ring and carrier rotations, by Willis | from `teeth_sun`, `teeth_ring` (and a [stepped planet](#stepped-planets)'s `teeth_planet_sun`, `teeth_planet_ring`) |
| `planet` | a planet's turn on its carrier, from the sun's and the carrier's | from `teeth_sun` and the planet's teeth |
| `intermittent` | rotation → rotation or offset, one step a turn | none: a step, a window and a law ([Intermittent](#intermittent)) |
| `contact` | rotation → offset or rotation | none: the shapes of the cam and the follower ([Contact](#contact)) |
| `sum` | two inputs → a third, forward only | a ratio per input ([Sum](#sum)) |
| `table_2d` | two inputs → a third, forward only | none: a table over both ([A table over two inputs](#a-table-over-two-inputs)) |

The ratio is derived from the kind's own numbers when they are given (tooth
counts, pitch radius, pitch) and otherwise taken as a bare `ratio`; a relation
given neither is refused, and so is a gear or a chain given both teeth and a
ratio (or `internal` with a bare ratio, which carries its own sign). A gear's
or a chain's tooth counts are kept (`teeth_a`, `teeth_b`), so `set_relation`
and the editor change the teeth and the ratio follows. `phase` is in b's
unit (radians or mm) and is what makes teeth mesh.

Refused at creation, naming what would do: a mate that lacks the DOF (a
fastened mate's `rotation` is an authored twist, not a DOF); a rack whose
slider runs *along* the pinion's axis (a slider slides along its connector
Z, and origin frames are Z-up). A gear pair whose axles are more than 5° off
parallel is accepted with a `warnings` entry (bevel and crossed pairs are
real), and so is a worm pair more than 5° off square.

### Linear

A linear couples a turn or a slide to a turn or a slide, `dof_b = ratio ·
dof_a + phase`. Each side's DOF is its mate's: a revolute turns, a slider
slides, and a cylindrical, which does both, names it (`dof_a`, `dof_b`:
`rotation` | `offset`). Like to like takes a bare `ratio`, which is unitless
either way (mm per mm, degrees per degree): a suspension's two wishbone
pivots coupled 1:1 move together in heave, -1:1 against each other in roll.
Across kinds a bare ratio would be read in the solve's radians and mm, a
unit nobody meant, so it is refused there, naming the key that carries its
unit: `ratio_mm_per_deg` for a turn driving a slide, `ratio_deg_per_mm` for a
slide driving a turn (the other one, given, is refused too). The solve holds
it as mm per radian or radians per mm; `list_relations`, `add_relation` and
`set_relation` answer with the stated key beside `ratio`, `set_relation`
takes it and refuses a bare ratio on such a relation, and the editor shows
it as "Ratio (mm per deg)". A unit key on any other kind, or `dof_a` on a
kind whose DOFs are fixed, is refused.

## Enforcement

**In a mate tree, by propagation** — `PropagateRelations`, run at the start of
every solve. Its nodes are (mate, DOF) pairs, so a cylindrical mate's turn and
slide can each take their own relation. The walk:

1. seeds the mate the caller just drove (a drag, `set_mate`, a motion sample),
   then every DOF the active configuration holds;
2. walks outward, setting each unsettled node from its neighbour and settling
   it; a relation is applied forward (b from a) or inverted (a from b), except
   a cam, which is never inverted;
3. when the frontier empties, first finishes any relation over several mates
   the walk reached but could not complete, holding one member
   ([below](#relations-over-several-mates)); otherwise seeds **one** new
   root — the `a` of the first relation neither of whose ends is settled
   (the first member, for one over several mates) — and continues. One root
   at a time, not all at once: seeding every `a` would settle every mate
   that is both a follower and a driver before anything reached it, and a
   chain would be applied at its two ends only. Only then is an input of a
   [relation with two inputs](#relations-with-two-inputs) that nothing
   drove held where it stands.

### The order a walk takes

A cam, a contact, an intermittent, a sum and a table_2d drive forward
only, from their inputs to what they drive. While one of them waits for an
input, what it will set — its driven DOF and everything the walk would
carry on to from there, those relations forward and the rest both ways — is
not a root and not held: a root there would claim a DOF from a stale value
before the relation that drives it ran. So the walk takes the relations in
the order of their inputs, a DAG: an input driven through its own chain (a
rack moved by a governor through a relation added after the valve's) is
set before the relation reads it, whatever order the relations were made
in. A [loop of drives](#loops-of-drives-are-refused) has no such order and
is refused, so one always exists.

Driven-first is what lets dragging either gear turn the other, and keeps a
free mate from claiming a node the driver is about to set from a stale value.
An unprompted solve (load, `solve_assembly`) has no driven mate, so `a`
drives `b` — deterministic, and a no-op after a driven pass because
propagation is idempotent.

**Inside a loop, as a row.** Each equality relation is one residual row in
the loop solve of the component its mates are in (a relation joins its mates'
components into one, [solver.md](solver.md#closing-loops))
([solver.md](solver.md#closing-loops)), `dof_b − ratio · dof_a − phase`, with
rotation rows scaled by the component's characteristic length like the cut
rows. A relation over several mates is one row, Σ cᵢ · dofᵢ − constant,
divided by its largest coefficient so it weighs like a binary one (weighted by
the characteristic length when every member turns). Rank sees it: a four-bar
with a 1:1 relation on its ground joints drops from one DOF to zero.

**Validation.** A relation with a problem is reported in its `error` and
skipped, never half-applied: a mate gone, a DOF the mate no longer has, a DOF
coupled to itself, a cam table with fewer than two points, a freewheel or
click with no direction, a missing or unsupported screw thread. A relation
suppressed by the active configuration (or coupling a suppressed mate) is
skipped without an error. Each one in error is counted in the solve's
`errored_mates` and named in the `errors` beside it; one inside a flexible
placement by its path and its own id there
([errors inside a flexible placement](README.md#errors-inside-a-flexible-placement)).

### When relations disagree

After placement and the loop pass, every equality relation is checked: one
whose `b` (for one over several mates, its last member) does not equal what
it asks for (to 1e-4 of its magnitude, the room
a closed loop needs) carries `not satisfied: mate N's rotation is X deg
where this relation wants Y`, and says why: *another relation drives it
too* when one does (in a tree the second relation was never applied, in a
loop the solver settled on a compromise), else *the mates round it hold it
elsewhere*, a loop that closes only there or a held value. Either way it is
said on the relation.

## Relations over several mates

A mate's DOF is measured relative to its parent. A planet's revolute sits on
the carrier, so its angle is relative to the carrier, and the coupling that
moves it involves three members — which no relation between two mates can
say. An epicyclic train is one equation over three:

    linear_n:   Σ cᵢ · dofᵢ = constant
    epicyclic:  zs · sun + zr · ring − (zs + zr) · carrier = constant    (Willis)
    planet:     (zs/zp) · sun − (zs/zp) · carrier + planet = constant

`add_relation {type: "linear_n", terms: [{mate, dof?, coefficient}, …]}`
takes two or more terms (`dof` is required only of a cylindrical mate, which
has both). `{type: "epicyclic", sun, ring, carrier, teeth_sun, teeth_ring}`
is the form a person writes: it is stored as the Willis terms with the tooth
counts kept, so `list_relations` and the panel show what was written
("epicyclic 14/40"). With `planets: [{mate, teeth}, …]` it also adds one
`planet` relation per planet — each planet's own turn on the carrier,
−(zs/zp)(sun − carrier) — returned in `planets`; `type: "planet"` makes one
alone. Members are mate ids, or `{mate, path}` for a mate inside a flexible
placement. A relation over several mates stores `terms` and a `constant` in
place of a and b, ratio and phase; `ratio` and `phase` are refused, and the
`constant` (in the members' units) defaults to where they stand, so adding
one moves nothing.

### Stepped planets

A stepped (compound) planet is two gears on one shaft: one meshes the sun
(zp1), the other the ring (zp2) — the usual two-stage hub reduction.
`add_relation {type: "epicyclic", …, teeth_planet_sun: zp1,
teeth_planet_ring: zp2}` takes the gears' real counts, both or neither, and
Willis becomes

    zs · sun + zr·zp1/zp2 · ring − (zs + zr·zp1/zp2) · carrier = constant

so with the ring held the carrier turns 1 / (1 + zr·zp1/(zs·zp2)) of the
sun. Each of `planets` turns on the carrier by the gear that meshes the sun,
−(zs/zp1)(sun − carrier), so its `teeth` may be left out (a different count
is refused); the ring then turns zp2/zr of the planet, which the relation
holds without a fifth term. The counts are written with the relation
(`teeth_planet_sun`, `teeth_planet_ring`), listed, shown in the row's tail
("epicyclic 18/72 stepped 30:18") and edited in the editor or by
`set_relation` (both to step a simple train), which derives the
coefficients again; the planet relations keep the count they were made
with. `tests/assembly_relations_smoke.py` runs a motion study of the sun and
checks the carrier and the planet at every sample.

The three members' rotations must be measured about one axis in one frame:
the sun, ring and carrier each on a revolute to the housing, the planets on
revolutes to the carrier. A member more than 5° off the sun's axis is named
in `warnings`.

Refused before anything changes (`RelationProblem`, which the Add relation
window asks too): a member missing, a mate used twice (across the planets
too), a member whose mate lacks the DOF, a tooth count that is not a whole
number above zero, fewer than two terms, a zero coefficient.

**Propagation.** A relation over several mates is a hyperedge. When every
member but one is settled, the walk solves for the last. With two or more
open it waits — for the walk to reach them, and, once the frontier is empty,
it holds its first open member **in term order** where it stands and goes
on. That hold comes before any new component is started, so a gear on the
carrier cannot claim the carrier from the far side. The relation says what
it held in `held` ("ring (ring axis) held where it stands: nothing drives
it"), in `list_relations`, `add_relation`'s and `set_relation`'s answers,
the row's tooltip and the editor. So:

- the sun driven: the ring (second) is held and the carrier turns
  zs/(zs+zr) of the sun; each planet relation, its sun and carrier now
  settled, turns the planet;
- the carrier driven: the sun is held and the ring turns;
- two members driven (one by a configuration's hold, which settles a DOF
  like the driver's): Willis sets the third — a differential.

A planet's terms are stored as {sun, carrier, planet} so that, without the
Willis relation, driving the sun holds the carrier and turns the planet.
Order matters only where several relations over several mates wait at once:
they are completed in the order they were made, which is why `epicyclic`
adds the Willis relation before its planets.

**In a loop** it is one row; with every member in the looped component, the
same relation solves there to the answer propagation gives
(`test_assembly_relations.cpp`, "An epicyclic inside a closed loop…").

**Everywhere else a relation is touched**, every member counts: a
configuration that suppresses any member (or hides its occurrence) takes the
whole relation out; a flexible sub-assembly's relation over several mates
moves with the placement only when all of its members do, and a parent's
term may name an inner mate by path; the freewheel cycle search walks from
each member to every other.

## Relations with two inputs

A relation that reads two mates and drives a third, forward only: a
delivery valve whose timing follows both the camshaft and the rack, a
timing offset by a rack, a mixer. `add_relation {type: "sum" | "table_2d",
inputs: [x, y], b, dof_b?}`, each input `{mate, dof?, …}` (`dof` required
of a cylindrical mate, which has both). They are stored as three terms [x,
y, driven], so everything that walks a relation's members — a
configuration suppressing one, a flexible placement moving with all of
them, the freewheel cycle search — reads them as it reads an epicyclic.

How they are walked: the driven DOF is set once both inputs are settled,
never inverted (a valve held by hand moves neither camshaft nor rack, and
the relation says `not satisfied`); an input nothing drives is held where
it stands and named in `held`; inputs reached through their own chains are
set first ([the order a walk takes](#the-order-a-walk-takes)), and a loop
of drives through one is refused. In a mate loop each is one row: a sum's
as linear_n's, a table's driven − T(x, y).

The two inputs are two degrees of freedom, not necessarily two mates: a
cylindrical mate's turn and slide may be x and y (a PES plunger turned by
the rack and lifted by the cam). The same DOF twice is refused, as are an
input the mate lacks (a slider's turn, a fastened mate's anything), and,
for now, an inner mate of a flexible placement (`{path}`).

`linear_n` is still the relation for a real differential: there every
member may drive, and driving the carrier and one wheel turns the other.
A sum is the directed form, for an output that only follows.

### Sum

    driven = ratio_x · x + ratio_y · y + phase

Each input states its ratio as a [linear](#linear) does: a bare `ratio`
like to like (mm per mm, degrees per degree), `ratio_mm_per_deg` for a
turning input driving a slide, `ratio_deg_per_mm` for a slide driving a
turn; the other key, given, is refused naming the right one, and a zero
ratio is refused. `phase` is in b's unit (radians or mm) and defaults to
where the three stand, so adding one moves nothing. Stored as linear_n's
terms (ratio_x, ratio_y, −1) and constant (−phase), in the solve's radians
and mm; `list_relations` answers the `terms` and `constant` and, beside
them, `inputs` with each ratio in the unit it was stated in, and `phase`.
`set_relation` takes its `phase` and `name`; other inputs or ratios are a
new relation. A reaction case carries load through it by its ratios, as a
linear one.

### A table over two inputs

    driven = T(x, y)

Each input carries its grid, in its own unit: `grid_deg` for a turning
input, `grid_mm` for a sliding one, at least two points, strictly rising.
`periodic: true` (a turning input only) makes the grid one turn, 0 ≤ deg <
360, that wraps: a camshaft past a turn reads the table again, like a
cam's lift table. The values are in b's unit — `values_deg` for a turning
b, `values_mm` for a sliding one — one row per x point, one entry per y
point. The wrong key (`values_deg` on a slide, `grid_mm` on a turn), a row
of the wrong length, too few rows, a grid that does not rise or a periodic
one outside a turn are refused, naming which.

**The interpolation** (`Table2DValue`, `src/core/Occurrence.cpp`) is
separable: a cubic Hermite along each axis whose tangents are three-point
differences over the neighbouring points (one-sided at a non-periodic end,
the secant with two points), limited as a cam's lift table's are: zero
where the values turn or stand still, and at most three times either
neighbouring slope. So the curve never leaves the span of the two points it
runs between — a valve shut on its seat over a dwell stays on it, and a
lift does not overshoot its peak — and its slope is continuous, which the
loop solver's differences and a reaction case's partial derivatives need.
Where the values rise (or fall) along an axis it is exact for any function
quadratic in that input, the cross term too. A narrow feature wants points
close enough to resolve it: the PES pump's delivery valve has a quarter
degree of cam across its window and ten degrees elsewhere.

**Outside its grid** a non-periodic input makes the relation's `error`,
naming the input, where it stands and the table's range, and the driven
DOF is left where it was: the table says nothing there, and an
extrapolation would be a plausible wrong answer. (A loop solve evaluating
past an edge reads the end cell extended, so its differences stay
smooth; the solve's answer is checked as above.) An input within a
millionth of the axis's span past an end stands ON it: a DOF held at the
grid's end comes back from a loop solve a few ulps over (a configuration
holds it by a row), and a pump's rack held at full load inside an engine's
loops is not outside its table.

**Everywhere else.** A reaction case carries load through it linear at the
pose: x's and y's terms are ∂T/∂x and ∂T/∂y where they stand (a motion
study sample's values for a case on a study), the driven term −1, so a
load on the valve is held at the camshaft by F ∂T/∂x and at the rack by F
∂T/∂y. The rest pose (`spring_equilibrium`) takes the driven DOF as set
and the inputs as coordinates, so each settles where its spring holds the
load's virtual work through the table. A motion study sets the driven DOF
from the driver and the other input (held by the study or a
configuration); `mate_range` reads it through the same solve.
`list_relations` answers the `inputs` with their grids and `values_deg` |
`values_mm`; `set_relation` takes only its `name`.

Tests: `tests/test_two_input_relations.cpp` — a sum holding (x + y)/2
exactly over a grid of both, and across units; a table against its own
grid points and midpoints through the solve; a periodic input across the
seam; an input reached through its own chain before the table reads it; a
loop of drives refused, naming it; each refusal; a table as a loop row; a
motion study at three rack positions; a reaction case against the driven
value's differences between neighbouring samples; the round trip and the
golden. `tests/test_spring_equilibrium.cpp`: two sprung inputs settling
through a table to the closed form.

## In the app

The occurrence panel's Relations section lists each relation with what it
was made from as its tail — "gear 14:13", "internal 13:40",
"epicyclic 14/40", "epicyclic 18/72 stepped 30:18", "planet 13 on 14",
"geneva 3" — and its members, ratio or
coefficients, `held` and any error in the tooltip; a relation that is not
satisfied keeps its red glyph. A double-click opens it in the tool window:
a pair's Drives and Driven combos, its teeth when it was made from teeth
(the ratio shown, derived) or else its ratio, and its phase; a relation over
several mates shows each member's combo by role, its teeth and its constant,
never its raw coefficients; an intermittent relation shows its step and
window and edits where the window opens, with no ratio.

**Add relation** (shown once the assembly has a mate that turns or slides)
opens the same window in create mode. Its Kind combo lists what the window
can make: Gear, Internal gear, Linear, Epicyclic, Geneva carry, Cam
contact and Sum of two; the other kinds (a table_2d among them, whose
table is typed as a cam's is) are made by `add_relation` or the SDK. A gear takes its two sides (started on
the first two mates that turn), both tooth counts (no default: a count is
read off the part) and a phase; Linear takes whether it couples slides or
turns, the two sides, a ratio and a phase (a turn to a slide is
`add_relation`'s); Epicyclic takes Sun, Ring and Carrier combos over the mates that
turn, their teeth, a Stepped planets check (with the planet's two counts,
at the sun and at the ring), and a Planets list — a row per planet, Add
planet, and the picked one's mate and teeth (none for a stepped planet)
below it. A Geneva carry takes the driving
mate, the Geneva's, its slots (no default) and where the window opens; its
step and window are shown, derived, and it is made where the parts stand.
A Sum of two takes, for each input and the driven mate, whether it
turns or slides and its mate, each input's ratio in b's unit per its own
("Ratio x (mm per deg)") and a phase. The phase starts where the three
stand, as `add_relation`'s does, and follows the members and ratios until
one is typed, so Accept on the defaults moves nothing; a loop of drives is
said on the red line. Its editor shows the members, the ratios and the phase; a
table_2d's shows its members and the table's size ("table 2-D 180x11"
in the row's tail).
A cam contact takes the mate the cam turns on, whether the follower slides
or turns, its mate, and the sense it is held in (From gravity, the
default, or Positive / Negative); the window builds it as it is drafted, so
a follower that never touches, a slide gravity cannot orient or bases that
move are said on the red line before Accept. Its editor shows the sense
and the table, and no ratio or phase.
What is wrong with the draft — a
member not picked, one mate used twice, a tooth or slot count missing — is said on
the window's red line and Accept stays disabled. Accept is one undo step.

## Cam

A cam drives b through a **lift table** — `[[angle_deg, lift], …]` spanning
one turn, `0 <= angle_deg < 360`: the table wraps, its last point joining
its first, so it stops short of 360 (a point at 360 is the one at 0, and is
refused) — instead of a ratio. The lift is in the follower's unit: mm for a
slide, **degrees** for a turn. The table is stored as authored and converted
to radians where it is read (`RelationValue`, the loop row). The follower is
whatever DOF mate b has: a slider slides, a revolute turns, and a cylindrical
b takes `dof_b: offset|rotation` (offset when omitted). `{rise | rise_deg,
duration_deg?, start_deg?}` builds a cosine lobe; `rise` on a turning follower
or `rise_deg` on a sliding one is refused, not converted. `profile: {part,
feature}` instead reads the motion a CamProfile feature was cut for, on every
solve, so editing the cam moves the follower
([../modeling/cam-profiles.md](../modeling/cam-profiles.md#the-cam-relation-reads-it)).

The table is interpolated periodically (a crank past 360° sees the profile
again) by a cubic with Fritsch–Carlson-limited tangents: the slope is
continuous, which the loop solver's finite differences need, and the curve
never leaves the interval its neighbouring points define, so a dwell cannot
dip below zero. A cam is not invertible — many angles give one lift — so it
drives forward only.

## Contact

A contact relation drives a follower from the SHAPE of its cam: at every
angle of a (the cam's turn, a revolute or cylindrical mate; or its slide, a
slider — see [a follower driving a follower](#a-follower-driving-a-follower))
b stands where the follower first touches the cam, approached from clear. b is a slider's
offset or a revolute's or cylindrical's turn. Edit the cam and the follower
follows the new shape; nothing about the motion is typed.

**Which bodies.** The cam is the side of mate a that is not rigid with mate
b's base, the follower the side of mate b not rigid with a's — "rigid" being
fixed, fastened or attached (`contact::RigidGroup`). `cam` and `follower`
(occurrence ids) name one when a mate moves several (a cam fastened to its
shaft), and `cam_body` / `follower_body` (the feature id that made the body)
when a part has several bodies; otherwise each is refused naming the
candidates. The bases of the two mates must be rigid to each other — the
cam's axle and the follower's guide may not move relative to each other. A
follower that is itself the next one's cam is a second relation whose a is
the first one's b ([below](#a-follower-driving-a-follower)).

**`toward`** (`positive|negative`) is the way b's value moves to reach the
cam. Omitted at `add_relation`, it is derived once from gravity: the sign of
the generalised gravity force on b over the follower and everything rigid
with it, at the current pose (`contact::TowardFromGravity`). It is refused
where gravity is under 2% of its full weight along the motion — a
horizontal slide, a pivot under its own mass centre — naming `toward`. It is
stored, never re-derived, so a file re-solves to the same placement.

**The plane.** The cam's axis is mate a's connector Z. A sliding
follower must slide square to it (a disc or face cam) or along it (a
[barrel cam](#grooves-barrel-and-face-cams)), and a turning one turn about
an axis parallel to it, within the tilt that moves the contact by less than
the contact tolerance across the width the two share; anything else (a
follower swinging across a barrel, a conical cam) is refused. Both bodies are cut across the axis in the
middle of the width they share along it (refused when they share none), the
cam in its frame at a = 0 and the follower at b = 0. A chamfer or draft that
reaches into the shared width is not in the cut; the exact 3D check of the
motion study sees it.

**The first touch** (`contact::FirstTouch`). Each section's edges are
sampled within a chord error of an eighth of the contact tolerance, which is
1e-5 of the smaller body's in-plane bounding-box diagonal (usually the
follower's: 0.11 µm for a pin of Ø8, 0.4 µm for a 40 mm one). Each body is
cut with the section's curves approximated (OCC's walking intersection
returns a polyline whose sagitta is a hundred times the tolerance). The follower is
carried along its path — a translation along the slide, a rotation about the
pivot — and every vertex of one outline is cast against the segments of the
other; the first hit in the `toward` sense is the contact. A turning
follower is looked for within half a turn either side of b = 0. The answer
is then solved again on the two curves' osculating circles (or lines) at the
contact, which is exact for arcs and lines and second order on a spline, and
gives the contact point, the common normal, both radii of curvature (signed:
convex or concave) and a second point when one touches within the tolerance
well apart from the first (the follower bridges a hollow).

**The table** (`contact::BuildTable`). The solve reads b from a periodic
table over one turn of a: 72 nodes, bisected until a cubic Hermite through
them (three-point tangents) reproduces an exact solve at every interval's
midpoint within a quarter of the tolerance. An interval that keeps failing
down to a microradian and jumps by more than ten tolerances is a **drop** — a
snail cam's step face — kept as a step the interpolation does not smooth;
steps less than a degree apart are one step, read linearly across. A
**drop**, as the follower check reads it, is the whole descent such a step
(or a stretch falling toward the cam with the pressure angle over 75° at
both ends: a rounded tip sliding down a step face, which no cam drives) is
part of, from the top the follower rolls off to where it comes to rest,
when it falls more than ten tolerances. A step met from below — the cam
turning against the way its steps were cut — is recorded the same way and
reported as a jam. `list_relations` reports, per contact relation,
`contact {points, tolerance_mm, bound_mm | bound_deg, drops [{at_deg,
to_deg, height_mm | height_deg}], bridges_deg}` (`at_mm`, `to_mm`,
`bridges_mm` for a sliding cam, and `driver_range_deg | _mm` for a table
over part of a's travel).

**Cached, never stored.** The table is derived state, cached on both
bodies' geometry, the frames between the two mates and `toward`
(`contact::ModelFor`, 64 entries): a solve, a drag frame or a motion run's
copied document hits it, and a cam edit misses it once. The frames match
to a quarter of the contact tolerance, not exactly: a follower closed
into a mate loop is placed by the loop's solve, which leaves it some 1e-5
mm from where the last one did, and the frames carry rounding, so an
exact key built the table again at samples of a study, half a minute a
time. The file stores the
relation (`toward`, and the occurrences and bodies when named) and the mate
values as always; an opened project rebuilds the table on its first solve.
Like a cam it drives forward only, as a value row in a mate loop.

**Errors, never half-applied.** A follower that never touches the cam in a
whole turn (it would travel without end), bases that move relative to each
other, a body gone or a part not loaded: the relation's `error` says which
and it is skipped. `add_relation` builds the table before adding, so these
are refusals there.

### A roller on its own pin

`roller` (a mate id) names the revolute or cylindrical mate a roller turns
on: one side rigid with the follower (mate b's moving side, or fastened to
it), the other the roller. The roller is then the body that touches
(`follower`, if given, must be it; a `follower` naming a roller on a pin is
refused, naming the pin to give). Its pin must be parallel to the cam's
axis, and its outline round about the pin — the support function constant
to twice the contact tolerance — else refused, naming how far out of round.
The contact is solved with the roller at its pin's zero, which a round
roller makes the contact at any spin.

The relation then turns the pin too, **rolling without slip**: what a
loaded roller does, and what the cam was designed for. In the cam's frame
a disc rolling on a curve turns by ds/R + dψ (s the arc length along the
cam at the contact, ψ the normal's angle), so in the plane its angle is
ψ + s/R, ψ now the normal's angle in the plane; the pin's value is that
less the follower's own turn (a rocker's), in the pin's sense. It is
integrated between exact touches over one turn of a at a quarter of a
degree and read by a cubic between them; a turn past 360° adds the turn's
advance (`roll_per_turn_deg`), so a cam turned three times rolls three
perimeters. Over a drop the roller is off the cam and is held where it left
it: no friction is modelled, so its spin there is unknown, and a guess would
be a number nobody can check. Skid at light load and the roller's own spin
inertia (in the follower check's masses) are not modelled either.
`roller_phase` (stored, radians; `roller_phase_deg` in `list_relations`)
is the pin's value where the law reads zero, set at `add_relation` so
adding one moves nothing. In a tree the walk sets the pin with b; in a
loop that holds the pin it is a second value row; and a pin off its law is
reported as the relation not satisfied.

### A follower driving a follower

A follower can be the next follower's cam: a rocker whose far arm lifts a
valve, a slide whose wedge lifts a second slide. That is a second contact
relation whose a is the first one's b — a revolute rocker (a turning cam,
as above) or a slider (a SLIDING cam). The two are separate relations; the
walk sets the first follower from the cam and the second from it, in that
order, as any tree of relations is walked.

**The travel a table covers.** A rocker swings through part of a turn and a
slide has no turn at all, so a second table over a whole turn would ask
where the follower touches at poses the mechanism never reaches — and often
find none. The table is built over the range of a that the contact driving
it can reach (its table's lowest and highest b, its phase added, widened by
5% of the span or twenty of its tolerances), else over mate a's limits
when it has them, else over a turn. A sliding cam with neither is refused,
naming the slider: it has no turn to repeat. Past the range (a driver
dragged further by hand) the follower is solved exactly rather than
extrapolated. `list_relations` gives the range as `driver_range_deg |
_mm`.

**A sliding cam.** The cam moves along mate a's slide; the plane is the one
the follower moves in — square to its pivot, or holding both slides — with
its X along the slide, and the cam is cut in it as a disc cam is. Refused:
a follower that slides along the cam's own slide, a cam that slides square
to that plane, or one that leaves it by more than the tilt allowed above.
The motion study's clash check reads its offset where a disc cam's reads
its turn. `check_followers` reads a turning cam (a rocker's included), so it
refuses a sliding one, naming the motion study as where its motion,
clearance and reactions are read.

#### Loops of drives are refused

A contact (or a cam, an intermittent, a sum or a table_2d) drives forward
only, and every other relation both ways; a contact whose follower reaches
its own cam's driver through the relations — a rack from the second
follower back to the camshaft — would have no order to solve in, and nor
would a table whose valve turns its own camshaft. The relation's `error`
(and `add_relation`'s refusal, and the Add relation window's red line)
names the chain: `relation 7 (contact) moves mate 6's rotation, then
relation 11 (contact) moves mate 10's offset, then relation 12 (rack) moves
mate 5's rotation, the cam's driver`; for a relation with two inputs it
ends at `its input x` or `y` (`assembly::DriveCycle`,
`src/core/AssemblyRelations.cpp`). Checked for contacts, sums and tables;
a cam or an intermittent in such a loop is applied once and the other
driver reported as `not satisfied`. A mate loop closing through linkage,
not relations, is not a loop of drives; the loop solver closes it as
before.

### Grooves: barrel and face cams

A follower between two walls is **captive**: a groove pushes it both ways,
and which wall it rests on is the one it reaches moving `toward`.
`add_relation` finds it from the pose the follower stands in: clear of the
cam (or a hair off a wall), with a wall ahead along its path and another
behind, the two separate boundaries of the cut (`contact::Captive`). It
keeps that pose (`groove {a, b}` in the file, `groove {a_deg|a_mm,
b_mm|b_deg}` in `list_relations`), so the file solves to the same wall: the
wall is the boundary of the cut the follower reaches first moving `toward`
from it, and the table is that wall's alone, solved as any cam's. A slot in
one outline (both walls the same boundary) is not a groove: it is reached
from clear like any cam. At every node of the table the follower resting on
its wall must not cross the other walls — else refused, naming the angle
where **the groove pinches** — and the play to the nearest other wall
against `toward` is reported, least and most over the table (`play_mm |
_deg`). The play is the cut's: a ball of radius r in a tube of radius
r + c, cut a depth d off its centre, sees sqrt((r+c)² − d²) − sqrt(r² − d²)
either side, slightly more than c.

A **face cam** is a groove in a face with the follower sliding (or swinging)
in the plane: the planar case with a captive follower. A **barrel cam** has
the follower sliding along the cam's axis. Both bodies are cut by the
cylinder about the axis in the middle of the radial width they share
(`barrel_radius_mm`), and the cut unrolled (`contact::UnrolledOutline`):
u = radius × angle, from the angle opposite the seam the follower stands
at, and v = height. A curve crossing the seam is split on it, and the cam's
cut is repeated a turn either side so a cam turned past the seam still has
walls there. The pieces are straight between points within the cut's
deflection (the 3D curve's curvature is not the unrolled one's). The cam
turning by a moves its cut by radius × a along u, repeating each turn; the
follower slides along v. The follower check's cuts across the width are
cylinders at other radii, the same wall picked in each. `check_followers`
refuses a barrel cam (its pressure angles, forces and torques are read in
a plane), naming the motion study.

**Checked against the law it was cut for.** `contact: barrel and face cams
follow their groove's law over a turn` cuts each groove with a tube 0.02 mm
wider than a Ø8 ball round a closed spline through the law — on the face a
cycloidal rise, dwell, return and dwell (12 mm over 120°); on the barrel a
harmonic rise and return of 12 mm (OpenCASCADE's sweep along the cycloidal
law round a barrel cuts a body BRepCheck rejects) — turns the cam a full
turn through the real solve and reads the follower back at 720 angles:
within the cut's play of the law (0.022 mm worst against a play of 0.020
each side), and within twice the contact tolerance (0.23 µm) of resting on
the wall, the play offset along the wall's normal (0.07 µm worst on the
face, 0.09 µm on the barrel).

### Contact in a reaction case

A [reaction case](README.md#reaction-cases) carries load through a contact
relation as through a gear: at the pose, b = q(a) is linear, b's term −1
and a's the table's slope dq/da where a stands — the stored sample's value
for a case on a motion study, else the mate's own
(`reactions::Coupling::contact`). So a load on the follower reaches the
cam's axle as the torque virtual work gives, T = F dq/da, and the mates
carry the rest; as with a gear, the contact's separating force is not
modelled (the bearings carry no contact load). A cam only pushes: where the
solve would have it pull the follower on along its DOF, the case is refused,
naming the relation (the follower lifts off under those loads). A captive
follower is pushed by either wall, so that check is skipped for it; a
roller's spin carries nothing (no friction is modelled). `contact: a
reaction case carries load through the cam, and refuses a follower that
lifts off` checks the held torque against the eccentric's closed-form
slope.

## The follower check

`check_followers {study, relations?, speed_rpm?, max_pressure_angle_deg?}`
says whether each contact relation's follower stays on its cam, answered
from the study's STORED run (a missing or stale one is refused: run it
first; a stale one's refusal names what moved since it ran). Per relation (`follower::Check`, `src/core/FollowerCheck.{h,cpp}`,
pure; the RPC in `src/remote/RemoteMotion.cpp`):

Samples inside a drop are in free fall: they are counted
(`samples_in_drops`) and left out of the checks below that read a contact.
A study whose driver slides is refused (a speed in rpm needs one that
turns).

- **Touching, across the width.** The solve cuts the two bodies in the
  middle of the width they share; the check cuts them at nine heights
  across it and, at every sample, solves each cut's first touch: the
  follower standing at the sample's b may enter none by more than the
  contact tolerance (`clash_mm`, the deepest, and where across the width),
  and b must be where the geometry puts it (`gap_mm`, which a run made
  before an edit would fail). A sample where the study itself listed the
  pair as a clash fails too (`study_clashes`). This is the check of the 2D
  solve: a rim, a draft or a boss away from the middle is seen here. It is
  not an exact 3D distance: a query boolean is fuzzy at 1 µm and, between a
  B-spline cam and a pin in tangent contact at a steep pressure angle, took
  175 s for one pair, so the exact pass is not run per sample.
- **Pressure angle**: between the contact normal and the follower's
  direction of motion, the worst over the samples and where. With
  `max_pressure_angle_deg` it says `ok`; without one it says `unchecked`,
  never a default limit.
- **Curvature**: the cam's smallest convex and concave radii at the
  contacts, the follower's own radius there (read from its outline, not
  declared), and the ranges where it bridges a hollow.
- **Deviation**, when the cam is a CamProfile's (its body's, or the one
  CamProfile fused into its hub): the realised b against the designed lift
  at the angle the follower actually stands on the cam (from the geometry,
  so the cam's mounting angle needs no stating), a constant mate zero
  (`mate_zero_mm`) removed, the drops' corners left out. A follower that is
  not the one the cam was cut for, or an edited cam, shows here.
- **Gravity and speed.** Everything that moves with b — the follower and
  what it carries through mate loops — is found by solving a copy of the
  assembly with b pinned and the relation left out, at nine values across
  b's travel, each side of a central difference of 0.02 mm (a milliradian
  turning) solved from the pose at its node. What is rigid with b's base
  does not move with it, and a body moving at under a thousandth of the
  follower's rate is the loop solve's leftover, not motion (a figure
  fastened to the box and carrying the lever's pivot was counted, and
  refused for having no material); with each occurrence's mass as built (printed where its part
  is printed, else solid from its material; one with neither is refused by
  name) that gives the generalised inertia M(q) = Σ m|∂x/∂q|² + ωᵀIω and
  gravity force Q(q) = Σ m g·∂x/∂q. At a steady cam speed ω contact holds
  while toward·(Q − (M q″ + ½M′q′²) ω²) ≥ 0, with q′ and q″ from exact
  touches 0.02 rad either side of 720 angles (none inside a drop: a touch
  is exact to some 1e-5 mm, which a milliradian's second difference made
  into a liftoff in the middle of a rise). Where the bracket
  has Q's sign — the motion asks for more acceleration toward the cam than
  gravity gives — the follower leaves above ω = √(Q / bracket); the least over the turn is
  `liftoff_rpm`, in the study driver's rpm (the driver-to-cam ratio is read
  from the samples). Where Q itself pushes it off, `held` is false over
  `not_held_deg` — any speed. Each drop reports its height, its free-fall
  time (from rest over the mass function: ½M(q)q′² is gravity's work from
  the top, and the time is ∫dq/q′; √(2h·M/|Q|) when M and Q are constant,
  and read at the top alone it timed the woodcutter's axe, a lever carried
  through a loop that stands nearest upright there, at 155 ms where it
  falls in about 106), the dwell the cam holds the landing level for (within
  ten table tolerances) and `drop_rpm`, the speed it just lands in time; at
  `speed_rpm`, the cam's turn while it falls and whether it `lands`. A
  step met from below `jams`, and the follower then does not hold.
  Friction in the guide is not modelled, so `liftoff_rpm` is an upper
  bound.

A `follower` requirement holds one of these numbers
([../requirements/README.md](../requirements/README.md#follower)).

### Contact forces

With `speed_rpm`, the check also says what each contact carries, so a
study of the shaft or the crank reads its loads instead of estimating them.
At each sample clear of a drop by the derivatives' step (the same exact
touches 0.02 rad either side as the liftoff, at the sample's angle), the
force the cam must put on the follower along b is

F = (M q″ + ½ M′ q′²) ω² − Q

(N, or N·m for a turning follower: `force_along_follower_n`|`_n_m`), with
ω the cam's speed and q′, q″ per radian of cam. The normal force at the
contact, `contact_force_n`, is F carried onto the contact normal: F /
(lever · n·m̂), m̂ where the follower's contact point moves with +b and the
lever 1 for a slide, the contact's distance from the pivot for a turn —
so 1/cos of the pressure angle on a slide. Negative is a pull the contact
cannot give: above `liftoff_rpm` the follower leaves there. The shaft's
torque, `cam_torque_n_mm`, is the moment of the follower's push on the cam
(−N n̂ at the contact) about the cam's axis, in the sense the cam turns;
`driver_torque_n_mm` is the same at the study's driver (divided by the
driver-to-cam ratio). The force is given at the contact in world
coordinates at that sample (`contact_mm`, `force_on_cam_n`) and in the cam
part's own frame (`in_cam_part`), which a part study of the cam or its
shaft loads directly. Per relation `forces` names the worst samples
(`max_contact_force_n`, `max_driver_torque_n_mm`, each {value, sample,
cam_deg}), and the reply's `driver_torque` sums every relation's at each
sample they all have one: what the hand on the crank feels, and its `max`.
Without a speed there is no force (`forces.checked: false`).

The same derivatives are read the other way by a
[reaction case at a driver speed](README.md#inertia-at-a-driver-speed):
there each part's acceleration comes from the neighbouring samples of the
stored run, and a contact relation carries the follower's inertia as it
carries any load. On a cam and follower at 60 rpm pushed on by 1 g, the
relation's reaction along the slide is this F at every sample
(`tests/test_follower_check.cpp`, "a reaction case at speed reads the
contact force check_followers does").

Not modelled: friction (in the guide and at the contact), the follower's
landing after a drop (an impact), and the cam's own inertia. Test:
`tests/test_follower_check.cpp`, "the contact force holds the follower's
statics": on the cycloidal lobe at 120 rpm the force along the slide peaks
at m·2πh/β²·ω² + mg on the rise and on the fall, the torque matches F·dq/da
read from the solved samples (virtual work), the dwell carries the weight
and no torque, a turn puts in no net work, and above the liftoff the force
goes negative; `tests/follower_check_smoke.py` holds the RPC to the same
statics in world coordinates.

Code: `src/core/ContactFollower.{h,cpp}`; tests
`tests/test_contact_relation.cpp` (an eccentric under a flat face, a roller
and a rocker's roller against their closed forms at 1000 random angles
between the table's nodes; the pressure angle; an edit rebuilding one
table; each refusal), `tests/test_follower_check.cpp` (a CamProfile cut for
a roller giving back its motion; liftoff against √(gβ²/(2πh)); a 10 mm
drop's 45 ms; over-centre; a rim the middle cut misses),
`tests/contact_relation_smoke.py` and `tests/follower_check_smoke.py`.

## Freewheel

A one-way clutch, rotation to rotation:

    b = ratio · a + phase + lead

`lead` is the only state — how far b has run ahead of a's drive line, in b's
unit — and it only grows in the `drives` direction (`positive` or `negative`,
required: a default would be a plausible wrong answer). Its position depends
on history, and `lead` is all of that history, saved with the document and
undone with the pose.

- **From a:** if the drive line is at or ahead of b in the drive direction, b
  follows (engaged). Behind, the clutch **slips**: b stays, and is left
  *unsettled* so another relation may move it.
- **From b:** forward, b overruns and a stays (unsettled). Backward, the
  clutch engages and drags a back — a bicycle's pedals turning with a wheel
  spun backwards — **unless** a is reachable from b through the other
  relations. There dragging would feed itself (turning one path back turns
  the other forward, which pushes the output further), so the clutch holds.
- **After the walk,** each freewheel is reconciled from where its two ends
  actually finished: output ahead of the line is slip, and `lead` takes it
  up; output *behind* the line is two drivers disagreeing, reported as
  `not satisfied`. Reconciling after the walk rather than in it is what lets
  two freewheels drive one output — a **reverser**: whichever way the input
  turns, one clutch drives and the other slips and absorbs the difference,
  order-independently (`test_assembly_relations.cpp`, "Two freewheels drive
  one output").
- **Idempotent:** after a pass the equation holds exactly (with a slack of
  1e-6 of its magnitude, so rounding and a loop's closing tolerance do not
  grow `lead`), so the many solves per action — `set_mate` then solve, every
  drag frame, load, tab switch — change nothing.
- **Created where it stands:** `lead` starts as the current gap between the
  two parts unless given, so adding a clutch moves nothing. `set_relation
  {lead}` puts the history back and moves b onto the drive line at that lead.
- **Teeth:** with `teeth`, it re-engages only where teeth meet — the drive
  line stands at the notch at or behind `lead`, so the input travels up to a
  pitch before driving again (a ratchet's dead band). `ride_mate`,
  `ride_dof`, `ride_mm | ride_deg` name what riding over the teeth lifts: the
  whole amount off a notch, nothing seated in one (solid dogs cannot stand part
  way over each other), added after the walk on top of whatever else drives
  that DOF, and allowed for by the residual check.
- **Not inside a loop:** a clutch that may slip is an inequality and the loop
  solve holds only equations. A freewheel is left out of the loop rows; if the
  loop moves one of its mates, it reports `a freewheel cannot be inside a mate
  loop`.

## Click

A pawl: ONE mate's rotation (a = b) that may travel only the way it `drives`.
`lead` is its mark, starting where the wheel stands. Moved the way it lets go,
the mark follows; moved against it, the DOF goes back to the mark and whatever
drove it is left disagreeing, which that relation's own residual check
reports. What rides over the teeth the click holds is a cam, which follows
their shape. Like a freewheel, it is left out of loop rows.

## Intermittent

A carry: per turn of `a` (or per `period_deg`), `b` advances ONE step
during a window of a's rotation and stands still the rest of the turn —
an odometer's carry, a Geneva's index, a film advance. Every other kind is
continuous, and a cam's table returns to where it started each turn, so
none of them can count.

    x = (a − start) / period,  n = ⌊x⌋,  u = (x − n) · period
    b = phase + step · (n + s(u / duration))   while u < duration
    b = phase + step · (n + 1)                 for the rest of the period

It is a pure function of a, with no history: the count is a's whole
turns, so a wheel turned back runs it back through zero, and a pose a
thousand turns on costs what one at zero does (`IntermittentValue` in
`src/core/Occurrence.cpp`). `s`, the window's progress from 0 to 1, is the
motion law:

- `uniform` — linear, a gear-driven step (a two-tooth carry):
  `{start_deg, step_deg | step_mm, duration_deg, period_deg?}`. The step
  is signed and in the follower's unit, and the wrong one is refused, as a
  cam's rise is; `period_deg` defaults to one turn.
- `geneva` — an external Geneva of `slots` N ≥ 3, exactly. The pin, at
  R = C·sin(π/N) from the driver's axis (C the distance between the axes),
  enters a slot radially and leaves it radially; with α the driver's angle
  from the line of centres the wheel's slot stands at
  β = atan2(R sin α, C − R cos α), so s = (β + π/N) / (2π/N). The window
  is 180 − 360/N degrees and the step −360/N (an external Geneva
  counter-rotates, as a gear pair does), once a turn; all three follow from
  `slots`, and giving one of them as well is refused. Being the geometry,
  a motion study's clash check on a real Geneva checks the shapes, not a
  guess at their motion (`tests/test_assembly_relations.cpp`, "A Geneva's
  law is the pin in its slot").
- `table` — any law a follower keeps to its driver's face by, given as
  points: `{table: [[driver, step], ...]}` beside a uniform step's keys,
  both fractions (of the window and of the step), s linear between them.
  It runs from `[0, 0]` to `[1, 1]`, the driver's fractions rising and the
  step's never falling; a table that is not that is refused, naming the
  point, and so is a `table` under another motion. An escape wheel turned
  by a pallet's impulse face is one: [generators/clock](../../generators/clock/README.md)
  derives the table from the face it follows.

`start_deg`, where a's window opens, is required for all three: the timing is
the whole of a carry, and no default would be the right one. `phase`
defaults to where b stands, so adding a carry moves nothing. A cylindrical
b names `dof_b`; a Geneva's b turns.

**Forward only.** A locked wheel says nothing about where its driver
stands, so, like a cam, an intermittent relation is never inverted: b
driven on its own leaves a where it is, and the relation reports `not
satisfied` — which is what a lock holding is. Turned that way in a motion
study, the parts that lock it clash, which is how
[generators/counter](../../generators/counter/README.md#what-is-checked-every-run)
checks its locks.
In a mate loop it is a residual row, dofB − value(dofA).

## Worm

A worm drives its wheel on crossed axes, `a` the worm's revolute and `b` the
wheel's: `add_relation {type: "worm", a, b, starts, teeth, hand: right|left}`.
A `ratio` is refused, and so is a pair whose axes are parallel or meet.

The size of the ratio is starts/teeth. Its **sign** is what a gear relation
cannot give. A right-hand worm turned +φ about its axis u screws its thread
back along u and carries the wheel's tooth with it. The wheel, on axis w,
therefore turns −φ·z1/z2 when the worm sits on the side c (from the wheel's
axis to the worm's) where (u × w)·c > 0, and the other way on the other side.
A left hand reverses it again.

A mate's DOF turns its B side about its A frame's Z. So a gear that is its
mate's A side (the carrier on B) turns the other way about that axis. The
carrier is taken as the occurrence the two mates share, else the fixed one,
else the A side.

`gear`'s fixed −za/zb is right for one of the ways a pair can be put
together. The pan/tilt head proved it wrong for the rest: the worm meshing
test with the sign reversed clashes within a quarter turn. That is why this
is a kind of its own (`worm::RelationRatio` in `src/core/WormGear.cpp`).

The ratio is derived once, when the relation is made, from the mates' frames
as they stand. Moving a mate's frame afterwards does not re-derive it. Once
made, it is an ordinary equality relation, propagated in a tree and a row in
a loop. Proved on real geometry in `tests/test_worm.cpp`: a motion study
turns the worm 1¼ turns, checks every sample exactly, and finds no clash,
right- and left-handed. Self-locking is reported by the features
([../modeling/worm-gears.md](../modeling/worm-gears.md#self-locking)), not
simulated.

## Surface

- `add_relation {type, a, b, …}` — kind-specific parameters as above;
  returns the relation, its `error` if the first solve found one, and any
  `warnings`.
- `set_relation {id, ratio?, phase?, name?, lead?, start_deg?, toward?,
  cam_body?, follower_body?}` — `toward` and the bodies only for a contact
  relation, which refuses a ratio and a phase; a sum takes only `phase`
  and `name`, a table_2d only `name`;
  `start_deg` only for an intermittent relation, which refuses a ratio;
  `lead` only for a
  freewheel or click; `ratio` refused on a thread-backed screw (edit the
  thread) and on a gear or chain made from teeth, which takes `teeth_a`,
  `teeth_b` (and a gear `internal`); an epicyclic takes `teeth_sun`,
  `teeth_ring`, a planet `teeth_planet`, `teeth_sun`, and every relation over
  several mates `constant` instead of a phase.
- `remove_relation {id}`, `list_relations`.
- `set_mate` and a drag within a mate propagate from the mate they changed.
- The occurrence panel lists, edits and makes them ([In the app](#in-the-app));
  a freewheel's `lead` is read-only there. The SDK has
  `Asm.gear(…, internal=)/epicyclic/linear_n/chain/rack/screw/cam/contact/freewheel/click/worm/intermittent/sum/table_2d`.
- Stored in the assembly's `relations/` directory, one file per relation
  ([../versioning/format.md](../versioning/format.md)).

`generators/gear_train.py` is the worked example: three gears on a carrier
coupled by two gear relations derived from their tooth counts (the idler
phased by half a pitch so the teeth interleave), and a toothless bar on a
slider coupled to the wheel by a rack relation; turning the pinion through a
pitch, the interference check says whether the teeth ever clash.
