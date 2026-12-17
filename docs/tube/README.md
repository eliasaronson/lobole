# Tube frames

A tube frame is a part of many bodies, one per MEMBER: a length of round tube
that is cut, bent, labelled and welded on its own. The app models the members,
the joints between them, the shop they are bent in, and the order that leaves
the building — a cut list, a bend schedule and one STEP per member.
`generators/chassis/` is the full-scale user of all of it.

## Members and their paths

A member is a body made by a `Pipe` whose path is a `Curve3D` of kind
`bent_path`. A bent path is a tube as a bender is programmed with it: `points`
are the CORNERS of the centreline in order, and `radius` (+`_expr`) is the
former it is bent round, measured to the centreline. It builds line–arc–line,
so every bend's angle, former, the free straight before it and the roll
between bends can be read back. A spline fitted through sampled arc points
cannot do that: it bows between points on the straights and has no radius
anything can read (`src/core/features/CurveFeature.h`, `Curve3DKind::BentPath`).

A path that cannot be bent — a straight shorter than the bends at its ends
need, a corner that doubles back — is refused by `add_feature` with that one
reason, naming the points (and, when a corner turns back past a right
angle, which one and by how much), and nothing is committed, so the `Pipe` a script adds next never runs
on it. A path that breaks later (an edit) still regenerates broken, and the
pipe on it names it ("pipe path '…' failed to build") rather than calling it
the wrong kind of path.

Points on a line between two corners are no corner: the straight runs
through them, and its length is the whole line's (the turn is read by
`atan2`, so a computed point's rounding is not a bend of 1e-8 rad that no
arc can be made of). A `Pipe` whose path bends tighter than the tube's
outer radius is refused naming where ("the path bends on a 5 mm radius at
(...), tighter than the tube's 15 mm outer radius"): the sweep would fold
the bend's inside through itself, and could still answer a solid. The
Pipe tool's default diameter (a tenth of the path's length) is therefore
no wider than the path's tightest bend, read off its polyline, so a helix
of radius 2 takes a 2 mm tube rather than a 5 mm one the Pipe refuses. A sweep
that fails otherwise says why where it can: a sharp corner, a path that
doubles back, a cusp (`PipeSpineProblem`).

The metal turns SHORT of each corner — on a 152.4 mm former round a right
angle, by R(√2−1) ≈ 63 mm — so anything asking "where does this member run"
must use the evaluated curve, not the corners. `curve_points {curve,
deflection_mm}` returns that polyline with the arc length of each point.

Every member stays its own body and nothing is unioned. Each member's `Pipe`
carries its own `outer_diameter` and `wall_thickness`, because a frame is
several sizes at once.

## Tube rules

`set_tube_rules` declares the SHOP a part is bent in; `get_tube_rules` reads
it back with every derived value resolved (`Document::Tube()`, serialized as
the document's `tube` key):

| field | meaning | unset |
|---|---|---|
| `material` | a CADMaterials slug; required | — |
| `former_radii_mm` | the die set: centreline radii the bender owns | any radius |
| `min_straight_mm` | straight a clamp needs between bends | 2 × that member's OD |
| `tail_length_mm` | straight gripped past the last bend | 1.5 × that member's OD |
| `max_thinning` | fraction of the wall the outside of a bend may lose | 0.25 |

There is deliberately no SIZE. A sheet part is cut from one blank, so sheet
metal's rules carry the gauge; a tube frame is several sizes by design (a
Formula Student chassis is 25.4 × 2.4 in its hoops and 19.05 in its tertiary
members), so each member's Pipe carries its stock and every check judges a
member against its own. The rules drive no geometry: setting them rebuilds
nothing and changes only what `check_tube` may say. `tube::Validate` refuses
an unknown material, a negative straight or tail, a thinning limit outside
(0, 1) and a former under what the stock takes, at the RPC and at load.

### Rules that are expressions

Every number of the rules -- each former radius, `min_straight`,
`tail_length`, `max_thinning` -- may be an expression of the part's
variables
([variables](../variables/README.md#numbers-that-are-expressions)).
`set_tube_rules` takes `min_straight_mm_expr`, `tail_length_mm_expr`,
`max_thinning_expr` and `former_radii_mm_expr` (one text per radius, `""`
where `former_radii_mm`'s own number stands), evaluated as the call arrives
and refused naming the key when they do not; a number alone unbinds.
`get_tube_rules` answers `former_radii_mm_expr`, `min_straight_expr`,
`tail_length_expr` and `max_thinning_expr`. A variable change re-evaluates
them; a value `tube::Validate` refuses keeps the last good ones and is
reported as `{owner: "tube rules", error}` in the regen's `owners`.

The stock table (`tube::SizeTable`) carries `steel`,
`steel_4130_normalized` (the chromoly a space frame, a wishbone or a
steering column is drawn from), `stainless_steel`, `aluminum_6061_t6` and
`titanium`, each size designated `ODxwall` ("25.4x2.4") the way
round tube is ordered. `LookupSize` refuses an unstocked size naming the
nearest ones; it never rounds to a neighbour.

The minimum former is set by D/t, not D — a thin wall folds on the inside of
the bend where a thick one bends. `tube::MinBendRadius` takes 2, 3 or 4 × OD
for D/t < 15, 15–30 and ≥ 30, times a material factor (steel and 4130 1, aluminium
1.15, stainless 1.2, titanium 1.5), and every bend carries where its limit
came from ("table:steel D/t<15"). The outer wall after a bend is
t·R/(R + D/2) (`WallAfterBend`, `WallThinning`).

## Cope and mitre

```
Cope {member_id, against: [ids], mitre: [ids], gap?: mm (+gap_expr)}
```

One `Cope` per member handles all of its joints. It cuts the member with each
neighbour and leaves every neighbour standing. A Boolean cannot do this: it
consumes its operands, so coping with one needs a throwaway copy of the
neighbour per joint, and every throwaway is a tube in the cut list that
nobody ordered.

- `against` — neighbours whose SIDE the member lands on: a fishmouth, cut with
  the neighbour's OUTER solid, so a hollow neighbour cuts as though it were
  solid.
- `mitre` — neighbours the member meets END TO END, where there is no round
  side to cut into: both tubes are cut on the plane through the joint that
  bisects them, so two tubes at 90° are each cut at 45°. The joint is the
  closest approach of the two centrelines. Both members must be on bent
  paths; two that share no node, or run in line, are refused.
- `gap` opens either cut for the weld root: a cope on the radius, a mitre by
  moving the plane back along the member. A gap against a neighbour that is
  not a tube is refused, and so is one that makes the cutter reach itself:
  the neighbour's own path clears its diameter (a Pipe that does not is
  refused), but grown by the gap the cutter can run through itself where
  the path comes back near itself, and the refusal names where and the gap
  that would clear.

Which cut a joint wants is TOPOLOGY the caller holds, not geometry the
feature reads. A plane through the very end of a tube only shaves a wedge off
it, so an end that will be mitred must be swept LONG — about a diameter past
its node — and once it is, a corner and a tee look alike. Only mitred ends are
drawn long: a cope's saddle reaches only to the node, so an overrun on a
coped end would stand proud of the frame.

A cope that lands on the neighbour's BEND is refused before it cuts: a
bend is a torus, thinned by bending, with no straight to fit against, so move
the joint clear (the message names where the bend ends). A cut that changes
nothing is refused too, and says which of two things it is: the two members
do not reach each other, or the cut is TANGENT, which is what every
equal-diameter joint drawn exactly to its node is, and a boolean hands back
what it was given. A `gap` of 0.05 mm makes the surfaces cross. A mitre that
removes nothing because an earlier cut at the same end already took that
material is accepted, and so is a cope that removes nothing from the member
as it now is but would have cut the UNCUT member: at a crowded node the cap
is cut first and can take a later neighbour's whole overlap
([nodes](#nodes-and-the-through-member)). A cope that never reached its
neighbour is still refused.

An overlap between two members is the weld: body-scope `contact_report`
counts it as a connecting clash, so never assert `clashes == []` at body
scope on a welded frame.

## Nodes and the through member

A NODE is where member ends meet. What it is decides every cut at it, and
the frame has to be drawn so that each node is one of three things:

- **A tee, or any number of ends round one through tube.** An end landing on
  the side of a member that runs on past the node is coped `against` it.
  Two ends landing on opposite sides of that tube are each coped to it and
  do not meet each other.
- **A corner of two.** Two ends meeting with nothing running through are a
  `mitre`: one plane, bisecting them, each swept a diameter long so the
  plane has metal to cut.
- **Three or more ends: one runs THROUGH.** A mitre is a plane between two
  tubes; with more ends there is a plane per pair, and the part of a
  cross-section no plane reaches stands past the node as a fin (the FS EV
  frame's rear top corner, six ends, left one 9 mm proud). So one member
  runs through — bent through the corner, or CAPPED: drawn past the node by
  the largest radius ending there, so its end face is flush with their
  outsides — and every other end is coped to it, and to an earlier end it
  still meets outside it (deepest overlap first).

```
upright: points [(0,0,0), (0,0,300)], swept to (0,0,312.7)   capped at the top
rail:    points [(-500,0,300), (0,0,300)]   Cope {against: [upright]}
cross:   points [(0,-400,300), (0,0,300)]   Cope {against: [upright, rail]}
```

`generators/chassis/chassis_frame.py` builds frames this way: `Frame.add(...,
through=(first, last))` caps a member's end, and a node of three or more ends
with nothing through is REFUSED before anything is built, naming the node,
its members and the fix. `Frame(d, crowded="cap")` caps the member tacked
first at each such node; `allow_mitre(point)` and `crowded="mitre"` build
the mitres anyway, for a caller who means it. `check_frame` asks the same
of a built part ([Checks](#checks)). `Frame.build` sends the whole frame —
paths, pipes, copes — as one [`batch`](../scripting/rpc.md#batch), so the
part regenerates once.

## The cut list and the bend schedule

`tube::Members` (`src/core/tube/CutList.cpp`) is the one derivation the
schedule, the CSVs, the member STEPs and `check_tube` all read, so they cannot
disagree about what a member is:

- It walks the BODIES and finds each one's path by provenance (a Cope leaves
  the member's Pipe in place; a Pattern names its source), and where that
  path is for a copy ([where a copy runs](#where-a-copy-runs)). A body that
  exists is a member, including one a mirror or pattern made; a curve whose
  tube was consumed is not.
- The cut length is MEASURED, not derived: every vertex of the body, with its
  edges sampled by deflection, is projected onto the path and the span of arc
  length it occupies is the metal (`MetalAlongPath`). A coped end is 8–9 mm
  shorter than the node-to-node centreline on a Ø19 brace into a Ø25.4 run,
  which is why `path_length_mm` and `cut_length_mm` are reported apart.
- Identical pieces — same stock, same bends, cut lengths within
  `kSameLength` (0.1 mm, finer than a saw and coarser than a boolean's
  residue) — collapse into one row with a `quantity`, reporting the LONGEST of
  the group so cutting to it can only leave a member long.

`tube_schedule {curve?}` answers with those rows: per member the quantity,
bodies, cut and path lengths, `coped_off_mm`, stock, and per bend the angle,
former, straight before and roll. A bend is `tight` against the declared
material and wall; with no rules it falls back to R < 1.5 × D and says so in
`tight_rule`.

### Where a copy runs

`tube::MemberBodies` (`src/core/tube/MemberBodies.{h,cpp}`) is the one walk
from a body to the path its metal is on; the cut list and a
[beam study](../simulation/README.md#beam-studies) both read it. The history
says which placements of a Pipe a body can hold. Where more than one fits in
the body's box, the metal says which: the tube's wall has to be there at
stations along the middle of the placed path (half a second on a coped tube,
so the answers are kept per shape).

| the body | its path |
| --- | --- |
| a Pipe's own, coped or mitred | the Pipe's |
| a mirror's copy | the Pipe's reflected, its bends turning the other way |
| a linear or circular pattern's instance | the Pipe's moved |
| a pattern of a pattern, a mirror of one | each placement after the last |
| a half tube fused in line with its reflection | both halves as ONE tube |
| a tube lying across the mirror plane | the Pipe's, once |
| copies fused where their ends meet at an angle | one length each |

A ghost (a Derived reference) is not a member. These are refused by a beam
study, naming the body and the feature, because the part does not say where
the tube runs or the members would not join at their ends:

- a piece a Split cut off,
- two Pipes in one solid (a Boolean union, a Pipe that adds to a body),
- copies fused where they cross or lie side by side,
- a body whose metal is along none of its Pipe's placements,
- a tube a Derived copied from another part, or one inside a Template.

`check_frame` reads the Pipes, not the bodies, and says nothing of copies.

## Checks

A part declared made by `tube` ([part sources](../assemblies/README.md#part-sources))
passes `check_sources` when every body is a member of this cut list.

`check_tube` — every member against its own stock and the declared bender.
Kinds: `size_not_stocked`, `bend_below_minimum_radius`,
`radius_not_in_die_set` (naming the dies owned), `straight_below_clamp_minimum`,
`tail_below_gripper_minimum`, `wall_thinning_over_limit`. `not_checked` names
ovality and springback, which belong to the tooling and the machine. Refused
on a part with no tube rules.

`check_frame` — is the frame a truss, and can its nodes be built, on the
member graph rather than the geometry (`src/core/tube/Frame.cpp`). Each
member carries its design path, its centreline clipped to where its metal
is (members are swept long), and the joints its part's Copes cut on it;
loose ends, bays and the nodes are read on [the joint
graph](#the-joint-graph) (a node is a cluster of joints; the members that
end there are the ends its joints join), the metal checks
(`joint_on_a_bend`, `metal_past_node`) on the clipped centrelines. Kinds:
`member_end_unattached`, `joint_on_a_bend`, `bay_not_triangulated` (a
four-member loop with no diagonal, flat to 5% of its own diagonal, remembered
by its four corners; past twelve, the rest are counted in `not_checked`),
and the [node](#nodes-and-the-through-member) kinds:
`node_without_through_member` (three or more ends meet, no member runs on
past the node and none has every other end coped to it; the message names
them and says to run one through and cope the others to it),
`mitre_at_crowded_node` (at a node that does have one, a member mitred to
two or more of the others at one end) and `metal_past_node` (a coped end
whose axis runs into its neighbour and out the far side: a cope cuts only to
the node, so that metal stands proud; `actual` is how far, in mm).
`not_checked` also names stiffness (a [beam study](../simulation/README.md#beam-studies)'s question) and panels (a
floor or firewall braces a bay as surely as a diagonal, and nothing here can
see one), so an empty `violations` is not a claim that the frame is stiff.

Both return `{violations[]{kind, message, member, bend, actual, required},
members_checked, bends_checked, not_checked}`.

### The joint graph

Where members meet, found on their DESIGN paths, not their metal
(`tube::FindJoints`): a member coped onto a neighbour at a shallow angle
stops far short of its node in metal (43 mm at 33 degrees), and a graph
found from the metal left that diagonal hanging and its bay a mechanism.
The Copes state the topology. For each neighbour a Cope names, the joint is
the closest approach of the member's end stretch (two ODs plus the
neighbour's, never past the middle) to the neighbour's path, or for a
`mitre` to the neighbour's end stretch; an end joins where the axes come
within the two radii, or, where neither end does, the closer within the two
diameters (an eccentric joint). A neighbour's joint landing at a member's
own end joins that end too (a corner). An end no Cope names joins the
nearest path within one OD of it, end to PATH; otherwise it is unattached.
Each joint records the arc length along both paths, the two points and how
far they miss (`eccentricity`), and each member the span between its end
joints (a mitred end drawn long carries nothing past its node). A beam
study is built on the same graph.

## Exports

- `export_cut_list {path, stock_length_mm?, kerf_mm?}` — CSV
  `member,quantity,material,size,cut_length_mm,bends,bodies`, columns following
  `export_bom`'s where they overlap. With a stock length it also packs the
  pieces first-fit decreasing, PER SIZE (a 19.05 member is not cut from a
  25.4 stick), taking the kerf between pieces, and reports the sticks and
  offcuts. There is no default stock length — it is a supplier's fact — and a
  member longer than the stock is refused.
- `export_bend_schedule {path}` — CSV, one row per BEND:
  `member,bend,distance_mm,angle_deg,roll_deg,former_radius_mm`, the order a
  bender is programmed in.
- `export_members {dir, overwrite?}` — one STEP per member, named for it and
  holding one product of the same name, ends already coped and mitred. It
  refuses to overwrite an existing file unless told to, and refuses two
  members with one name.

## Code

`src/core/tube/` — `Rules.{h,cpp}` (stock, rules, bend arithmetic), `Check`
(check_tube), `CutList` (members, measured cut length, stick packing),
`MemberBodies` (where each body's tube runs), `Frame` (the joint graph and
check_frame). `src/core/features/CopeFeature.{h,cpp}`,
`PipeFeature`, `CurveFeature`. RPCs in `src/remote/RemoteTube.cpp`
(`set_tube_rules`, `get_tube_rules`, `check_tube`, `check_frame`,
`export_cut_list`, `export_bend_schedule`, `export_members`) and
`src/remote/RemoteMeasure.cpp` (`tube_schedule`, `curve_points`).

GUI: the 3D Curve and Pipe toolbar tools make members. There is no GUI for
`Cope` or the tube rules; both are reached through `add_feature` and the RPCs.

## Tests

`tests/test_tube.cpp` (stock table, D/t rule, thinning, derived rules, die
set, validation, every `check_tube` kind), `tests/test_cope.cpp` (neighbour
survives, hollow neighbour cuts as solid, a cope that meets nothing, a gap on
a non-tube, a gap that makes the cutter cross itself, a cope onto a bend, mitres and their angles, a cope whose overlap
an earlier cut took), `tests/test_frame.cpp`
(every `check_frame` kind, a capped corner reported clean, a shallow coped
diagonal triangulating its bay), `tests/test_beam_copies.cpp` (mirrored and
patterned frames against the same frames drawn whole, and every refusal), `tests/test_curve3d.cpp` (bent path), and the
tube section of `tests/headless_smoke.py` (schedule, cope, CSVs, member
STEPs, `curve_points`).

## Not built

- A weld is not a model object; a Cope saying two members meet is where one
  would hang.
- A frame's stiffness is a [beam study](../simulation/README.md#beam-studies),
  which models a bend as straight elements of the tube's own section: the
  bent tube's extra flexibility and its thinned wall are not modelled.
- The exact contact sweep over a whole frame takes minutes; the chassis
  generator makes it opt-in (`--contact`).
- Ovality and springback are not modelled; a tube is not marked with its name
  (a flat blank's DXF can be, see `export_dxf {mark}`).
