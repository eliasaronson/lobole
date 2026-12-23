# Routing

A route is a hose, a cable or a hard line run between parts of an
assembly. It is an object of the assembly, like a mate: its ends and clips
are Frames on parts, reached through occurrences, and it is solved after
the mates, so it follows them. Its output is an ordinary solid in an
ordinary part, so the BOM, mass, clash, drawings, renders and exports read
it with no change.

Three kinds are built: **rigid** (a brake line, a fuel line, a bent tube,
bent line-arc-line on its former), and **hose** and **cable**, the smooth
run that bends least between its nodes, taut, with slack or at a fixed cut
length. A hose or cable may [branch](#branching), and a cable may carry
[wires](#wires-and-bundles): a loom, sized, bent and weighed by its wires,
each wire cut to its path. A route's checks run where its parts stand or
[over a motion study](#over-a-motion), with its
[clearance](#clearance) to what is around it. A run is made, clipped,
moved and edited [in the GUI](#in-the-gui) by dragging, and a loom is
drawn [flat on a sheet](#the-harness-drawing) with its wire table.

## The route

`Route` (`src/core/Occurrence.h`) sits in `AssemblyDocument` beside `Mate`,
in the same id space, and assembly undo snapshots it with
everything else. It holds:

- `kind`: `rigid`, `hose` or `cable`. Anything else is refused naming the
  three.
- `nodes`, in order along the run (or, with `segments`, in any order).
  Each has an id within the route and an optional name, and is one of:
  - a **stop**: a `Connector` whose anchor is a `Frame` of a part
    (`{occurrence, frame, inner_path?}`), the same struct a mate uses, so
    it reaches into sub-assemblies. The run passes through the frame's
    origin along its Z. At an end it is a **port**: the run leaves along
    +Z. In the middle it is a **clip**: a hard line is checked to sit on a
    straight through it; a hose or cable passes through it along its Z, in
    the sense that turns least. On a flexible route a stop may carry
    `swivel_deg` (half-angle of the cone about the frame's Z within which
    the solve may turn its direction, choosing clearance first and tightest
    bend radius second; up to 180 degrees with `about` `"x"` or `"y"` in the
    frame's plane).
  - a **via point**: `{occurrence, point_mm, inner_path?}`, a point in that
    part's coordinates with no direction, riding with the occurrence. On a
    placement of the opposite hand the point is reflected with the part
    ([mirrored occurrences](README.md#mirrored-occurrences)). A hard line's
    corners are via points; a hose passes through one smoothly. With
    `radius_mm` it is [soft](#soft-via-points): the run passes within that
    of the point, where it bends least.
- its section: `type`, a [library entry](#route-types), or a section stated
  in full (`od_mm`, `wall_mm`, `min_bend_radius_mm` or `min_bend_ratio`,
  `former_radius_mm?`, `kg_per_m?`, `material?`). Not both, not neither, and
  a stated section without its minimum bend is refused: nothing assumes how
  tight a run may bend.
- a hose's or cable's length: `slack_pct` (that much longer than taut) or
  `fixed_length_mm` (a cut length that stays when its ends move); neither
  is taut. Optional `spans` (`[{from, to, slack_pct? | length_mm?}]`,
  consecutive stops only within one branch) pins or gives slack to
  chosen spans while the rest share the route's slack or remaining fixed
  length. A rigid line takes none of these: its bends make its length.
- `max_unsupported_mm`, optional: the [clip_spacing](#checks) check's limit.
- `clearance_mm`, optional: the gap its tube keeps to every other body.
  The solve keeps it -- a hose or cable that comes nearer a body is built
  clear of it, or its `clearance` check fails naming the body -- and
  `route_report` measures it the same way ([clearance](#clearance)); and
  to the routes solved before it.
- `priority` (a whole number, 0 unset) and `bundled_with` [route ids]:
  which routes it yields to and which it may touch
  ([routes keep clear of each other](#routes-keep-clear-of-each-other)).
- `segments`, optional: pairs of node ids, the route's [tree](#branching).
  None: the nodes in order are a chain.
- a cable's `wires`, `sleeve` and `fill` ([wires](#wires-and-bundles)).
- `partId` and `occurrenceId`: the [part it writes](#the-route-part) and its
  placement.
- transient, never saved: `error`, the last solve, its key and the save
  stamp its part was left at.

## Route points

Any `Frame` can be a stop. What a route also wants to know about it goes in
one optional block on the Frame (`src/core/features/FrameFeature.h`):

```
route: { bore_mm, stub_mm?, internal_mm?, panel_hole_mm? }
```

| field | meaning |
|---|---|
| `bore_mm` | the hole the run passes through: a clip's bore, a gland's seal; at a hose's end on a barb, the bore of the clamp's band it is clamped in (the hose's outside passes inside it) |
| `stub_mm` | the straight the run keeps out of the frame before it may bend. Unset: 1.5 x the run's diameter |
| `internal_mm` | the length inside a connector, added to the cut length of each wire ending there |
| `panel_hole_mm` | a grommet's: the hole in a panel it is fitted in ([the grommet](#allowance-and-the-grommet)); wider than `bore_mm` |

A Frame without the block can still be a stop: its fit is reported
`unchecked`, not passed. A DatumPlane or DatumAxis cannot: the run needs a
Z it means. A stop on a bought clip is a Frame added on its imported bore
(`from_element` on the cylinder), as a mate on an imported face is. A
fitting drawn as a [feature template](../modeling/templates.md) -- a barb on
a port face -- brings its own: the stop names the Frame the instance
publishes, `frame: {instance, name}`
([published frames](../modeling/templates.md#published-frames)).

## Route types

A run's section comes from a catalogue entry chosen before routing, as in
every commercial router, beside the material library: `src/core/Route.h`.
An entry has `kind`, `od_mm`, `wall_mm` (none on a cable),
`min_bend_radius_mm` (to the centreline) or `min_bend_ratio` (times the
diameter), `kg_per_m?`, `former_radius_mm?` (rigid only), `material?`,
`colour?` and `source`, the datasheet in words.

Besides the runs it holds what a loom is made of: a **wire** (`kind:
wire`: `od_mm` insulated, `gauge_mm2`, `kg_per_m`, a bend of its own
optional, since the bundle's governs) and a **sleeve** (`kind: sleeve`:
`wall_mm`, `min_bend_ratio` of the bundle it covers, and `kg_per_m` at the
size `od_mm` it was weighed at: a thin wall's mass follows its
circumference). A run's `type` naming a wire or a sleeve is refused, and so
is a wire's naming anything but a wire.

The built-in entries, each with its source; `verified` says whether its
numbers were read off that sheet:

| name | kind | od x wall, mm | min bend, mm | source |
|---|---|---|---|---|
| `brake_tube_4_75_cunifer` | rigid | 4.75 x 0.7 | 14.25 (3 x OD), former the same | ISO 4038 brake pipe; the copper-nickel data sheet's 3 x diameter rule (quoted, not read: `verified: false`); kg/m the section's at 8.9 g/cm3 |
| `brake_hose_3_ptfe` | hose | 7.2 x 2.0 | 50.8 (2 in) | Goodridge 600 series -3; bore and mass the size's nominal values (`verified: false`) |
| `silicone_hose_9_5mm`, `_12_7mm`, `_19mm`, `_25mm` | hose | bore + 8 x 4 | the sheet's inside radius + OD/2 | Samco Sport's minimum inside bend radius sheet, SHL standard hose (`verified: true`); the 4 mm wall is the class's |
| `flry_b_0_35`, `_0_5`, `_0_75`, `_1_0`, `_1_5`, `_2_5`, `_4_0` | wire | 1.4, 1.6, 1.9, 2.1, 2.4, 3.0, 3.7 | none (the sheet states none) | Caledonian Cables' FLRY-B table (ISO 6722 class B): overall diameter and approximate kg/km, 5-42 (`verified: true`) |
| `dr25_tw_sleeve` | sleeve | wall 1.09 (weighed at 15) | 6 x the bundle | TE (Raychem) DR-25-TW-1-1/4-0 datasheet's recovered wall; its kg/m at an estimated 1.3 g/cm3 and the 6 x bundle bend are not off a TE sheet (`verified: false`) |

A project adds its own with `add_route_type`, with `verified: true` when
its numbers were read off the datasheet its `source` names (refused
without a source); they are saved in
`project.json` under `route_types`, undone like a variable, and a project
that has any is saved in the container form. A project entry is refused
without its minimum bend, under a built-in name, or under a name it already
has unless `replace: true`. A route naming a type the library does not have
is refused naming the nearest. `list_route_types {kind?, fits_bore_mm?}`
lists them.

A route on a type reads it at every solve: replacing a project entry moves
every run on it.

## Rigid routes

A rigid line is the bent path a tube member already is
(`bentpath::Build`, `src/core/BentPath.h`, the plan the Curve3D `bent_path`
builds its wire from): straights between corners, each corner turned on the
former. The corners are, in order:

- an end that is a stop: its origin, then a corner standing out along its
  +Z by the stub plus the bend's tangent length, so the straight out of the
  frame is the stub (found in a few passes, the turn depending on where the
  corner is);
- every via point;
- an end that is a via point: the point itself.

A clip does not drive the path. The former is the type's (or the stated
section's) `former_radius_mm`, else its minimum bend radius. A line whose
straights are too short for its bends, or that doubles back, does not
build, and says which points and by how much.

The centreline's length is the cut length (`length_mm`), with the bend
table (angle, straight before, roll) a bender is programmed with. A stub
of 0 turns straight out of the frame: the bend at a stub's corner takes
the frame's Z as its incoming direction.

## Flexible routes

A hose or a cable (`src/core/RouteHermite.h`) is one cubic Hermite span
per pair of consecutive nodes. A port contributes its stub straight, and
its span starts at the stub's end along the frame's +Z (arriving at the far
port along its -Z); a via point takes the Catmull-Rom direction of its
neighbours (next minus previous), so the run passes through it smoothly; a
clip takes its Z. The span's end positions and directions are fixed; the
two tangent magnitudes are the unknowns, and the run takes the member of
that family that bends least:

- **Taut** is the minimum of the scale-free bending energy L x
  integral(kappa^2 ds). Plain integral(kappa^2 ds) has no minimum with the
  length free (a wider loop always bends less); times the length it is at
  least the square of the total turning, equal on a circular arc. Two
  facing coaxial ports give the straight; two antiparallel ports d apart a
  U whose tightest radius is about 0.9 x d/2 at its tip (a cubic is no
  half circle; it is rounder towards its ends).
- **With slack or a fixed length**, the route's taut length (stubs
  included) times 1 + slack, or the fixed length, is what its spans share.
  A via point holds the run's position, not its direction: given length
  to place, each via first turns its direction (up to about 70 degrees,
  two angles by golden section) to the one whose two spans bend least
  tightly at their share. The extra length is then given out in 24 equal
  steps, each to the span whose taking it leaves the route's tightest
  radius largest. Each span keeps its taut shape's ratio of magnitudes,
  scaled (regula falsi, 32-point Gauss quadrature) to its length, or bows
  where that folds (below). Shared in proportion to taut length, with the
  via directions held, a long span running along its chord took most of the
  slack while another could have bent more gently for it. (The least integral(kappa^2
  ds) of a given length, which the first design took per span, is not
  unique either: two mirror shapes tie, and the search jumped between
  them as an end moved.)
- **Too tight.** When that shape bends tighter than the minimum radius,
  the span takes the shape of the same length whose tightest radius is
  largest, then the arc-straight-arc of that length
  ([reach](#reach)), then a bow; when none keeps the minimum the run is
  built and its `bend_radius` check fails, with the place and the radius.
- **A bow.** A cubic whose ends point along its chord lies in that line, and
  lengthens only by folding back along it: 4 mm of slack over a 246 mm
  cable folded it on an 11.8 mm radius. A real cable bows sideways, and so
  does the span (`hermite::BowOfLength`): the straight of its
  arc-straight-arc goes out and back in four arcs of one radius, the end
  arcs on the radius that leaves every arc of the run as round as it can
  be. 4 mm over 200 mm is four arcs of 148 mm. It bows to the side its ends
  lean, with a weight of 0.05 rad downwards (-Z), so ends that lean nowhere
  hang, and a lean passing through nothing as an end moves turns the bow
  over instead of leaving the side to rounding. An arc of a bow turns at
  most a quarter: past pi/2 times its straight it would be a loop.
- **Too short.** A fixed length is judged against the shortest run that
  keeps the minimum radius ([reach](#reach)), not against the run taut:
  shorter than that is `does_not_reach`, which `add_route` refuses, naming
  the shortfall, and a route left so by a move is errored with it.
- **Per-span lengths (`spans`).** A flexible route may list `{from, to,
  slack_pct? | length_mm?}` on consecutive stops with no stop between them
  (via points inside are its own; on a tree, within one branch; any other
  pair is refused naming the consecutive stops). Each stated span is given
  its own length -- its taut length (stubs included) times 1 +
  `slack_pct`/100, or `length_mm`, which stays when its ends move (the cut
  tail to a moving end) -- placed over its segments by the same rule as
  above, its vias turning to take it; one shorter than its reach is
  `does_not_reach`, naming it. The rest of the run shares the route's
  `slack_pct`, or its `fixed_length_mm` less the stated spans (a remainder
  under the rest's reach is `does_not_reach` naming those spans; with
  every span stated, the fixed length must equal theirs). The route's
  `length_mode` is its own, the rest's. A route that states no span solves
  exactly as before spans existed (`tests/test_route_spans.cpp` holds its
  runs bit for bit). New `nodes` keep the stated spans, by node id: a span
  they no longer fit is refused, named, not dropped; a stop inserted
  inside a span, or the removal of a span's end, is refused naming it.
- **`nodes` keep the ids of those still in their place.** `set_route
  {nodes}` replaces the list; a node still at the stop or the point an old
  one stood at keeps that one's id, whatever its position in the list, and
  the rest take ids the route has not used (above its highest). What the
  route keeps of its own -- its spans, segments and wires -- therefore
  still names the nodes it named. `segments`, `spans` and `wires` given in
  the same call number the nodes 1, 2, ... in the order `nodes` lists
  them, as `add_route`'s do.
- **A stop free to turn (`swivel_deg`).** Its direction is searched within
  its cone (or about its `about` axis) by two angles in turn, each
  candidate built as the solve builds the whole branch, and the one whose
  spans bend least tightly -- keeping a clearance first -- is taken, a
  little in favour of the smaller turn; then the branch is solved with it
  held there, so a soft via near it relaxes against the turned stub, and a
  tree is solved again so a breakout's trunk runs from where its ends
  point. The node answers `z` as turned and `turned_deg`.
- **A fold.** A span whose direction turns back on itself -- more slack
  between two coaxial clips than a bow can take -- has radius 0, not
  "straight" (`hermite::MinRadius` reads a tangent that reverses between
  two samples as the cusp it is). So the
  slack goes to a span that can bend; when none can, the run does not
  build, naming where it folds and stating how turning a stop raises its
  bend radius.
- **A via beside a clip.** A via's Catmull-Rom direction is the chord of its
  two neighbours whatever their distance, so a clip put on the laid run a
  few millimetres from a via turned the run there away from the way it was
  laid, and the short span between them folded (on the car, clips on runs
  whose vias hold a clearance). Where the run would fold, a via of the span
  that folds with a neighbour nearer than the minimum bend radius is passed
  along the direction that bends the whole run least instead
  (`SolveOpening`; a steered run is steered from there). A run that builds
  without is not touched, nor one whose own stops turn (`swivel_deg`), and
  one that folds with its nodes farther apart (listed out of order, say) is
  refused as before.

### Reach

The run that bends least is not the shortest one that keeps the radius:
between ends ~520 mm apart turning 90 degrees the cubic of least L x
integral(kappa^2 ds) was 708 mm where an arc, a straight and an arc on
the hose's 33 mm radius are ~560. Each span's **reach** is that
arc-straight-arc (`hermite::ArcStraightArc`, the 3D CSC path: an arc of
the minimum radius out of each end in the plane of its direction and the
straight, found by iterating the straight's direction), or the taut cubic
when that is shorter. A route answers both, `taut_mm` and `reach_mm`
(stubs included; per segment too).

- A fixed length at least the reach builds; between the reach and taut
  each span takes its reach plus the same fraction of its difference to
  taut.
- A span at a length whose cubic bends tighter than the minimum is built
  instead as arc-straight-arc of that length on the largest radius that
  makes it (`ArcStraightArcOfLength`, its length growing with the radius),
  when there is one: a Curve3D `hermite` piece per quarter turn of an arc
  and one for the straight. A span already round enough keeps its cubic.
- The reach is a CSC path, not proven the shortest of every kind (a path
  of three arcs, or a helix, can be shorter between ends close together):
  a cut length it calls short is short by that much at most.

### Soft via points

A via with `radius_mm` is a place the run passes near, not a point it is
pinned through: a loom's polyline corners pinned as vias kinked a bundle
that bends on 6 x its diameter. Before its branch is solved, each soft
via moves inside its ball to where the run through it bends least, scored
as the solve builds it: the taut span between each pair of span ends
(each node's direction the one the solve gives it), a via's score the
tightest radius of the spans its place shapes -- the two it ends and
their neighbours, whose Catmull-Rom directions it turns. A pattern search
(the six axes and the corner's inside, at the ball's radius, a half and a
quarter of it, in up to three sweeps over the vias) moves a via only to a
place that raises its score, so a ball, however large, never makes the
run bend tighter than through its point. (A cheaper proxy, each span a
cubic with its chord's tangents scored by L x integral(kappa^2 ds), moved
vias near a port to places the taut run bent tighter through.) The run is
then solved through the moved points as through hard vias; a loom's
dozen soft vias cost it about a second. The node answers where the run
passed (`at_mm`) and `offset_mm`, how far from its point. A stop, a
breakout, a route's end and a hard line's corner take no `radius_mm`
(each is where the run is held or bends).

A span's taut solve costs about 0.4 ms (a coarse grid over the two
magnitudes, then nested golden sections), the length that follows a few
tens of microseconds, turning a via a few tens of milliseconds; none of
it needs the kernel, and an unchanged route does not solve at all. What a
changed hose costs is its part's regeneration: about 0.2 s for a 560 mm
hose through one via (a rigid line 0.05 s; measured 2026-12 on this
machine), most of it the Pipe's hollowing boolean between the swept
tori; a hollow Pipe is now built from its two sweeps' faces with no boolean
([pipe](../modeling/README.md#3d-curves-sweep-loft-and-pipe)). The part holds a Curve3D of kind
`hermite`: its points and, per piece, the start and end tangents, each
piece built as biarcs within 0.1 mm of its span (a straight where both
tangents are zero), swept by a Pipe (a cable's with no wall, solid). Arcs
sweep into tori and cylinders, as fast to mesh, weigh and clash as a bent
tube: the exact cubic swept into an approximated high-degree surface that
cost about 2 s a hose downstream. The cut length is the spans' own. So a
hose is many faces meeting tangentially; the viewport draws none of their
borders ([tangent edges](../rendering/README.md#tangent-edges)), only the
tube's silhouette and its ends.

## Branching

A hose or a cable with `segments` is a TREE: each pair a segment between
two nodes, every node reached, no loop (refused naming the segment that
closes one, or the node left out). A **breakout** is a node with three or
more segments; it is a via point (a stop is refused there: it passes the
run along its Z). Its first two segments, in the order `segments` lists
them, are its **trunk**: the run passes through it along the Catmull-Rom
direction of those two neighbours, as through any via. Every further
segment leaves it in the direction of the circular arc through the
breakout and its next node that meets that node's direction: L x
integral(kappa^2 ds) is at least the square of the turning, equal on a
circular arc, so that is the way that bends it least. (A search over the
direction scoring the taut cubic found cusped loops whose sampled energy
read low: a 100 mm leg swung 300 mm out.)

The tree is solved in **branches**: chains between two nodes that are not
a run's middle (an end or a breakout), walked from the first node that is
an end. Each branch is the flexible run above with its ends' directions
given (a port's Z, a breakout's trunk or chosen direction), its slack its
own share (`slack_pct` of its taut length; a tree has no one cut length,
so `fixed_length_mm` is refused on one). The route part holds a Curve3D
and a Pipe per branch, named `<route> to <node>` (a chain is one branch,
named as before), so a loom is thick at its trunk and thin at its
branches. `clip_spacing` on a tree is the longest path between two stops
with no stop between them, through breakouts; its place is between the
two. `insert_route_node` on a tree puts the node where it falls on the
nearest branch and splits that segment; `after` is a chain's.

## A route's other hand

`add_route {mirror_of: {route, plane}, name?}` places the other hand of a
route: its nodes reflected about `plane` (`"XY"`, `"XZ"`, `"YZ"`, or
{`origin_mm`, `normal`}), each stop re-resolved on the Frame that stands
at the reflected stop with its Z reflected (to 0.01 mm), on whichever
placement holds it -- the other hand of the part, a mirrored occurrence,
or the same part when the port sits on the plane. A stop with no Frame
there is refused naming it (place the other hand first:
`add_occurrence {mirror_of}`), and one with two there as ambiguous. A via
goes to the other hand of its part when one stands mirrored across the
plane, otherwise stays on its own part at the reflected point. Nothing
else is given: its type, section, slack, spans, segments, wires and
clearance are the source's (`route::DeriveMirror`,
`src/core/RouteMirror.cpp`). A stop on a Frame a Template instance
publishes ([published frames](../modeling/templates.md#published-frames))
goes to the other hand's Frame of the same id; of several at one place,
the one of the same `<instance> / <name>` is taken.

It is a route like any other: solved and checked, with a part of its own,
a BOM row with its length, `route_report` rows. It is also derived:
`Route::mirrorOf` (saved as `mirror_of` {route, origin_mm, normal}) makes
every sync re-derive it from its source before solving, so a change to
the source's type, nodes or slack changes both, and a mirror whose port is
gone errors naming it. Editing it is refused, naming its source
(`set_route`, `insert_route_node`, moving or removing a node): edit the
source. A mirror of a mirror is refused. Its `list_routes` row carries
`mirror_of`. `tests/route_mirror_smoke.py`, `tests/templates_smoke.py` (a route
between two clips' published bores), golden
`assembly/v288-route-mirror`.

## Wires and bundles

A cable's `wires` (`set_route_wires`, or on `add_route`): {`name` (its
circuit, unique), `from`, `to` (ends of the tree: a wire runs connector to
connector, not from a clip or a breakout), `type` (a wire type) or `od_mm`
and `kg_per_m` stated (with `gauge_mm2?`), `colour?`, `part_number?` (a
type's name when it has a type and none is given)}, with `sleeve` (a
sleeve type: required, since how tight a bundle bends is the sleeve's
ratio of it and nothing assumes one) and `fill` (0.75). A loom's section
is its wires': it takes no `type` or stated section beside them.

- **Each wire's path** is the unique one through the tree between its
  ends, and its **cut length** that path's segments plus each end frame's
  `internal_mm`. The slack is already in the geometry.
- **A branch's bundle** is sqrt(sum od^2 / fill) plus the sleeve's two
  walls, over the wires through it -- the same ones its whole length,
  since a wire ends only at an end. A branch no wire runs through is
  refused.
- **Its bend**: no tighter than the sleeve's ratio of that diameter or the
  stiffest wire's own minimum, whichever is larger; the `bend_radius`
  check holds each branch to its own.
- **Its mass**: its Pipe weighs, by mass override, each wire's kg/m and the
  sleeve's (scaled from the size it was weighed at by the bundle's
  diameter) times the branch's length -- what the copper weighs, not a
  rod of PVC. Its material is the sleeve's.

Every route answer carries `wires` (each with `cut_length_mm` and its
`path`), `branches` ({nodes, length_mm, diameter_mm, min_bend_radius_mm,
min_radius_mm, mass_g, wires}) and `mass_g`; `export_route_cut_list
{route, path}` writes the cut list
(`wire,from,to,type,gauge_mm2,od_mm,colour,part_number,cut_length_mm`).

## The BOM

A route part's BOM row carries `length_mm`: its run's length (a hose's or
hard line's cut length, a loom's branches together), in the configuration
it was solved in; `export_bom` writes it as the last column. A project with
looms answers `wires` beside the rows: per wire type, gauge, colour and
part number, the pieces, their cut lengths summed over every placement
(the spool usage) and their mass, with the routes they are in. The loom's
own row stays one part: what is bought is the made-up loom, and the spools
are what it is made of.

## The harness drawing

A hose's or a cable's tree is drawn flat at true length on a drawing sheet
by a harness view (`add_harness_view {route, root}`, or the Add view
window's Harness section): laid out from one of its ends, each branch
straight and the branches fanned at their breakouts so that none cross,
with every segment's length, each branch's name and bundle, and each
connector's and breakout's name; a loom's wire table (from, to, gauge,
colour, cut length, part number) and its spool and sleeve summary stand
beside it as table notes. It is drawn from the route's solve, so it
follows the route, and it exports as any sheet does. How it is laid out
and placed: [../drawings/README.md#harness-views](../drawings/README.md#harness-views).

## Checks

Each solve answers these, each a row {name, status `pass` | `fail` |
`unchecked`, value, limit, node?, at_mm?, note}. A check that fails is a
design finding, not an error: the line is built.

| check | what |
|---|---|
| `bend_radius` | rigid: the former against the section's minimum bend radius; hose and cable: the tightest radius of the curve, sampled, and where; a straight run passes. On a tree one row per branch, `node` its far end |
| `fit` | each stop's `bore_mm` against the run's diameter there (a loom's: its branch's bundle): larger than the bore fails; `unchecked` without a route block |
| `clip_off_straight` | rigid: a clip sits on a straight of the line, within 5 % of the diameter, its axis within 1 degree of the straight's |
| `clamp` | `route_report` only, a hose: per end stop, `pass` where a [hose clamp](../parts/README.md#hose-clamps) on its axis within the stub holds the hose's `od_mm` and is closed on it, `fail` where its range no longer holds the hose or it is closed on another diameter (after the route's type changed), `unchecked` where none is there |
| `clip_spacing` | with `max_unsupported_mm`: the longest run along the centreline between two consecutive stops (ports and clips; a via point, a breakout too, holds nothing) |
| `does_not_reach` | with `fixed_length_mm`: the cut length against the [reach](#reach) here (failing it at the route's own pose is an error, not a row) |
| `clearance` | with `clearance_mm`, at every solve: the [clearance](#clearance) of its tube to the bodies around it; a hose or cable is built to keep it, and the row fails, naming the body and what was tried, where no run within reach does; `unchecked` from a solve given no bodies (the live preview) |
| `route_clearance` | with `clearance_mm`, when a route solved before it runs in its region: its tube's gap to the other route's, against the larger clearance of the two, naming it ([routes keep clear of each other](#routes-keep-clear-of-each-other)); `route_report` gives the row to both routes of every checked pair |

`route_report {route?}` answers them per route with an overall `pass`,
the segments ({from, to, length_mm, taut_mm, reach_mm, min_radius_mm,
diameter_mm, branch, span?}), the length mode and a loom's wires and
branches; `centreline: true` adds each branch's sampled centreline;
`study` checks them [over a motion](#over-a-motion).

**Which way a stop should point.** `directions: true` adds a row
{node, direction, angle_deg, radius_mm?, sample?} per stop ending a span
that bends under its radius or folds (`route::AdviseDirections`): the
direction within 90 degrees of where the stop points -- where the solve
turned it, for one with `swivel_deg` -- that raises the tightest radius of
its spans most without making another span tighter, and that radius
(absent: its spans run straight). Each direction tried is built as the
solve builds the route (its own length allocation, the same two-angle
search a swivel uses), so turning the stop's frame by `angle_deg` toward
`direction` builds its spans at `radius_mm`. A stop no turn helps has no
row; `directions_note` says why the list holds none or lacks one: a hard
line (its stops hold their frames), nothing fails, or no turn helps. With
`study` the advice is per sample whose `bend_radius` or `builds` row
fails, the route held as the motion holds it there (`route::ResolveHeld`).
A fold's error says the same in words: "... ; 'Inlet' turned 40 degrees
toward +Y this span takes its length on a 34 mm radius".
The `route` requirement kind is route_report's verdict for one route
([requirements](../requirements/README.md#route)).

### Clearance

A route's `clearance_mm` is kept by its solve and measured by one
function, `route::Field::Worst` (`src/core/RouteField.h`), for the row
every solve answers and for `route_report` alike: the run the solve calls
clear is clear by exactly what the report measures.

**The measure.** `route::Leaves` flattens the assembly: every visible
non-reference body but the route parts', each with its world box (route
parts stay out: another route is measured as its run, by the rule of
[routes keeping clear of each other](#routes-keep-clear-of-each-other)). A `route::Field` is the leaves inside one box with their
meshes, ordered by path, immutable -- what a solve is handed and may ask
from any thread. The run is measured as its branches' centrelines at
2 mm at most, each point's distance to every body whose box is within
reach (`collide::Mesh::DistanceTo` on the body's cached mesh, `Contains`
for a point inside it), less the tube's radius and what the mesh may be
off the body there -- so a gap it passes is a gap the part has. That is
the body's deflection, except where the nearest triangles are a plane's
and the point's foot falls on them (or on an edge two of them share): a
plane meshes exactly, so a hose under a 2 m flat panel is measured to the
panel, not to the panel less the 4 mm its size lets its curved faces be
meshed to (`collide::Mesh::DistanceLessDeflection`, asked only for a gap
that would be the least so far; the row says "to a plane of it"). A stop's own part is not
measured, nor anything within a stop's stub (and a diameter) of it along
the run: the fitting it ends in, the clip it passes. The row names the
nearest body and where; `route_report`'s `nearest` lists the five
nearest, and its `clearance_to` [occurrence paths] narrows what that
report measures (the run is the document's: it is not steered again).
The shape has no gravity, so the row says it is measured without sag.

**The solve keeps it** (hose and cable; a rigid line is measured, never
steered: its bends are where its via points are). `route::Build` with a
field:

1. **Blind first.** The run is solved as without a clearance and measured.
   Clear and round enough (no bend under the section's minimum), that run
   is the answer, bit for bit: a route that already clears its neighbours
   keeps its geometry and costs one measurement. A clear run that bends too
   tight goes on to step 2, and then to the rounding points of step 6.
2. **Its choices placed clear.** The three choices the solve makes are
   scored by violation first (the clearance less the least gap of the
   spans the choice shapes, 0 when they clear) and radius second: each of
   the 24 length steps goes to the span whose taking it leaves the least
   violation; a via turns its direction to the one whose two spans violate
   least; a [soft via](#soft-via-points) moves in its ball when the move
   lowers the violation, or keeps it and raises the radius -- so a soft via
   beside a tube stays clear inside its ball instead of dropping into the
   tube.
3. **Steering points.** While a span still comes too near, a steering point
   is put at its worst place, moved along the direction out of the body
   there (`Field::Away`, from the body's nearest surface point:
   `collide::Mesh::ClosestTo`) by the shortfall and a tenth of the
   diameter -- and, where that lands it within the clearance of another
   route's run (routes stacked at one place, each hopping the ones before
   it), on the same way past each such run by its shortfall -- and the
   branch is solved again through it as through a soft via whose ball is
   how far it moved. A point is kept only when the
   branch's worst violation falls and the run still keeps its minimum
   bend radius (one already under it gets no tighter): a run is not made
   clear by bending it tighter than the section allows, which on the car
   traded a 10 mm clearance for a failing `bend_radius` on most hoses. One
   that is not kept is removed and its span is finished. A try holds the
   points already kept where the last kept run passed them and searches
   only the new one, inside its ball (the run is still a pure function of
   its inputs: the order of the tries is fixed). At most three a span and eight a route, each no
   further than the **steer reach** from the blind run: twice the minimum
   bend radius (a dodge shorter than that cannot be bent into), derived
   from the section, not a setting. Steering points are not nodes: they
   are in the answer (`steered` [{at_mm, from_mm, body}]: where the run
   passes, the place it was moved from, the body), never saved, and node
   ids, segments, `clip_spacing` and `insert_route_node` see the declared
   nodes only.
4. **The length grows to go round.** A steered run is longer taut. Under
   `slack_pct` the length is the steered run's taut length times 1 +
   slack, as a fitter cuts a hose for the way it actually goes, and the
   `taut_mm` and `reach_mm` a route answers are the steered run's. Under
   `fixed_length_mm` the cut length holds: a steering point whose run no
   longer reaches at it is not kept.
5. **No clear run.** When no point helps, the run built is the
   least-violating one found and its `clearance` row fails, naming the
   body, the place, the gap and what was tried ("2 steering points within
   the 66 mm it may move (twice its minimum bend radius), 4 tried; give it
   a via beyond, more length, or a smaller clearance"). It is a finding,
   like `bend_radius`: the run is built and `add_route` is not refused;
   it is never built through the body and called clear.
6. **Rounding a clear run.** A run that is clear but bends tighter than
   the section allows gets a steering point at its tightest place, free
   inside the steer reach and searched as a soft via is (clear first, then
   round), kept only while the run stays clear and its tightest bend
   opens by more than a thousandth; up to three, inside the route's
   budget. Such a point is in `steered` with `for: "bend_radius"` in place
   of a body (`tests/test_route_field.cpp`, "A clear run that bends too
   tight is opened, not kept").

Every loop is bounded and every acceptance a strict improvement, with no
random start: equal inputs build an equal run, on any thread, from leaves
in any order (`tests/test_route_field.cpp`). A tree's branches are steered
at once (`parallel::For`), each with the whole budget left, and taken in
branch order as one after another would spend it: a branch that kept
fewer points than were left by then never met the bound, and one that met
it is steered again with what is left -- so the answer does not depend on
the threads (on a live worker they are steered one by one).

**What it costs.** A place a soft via or steering point is tried at is
scored span by span: the spans already built first, then the one that
violated most when last asked, each span's field stopping at the first
probe nearer than the place to beat (`Field::Least`'s `stopBelowMm`), and
a place stops at the first span that says it cannot beat the best. A
span's taut shape is kept by its ends while its via is searched, and
refined from the shape it had at the place before (`hermite::TautNear`);
a steering point goes on the way it last went first. The searches that
compare a score with the best so far ask the field only as far as the
comparison needs, and answer as a search asking every value exactly
would: a via's turn (`MinimiseScalar` asks each place against the value
it is compared with, and a place's spans stop at the first probe that
shows it cannot win) and a length step's span (asked only until it is
shown to lose the step). Under those, a mesh of more than a few dozen
triangles answers a bounded distance from a grid of the cells its
triangles cross, skipping a cell or a triangle (by its plane) further
than the best (`collide::Mesh::DistanceTo`: the tree of boxes served the
frame's tube sides and the cables badly, each sliver's box as long as
its tube), and once made the grid serves the inside-or-out ray count
too; and the taut span's length and bending sum precomputed Gauss
weights in a loop the compiler pairs. (A bound narrowed for one caller --
the least of the bodies already walked, or a span asked only for more
than its neighbour's violation -- was faster again and changed a hose's
run over a motion: which points the inside-or-out count is asked at is
part of the answer where a body's solids overlap, so the bound a body is
walked within is the same however it is asked.) Each is the same answer
bit for bit (`tests/test_route_field.cpp`, `tests/test_route_path.cpp`, and the
car's runs compared run for run: [In the GUI](#in-the-gui)). With 10 mm on all
33 hoses and cables of the car's systems project, one `set_route` each:
3.1 s with the bodies' meshes cached (blind, 0.26 s), 7.2 s in a fresh
process, about 4 s of it meshing the bodies near the runs once
(`collide::WarmAll`, every core); the LV loom 0.44 s warm (7.6 s before
any of this).

**What it reads.** The blind run is a pure function of the route's key,
and the solve looks no further from it than the steer reach, the
clearance, the radius and the horizon: that region (`Solved::reads`, a
`route::Reach`: the blind run cut into pieces that long, each piece's box
grown by it -- a tube of boxes, so a loom across a car reads the bodies
near its branches, not everything in its bounding box) is all whose
content can change the answer. The route's **field key**
(`route::Leaves::Key`) is a hash over the leaves whose box meets it, in
path order, of each one's part instance, version, hand, body and
placement -- no mesh touched. `SyncRoutes` skips a route whose key, field
key and part stamp are unchanged; a body moved elsewhere in the assembly
solves nothing, and one moved in the region but out of reach of all the
solve asked gives back the run there was ([what a solve
asked](#what-a-solve-asked)). The leaves are flattened once per pass, only when a route
with a clearance is in it, and the meshes are fetched (`collide::WarmAll`,
main thread) only for the leaves in the region of a route about to solve.

A failing row is in the answer of the call that caused it: `add_route` and
`set_route` return the route with its checks, and every answer that
carries `errored_mates` (a move's in its `solve`) carries `failing_routes`
[{id, name, failing}] beside `errored_routes` when a route's solve has a
failing row: `failing` names each failing check, one per row, and
`route_report` or `list_routes` answer the rows themselves
(`tests/regen_honesty_smoke.py`).

### Routes keep clear of each other

A route keeping a `clearance_mm` is held clear of the other routes too --
not all of them: the routes **solved before it**. `route::SolveOrder` puts
first the routes that do not steer (a rigid line, a hose or cable keeping
no clearance: nothing moves them), then the rest; within each, the higher
`priority` first (a whole number, 0 unset), then the lower id. A route is
measured and steered against the bodies and the runs before it, never
after, so the later of two routes yields. Each run is still a pure
function of what it reads: its key, the bodies in its region and the runs
before it there. A new route has the highest id and moves no run already
there; an edit moves only the routes after it whose region its run is in.
(A joint relaxation of every route against every other would make each
answer depend on all of them, and any edit move them all.)

- **The measure.** An earlier route's run is a leaf of the later route's
  field: each branch's sampled centreline and its radius (`route::Tube`,
  `route::TubeLine`), its distance the polyline's -- no mesh, no kernel --
  less a deflection taken from the branch itself (the sagitta `c^2/8R` of
  its longest curved chord on its tightest radius: a rigid run's straight,
  sampled at its two ends, is on its line, and only its arcs' chords
  count). The gap is the later tube's
  surface to the earlier's: centreline to centreline less both radii. The
  pair keeps the larger of the two routes' clearances: the earlier tube is
  padded by what it asks beyond the later route's own. Steering reads such
  a leaf as any body (`Field::Away` points off its centreline), so a hose
  crossing another goes over it.
- **A bundle is exempt where its runs share, and nowhere else**
  (`route::SharedStretches`). A stop of each **shares** when the two stand
  at one point along one axis (one clip's bore holds both runs), or -- the
  pair bundled by name, either naming the other in `bundled_with` [route
  ids or names] -- when they stand nearer than the pair keeps clear
  (centre to centre under both radii and its clearance: a double clip, two
  unions side by side). The **stretch** they share, along the earlier run:
  around each shared stop, the later stop's stub (a diameter and a half
  without one) and a **lead**, the run the later route needs to bend
  clear of the earlier at its own minimum radius R while the earlier holds
  its line -- the arc s with R (1 - cos(s/R)) equal to both radii and the
  clearance less how far apart the stops are, straight on past a quarter
  turn (`route::BundleLeadMm`; a loom's R and radius are its whole
  bundle's); and between two shared stops next to each other along both
  runs, the whole span, since two runs held in the same bores at both ends
  lie together between them. A point of the later run is not measured
  against the earlier where the earlier run nearest it is in that stretch
  (`TubeLine::shared`); everywhere else the pair is measured, steered and
  reported as any pair, so two hoses through one clip that part ways are
  held apart once past the lead, and their `route_clearance` row ("...
  outside the stretch the two share at a stop") and `least_route_gap`
  give the gap there. The stretch is in the later route's field key: a
  stop moved into or out of a bundle solves it again.
- **`bundled_with` with no stop shared exempts nothing.** A pair named
  but sharing no stop (their stops further apart than they keep clear) is
  measured along its whole length, as any pair, and its row says so:
  "`bundled_with` names the pair, but no stop of the two stands
  together, so it is measured along its whole length". It is not refused,
  since where two stops stand is the parts' and moves as they do.
  `bundled_with` naming the route itself, a route twice, or a route that
  is not there is refused; `remove_route` takes the id out of every other
  route's list.
- **The rows.** The solve's `clearance` row stays the bodies'. A route
  whose region holds a run solved before it answers `route_clearance`
  beside it: the tightest pair, its value the true gap, its limit the
  pair's, its note naming the other route and which of the two yields; a
  failing one adds what to try (a via, more length, a smaller clearance, a
  higher priority, or `bundled_with`). `route_report` measures every pair
  of the assembly's routes from the later one's side -- the solve's own
  measure, so the value is the solve's -- and gives each route keeping a
  clearance, and each route a checked pair reaches, a `route_clearance`
  row: the earlier route of a pair answers it too. The answer's
  `least_route_gap` {routes (the earlier first), names, gap_mm, at_mm,
  limit_mm?, status} is the nearest pair (with `route`, its nearest);
  a pair where neither keeps a clearance is measured, `unchecked`. The
  `route` requirement reads the row as any check
  (`checks: ["route_clearance"]`), and a failing row is in the mutating
  call's `failing_routes`, as `clearance` is.
- **Over a motion** the routes are built in solve order at every sample,
  each steered against the posed bodies and the runs built before it
  there; the pairs are measured per sample, each route keeping its worst
  `route_clearance` with the sample, and each pose answering
  `route_gap_mm` and `nearest_route`. With `route`, the routes it yields
  to are built with it: each earlier in solve order whose run, where the
  parts stand, is in its region, and theirs in turn
  (`tests/test_route_motion.cpp`).
- **The keys stay fine-grained.** A route's field key is the bodies' key
  over its region combined with a key over the runs before it there (each
  one's route, branch, samples to the nanometre, radius and pad,
  `route::TubeLeaves`); with no run in reach it is the bodies' key alone,
  so a saved solution with no other route near it still matches. One
  route's edit changes its run, and only a later route whose region that
  run meets -- before the edit or after -- has a new key and solves.
- **Off the frame**, the open's job solves in waves: the routes that do
  not steer, then each route keeping a clearance once every one before it
  whose region meets its own has landed, every wave on every core; then it
  walks the order once more, and a route whose runs before it are not the
  ones it was solved against (a run that left its region after all) is
  solved again there. A route the frame would keep, but behind one the job
  solves, goes to the job with its run and is kept when its key still
  matches. The runs land as an in-place solve has them
  (`tests/test_route_pair.cpp`). A **live** solve during a drag reads the
  other routes' document runs.

What it costs: an assembly whose routes keep no clearance pays nothing;
one that does pays, per route, a hash over the runs before it in its
region, and a solve only where one moved. With a run before it in reach,
a steered solve's field holds a few more leaves, each a polyline distance
(boxes over every 16 samples, then the segments).

### A proposed path

The solve steers a run within twice its bend radius; past a wall or round a
block it needs via points. `propose_route {routes}` (`Route.propose()` in the
SDK) looks for them: for each route's stops, clearance and minimum bend
radius it answers `nodes`, which `set_route` takes as they are. It changes
nothing, and it is no part of any solve: accepting is the one, undoable edit,
and a run stays a function of what is saved (`src/core/RoutePropose.h`).

**What it answers** is judged by the route's own solve, never by the search:
`run` is the length, the tightest bend and the checks `set_route` will give,
`without_vias` the same through the stops alone. `status` is `clear`;
`tight`, the best found, with `run.tight` saying which check, what body,
where and by how much; or `no_path`, with `blocked` naming the body that
closes the way between two stops, the gap there and the gap it needs.
`stopped` names the bound that ended the search, if one did. `crowds` names
the routes solved after it that its run comes nearer than the two keep: they
yield when it is accepted, so look at them again (or propose them together).

**How it searches** (`src/core/RoutePropose.cpp`):

1. The solve through the stops alone. Clear: no vias are proposed.
2. Between two stops, the cheapest way over a grid of cells (a third of the
   minimum bend radius, no wider than the room the tube needs, coarser where
   the space is large), measured by the route's own distance field only
   where the search goes. A state is a cell and a heading, so a turn costs,
   more the tighter it is, and a stop is left along its axis. A closed way is
   looked at once more in cells of half the size.
3. The path cut down to a few vias, hard and soft, several ways; each set is
   solved. The best is kept by the worst it violates, then by its number of
   vias, then its length; vias are moved and added where it stays tight, and
   any it is clear without is dropped. With `fixed_length_mm` the vias are
   also tried about the path, for a cable that must spend its length.
4. Several routes: each alone, then the places two paths want are made
   dearer and only those routes searched again; after the solves, one that is
   still tight has its neighbours yield to the run it would have without
   them. The best round of four is kept. Those named in `bundled_with` may
   lie together.

Every step is counted, not timed, so equal inputs give an equal proposal on
any machine; only `budget_s` is a clock, and an answer it cut says so. It
runs as the `route_propose` job on a worker, on the one progress bar, and a
cancel answers nothing.

**Refused by name**: a hard line (its vias are its bends), a branched route
(where a loom branches is not chosen here), a mirrored one (its partner's to
change), one that states no `clearance_mm`.

**What it is worth**, on the 16 hoses and cables of generators/fs_ev that
have via points placed by hand, those taken out: the solve alone holds
clearance and bend radius on 6, the points placed by hand on all 16, and the
proposal on all 16, with 14 vias against the 32 by hand, each run between
8 % shorter and 5 % longer than the hand-laid one. One at a time they took 0.0-29 s; all together 69 s among 4186
bodies. `tests/test_route_measure.cpp` measures it on any project.

**What it does not know.** It judges where the parts stand, not over a
motion: check a route on moving parts with
[a study](#over-a-motion) after accepting. A stop's own part is not measured
by the solve, so a run may pass through it; the search charges for that, and
the solve does not. It proposes no clips.

In the GUI there is no button. One would need the call on the `clearance`
row that fails, the proposed runs drawn beside the present ones (the live
solve's preview line does that) and an Accept that makes the one `set_route`
edit.

### Over a motion

`route_report {study}` reads a motion study's stored run (current, every
sample solved, or refused; a stale run's refusal says what moved since it
ran -- the study's own fields by name, the assembly, a flexible
placement's configuration, or which part: `ui::MotionStaleWhy`) and checks
each route at every sample
(`route::OverMotion`):

- the assembly is posed as the sample left it (`route::PosedAt`: each
  top-level placement, and each moving occurrence inside a flexible
  placement), so a stop on a part that moves -- inside a flexible
  sub-assembly too -- moves with it;
- the route is resolved there and built at the length it was cut to
  (`held`, `route::HoldOverMotion`): its fixed length, else the length it
  has now, since a hose is cut once ("as cut"). With `spans`, a span
  stating a length keeps it, one stating slack is cut to the length it has
  now, and the rest of the run to what it has -- the spans' lengths and
  its own, so a run whose every span states one is held at those alone,
  never at a total the built spans must meet to the micron.
  `does_not_reach` and `length_change` are then per stated span (`span`)
  plus one for the rest. A tree has no one cut length: its branches take
  their slack again at each sample ("slack");
- a stop with `swivel_deg` is turned once, as the **worst sample** wants
  it -- each sample solved with the stop free, the worst the one that
  does not build, then the one keeping its clearance least, then the
  tightest -- and held there, in its frame, at every sample: a fitting is
  tightened once. Each pose answers it, `poses[].nodes` [{id, z,
  turned_deg}];
- each check keeps its worst sample, `sample`, `t` and the driver
  (`driver_deg` or `driver_mm`), and the rows a motion adds:
  `does_not_reach` (the cut length against the largest reach over the
  study), `length_change` (the reach's range over the study, with the
  taut run's: what a cut length must cover), `builds` (a sample where the
  run does not build -- it folds, or bends tighter than its own radius),
  and on a rigid line `moves` (its nodes moving relative to each other,
  which a hard line cannot follow). `fit` does not change with the pose;
- a route that states `clearance_mm` is **steered at every sample** as its
  solve would steer it there: against the posed bodies (every one, even
  with `clearance_to`, which narrows only what the row measures), at the
  cut length -- the steered run's, since the document's run is steered --
  and its `clearance` row is the solve's own. A hose does not jump to the
  other side of a tube between two samples, so each sample starts from
  the steering points the sample before kept (`route::CarrySteering`:
  each carried in the frame of the declared node nearest it,
  `ResolvedNode::frame`; the first sample's from the document's run), all
  at once, each free to settle within the clearance and a tenth of the
  diameter: kept while that run violates no more than the best so far,
  then more points as the solve adds them. When a sample's run holds off
  a body from a point the segment from the sample before's point would
  pass through it, the run has changed sides: `builds` fails, "it passes
  'Post' on the other side at sample k than at the sample before ...:
  between them it would pass through it -- give it a via on the side it
  should keep";
- `poses` gives every sample: built, its length, its tightest radius,
  taut and reach, its clearance and nearest body, how many steering
  points it took (`steered`), each turned stop (`nodes`), or why it did
  not build.

**Over several studies.** `route_report {studies: [ids]}` (instead of
`study`; both is refused, as is an id listed twice) checks the routes over
each study as above and keeps, per check (by name, node and span), the
worst of them by the rule a study keeps its worst sample by
(`route::WorseOverMotion`: a fail first, then the smallest radius or
clearance, the largest reach to cover, the largest of the rest), naming
its `study` beside its `sample`; a route passes only where it passes over
every study. `poses` holds every study's samples, each with its `study`;
`directions` rows name theirs; the answer lists `studies`. Each study is
checked from where the parts stand: steering and a turned stop are chosen
per study, never carried from one into the next. A route that cannot be
checked over one study is that study's error. A wheel's hose over a heave
with the rack held at full lock either way and at centre is three studies
of one heave ([holding a second
mate](README.md#holding-a-second-mate)). The `route` requirement takes
`studies` the same way.

**One study too.** With `study` alone, every row with a `sample`, and
every row of `poses` and `directions`, names its `study` the same way.

**Off the frame, side by side.** The check is in two steps: the documents
are read on the main thread (`route::PrepareOverMotion`: every sample's
placements, and copies of what the routes and the bodies near them are),
and the rest -- each sample's routes resolved, steered and measured -- is
any thread's (`route::OverMotion` over that work). Samples run side by
side; the rows are folded in sample order afterwards, so the answer does
not depend on the threads. A steered route's sample starts from the sample
before's points, so one route's samples follow each other while another
route's run beside them. Bodies not meshed yet are copied on the main
thread, the triangulation they carry with them, and meshed there
(`collide::CopyUnmeshed`, `collide::WarmOnCopies`): never the shapes the
frame draws, and the mesh a check in place takes.

The route parts are left out of a motion study's own clash sweep: there
they are fixed solids while their clips move, and their clearance over the
motion is this check's.

## Clip sites

`route_clip_sites` answers where clips can hold a run; `clip_route` puts
them there (`src/core/RouteSites.h`, pure over a solved route and its
fields; `src/ui/RouteClips.cpp` in the app).

```
route_clip_sites {route, on: [occurrence paths], spacing_mm?, from?, to?,
                  clip?: {part, frame, seat, bolt?} | reach_mm + width_mm
                  (+ bore_mm?), max_stand_off_mm?, keep_clear?: [paths],
                  spacer?: {part, frame}, study?, rejected?}
```

- **How many supports, and where along the run.** The supports wanted are
  the fewest that leave no stretch between two holds longer than
  `spacing_mm` (unset: the route's `max_unsupported_mm`; neither stated is
  refused). The holds are the stops, as `clip_spacing` counts them; a via
  end of a chain holds nothing and asks nothing. On a tree a breakout is
  held at half the spacing either side of it: the path between two stops
  through it then keeps the spacing however its other branches are clipped
  (conservative, see [known limits](#known-limits)). A branch between two
  breakouts too short or too bent to take the clip that asks for is
  **bridged** when the clips on the branches round it can stand near
  enough: their halves either side shrink by the branch's length, so a
  stretch from a clip through both breakouts to the next keeps the
  spacing. `bridged` lists such branches, and `longest_mm` counts the
  stretches through them. One the neighbours cannot hold stays
  `unsupported`. Between two holds `L`
  apart with `k` supports, support `i` has a **window** -- the places it
  may stand and still leave a spacing a placement of the others can keep:
  no earlier than the far hold less `k - i` spacings, no later than the
  near hold plus `i - 1`.
- **The clip.** `clip` names a part: `frame` its bore (a Frame with a route
  bore; the run passes along its Z), `seat` a Frame on the face it is fixed
  by, its Z out of that face toward what it is fixed to (square to the
  bore within a degree), and `bolt` -- to bolt it -- where the bolt's head
  bears, its Z along the bolt. Its **reach** is the bore's axis to the
  seat's plane, its **width** its box along the bore, its bore the bore
  frame's. Without `clip`, `reach_mm` and `width_mm` are stated (`bore_mm`
  optional: unset, the run's own diameter).
- **Where a clip may sit at all.** The run is walked at half the clip's
  width in each window. A place is turned down (each with its `rule`):
  within a stop's stub and half the clip's width of it (`stub`); where the
  run turns, over the clip's width, more than the **play** the bore leaves
  it (`atan((bore - od) / width)`, at least clip_off_straight's 1 degree)
  -- on a hard line that is anywhere but a straight, so its sites keep off
  each bend by the bend's tangent length and half the clip (`bend`), on a
  hose or cable `turn`. The `od` is the branch's own: on a loom's tree a
  branch is the bundle of the wires it carries, so a clip sized to a thin
  branch is judged there and turned down on a thicker one, whose bundle
  its bore does not pass (`fit`). `clip_route` refuses a clip whose bore
  passes no branch of the run.
- **What it is fixed to.** At each place every body under `on` is asked
  through the route's field (`route::Field`, the meshes the clearance
  check uses) for its nearest point (`collide::Mesh::ClosestTo`, which
  also says when that point is where triangles meet at more than 30
  degrees). The place is a candidate on that body when the run is outside
  it (`inside`), the point is on a face rather than an edge or corner
  (`edge`), the surface's normal is square to the run within the play
  (`square`), and the surface is no nearer than the clip's reach less a
  joint's touch (0.1 mm) or the mesh's deflection (`too_near`: the clip
  would stand in it) and no further than the reach plus
  `max_stand_off_mm` (unset: the reach; `too_far`). Further than the reach
  it **stands off** by the difference: what a spacer or a tab must make
  up. With a clip part, its mesh placed there -- bore on the run, Z along
  it, seat toward the surface, seated on the surface when it seats -- is
  measured against every body under `keep_clear` (unset: every body)
  but the one it sits on, and one that would run into a body is turned
  down (`clearance`); the gap is in the answer. Distances are measured nearest
  box first, each only as far as the least so far and as the two bodies'
  nearest points, found from one to the other, show they come
  (`NearerThan`: a frame's long slivers are walked no further); a least gap above 0
  says nothing crosses, and only whether one body is inside the other is
  left to ask.
- **The answer** is per support: its window, its candidates best first
  (seated before stood off, then nearest the window's middle), and
  `chosen`: one per support such that every stretch keeps the spacing --
  a search best first that backs up a window when the next has nothing
  within the spacing of it; when no choice keeps it, the best of each
  window in order. Each candidate answers `{at_mm, s_mm (along its
  branch), branch, direction, on, body (its index in on's part), foot_mm,
  normal, offset_mm,
  stand_off_mm, clearance_mm?, clear_of?, spans_mm: [before, after]}`, the
  spans to the holds either side as chosen. A window with no candidate is
  listed under `unsupported` with the nearest surface, why it was not
  taken and the stretch left unheld; `longest_mm` is the longest stretch
  the chosen sites leave. `rejected: true` lists every place turned down
  with its `rule` and `reason`.
- The search reads the model and changes nothing (`describe` row
  Deferrable; the document's version and undo stack are as they were), and
  runs [off the frame](#answers-off-the-frame).

### Clip sites over a motion

With `study` (a motion study whose stored run is current and every sample
solved, as `route_report {study}` asks), a candidate on a body that moves
relative to the run's stops is scored over the samples
(`route::ClipSitesOverMotion`): the route with a stop there is solved
where the parts stand, held as a motion holds it
([over a motion](#over-a-motion): cut once), and built at every sample with
the clip riding its body (its frame in that body's frame) and every other
node where `route::ResolveHeld` puts it. The first sample where that run
does not build, or where a span to the clip bends under its radius,
rejects it (`motion`, `sample`, the reason naming the sample); a window
left with none says so. A candidate on a body that keeps its place
relative to every stop is not built again (`over_motion: true`, as on any
candidate scored). Those builds are blind: they do not steer for a
clearance, which `route_report {study}` measures once the clips are in.

### Placing clips

```
clip_route {route, clip: {part, frame, seat, bolt?},
            sites?: [{at_mm, on, body?}] | on + spacing_mm?, from?, to?,
            max_stand_off_mm?, keep_clear?, spacer?: {part, frame},
            fasten?: {size, standard?}, study?, dry_run?}
```

- **The sites** are `sites`, each judged again where it is (the run's
  nearest point to `at_mm`; of the bodies under `on`, the one there
  that holds it -- a nearer one it cannot stand on, an edge or a tube
  turned off square, does not refuse it) and refused naming the rule it
  breaks when none does. `body` names which body of the part `on` places
  it sits on, by its index (get_state's order; each candidate of
  `route_clip_sites` says its `body`); unsaid, a site that two bodies
  under `on` hold is refused naming them (`'Plate' body 0, 'Plate' body
  1`): which one the clip is fixed to is the caller's to say, not the
  nearest's. Or, without `sites`, the ones
  `route_clip_sites` chooses for `on` -- a support with no site refuses the
  call, naming it.
- **The clip's Frames** (`frame`, `seat`, `bolt`, a spacer's `frame`) may
  be ones a Template instance of the clip part publishes, by id, name or
  `{instance, name}` ([published
  frames](../modeling/templates.md#published-frames)): a clip drawn as a
  template places as a hand-made one. One whose instance is suppressed or
  did not build is refused saying so.
- **Each clip** is an occurrence of the clip part, placed with its bore on
  the run (its Z along it) and its seat on the surface -- on a hose or a
  cable, which follows its clip, the bore's Z is the run's direction
  turned square to the surface's normal (no more than the play: the
  `square` rule), so the seat lies flat on the surface or on a spacer
  standing square off it; a hard line's clip lies along its straight, and
  its spacer leans with it (welded or bonded at that angle, its Z the
  seat's normal) so the bolt through the clip's ear stays on the spacer's
  hole: the surface's
  point under the run is found again exactly on the B-Rep (the mesh's is
  within its deflection), and the clip set at the reach off it, so a
  seat lands within a joint's touch. A site that stands off is refused
  unless `spacer` names what fills it: a part whose `frame` is on its face
  against the surface, Z toward the clip, as thick along that Z as the
  stand-off to within half the run's diameter; the spacer is placed on
  the surface and the clip on the spacer. A spacer that does not fill the
  stand-off, or would run into a body under `keep_clear` (the one it stands
  on aside), turns the place down (`spacer`): the same judgement
  (`route::SiteAt`) in `route_clip_sites {spacer}`, in this search and at a
  site given, so a site listed for a spacer is one it stands at.
- **Names.** A clip or spacer is named after its part and numbered on from
  the highest of that part's name in the assembly ("P-clip 4"), so clips
  of several calls never share one.
- **The stop.** The clips' bore frames are inserted into the route where they
  fall, all at once (`ui::InsertRouteNodes`, as `insert_route_node` puts in
  one): a hose then runs through the clip; a stop
  inside a stated span is refused, as insert_route_node refuses it. The
  routes are solved with the stops in the run, once: the assembly solve
  that places the clips leaves them (`ui::RouteSyncHeld`), since every
  route near a clip would be built against a run about to change.
- **What holds it.** A `clip` joint mate where the clip touches the
  surface ([joints and attachment](README.md#joints-and-attachment), its
  faces found where they touch), and the spacer's own to the surface (a
  seat leaning with a hard line dips an edge into a round surface and
  crosses it there: held by the seat's face and the one it faces); or,
  with `fasten`, a bolt through the clip's `bolt` frame and the holes
  already in the clip and the surface (`fit_fastener {through}`, its size
  and standard), whose fastened mates hold it. Drilling them is refused
  here: a drilled hole is an edit of its own part, outside this one undo
  step -- `fit_fastener {through, holes: drill}` first. Either makes the surface's part
  an input of the route ([solving off the frame](#solving-off-the-frame)):
  the joint or the bolt ties the clip's occurrence to it, so a heavy
  feature building in that part holds the route's solve, and
  `route_clip_sites` and `clip_route` themselves wait, as `add_route`
  does, for any build while an assembly is in front (they read the bodies
  of the parts `on` names).
- **One undo step**: the clips, spacers, stops and joints (or bolts), each
  step folded into the first; a refusal part way -- a joint whose faces do
  not touch, a bolt that does not fit -- takes the whole step back and
  says which clip. `dry_run` answers where each clip would go and places
  nothing. The answer is `clips` [{at_mm, s_mm, on, stand_off_mm,
  position_mm, occurrence, spacer?, node, mates, fasteners?}] beside the
  route as `list_routes` gives it, with its checks; a clip's
  `stand_off_mm` is measured to the exact surface (the search's, to the
  mesh, is within its deflection), so a dry run says what a spacer cut to
  length fills -- a hard line's clip off its straight by the difference
  fails `clip_off_straight`.

## The route part

The assembly document has no features of its own, so a route writes a PART,
the way `add_fastener` does (`src/ui/RouteActions.cpp`):

- `add_route` makes a part slot named after the route in the `Routes`
  folder (`ui::kRoutesFolder`), without switching tabs, and places one
  occurrence of it, fixed, at the assembly's origin. The part holds a
  `Curve3D` (`bent_path` through the corners, or `hermite`, in the
  assembly's frame) and a `Pipe` of the section per [branch](#branching)
  -- one for a chain -- with its material, its colour and, when the type
  has a `kg_per_m` (or the loom's wires do), a mass override of kg/m x the
  length. It is complete on its own: it opens, exports, draws and weighs
  without the assembly.
- The part carries `route: {assembly, route}` (`Document::RouteOwnerOf`).
  Its content is the route's output:
  - an RPC that changes it is rolled back and refused, naming the route to
    edit instead (`remote::RoutePartEditRefusal`, run after every call and
    every call of a batch);
  - a mate to it is refused, as is moving, unfixing or removing its
    occurrence (`remove_route` removes the route, its occurrence and its
    part). A joint mate to it is taken: it holds, never drives
    ([holding mates](solver.md#holding-mates)), so a clamp on a hose that
    nothing else places follows the run.
- `check_attachment` reads a built route as a hold
  ([joints and attachment](README.md#joints-and-attachment)): its part is
  held by the parts its stops are frames of, and holds them to each other,
  as a hose is what holds a tee between two runs. A via point holds
  nothing, and a route in error holds nothing.
- The part's version is left out of what `AssemblyPartsStale` compares, so
  the route's own write never asks for another solve: one solve per edit,
  which `test_route.cpp` counts.
- A write that would put exactly what the part holds writes nothing, so a
  project opened and solved reads clean.
- A write that changes the run replaces each `Curve3D` and `Pipe` in
  place, keeping their ids, so a joint mate, a measurement or anything
  else naming the hose's faces still resolves after `set_route`
  (`tests/route_part_ids_smoke.py`). Only a change in the number of
  branches rebuilds the part with new ids.

## Openings

A hose through a firewall, a loom through a cover, a bracket through a
shield: each needs a hole in the panel, sized to what passes with a gap
round it, that moves when what passes moves. A part cannot read the
assembly ([in-context editing](README.md#in-context-editing)), so the
assembly writes it: an **opening** is an object of the assembly, like a
route, that names a panel and what passes through it, is solved after the
mates and the routes, and writes its cut into the panel's part as one
feature (`src/core/Opening.{h,cpp}` solves; `src/ui/OpeningActions.cpp`
keeps the part in step).

`Opening` (`src/core/Occurrence.h`, beside `Route`, the same id space,
snapshotted by assembly undo):

- `panel {occurrence, inner_path?, body_id?}`: the placed part that is cut
  and, in a part of several bodies, the one (by the feature that made it).
  A panel placed mirrored, a sub-assembly without the part named in it, and
  a route's own part are refused.
- `through`: `{route, branch?}` (every branch of a tree, or the one) and
  `{occurrence, inner_path?}` (a part, or everything in a sub-assembly).
- `clearance_mm`: the gap left all round. Unset, a route's own
  `clearance_mm`; with neither the call is refused: no gap is right for
  every panel.
- `shape`: `round` (the smallest circle round the passing region),
  `outline` (the region itself) or `rect` (its box in the face's own
  directions). A route defaults to `round`, a part to `outline`.
- `min_web_mm`: openings of one body left with less material between them
  are made one. Unset, twice the wall there.
- `study`: a motion study of the assembly; the cut passes what passes at
  every pose of it too ([over a motion](#an-opening-over-a-motion)).
- `allowance {for: grommet | edge_trim, part?, mm?}`: what is fitted in the
  cut ([the grommet](#allowance-and-the-grommet)).

### How an opening is solved

`opening::Build` crosses each branch's solved centreline (in the panel
part's frame) with the panel body: each entry and exit is a crossing, its
faces flat and parallel (a curved face or a wall that is not one thickness
there is refused naming it; so is a run grazing the face). The passing
region on the entry face is the hull of the tube's section, grown by the
clearance, where it enters and where it leaves, so a run crossing at an
angle leaves the hull of two ellipses offset along its lean, not one
ellipse. `round` is exactly the circle of the diameter plus twice the
clearance for a square crossing, else the smallest circle round that hull;
the regions are polygons in the face's plane (Clipper2). Something in
`through` that does not cross the panel is the opening's error, naming it
and its distance from the panel; the feature keeps its last cut, as a
route's part keeps its last run. One in error since its project opened has
no last outline to keep: the feature stays as saved, and the other
openings through that body are not written until it solves or goes.

A part passing through is measured where it overlaps the panel's body
(a non-destructive common): at each overlapping piece the wall is the
thinnest span of the body's planar faces through it that it reaches a face
of (where a floor steps from one thickness to another there is none, and the
part is refused as at a wall that is not flat), and what of the part
lies between the wall's two faces is meshed and projected onto the face
(`opening::Build`, `Shadow`); each island of that shadow is a crossing, its
outer boundary grown by the clearance (and by the mesh's chord deflection
where the part has curved faces). A part that only touches the panel is
refused saying so; one clear of it names its distance.

Openings of one body nearer than the larger of their `min_web_mm` (unset,
twice the wall) are united, and an outline holding another takes it in
(`opening::Merge`); the gap between two that are merged is filled, so the
web left is never a sliver. An outline that reaches past the face's outer
edge is a notch: the cut removes what it covers, and the answer says
`notch: true` with `web_to_edge_mm` 0.

It solves against the panel's body as it is BEFORE the opening's feature
(`BodiesBefore`, `src/core/features/OpeningFeature.cpp`: the regeneration
cache's entry for the feature before it, or, for a part an open installed
from saved geometry, which has none, the history up to the feature rebuilt
on a copy), so the cut never reads itself. A rebuilt history is kept by
its chain hash, the regeneration cache's own key, so it is rebuilt once and
not at each solve: every route edit ends in the openings' sync, and on the
car's undertray each rebuild took seconds. Its key is the opening's definition, the panel's placement,
the panel's history up to the feature (`Document::ChainHashAt`) and what
passes (a route's solve key, a part's tip chain hash, configuration and
placement): a solve that moves none of them does no work, and one whose
outlines come out the same writes nothing. Each opening's solve is kept by
that key, and each gap measured by the key and the panel's chain hash as
built (`MemberSolves`, `GapStore`), so an undo or a redo that brings back
an earlier definition solves nothing, and an opening that does not solve
is not solved again at every sync.

### The Opening feature

One `Opening` feature per panel body holds every opening of it from one
assembly (`owner {assembly}`, `body_id`, `cuts`: per face crossed, a plane,
the wall's depth, the openings it serves and its loops, whole circles or
closed polylines, in the part's frame; `key`, the solve it came from).
`Execute` reads only that: each cut's loops are a prism through the wall
from half a wall outside the face, subtracted from the body. So the part
opens, exports and draws without the assembly. The solve writes one cut a
face and joins outlines that meet, so a file listing a cut, or an outline
of one, twice is damaged and refused.

- It goes last in the part, before a `FlatPattern` that ends it. A new one
  or one taken out shifts the indices the part's undo stack holds
  (`Command::ShiftFeatureIndices`), so the part's undo is unaffected.
- It is rewritten in place, never replaced, and only when its cuts differ
  from what the part holds at 0.01 mm (`opening::SameCuts`). The assembly's
  write asks for no second solve: the written parts' versions are recorded
  as solved, as a route's part is.
- On open, a feature whose `key` matches what the solve would read is
  taken as current without solving; its report is made when
  `list_openings` asks, with those of every other opening of that body.
  So is the report of a solve that writes nothing (the same outlines from
  other inputs: the feature keeps its key, and each open solves it once
  more): its gaps are a Boolean a crossing, 0.1 s of the FS car's open on
  the frame, for a report nothing had asked for.
- Its content is the assembly's: an RPC that changes it is rolled back and
  refused naming the opening and the assembly (`ui::OpeningEditRefusal`,
  after every call and every call of a batch, beside the route part's
  check).
- A panel part placed more than once is cut once; `also_shown_by` names
  the other placements. A panel in two assemblies takes a feature from
  each.
- An opening removed takes its cut out; the feature goes with its last
  opening.

The answer (`add_opening`, `set_opening`, `list_openings`) gives each
opening its panel's `part_id`, `body_id` and `feature`, its `crossings`
(`at_mm` and `normal` in the assembly's frame, `angle_deg` from the
normal, `thickness_mm`, and `gap_mm`: the least gap actually left,
measured on the built panel near the crossing, 0 where they touch), its
`outlines` (`area_mm2`, `notch`, `web_to_edge_mm`, `web_to_other_mm`,
`open_fraction` of the face, `merged`), `also_shown_by` and `error`;
`errored_openings` beside it.

### A route through its opening

A route keeping a `clearance_mm` would fail it against the panel it
crosses, or be steered round it, before the opening exists and after: the
panel is in the way where the run passes, and the cut is the run's
consequence, not its input. So the clearance field
(`route::Field`, `src/core/RouteField.cpp`) treats a panel an opening lets
the route through apart (`Field::Own` marks it 2):

- It is measured as its body is BEFORE the openings' feature
  (`BodiesBefore`, as the opening's own solve reads it), keyed by the
  history up to it (`Document::ChainHashAt`), so the run never depends on
  the cut and one pass settles -- mates, routes, openings, the panel's
  regeneration. A part opened from its saved geometry is measured and keyed
  the same way: read from the regeneration cache alone, it was measured cut
  and keyed by its tip, and every route near a panel missed its [saved
  key](#a-saved-solution) and was solved again at each open.
- Along the run, the stretch whose centreline is inside the panel, widened
  either way by (r + the distance looked to) / sin(angle to the face), is
  not measured against it: within that reach the tube comes near the face's
  plane only because it passes through the hole there. Beyond it the panel
  is measured as any body is, so a run that then lies along the panel still
  fails its clearance naming it.
- The stretch is found on the whole centreline (`Crossed`): also where the
  wall is thinner than the 2 mm between two probes, and next to a stop,
  where the run is not measured but still passes (`Probe::measured`).
- Which routes an opening lets through is part of the field's key: adding
  or removing one solves the route again.

The gap the run actually has in the hole is the opening's own `gap_mm`.

A call that reads or edits openings waits, as the route verbs do, while a
part they read builds (`RouteInputParts` holds every panel and every part
let through); `get_state` of a panel part waits for its assemblies'
openings.

### An opening over a motion

A wishbone through the body needs the hole its whole swing passes, not
the one at the pose the assembly stands in. With `study`, `opening::Build`
runs at the standing pose and at every sample of the study: the assembly
posed as the sample leaves it (`route::PosedAt`), each part let through
where it stands there, each route held as a motion holds it and built
there (`route::OverMotion`, `route::ResolveHeld`), all in the panel
part's frame at that sample -- a panel that moves takes its hole with it.
`opening::Unite` unites the regions per face: each sample's swept to the
next sample's along the step between their centres (a Minkowski sum with
that segment), so a coarse study still opens what passes between two
samples; each island of the union is one crossing, shaped as the opening
asks, and a face nothing moved on keeps its outline exactly. `gap_mm` is
the least over every pose, `gap_sample` the sample it is at, `poses` how
many were united.

The poses are solved by the opening, not read from the study's stored
run: that run's inputs hash the panel's bodies, so the cut it makes would
leave it stale at once. The study runs without its clash check
(`motion::Run`), keyed by the study's definition, the assemblies'
placements, mates, relations and configurations, and every part's history
up to its Opening features (`MotionKey`); openings over one study share
the run, and a solve that moved none of that runs nothing. A sample that
does not solve, a route that does not build at one, and a study removed
are the opening's error; the cut keeps its last outline. Run the study
again after the cut to see its clashes clear.

### Allowance and the grommet

A hose through a firewall goes through a grommet: the hole is the
grommet's, not the hose's plus a gap. `allowance {for: "grommet", part}`
names a placed part (a top-level occurrence) with one Frame whose route
block states `panel_hole_mm`, the hole in a panel it is fitted in, beside
its `bore_mm`, the hole the run passes ([route points](#route-points)).
The opening lets one route through; its run is crossed bare and the hole
is the circle of `panel_hole_mm` round the centre of the run's section
there, which must lie inside it. `clearance_mm`, a shape other than round
and a `study` are refused with it -- none is read. The grommet is seated
there: its Frame's origin on the face the run enters, its Z out of the
panel there, its X the face's own, riding the panel's occurrence as a
fastener rides its hole (`attached_to`, no seat), so it moves with the
panel and the next solve moves it with the run. A grommet fixed, mated,
riding something else, or the panel itself is refused.

The route's `fit` rows gain one at each grommet it passes, its run's
diameter against the grommet's `bore_mm` (`ui::OpeningFitChecks`, in
`list_routes`, `route_report` and the failing rows), and the opening's
answer carries `grommet {occurrence, frame, panel_hole_mm, bore_mm,
run_mm, fit}`. The clearance field does not measure the route against
its grommet (`FieldLeaf::fitFor`, marked 1 as a stop's fitting is).

Without a part, `mm` is what the trim adds to the clearance all round:
an edge trim pushed onto the cut edge, or a grommet the model does not
place.

### Openings in the GUI

**Opening** on the assembly toolbar (`###tb_opening`, `assembly.opening`;
`src/ui/OpeningTool.{h,cpp}`) is a toggle with a tool window: pick the
panel, then each route or part that passes through it (a second click
takes one out), in the viewport or from the window's lists. The clearance
is derived until one is typed -- a route's own `clearance_mm`, else a
tenth of what passes across (a run's diameter, a part's smallest extent)
-- and the shape is the kind's until one is chosen. The outline it would
cut is drawn on the panel's face before Add (`ui::PreviewOpening`: the
standing pose, unmerged, written nowhere), and Add is refused, saying
why, while it does not solve. While a route is dragged, every opening it
passes is drawn where the live run crosses the panel
(`UpdateOpeningPreviews`, from `RouteSession::live`); the cut is written
on release, as the route's part is. The Model panel lists each opening
under its panel's row: a click opens it in the tool to change, the menu
removes it. A study and an allowance are set through the RPCs or the SDK.

## Where the solve runs

Routes solve after `assembly::Solve`, in `ui::SolveActiveAssemblyReport`,
so they see the placements after flexible sub-assemblies collapse and
riders seat; and in a project variable's edit, for every assembly it moved.
The core is `route::Resolve` and `route::Build` (`src/core/RouteSolve.h`):
pure, reading the occurrences' placements and returning the centreline and
the checks. `SolveCore` does not change.

What a solve costs:

- **An assembly without routes** pays one test of an empty list.
- **A route whose key did not change** pays its resolve and a hash. The key
  is the route's content, its section, every node's resolved frame, label
  and occurrence, and the solver's revision (`route::kSolverRevision`); it
  is unchanged, so nothing is built, and the part is written only if
  something else changed it since the route last wrote it (and then only
  when it no longer holds that run).
- **Positions are keyed to the nanometre.** A node's frame and a field
  body's placement enter the keys rounded to 1e-6 mm (axes to 1e-9), the
  tolerance a settled run is compared at: a placement solved again, or
  read through a flexible placement's inner poses, lands a few ULP off and
  builds nothing. On the Formula Student car each toggle of a
  suspension's `flexible` or its configuration had re-solved 7-11 routes
  on the frame (5-8 s, every one landing on the run it had).
- **A route whose key changed** pays its build (microseconds a span, no
  kernel) and its part's regeneration of a Curve3D and a Pipe per
  branch.
- **A stop that turns, or a soft via,** multiplies that: every direction
  tried builds its branch and settles the branch's soft vias, a taut search
  of some 600 members of the family a span. Most spans of a try are those
  of the try before, so a build remembers the taut spans and least radii it
  worked out, by their ends to the bit (`hermite::Remember`), and the
  members are measured several points at a time with the same rounding.
  With a soft via to settle, a stop's directions are tried several at once
  (the next ones its search may ask, `hermite::RememberLanes`), and a
  steering try holds the stops where the run it starts from turned them,
  turning them again once at the end. The first two leave the run as it
  would be without them, to the bit; the third is another search, which
  gave the runs of before on every hose of a sample of fourteen. A hose with both ends turning, five vias
  and a clearance takes 5-45 s (it took 35-270 s).
- **A route with `clearance_mm`** pays, unchanged, the field key over the
  bodies in its box -- the assembly flattened once a pass for every such
  route -- and, changed where its solve asked
  ([below](#what-a-solve-asked)), one measurement of its blind run against
  the meshes there; steering only when that run comes too near
  ([clearance](#clearance)).

### Answers off the frame

`route_report` and `route_clip_sites` read the documents on the main thread
and answer from a `route_report` or `route_clip_sites` job
([long operations](../ui/long-operations.md#the-registry),
`remote::ParkRoutingRequest`): the call waits parked
([requests that wait](../architecture.md#requests-that-wait)) while the app
goes on drawing, and answers for the assembly as it was asked, whatever is
edited meanwhile. `clip_route` finds its sites on a `clip_route` job the
same way; its handler then runs and places them on the main thread as one
undo step, and is refused, changing nothing, when the assembly or any
document was edited since it was asked. The run with its new stops is
solved off the frame first ([route edits](#route-edits-off-the-frame)).
Place clips in the panel does the same under the progress bar.
`clip_route` is refused in a `batch`. Inside a
`batch` the other two answer in place as before. A `route` requirement's
measure reads the report on the main thread and solves and measures it on
the check's worker
([checking is a job](../requirements/README.md#checking-is-a-job)). On the Formula Student car a
report over one study held the frame 10 s and a loom's search up to 3 s.

### Route edits off the frame

An edit that solves a route or an opening -- `add_route`, `set_route`,
`set_route_wires`, `insert_route_node`, `clip_route`'s placing,
`add_opening`, `set_opening`, `remove_opening`, the Routes panel's edits,
the via drag and the port-to-port drag, and the Opening tool's Add or Apply
and the panel's Remove opening -- solves on a `route_edit` job
(`ui::StartRouteEdit`). The trial also notes each opening whose solve is
not kept (`ui::OpeningAsks`); the job solves those after the runs, and the
landing finds them. One solved over a motion study's poses is solved in
place. The cut written into the panel's part, that part's regeneration and
the gaps of a new outline, measured on the panel as built, stay on the
frame. The edit is made once as a
trial: `SyncRoutes` and `RouteBuildRefusal` only note what they would
build, the assembly and its undo history are put back -- copied back
into the same storage, so a route, opening or occurrence a caller holds
across the edit (the Routes panel drawing the route it edits) stays where
it was -- and every other document must be as it was (else, or when nothing needs solving, the edit
is made in place at once). The job builds those runs into the run store
(`route::RunStore`). When it lands the edit is made again on the main
thread, as one undo step, and finds every run in the store: the answer is
the one the edit gives in place, with nothing built on the frame. It is
refused, changing nothing, when the assembly or any document was edited
meanwhile (`ui::kRouteEditOvertaken`), and cancelled
(`cancel_background_job`, or the Routes section's bar) it is not made.
An RPC waits parked; inside a `batch` it is made in place.

Left on the frame: an occurrence drag that drops a clip onto a run (its
stop is part of the drag's undo step), and the solve that follows a mate,
a move, a variable, a route type or an undo. Those edits are already
made when the routes solve, and their own answer must say which routes
broke (`errored_routes`). Off the frame, that answer could only say
`routes_pending`, and the next call would wait for the job anyway: a
caller posing a flexible placement and then rendering it waits as long
either way. A caller that only wants to SEE routes at many poses -- a film
-- poses a copy instead and has them drawn carried or solved there, never
written ([routes at a display
pose](README.md#routes-at-a-display-pose)). On the FS car a new pose of the steering rack held the frame
3.3-4.4 s (median 3.8 s, 4.2 s of CPU), most of it the route parts'
tubes regenerated, each hollow `Pipe` then a boolean of two sweeps; built
from the sweeps' faces, it holds it 0.5-0.95 s (median 0.6-0.9 s over two
runs, 1.0-1.4 s of CPU), about half of that the 10 runs solved
([known bugs](../known-bugs.md#a-new-pose-of-a-placement-its-routes-pass-costs-under-a-second)).

Placing a clip's joint finds the faces it touches (`attach::TouchingFaces`)
with the bodies' meshes kept in the attachment check's cache, and meshes
and measures only the bodies whose boxes come within the touch of the
clip's or spacer's ([joined where they
touch](README.md#joints-and-attachment)): a spacer on the frame meshes the
few tubes it is near, not its 99.

On the Formula Student car, `clip_route` with a clip and a bolted spacer
on the LV harness held the frame 6.6 s the first time in a session and
2.8-3.3 s after, then 2.8-4.2 s and 2.1-3.1 s, 2.3 s of each the spacer's
joint finding the faces it touches; it now holds it 0.85 s and 0.34-0.55 s
(1.6 s of CPU), the rest the stops, the bolt (0.1 s) and the solves. The
answer, the joints' faces and the routes are the same. What a clip on a
run through an opening adds -- the cut written into the panel's part, its
regeneration and the gaps of a new outline -- is still made on the frame.
The first `set_route` of a clearance held it 5.1 s and now 0.7 s. The answers
are the same. `set_opening` on a side skirt's opening held it
0.26-0.43 s, its undo 0.3-0.44 s (the session's first 1.2-1.5 s) and its
redo 0.3-0.37 s; now 0.1-0.21 s, 0.15-0.24 s and 0.08-0.15 s.

### What a solve asked

The region a solve may read is a tube 50 mm and more wide round its blind
run, and a clip put on one hose stands in the tubes of every run near it.
What a solve asks is narrower: each question is whether anything is nearer
a point than the least so far (`Field::Least`), and a body further from
every point asked than the answer could not have changed it. The solve
notes its points, in 8 mm cells, each with how far from it a body could
have mattered (`route::Asked`, `src/core/RouteAsked.h`), and a hash of the
bodies within that of them and of the stretches of other runs there -- what
and where they are, to the bit.

The runs solved lately are kept by everything else their solve read: the
route's content, its nodes to the bit, its steering seeds
(`route::RunStore`, 192 MB, the least lately used dropped first). Before a
route is built the store is asked for a run of the same inputs whose hash,
taken over the bodies there are now, is the same; that run is the one the
build would give, bit for bit, and nothing is solved
(`route::BuildStored`). So a body moved in a route's region but away from
all it asked re-solves nothing, an undo brings back the run it left, and
[a report over a motion](#over-a-motion) -- which builds every route the
one asked yields to, at every sample -- builds each once however many
routes are reported. A run read from a file has no note of what it asked
and is solved again the first time its field key differs. The job off the
frame solves without the store. Held by
`test_route_field.cpp` against `route::BuildCount`, with each run compared
to one built afresh. On the Formula Student car the 33 reports of its
suspension studies went from 272 s of CPU to 110.

### A pose seen before

A route keeps the last four runs it had (`Route::recent`), each with the
keys it was solved at. When its keys match one of them -- an undo, or a
mate set back to a value that lands its parts within a nanometre of where
they stood -- it takes that run as it keeps its last one when nothing
moved (`ui::SyncRoutes`, logged as "given a run they had"), and its part
is written with the bits it held then, which its regeneration cache still
has: nothing is built or swept again. A route's part keeps `5 × features`
evaluations in that cache, the remembered runs and the current one, not
the 256 a part keeps, since each holds a tube and its tessellation. Held
by `test_route_saved.cpp`.

On the FS car the steering rack set back to the value it just left takes
every route's run back in about 0.17 s, where a new value builds the 10
routes it moves again in about 0.5-0.9 s: the loop solve puts it back to
1e-11 mm. Set back over another value in between (5, -5, 3, 5) its tie
rods keep a spin 5e-5 apart and the routes are built again
([solver](solver.md#the-same-inputs-give-the-same-pose)).

### A saved solution

A route's run is kept with the project, so an open does not solve it again
(`src/core/io/SerializeRouteSolutions.cpp`). The directory form writes,
beside each route's file, `routes/<id>-<slug>.solution.json` and `.bin`:
the whole solve's answer (`route::Solved`: the centreline, its branches,
checks, steering points and the region it read, every number exact) and
the two keys it was built at -- the resolution key above and, for a route
keeping a clearance, the field key over the bodies in that region. A load
puts the run back on the route with its keys, and the first solve then
compares them as it compares a run made in the session: both match, and
the route builds nothing. On the Formula Student car (46 routes, 35 of them
keeping a clearance) the open's route pass went from 9.0 s of solving and
meshing to the field key's flatten, about 0.15 s, and `open_project` from
12.3 s to 3.8 s.

- **The keys are the same in every process.** A node's frame is the
  placement the solve read; a body in the field is its part's chain hash
  (`Document::TipChainHash`, what [baked
  geometry](../versioning/README.md#baked-geometry) is checked against, less
  the datums at its end, which change no body: a Frame added to a part
  solves no route near it; a panel an opening cuts, the chain hash before
  the opening's feature: [a route through its
  opening](#a-route-through-its-opening)), its body index, its hand and its
  placement -- not which document instance
  holds it (`route::Leaves::Key`). A part with no chain hash (a heavy
  feature not yet built) keys on its instance, salted per process, and so
  never matches a saved key: that route builds.
- **A stale key builds.** An end moved on disk, a part edited by another
  project, a new solver revision: the key differs and the route is solved
  as any edit solves it. A solution file that does not read (torn, its bin
  the wrong size) is dropped with a warning and the route builds; one from
  another solver revision is read as none.
- **A run solved again to within a nanometre leaves its part alone.** A
  solve from another start can land a few ULP off the run the route's part
  holds; the part is written only when a point or tangent moved more than
  1e-6 mm (`SameRun` in `src/ui/RouteActions.cpp`), so its input hash --
  and every requirement reading the assembly -- stays current on an open
  that changed nothing. A run within that nanometre of the one the part
  held as saved is written as those bits (`Route::settled`, kept at the
  first write while the part reads saved): a route moved away and back --
  its end on a corner a motion study left at a sample -- reads as saved
  ([solver](solver.md) does the same for poses).
- **Derived, as a study's result.** Written only when its bytes differ,
  never into the single-file form (an autosave's), and kept out of the
  project's history ([saved results stay out of the
  history](../versioning/README.md#saved-results-stay-out-of-the-history)),
  so a clone solves its routes on its first open.

### Solving off the frame

What an open does have to solve -- a route whose saved run is stale, or a
project saved before runs were kept -- does not hold the frame. An open a
person starts (`StartOpenProject`'s adopt, under `ui::RouteSolvesOffFrame`)
leaves the routes `SyncRoutes` would build to a `route` job
([long operations](../ui/long-operations.md#the-registry)); the saved runs
stay drawn and listed until it lands, under the one progress bar at the top
of the Routes section, which also cancels it.

- **The main thread hands over, the worker does the rest.** The main
  thread resolves each route (as every solve does) and, when one keeps a
  clearance, flattens the assembly once (`route::Leaves`) and hands the job
  its leaves by value: each body's box, placement, identity and a handle on
  its shape. The worker takes each route's region from its blind run
  (`route::BlindReads`, which for the loom relaxes its soft vias), keys it
  (`route::KeyOver`, `Leaves::Key`'s hash over the copies) and finds the
  bodies there (`route::Meeting`); a body the collision cache has meshed
  is shared as it is (held by the job from the start, so the cache letting
  it go changes nothing), any other is meshed from a deep copy made on the
  frame before the job starts (`collide::CopyUnmeshed`), since the copy
  reads what the frame's mesher writes. Then it solves every route on
  every core. The meshes it made are filed under the originals
  when it lands (`collide::Adopt`), so the next solve on the frame finds
  them.
- **It lands only on what it was solved for.** Its finish applies the runs
  when the assembly in front and every document are as they were when it
  started (their versions), writes the parts, and leaves the rest to the
  next solve; another project, another tab or an edit in between drops its
  runs, and an edit asks for the routes again, off the frame.
- **Every answer waits for it, parked.** Every RPC but `ping`,
  `frame_stats`, `background_jobs` and `cancel_background_job`
  (`ui::LandsRouteSolves`) lands it first (`ui::LandRouteSolves`, from
  `HandleSemantic`), as does any solve of the assembly in place, so
  `list_routes`, `route_report` or a check over a route never reads a run
  still in flight. Landing joins the worker, so a call that arrives while
  the job runs is PARKED until the worker is done (`JobGate`,
  [requests that wait](../architecture.md#requests-that-wait)) and only
  then dispatched: joined on the main thread, a call after the FS car's
  open held the frame for the whole solve. The frame and every other
  connection's calls go on meanwhile (`tests/route_wait_smoke.py` holds
  the job with `LOBOLE_TEST_ROUTE_MS` and counts a second connection's
  pings answered while a `list_routes` waits). `open_project` itself
  solves in place: its caller asked for the project as it stands.
- **Nothing is solved against a part still building.** While a part the
  routes read builds a heavy feature off the frame
  ([heavy features](../ui/long-operations.md#heavy-features)),
  `SyncRoutes` solves nothing and says so (`RouteSyncReport::deferred`):
  those bodies are about to change, and landing moves the world again.
  The parts an assembly's routes read (`ui::RouteInputParts`) are those
  placed by the occurrences their nodes name, and by every occurrence a
  mate, a relation or an attachment ties to one of those, however long
  the chain -- what can move a stop -- with the parts any of them copies
  from (Derived and hole pattern links); a route keeping a
  [clearance](#clearance) reads every part its assembly places. The rule
  is conservative where it cannot tell (a tied occurrence counts though
  it is fixed); a build of any other part holds nothing up, and the
  routes are solved at once. The assembly that asked is remembered, and
  once none of its parts builds one `ui::PollDeferredRouteSolves` solves
  it -- the one in front off the frame, any other (a variable's edit
  follows them all) in place, whichever tab is in front.
- **A call waits only for the routes it reads.** While an assembly's
  routes are pending (`ui::RoutesPending`: its solve deferred, or a part
  they read building), a call that reads or edits them
  (`ui::ReadsRoutes`) waits PARKED for the builds and the solve after
  them, as for a running job, so `add_route` and `set_route` answer the
  run they made and `list_routes` never the one from before the edit.
  The route verbs read the assembly in front's routes (`add_route`,
  `set_route` and `insert_route_node`, which may name new stops, wait for
  any build while an assembly is in front); the BOM, requirements and
  drawing calls any assembly's. `get_state` has no route section: it
  reads a route only as the bodies of a route part, so it waits only when
  the part it describes is the route part of pending routes, and answers
  every other part at once. The route reads (`list_routes`,
  `route_report`, `list_openings`, `route_clip_sites`) are `BuildAware`:
  this is the only wait they take, so a build of a part no route reads
  holds none of them. A call that reads more than routes -- a move, a
  solve, a measure -- waits for any build first
  ([calls while features build](../ui/long-operations.md#calls-while-features-build)),
  so it answers its routes solved; one that moved parts while its routes
  were still pending all the same says so in its own answer
  (`routes_pending`, beside `errored_mates`) rather than list routes it
  did not solve. A harness
  view drawn meanwhile shows the run before until the solve lands; the
  requests for its sheet wait (`tests/route_spans_smoke.py`,
  `tests/test_route_deferral.cpp`).

### A problem as a file

`export_route_problem {routes, path, margin_mm?}` writes what the solve of
some routes reads to a folder, and `solve_route_problem {path}` solves them
from the folder alone, in any instance: a run that comes out wrong on a large
assembly can then be studied, timed or kept as a test without it. The answer
is the assembly's own to the last bit, which `digest` (a hash of the run's
samples and rows) shows at a glance.

`problem.json` holds the routes with their sections and their stops as
resolved, the region the solves may read, and the runs of the other routes
that reach into it, before and after them in the solve's order;
`problem.bin` holds the bodies whose boxes meet that region, as the
triangles, edges and planes the solve asks (`collide::Raw`). `margin_mm`
takes in the bodies within that of the routes' nodes too, for a search that
looks further than a solve does. A solve that reads past the region is
refused, never answered as if nothing were there. Written by another version
of the problem's form, a folder is refused; it is an exchange with this
build, not a document. The same struct in memory is `route::Problem`
(`src/core/RouteProblem.h`), and `ui::RouteProblemRead` reads one off a
document.

It holds the standing pose: not a motion's poses, nor the panels an opening
is cut in. `tools/route-problem-fixtures.py` writes the ones `tools/bench.py`
times ([the workloads](../performance/README.md#the-workloads)).

## Errors

A route whose node does not resolve (an occurrence gone, a frame deleted,
an occurrence the active configuration suppresses or hides), whose line
cannot be bent, or whose flexible run bends tighter than its own radius
(no tube can be swept along a run that folds through itself: a bend under
the type's minimum but over the tube's own radius is a `bend_radius`
finding, this is not) is errored, naming the node or the place, and its
part keeps the last good run.

- Every answer that carries `errored_mates` (a move's, in its `solve`)
  carries `errored_routes` [{id, name, error}] beside it when the
  assembly has routes, and `failing_routes` [{id, name, failing}] when a
  route's solve fails a check (a `clearance` a moved body broke, a
  `bend_radius`): the failing checks' names, the rows in `route_report`;
  the route RPCs answer them themselves.
- A part edit that removes or breaks a Frame a route stops on says so in
  its own answer: a `regen.assemblies[]` row {assembly, failed: [{owner:
  "route 'Line'", id, error}]}, `regen.ok` false
  (`tests/regen_honesty_smoke.py`). The route itself errors when its
  assembly next solves (on activation, as for any part edit).

## Undo

`add_route`, `set_route` and `remove_route` are each one assembly undo
step. The route part follows the routes restored (`ui::RestoreRouteParts`):
an undo that brings a route back makes its part again, one that takes it
away deletes its part, and a run that differs is rewritten. Only these make
or delete a route's tab -- a solve never does -- so `add_route` and
`remove_route` are refused inside a batch, whose rollback could not take a
tab back; a route whose part is missing outside an undo is errored, saying
so. A project route type is undone with
the project's variables.

## Saved form

An assembly writes `routes/`, one file per route, its ids in the index's
`routes` (inline `routes` in the single-file form), each
`{type: "Route", id, name, kind, route_type | section, nodes,
slack_pct? | fixed_length_mm?, spans?, max_unsupported_mm?, clearance_mm?,
priority?, bundled_with?, segments?, wires?, sleeve?, fill?, part_id,
occurrence}` (a loom writes
neither `route_type` nor `section`), a node `{id, name?, stop: <mate
connector>, swivel_deg?, about? | via: {occurrence, inner_path?, point_mm, radius_mm?}}`, a wire `{name, from, to,
wire_type? | od_mm + kg_per_m, gauge_mm2?, colour?, part_number?}`. A
segment list that is not a tree, or a wire not from end to end, is refused
on load as at the call. A Frame writes its `route` block; a
route's part writes `route: {assembly, route}`; `project.json` writes
`route_types` (an entry `verified: true` only when it is). Each is refused on load when malformed: an unknown kind, a
stop that is not a Frame, a section stating both minimum bends or neither,
an unknown key ([../versioning/format.md](../versioning/format.md)).
Beside a route's file the directory form keeps its last run, derived
([a saved solution](#a-saved-solution)).

An assembly writes `openings/`, one file per opening (inline `openings` in
the single-file form), each `{type: "Opening", id, name, panel
{occurrence, inner_path?, body_id?}, through [{route, branch?} |
{occurrence, inner_path?}], clearance_mm?, shape?, min_web_mm?, study?,
allowance? {for, part?, mm?}}` (`study` and `allowance` v284); a panel
part writes its `Opening` features ([the Opening feature](#the-opening-feature)).
An unknown shape or allowance, a `through` naming both or neither, a
negative clearance, and an allowance with both or neither of `part` and
`mm` are refused on load. A Frame's route block takes `panel_hole_mm`
(v284), refused when it is no wider than `bore_mm`.

## RPCs

`add_route`, `set_route`, `insert_route_node`, `remove_route`,
`list_routes`, `route_report`, `list_route_types`, `add_route_type`,
`set_route_wires`, `export_route_cut_list`, `route_clip_sites` and
`clip_route` ([clip sites](#clip-sites)), `add_opening`, `set_opening`,
`remove_opening` and `list_openings` ([openings](#openings)),
`export_route_problem` and `solve_route_problem`
([a problem as a file](#a-problem-as-a-file)), `propose_route`
([a proposed path](#a-proposed-path))
(`src/remote/RemoteRouting.cpp`); `add_harness_view` draws one flat on a
sheet ([the harness drawing](#the-harness-drawing)); `bom` carries the lengths and the
spools; `describe` and `help('add_route')` carry
their rows. Every route answer is the route as `list_routes` gives it:
nodes with where they stand (`at_mm`, a stop's `z`, `turned_deg?`), `length_mm`,
`length_mode` (`bent`, `taut`, `slack`, `fixed`), `spans?`, `segments`, `bends`
(a hard line's bend schedule only: a hose or cable bends everywhere and
has none), `min_radius_mm`, `checks`, the `configuration` the run was taken
in, and `error` when it does not build. The run's path itself is
`route_report {route, centreline: true}`: each branch's sampled points.
`route_report {directions: true}`
adds `directions` advice where a bend or fold occurs. `insert_route_node {route, node,
after?}` puts a node after the one named, or where it falls along the run
(the nearest point of the centreline; the ends stay the ends). The SDK
reaches them as `Asm.route(kind, *nodes, slack_pct=, fixed_length_mm=,
max_unsupported_mm=, **section)`, a node `occ.stop("barb")` or
`occ.at(x, y, z)`, a port as `Part.frame(..., route_bore_mm=...,
route_internal_mm=...)`; `segments=`, `wires=`, `sleeve=`, `fill=` make a
loom; the route it answers has `.insert(node, after=None)`,
`.wires(wires, sleeve=)`, `.cut_list(path)`, `.report()`, `.sites(on, clip=)`
(route_clip_sites) and `.clip(clip, on=)` (clip_route).

## In the GUI

Direct manipulation, not a pick sequence (`src/ui/RouteTool.cpp`, the
panel `src/ui/RoutePanel.cpp`).

- **The Route command** (`###tb_route`, `assembly.route`, `R` on an
  assembly tab) is a toggle with a tool window. While it is on, every
  Frame of every part placed (into placed sub-assemblies too, route parts
  left out) is a **port** -- the part's own and those its Template
  instances publish ([published
  frames](../modeling/templates.md#published-frames)), named "Engine: Barb
  / seat". The window chooses the kind (hose, cable, hard line), says what
  the last gesture did or why it was refused, and names each placed
  instance that publishes nothing now -- suppressed or not built -- and
  the Frames that are therefore not ports (`ui::UnofferedPortNotes`).
- **Port glyphs** (`ui::PortGlyph`) are sized in pixels at the port's own
  depth, from the font: the same on a five-frame rig and on a car with 136
  bored ports, and the same far from the camera's pivot as at it. A port
  with a route bore is an orange **dot**. Within a few glyph lengths of the
  cursor it becomes its **arrow**, at its origin along its Z -- the form
  that is a viewport handle, so what can be grabbed is what is drawn, and
  its grab radius is its own pixels (`ViewportHandle::grab`). A Frame
  without a bore (any Frame can be a stop) has no dot and shows its arrow,
  grey, only there: a car has a hundred mate frames, and a run is sized
  from a bore. The port under the cursor names itself and its bore in a
  tooltip. While a run is dragged out, the port it started at keeps its
  arrow, every bored port the run would fit is **ringed** (its bore passes
  the outside diameter of the type the run would be made with; dragged
  from a frame without a bore, a port some type passes), and the others
  dim: a run still lands on one of those, and fails its `fit` check there.
- **Port to port.** Press on a port and drag: a preview run follows the
  cursor out of it along its Z, and arrives at a port under the cursor
  against that port's Z. Release on another port: the run is made
  (`ui::MakeRouteBetween`, `add_route`, one undo step).
  - Its defaults come from the bore ([defaults and
    refusals](../ui/tool-sessions.md#defaults-and-refusals)): the type is
    the library entry of the kind whose outside diameter passes the bore
    of the port the drag started at (else the one it ended on) -- the one
    last used when it does, else the largest, the closest fit
    (`ui::RouteTypeForBore`); a hose or cable gets 5 % slack. With no bore
    on either ("'Pump: drain' has no route bore, nor has ..."), or no entry
    passing it ("no hose type fits a 4.0 mm bore: add one"), nothing is
    made and the window says so. A run that does not build is refused as
    `add_route` refuses it. The panel swaps the type afterwards.
  - Releasing on a part instead drops a **via point** there (the point
    under the cursor, in that part's coordinates) and the run goes on
    following the cursor with the button up; the next click on a port
    lands it, on a part drops another via. A click on a port without
    moving also starts a run that follows the cursor. Releasing over
    nothing, Escape or a right click drops it.
- **A clip joins a run by being dropped on it.** When a gizmo drag of an
  occurrence that moved is let go (`HandleGizmoInput`'s release), each of
  its Frames (its Template instances' published ones too) lying within a
  run's diameter of a built run's centreline,
  and not already one of its stops, is inserted into the nearest such run
  as a stop where it falls (`ui::DropClipsOnRoutes`, `insert_route_node`).
  The insert folds into the drag's own undo step, so one Ctrl+Z takes the
  move and the clip back.
- **Live re-route.** While the gizmo drags (an occurrence, a mate's value)
  or a via handle is dragged, every route whose input key moved is
  re-solved off the frame, latest wins, and drawn as a line over the
  model (`ui::UpdateLiveRoutes`); a route whose key did not move costs its
  resolve and a hash. Nothing is swept during the drag: the solve after a
  mate-drag frame leaves the routes as they are (`ui::RoutesHeldForDrag`),
  and the release's solve writes the parts once.
  - **A route that keeps a clearance is steered live.** The drag's bodies
    are flattened once (`route::Leaves`, at the first such route of the
    drag) and placed again each frame from the placements the drag writes
    (`Leaves::Repose`: no flatten, no shape read). A route is submitted
    when its key or its **field key** over the region its document run
    read moved -- a body dragged into a hose's way re-solves it, one
    dragged elsewhere does not -- with that region's field
    (`Leaves::Take`: meshes fetched on the main thread, only for the
    routes about to solve; a worker only reads immutable meshes:
    `RouteLiveSolver::Around`). The line is the steered run -- solved as
    the release will solve it, from nothing carried, so the run written is
    the one shown when the drag ends where the last line was; the stretch
    of it nearer a body than the clearance is drawn over it in the error
    colour, and its steering points as dots. A route whose solve still
    waits for a worker is not taken again that frame. Each solve's time
    on its worker is kept (`RouteSession::liveSolveMs`). The frame's own
    work for it (`UpdateLiveRoutes`) on the car, 10 mm on every run and
    the systems sub-assembly dragged, was about 3 ms median and 10 ms at
    the 95th percentile, against 1 and 2 blind. What a live solve costs
    is measured off the GUI by `[.route_live_bench]`
    (`tests/test_route_live_bench.cpp`): a project's assembly opened, its
    hoses and cables set to a clearance, one occurrence dragged frame by
    frame and every run solved as a live worker solves it (one thread,
    the field taken over the region its run read), the thread's CPU time
    per solve, and with `LOBOLE_ROUTE_BENCH_DUMP` every run built written
    out at full precision, so two builds' runs are compared with `cmp`.
    On the car (35 hoses and cables at 10 mm, the systems dragged 12
    frames of 1.5 mm, 420 solves, the machine shared with other builds at
    a load of 4 to 10): 40-43 ms at the median and 279-285 ms at the 95th
    percentile, the loom 2.4-2.5 s, before the field and the searches were
    made cheaper (2026-12); 27-32 ms and 86-122 ms, the loom 1.2-1.4 s,
    after, every run the same bits as before. The 95th percentile is the
    front phase cables' (R) run, about 90-100 ms on its own, which steers
    round the most bodies.
  - **The workers end with the session** (`ui::RouteLiveSolver`,
    `src/ui/RouteLive.cpp`). A solve is pure and is handed copies, so the
    only question is how long its thread lives: the solver owns up to four
    joinable workers, started at the first solve asked, and its destructor
    stops and joins them -- at most the solve each is in, milliseconds. The
    session owns the solver and goes on a tab switch, a replaced project
    (`ReplaceDocument`) and at exit before anything is torn down
    (`main`), so no worker runs into a document that is not its own or
    into static destruction. Per route the newest solve asked replaces one
    still waiting, and one running is let finish first, so a route's
    answers arrive in the order asked.
  - **A run is drawn only over the document it was solved for.** What is
    shown and what is in flight belong to an owner -- the project
    generation, the tab's slot and the undo and redo depths
    (`RouteSession::LiveOwner`); when any moves, the lines go, what waits
    is dropped and what is running is dropped when it finishes
    (`RouteLiveSolver::Clear`). Within one owner a result names the key it
    was solved at, and equal keys solve to equal runs.
  - **A drag does not outlive the assembly it began on.** A via drag holds
    a copy of its route and a port drag the ports as listed; if the
    assembly's version moves under either (an undo, an RPC from a script),
    the drag is dropped and the window says so, rather than set the old
    copy over the change.
- **Via handles.** The vias of the route selected in the panel (a run
  just made is selected) are each a small ring facing the camera, in
  pixels as a port is
  (`HandleOwner::Route`, [viewport handles](../ui/viewport-handles.md)).
  Dragged, it moves over the surface of the part it is on, or on the plane
  facing the camera off it; the route is re-solved live and set once on
  release (`set_route`, one step, refused naming why). A soft via's ball is
  drawn as a faint ring of its radius.
- **Find clip sites.** Under a route's failing `clip_spacing` row the
  panel offers the clip parts that fit the run (`ui::ClipPartsFor`: a part
  with a Frame whose route bore passes the run's diameter and a Frame
  square to it standing out from it -- its seat; the tightest bore first;
  a Template instance's published Frames count, named "T-clip: Clip /
  bore")
  and **Find clip sites** (`###route_find_clips_<id>`): `route_clip_sites`
  at the route's own spacing, with that clip, on every placed occurrence
  but the route parts and the clip's own (`ui::FindClipSitesInPanel`). Each
  site is drawn on the run as a ring where the clip's bore would be, with a
  line to the surface it is fixed to; the chosen ones solid, the others
  ghosts, and only sites at least a clip's width apart (every candidate is
  half a width from the next). A click on one chooses it, letting go of
  its support's other; a click on a chosen one lets it go. **Place**
  (`###route_place_clips_<id>`) runs `clip_route` over the chosen sites
  (`ui::PlaceChosenClips`: one undo step, refused under the route naming
  why); **Clear** drops them. The search runs off the frame under the
  progress bar, whose Cancel (`###route_clips_cancel_<id>`) stops it and
  shows nothing. Sites found for the documents as they were --
  any edit since, a part's as well as the assembly's, an undo -- are
  dropped rather than drawn or placed (`ui::RouteWorldStamp`, the stamp a
  route edit's landing is held to).
- **Span rows.** A hose or cable with more than one span lists them under
  **Spans**, each with its length and taut length, and **Shared** (its
  share of the route's slack or length), **Slack** (its own, starting at
  the route's) or **Length** (its own, starting at the length it has),
  then the value: each change one `set_route {spans}`.
- **The panel** ([panels](../ui/panels.md#assembly-tab-the-model-panel)):
  a Routes section beside Mates. A route that does not build is red with
  its reason, and the section header says some do not; the Route window
  lists them too. A route's details hold its type, its length mode (taut,
  slack, a cut length, which starts at the length it has), its length, taut
  and reach, its **clearance** (`Keep clear`: switched on at the tube's
  radius, derived from the section -- refused, naming the body, when a
  third body already sits nearer than that to where the run leaves a stop
  -- then typed; the clearance row's note under it, naming the nearest
  body), its checks coloured by verdict (a click frames the worst
  place and marks it), its nodes (a via made **Soft** at three times the
  run's diameter, its radius editable) and a loom's wire table (each cell
  editable). A node is **removed** from its row's x (`ui::RemoveRouteNode`:
  a chain closes over it, a tree joins the two segments that met there; an
  end or breakout of a tree, a node a wire ends at and a run of two nodes
  are refused), and a chain's node is **moved** by dragging its row onto
  another (`ui::MoveRouteNode`: it lands where that one stood; a tree's
  order is its segments', so its rows do not drag). Every edit is one
  `set_route`: one undo step, refused with the reason under the route and
  nothing changed -- a node moved to where the run no longer builds is
  one such.

## Known limits

- **An opening's loops are lines and whole circles.** A part's outline is
  its section's polygon grown by the clearance (round joins drawn as short
  lines, within a micron outside the true arc); an arc of a circle is not
  kept as an arc. A run crossing at an angle leaves the hull of its entry
  and exit ellipses, which is what the wall needs, not one ellipse.
- **A face the cut splits is not reported with the mates on it.**
- **Over a study, the sweep between samples is a translation.** A
  section that turns a lot between two samples is opened by the union of
  the two and the slide between them; a turn within the step is not
  swept. Sample the study finer where it turns. The GUI's preview shows
  the standing pose; the union is solved when it is written.
- **The panel's body is named by the feature that made it** (`body_id`),
  as `NormalCut` names its body, not by a body name.
- **A clip site is judged on the meshes.** The nearest surface, its
  normal and whether it is an edge come from the field's meshes (a crease
  is triangles meeting at more than 30 degrees), so a finely curved face
  can read as square where the B-Rep is a little off; the seat itself is
  placed on the B-Rep (`clip_route`).
- **A tree's breakout is held at half the spacing**, which is safe but
  asks a clip near each breakout that a careful placement on the branches
  might not need; `from`/`to` bound only a chain's search.
- **The bolt's way is not judged by the search**, only where the bolt is
  fitted ("cannot be passed through to
  layers beyond"). The car's generator checks each
  clip, spacer and bolt it places with `interference` against the bodies
  about it, takes the step back on an overlap, and tries the window's
  other sites, the other bodies there and the clip's other hand
  (generators/fs_ev/README.md).
- **Sites over a motion are built blind.** Each candidate on a moving body
  is built at every sample without steering for a clearance; the clips
  placed are then measured by `route_report {study}` with the route's own
  clearance.
- **A clip is bolted only through holes already there.** `clip_route
  {fasten}` requires the holes in the clip and the surface; drilling them
  (`fit_fastener {through, holes: drill}`) edits the parts, outside the
  clip's one undo step.
- **A swivel turns blind, then keeps clear.** A stop with `swivel_deg` is
  turned against the run's bends first; with a clearance its branch turns
  it again scored against the bodies near the blind run, and steering
  starts from there. A turn that would take the run outside that region
  is scored against what is in it.
- **Only a route that states `clearance_mm` keeps clear**, and of other
  routes only of those solved before it: the earlier of two routes does
  not move for the later, so a pair the later cannot clear within its
  reach is its failing row, not a compromise of both. Raise its priority,
  or give it a via. A dodge larger than the steer reach (twice the minimum
  bend radius) wants a via point.
- **A bundle's lead is the later run's, and solved runs part slower.**
  Past the lead a pair through one clip is measured, but the solve's runs
  leave a clip on a gentle curve rather than at their minimum radius, so
  a pair that runs side by side for a while after its clip reads its gap
  there -- a fail where it is under the clearance. Give each a via where
  it should turn off, or another shared clip where they should stay
  together (the span between two shared clips is exempt).
- **A point of the later run nearest the shared stretch is not measured
  against any of the earlier run**: an earlier run that comes back past
  its own shared clip within the clearance is not seen there.
- **A fan of routes through one point stacks to about a dozen.** Each
  later run hops the stack the earlier ones built, a steering point going
  on past every run it meets there (eight hoses in a plane through one
  point stack 8.5 mm apart, `tests/test_route_pair.cpp`); in a fan of
  thirteen or more the hops' ramps meet the neighbours' ramps, and three
  steering points a span do not clear them all. Give such a crossing a
  via per route, or a clip.
- **A drag's live line yields to the other routes' document runs**, not to
  their live ones: two routes moved by one drag are kept apart on release.
- **Over a motion, `route_report {route}` builds the routes it yields to
  as they stand now**: an earlier route whose run comes into its region
  only at another pose is not built with it; the report of every route
  builds them all. A stop's swivel is chosen against the bodies alone.
- **The live line reads the region its document run read.** A drag that
  takes a run far from where it was solved steers it against the bodies
  near the old run only; the run written on release reads its own. The
  drag's bodies keep their places inside their top-level occurrence: a
  flexible sub-assembly's inner moves are read at release.
- **A live steered solve is about 100 ms at the 95th percentile** on the
  car (86-122 ms on a shared machine, [In the GUI](#in-the-gui)), the
  front phase cables' run at it; the loom's takes over a second (its
  dozen soft vias and each steering point tried are a relaxation scored
  against the field). Their lines follow some frames late; the frame does
  not wait for them.
- **An open that finds every route stale pays the whole solve once, off
  the frame.** The car's first open without saved runs (a clone, a project
  saved before they were kept, a new `kSolverRevision`) meshes 1939 bodies
  from copies and solves 46 routes on a worker: 5.6 s and 3.4 s windowed
  while the tessellation job shares the cores, against 9-19 s of frame it
  used to hold. A call made meanwhile waits for it.
- **The car's LV loom states its clearance (5 mm, as its hoses and cables)
  and does not hold it everywhere**: laid by its soft vias and pinned by its
  clips, it passes nearer than that where the design leaves less room than
  its steering can find
  ([../plans/route-clearance-solve.md](../plans/route-clearance-solve.md)).
- **Over a motion a via point holds its place** (a soft one relaxes again
  at each pose, within its ball): a hard via between a clip and a moving
  end is a place the run is held at every pose, which a real hose is not.
  Make it soft, or end the route at the last clip.
- **A study is posed in the active configuration**: its placements are the
  run's, its suppressions the configuration active when the report is
  asked.
- **One geometry, the active configuration's.** A route part holds the
  active configuration's run, so a BOM of another configuration reads the
  active one's lengths. Each route answer says which configuration its
  length was taken in. Per-configuration route geometry (a part
  configuration per assembly configuration) waits for a model that needs
  it.
- **Two bodies in one hose's way can leave it unsteered.** A steering point
  is kept only when the branch's worst place gets better, so a run that two
  bodies block as badly, one from each side, is not moved off either: a
  600 mm hose between two pegs stays straight through both, its `clearance`
  row failing. [`propose_route`](#a-proposed-path) finds its via.
- **No sag.** The flexible shape has no gravity, so the clearance below a
  long slack hose is optimistic; its clearance row says so ("without
  sag") rather than read as a plain pass.
- **A bow chooses its side by its ends alone**: it does not look for the
  side with room. A route with `clearance_mm` is steered off what it meets;
  one without wants a via on the side it should take.
- **A route inside a placed-many sub-assembly** writes one part shared by
  every placement, which is right while every stop lies inside it. A route
  reaching outside belongs to the parent.
- A route part edited in the GUI's feature panel is not refused there (the
  RPCs refuse it); the route's next write puts its run back.
- **A loom's branches meet at a breakout as separate bodies**, each its
  own bundle: no transition is modelled, and a branch leaving its trunk
  starts inside it.
- **A sleeve is one size for the whole loom**: its wall is the size's the
  type names, at every branch; a loom sleeved in two sizes is two sleeve
  types the route cannot yet mix.
- **A wire ends at an end of the tree**: a splice, or a wire ending at a
  clip, is a short branch to a node of its own.

## Not built

The AN-6/8/10 hoses (no datasheet found) and TXL wire (for a team that
wires to SAE) in the library. A `bench.py` workload timing a car's mate
edit with its routes against the same car without them. In the GUI: a
branching loom is not drawn out port by port
(`segments` through the RPC), and a hose dropped onto a frame that is not
a clip is not told apart from one that is. Removing or moving a node has no
RPC of its own (`set_route` with the `nodes`). A stop's swivel has no
field in the Route panel: it is set with a node's `swivel_deg` (the panel
shows a turned stop where it points). Find clip sites places clips by a
clip joint only: a spacer and a bolt are `clip_route`'s.

## Tests

The GUI (`src/app/guitests/GuiTestsRoutes.cpp`):
`routes/drag_port_to_port_makes_a_hose` (a drag makes one hose, one undo
step, and a drag released on a part goes on from a via),
`routes/a_run_ends_on_a_barbs_seat` (a template instance's published Frame
is a port, named "Engine: Barb / seat", and a run dragged onto it ends
there),
`defaults/route` (the type from the bore, the refusals without one),
`routes/dropping_a_clip_on_a_hose_inserts_it`,
`routes/a_dropped_template_clip_joins_the_hose` (the same with a clip whose
bore is a published Frame), `routes/a_template_clip_is_offered` (Find clip
sites offers a template clip and places it on its published bore),
`routes/dragging_a_clip_reroutes_live` (the live line passes the clip mid-drag
and the part is untouched until release), `routes/a_via_handle_moves_the_via`,
`routes/panel_edits_are_undone` and `routes/wire_table_cells_edit_and_undo`;
`routes/clip_sites_are_found_and_placed` (the search from the failing
row changes nothing, a click lets a site go and takes it back, Place clips
the run so `clip_spacing` passes, one Ctrl+Z takes clips, stops and joints
back) and `routes/a_span_takes_its_own_slack` (a span given 10 % is 10 %
longer than taut while the other keeps the route's, each edit one step);
`routes/ports_are_dots_until_aimed_at` (a dot until the cursor is near, the
arrow the same pixels from three times as far and still grabbed there, the
ports a dragged run fits ringed), `routes/panel_removes_and_moves_nodes`
(each one step, a via moved to the end refused), and three that hold a live
solve on its worker across the thing they do:
`routes/a_tab_switch_mid_solve_ends_it` and
`routes/a_new_project_mid_solve_ends_it` (the worker stopped and joined,
none alive after) and `routes/an_undo_under_a_via_drag_drops_it` (the drag
dropped, the undo kept, the solve in flight never drawn);
`assembly/an_opening_follows_a_dragged_route` (the Opening tool's outline
before Add, the opening drawn where a live run crosses its panel while the
clip is dragged, the cut written only on release, the panel's row).
`tests/test_opening.cpp` (`[opening]`): a line square through a plate
leaves a circle of its diameter plus the clearance and follows the line;
a part leaves its section; openings merge, notch and cut sheet metal; a
link swinging through a panel leaves the union of its sections, the same
from a coarse study, its gap the clearance at the worst sample; a grommet
makes the hole its `panel_hole_mm`, is seated at the crossing and rides to
it when the hose moves, the route's fit row reading its bore; an edge
trim adds its mm; every bad allowance refused by the loader and the rule.
`tests/test_route_problem.cpp` (`[route_problem]`) and
`tests/route_problem_smoke.py`: a problem written and read solves to the bits
the assembly has, with a run kept clear of and one that yields; a solve past
its region, a folder of something else and a damaged one are refused; an
export cancelled writes nothing.
`tests/test_route_propose.cpp` (`[route_propose]`) and
`tests/route_propose_smoke.py`: through a wall's one hole, round a block, no
way at all, two hoses that want one gap; every "clear" asked again of the
solve through the nodes proposed; the same answer twice, none when cancelled,
each bound said; accepting is one undo step and gives the run judged.
`tests/test_route_sites.cpp` (`[route_sites]`): a hose 20 mm over a 1 m
plate gets three seated supports at 250 and two at 400, the spans within
the spacing, stood off by what the clip does not reach, refused nearer
than its reach; a gap in the plate moves a site to its window's edge
(the edge rejected); a window with no surface `unsupported` with the
stretch it leaves; a hard line's sites off its bend by the tangent length
and half the clip; a surface turned 30 degrees from square rejected; a loom's sites judged
on the bundle of their branch (the trunk's turned down `fit` for a clip
sized to the branch);
no spacing refused; and over a motion, a site on a plate that drops away
from the run rejected naming its sample while one on the still plate
holds. `tests/test_route_clip.cpp` (`[route_sites]`): `route_clip_sites`
leaves the version and undo stack as they were; `clip_route` places three
clips with clip joints, the run through them passes `clip_spacing`, the
plate becomes a route input, one undo takes it all back; a stand-off
refused without a spacer, changing nothing, a dry run with one, and
placed with one; given sites judged again; `fasten` without a `bolt`
frame refused; a hose's clip on a plate leaning 3 degrees along the run
seated flat on it, its bore in the plate's plane; a site given on a part
held by the body of it that holds the run, not a nearer edge; a hard
line's clip over that leaning plate along its straight, its spacer
leaning with it; a site over a tube answering its stand-off to the exact
surface.
`tests/test_route_pair.cpp` (`[route]`): two hoses crossing in a slot end
up at least their clearance apart, centreline to centreline, the later
one steered off the earlier and the earlier as it was alone, bit for
bit, route_report's `least_route_gap` and both rows the solve's value; a
hose held through a hard via on another's run fails its row naming it and
is in `failing_routes`; two hoses through one clip's bore exempt over
the shared stretch (the stub and `BundleLeadMm`'s lead about the clip)
and measured past it, the row and `least_route_gap` alike; a pair named in
`bundled_with` with no stop shared steered and measured bit for bit as
an unnamed pair, its row saying so; two outlets side by side nearer than
the pair keeps clear failing there unnamed and exempt there named; eight
hoses through one point stacking, each the diameter and clearance above
the last; a removed route leaves no list naming it; the order (what does not steer, priority, id) in any listing,
a priority that turns who yields; an edit to the later route solves
neither the earlier nor a route far off, one to the earlier solves the
later; and an open's job landing every run as an in-place solve has it.
`tests/test_route_motion.cpp` also: two hoses on the slider-crank, the
later keeping 4 mm, its worst gap over the samples kept with its sample
and answered by the earlier too. `tests/route_pair_smoke.py`: the same
over the RPC, the refusals, a named pair with no stop shared still
measured, two hoses through one clip measured outside their stretch, a
clash in the mutating call's own answer, and `priority` and
`bundled_with` saved; golden
`assembly/v293-route-bundle`.
`tests/test_route_live.cpp` (`[route]`): the solver gives the run `Build`
gives, a run that does not build its reason; destroyed with a solve in
flight it joins its worker; clearing drops the one in flight and the one
waiting; the newest solve asked of a route wins; forty routes share at
most four workers.
`tests/test_route_path.cpp` (`[route]`): facing ports give a straight,
antiparallel ones a U of about half their distance, symmetric ends a symmetric
run, no slack the taut run, a fixed length met to 0.01 mm, a moved end a
small move, a too-tight hose built and failing, a rigid stub of 0.
`tests/test_route_path.cpp` also: arc-straight-arc on a quarter turn
(its length, its pieces, the largest radius of a given length), a cut
length between the reach and taut that builds keeping its radius, a fold
read as a fold, the slack kept off two coaxial clips and bowed between
ends in line (its length, its radius all along, no corner, and no jump as
the ends' lean goes round), a soft via
rounding a corner within its ball, and where a soft via is refused.
`tests/test_route_field.cpp` (`[route]`): `Mesh::ClosestTo` against
`DistanceTo` on a sphere and a box, inside and out; a hose with 5 % slack
that bows into a block blind built clear of it, steered, its slack on the
steered run and the row equal to `Field::Worst` on what it built; the same
hose with the block away byte-equal to its blind run; a hose through a
block going round it taut, failing the row cut too short to go round (its
length held), and failing it against a wall across its reach (built, no
worse than blind); a soft via kept clear of a bar inside its ball; and one
run built 50 times, on four threads at once and from shuffled leaves;
`DistanceTo` within a bound (the grid, the plane bound) the plain tree
walk's least bit for bit, and `Contains` by the grid the tree's inside or
out, on a frame of thin tubes, a sphere and a box.
`tests/test_route_path.cpp` also: a span's length and energy are
`Span::D1`'s and `D2`'s, bit for bit. `[.route_live_bench]` (hidden, it
needs a project): the live solves of a dragged assembly timed and
dumped ([In the GUI](#in-the-gui)).
`tests/test_route.cpp` also: a route keeping a clearance re-solves when a
body moves beside its run, not when one moves elsewhere in its box or out
of it, and a route without one never flattens the assembly.
`tests/test_route_motion.cpp` (`[route]`): a hose on a slider-crank cut as
built does not reach at the ends of the stroke, one cut long enough
reaches at every sample keeping its radius, one 10 mm shorter fails at an
end of the stroke; a tube's clearance to a block beside it, narrowed to a
stop's own part, and through a block in its way; `spans` reporting per-span
`length_change` and `does_not_reach`; and `swivel_deg` picking one direction
for the worst sample and holding it across all samples.
`tests/test_route.cpp` (`[route]`): a route builds its part and checks
itself; a hose writes its hermite run and does no work unchanged, does not
reach when cut short, takes an inserted clip where it falls and checks its
spacing; follows a moved occurrence; an unchanged one does no work and one
solve is one solve; a lost stop names its node; its part takes no mate and
no edit; undo and redo of add and remove; a clip on a straight; refusals
that change nothing; the saved form; `spans` slack allocation and refusals;
`directions` advice and fold turn advice; `swivel_deg` and `about` cone
turns. The golden
`tests/golden/assembly/v260-route.json` and
`tests/golden/v260-route-port-frame.json`, `tests/golden/v261-hermite-curve.json`
and `tests/golden/assembly/v261-route-hose.json`,
`tests/golden/assembly/v262-route-wires.json` (a branching loom with
wires), `tests/golden/assembly/v263-route-soft-via.json` (a soft via
and a clearance), `tests/golden/assembly/v279-route-spans.json` and
`tests/golden/assembly/v279-route-swivel.json`; a soft via, a clearance and a verified type saved and
read back, and `requirements_smoke`'s `route` requirement; `refused_calls_smoke` and `regen_honesty_smoke` each carry a route
case. The loom (`[route]`): three branches whose wires are cut to their
hand sums, a bundle per segment, the mass of each branch, the BOM's length
and spools, the cut list; a loop, a route in pieces, a wire to a breakout,
a loom without a sleeve, a breakout that is a stop refused; a node
inserted into a tree splitting its segment.
