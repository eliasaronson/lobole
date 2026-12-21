# Standard parts

Bought hardware — screws, nuts, washers, bearings, rod ends and spherical
plain bearings, retaining rings —
generated from vendored ISO and DIN dimension tables and placed in assemblies, so the BOM lists what to buy, mass
properties include the hardware, and interference and contact checks see it.
A fastener's size and length are **derived** from the hole it is picked in,
never typed: a wrong-length screw looks right in the viewport.

Engineering catalogs (user-imported bearing data) are on their own page:
[catalogs.md](catalogs.md).

## The data

`assets/parts/`, staged by CMake to `build/assets/parts` and installed to
`share/lobole/parts`; `RuntimePaths::PartsDir()` (`src/common/RuntimePaths.h`)
is the one place the directory name is written, under `DataDir()`
(`LOBOLE_DATA_DIR` overrides it).

| file | from | licence |
|---|---|---|
| `iso4762def.csv`, `iso14579def.csv`, `iso4017head.csv`, `iso10642def.csv`, `iso7380def.csv`, `iso4032def.csv`, `iso7040def.csv`, `iso7089def.csv`, `iso888length.csv`, `iso10664def.csv` (torx lobes), `iso4757def.csv` (Phillips, unused) | FreeCAD Fasteners Workbench | GPL-2.0-or-later |
| `iso7042def.csv` | typed from ISO 7042:2012, Table 1 (no permissive table carries it) | — |
| `clearance_hole_sizes.csv` | typed from ISO 273:1979 clause 2 (fine / medium / coarse as Close / Normal / Loose), M1 to M150 | the standard's numbers |
| `tap_hole_sizes.csv` (metric rows only), `clearance_hole_sizes_inch.csv` (inch rows #0 to 1-1/2, each drill as its diameter in inches) | bd_warehouse | Apache-2.0 |
| `iso4014length.csv` | typed from ISO 4014:2011 Tables 1 and 2 ([partly threaded bolts](#partly-threaded-bolts)) | the standard's numbers |
| `bolt_property_classes.csv`, `iso898_1_stress_area.csv` | typed from ISO 898-1:2013 Tables 3 and 4 and ISO 3506-1:2009 Table 3 ([what a bolt carries](#what-a-bolt-carries)) | the standards' numbers |
| `din3017_1.csv` | typed from DIN 3017-1:1998-05 Tabellen 3 to 5 ([hose clamps](#hose-clamps)) | the standard's numbers |
| `asmeb18_3def.csv`, `asmeb18_2_2def.csv`, `asmeb18_16_6def.csv` | typed from ASME B18.3-2012 Table 1, ASME B18.2.2's hex nuts, and ASME B18.16.6-2017 Type NM and Type NE nylon-insert lock nuts ([inch joints](#inch-joints)) | the standard's numbers |

Each vendored file keeps its upstream name and content below a provenance
header, so a re-vendor can diff; attribution is in `THIRD_PARTY.md`. A typed
file says in its header which table of which standard it is, column by
column. The metric clearance table was bd_warehouse's until its M12, M14
and M16 rows turned out to be wrong (M12 13 / 14 / 15 where ISO 273 has
13 / 13.5 / 14.5, so a 13.5 mm hole was no clearance at all); it carried
M9, M15, M17, M25, M28 and M32, which ISO 273 does not list, and lacked
M4.5 and M115 to M150. It is now the standard's table and nothing else
(`tests/test_parts.cpp`, "the clearance table is ISO 273's").

Read against their standards where a copy could be had (2026-12): ISO 273
(all rows), ISO 4014's lengths (all sizes). Two things in the FreeCAD
tables look wrong and are left as vendored for want of the standard's
page: `iso4762def.csv`'s range gives M20 16 to 100 mm (M16 is 25 to 160,
M24 40 to 200), and `iso4017head.csv` gives M14 22 across flats where ISO
4014:2011 (whose head is ISO 4017's) has 21.

`src/core/parts/FastenerTable.{h,cpp}` reads them. A file can hold several
tables separated by blank lines (`iso4762def.csv` holds the dimensions, the
nominal length series, and the length range each size is made in), with or
without a table-name line. A blank cell is absent from the row, not zero; a
non-numeric cell (a torx driver size, `T30`) is text and absent from the
numbers. A parenthesised size (`(M3.5)`) is a size. A malformed file is
refused naming the line, and a missing data directory is refused naming the
path it looked in.

**A vendored table is a fixed scope.** An unstocked size is refused naming the
nearest stocked sizes and then the full list — never interpolated or rounded,
because a screw at a size nobody makes is plausible and cannot be bought.
Lookups: `Dimensions(stem, size)`, `NominalLengths`, `LengthRange`,
`SnapLength` (shortest stocked length ≥ required, within the size's range) and
`SnapLengthDown`, `ThreadForClearance` (diameter → thread and fit, refused when
it matches nothing *or several* — 35 of ISO 273's 112 diameters are a
clearance for two threads: 24 mm is an M20 Loose and an M22 Normal),
`InchSizeForClearance`, `InchNominal` and `ClearanceFits` (the inch side,
[inch joints](#inch-joints)), `WidestClearance`, `HoleDiameter` and
`CoarsePitch` (used by the Hole feature's fit,
[../modeling/holes-and-threads.md](../modeling/holes-and-threads.md#hole)).

## The model: a fastener is a part, placed as an occurrence

`FastenerFeature` (`src/core/features/FastenerFeature.{h,cpp}`, JSON type
`Fastener`): `standard`, `size`, `length` (+ `length_expr`), `drive`. Every
other dimension is read from the table row, which is the specification — so a
test checking the generated body against the row checks it against the
standard.

`src/core/parts/FastenerProfile.{h,cpp}` says which standard is which shape:

| standard | what | length is measured |
|---|---|---|
| `iso4762` | socket head cap screw, hex drive | under the head |
| `iso14579` | hexalobular (torx) socket head cap screw | under the head |
| `iso4017` | hex head screw | under the head |
| `iso4014` | hex head bolt, partly threaded (ISO 4017's head, its own lengths) | under the head |
| `iso7380` | button head socket screw | under the head |
| `iso10642` | countersunk socket head screw | overall |
| `iso4032` | hex nut | — |
| `iso7040` | prevailing torque hex nut, nylon insert (to 80 °C) | — |
| `iso7042` | prevailing torque hex nut, all-metal | — |
| `iso7089` | plain washer | — |
| `asme_b18_3` | socket head cap screw, inch (UNC) | under the head |
| `asme_b18_2_2` | hex nut, inch (UNC) | — |
| `asme_b18_16_6` | prevailing torque hex nut, nylon insert, inch (UNC) | — |

- **The standard fixes the drive.** An empty `drive` is the standard's own; a
  different one is refused naming the standard that has it (a torx socket cap
  screw is an ISO 14579, not an ISO 4762 with another recess). Drives are
  `hex`, `torx`, `none`.
- Every fastener is built with its **bearing face on z = 0**, body below: a
  screw's head at −z and shank at +z, a nut and a washer at −z. That one
  convention lets placement point any of them along a hole axis without
  knowing which it holds.
- Material defaults to `steel` (a slug; the feature stamps its own material).
  The thread is cosmetic, so a screw is a full-diameter shank and a nut a
  full-diameter bore: generated screws are slightly heavy and nuts slightly
  light. A screw's shank carries an external thread region, so it engages a
  tapped hole or an engagement-enabled thread instead of clashing.
- A button head's socket opens through the crown, so its head is shorter than
  the table's `k`.

### Partly threaded bolts

ISO 4014 is ISO 4017's head on a shank threaded over its last `b` only, the
plain shank under the head being what a pivot in double shear bears on. Its
head has no table of its own: its profile reads ISO 4017's file
(`Profile::table`, `iso4017head`) under a stem of its own (`iso4014`), the
stem being what a document saves. Its LENGTHS are its own
(`Profile::lengths`, `iso4014length.csv`, typed from ISO 4014:2011 Tables 1
and 2): the nominal series 12 to 500 mm, and per size the first and last
length the standard gives a shank for, its preferred lengths — M12 50 to
120, M16 65 to 160, M20 80 to 200, M24 90 to 240, M36 140 to 360. Sized
from ISO 4017's they were wrong both ways: an M20 stopped at 160 and an M12
started at 25, where the standard sends anything shorter than 50 to ISO
4017. Its scope sends a length outside the table to ISO 888 "in special
cases", which is not a stocked bolt, so a fit refuses it naming the range.
(It does not run an M12 to 240 mm: the M24 does.) `b` is the standard's, `parts::ThreadLengthB`: 2d + 6 up to
l = 125, 2d + 12 up to 200, 2d + 25 past it. The shank is two faces, the
plain one and the threaded last `b`, and the thread region names only the
second, so a nut or a tapped hole relieves only where the thread is. A
length at or under `b` would be threaded to the head and is refused naming
ISO 4017, the fully threaded one; it is not quietly built as one.

**One generated part document per distinct `(standard, size, length, drive)`**,
named as its designation (`ISO 4762 M6x20`), reused by every occurrence of that
spec, and filed in the **"Standard parts"** tab folder (`kStandardPartsFolder`)
so that twenty of them do not bury the person's own parts in the tab bar.
`bom` counts eight identical screws as one row of quantity 8 without knowing
about fasteners. A fastener is **refused on a part tab**: CAM would machine a
screw body in a part, mass and BOM would count it as the part, and
`check_geometry` would flag it as a disconnected component.

### Naming what is placed

The PART is its designation, and so is its BOM row: what a purchase order
needs. The OCCURRENCE is named that too unless the call says otherwise, so
an assembly holding 250 of them has 250 "ISO 4017 M8x35". Every placing
call (`add_fastener`, `fit_fastener`, `add_bearing`, `fit_bearing`,
`add_spherical_bearing`, `add_rod_end`, `fit_rod_end`,
`add_retaining_ring`, `fit_retaining_ring`) takes an optional `name` for the
occurrence it places ("LCA FL front bolt"): a fitted joint's nut and washers
become "<name> nut" and "<name> washer", a swivel's ball "<name> inner
ring". It is named inside the placement's own undo step, and a `name` that
is not a non-empty string is refused before anything is placed
(`tests/test_spherical.cpp`, "A bought part is named where it is placed").
`rename_occurrence` renames one afterwards.

### Placing is one undo step

Every placement — `add_fastener`, `add_bearing`, `add_retaining_ring`, the
three `fit_*` and the GUI tools that call them — takes an assembly snapshot
(`ui::SnapshotAssembly`) after its last refusal and before its first change,
so Ctrl+Z (or `undo`) takes it back whole: a fitted joint's screw, washers,
nut and mates are one step, as are a bearing and its seat mates. A fit that
places nothing drops its snapshot again (`ui::DropAssemblySnapshot`). The
generated part tab a first placement creates stays; it is the part, and the
next placement of that spec reuses it. `tests/placement_undo_smoke.py` and
the GUI test `parts/a_fastener_is_placed_by_picking_a_rim` check it.

`through` and `along` also edit PARTS -- the holes they drill, a row's
pattern and its copies -- and those go in the same step. The edits are held
as one (`FastenerEdit`, src/ui/FastenerActions.cpp): each part's commands
since the call began are coalesced into one, and the assembly step carries
them (`AssemblyHistory::partSteps`, by the step's stamp), so undoing or
redoing it undoes or redoes each part's edit too -- while that edit is still
its part's top command; one already taken back in the part's own tab is not
taken twice. A call that fails part way -- a hole that will not build, a
screw that will not place after its holes are cut, a row's later site
refused -- takes back every part edit and every placement it made, and
leaves each redo stack as it found it: a refused call changes nothing.
`test_actions.cpp` ("fit_fastener through drills plain stack and matches rim
fit", "fit_fastener along drills every part the row crosses, or nothing")
and the GUI test `parts/a_bolt_through_a_point_drills_its_stack` undo and
redo it.

## Inch joints

`asme_b18_3` is the inch hexagon socket head cap screw, #4-40 to 3/4-10
UNC, 1/4-20 and 3/8-16 among them (the camera and tripod threads),
`asme_b18_2_2` the plain inch hex nut, 1/4-20 to 1-8, and `asme_b18_16_6`
the prevailing-torque nylon-insert inch hex lock nut (#2-56 to #12-24 Type
NM, 1/4-20 to 1-8 Type NE). No permissively licensed inch table carries any
of the three, so `assets/parts/asmeb18_3def.csv` is typed from ASME
B18.3-2012 Table 1, `asmeb18_2_2def.csv` from ASME B18.2.2's hex nuts, and
`asmeb18_16_6def.csv` from ASME B18.16.6-2017 Tables 7 and 3, and each says
so in its header, column by column: for the screw the body diameter D, head
diameter A (`dk_max`), head height H (`k`), socket size J (`s_mean`) and
key engagement T (`t`), max or min as the table gives them; for the plain
nut the width across flats F (`s_nom`) and thickness H (`m`), basic; and for
the nylon-insert lock nut the width across flats (`s_max`, `s_min`), overall
height including the nylon collar (`h_max`, `h_min`), and minimum wrenching
hex height (`m_min`) — the nut builder reading `s_max` and `h_max`, as it
does for `iso7040`. The screw's nominal lengths are the standard's recommended
series (1/8 in. steps to 1 in., 1/4 in. to 3-1/2, 1/2 in. to 7, 1 in. to
10); the per-size length range is not the standard's but a conservative
envelope of what suppliers stock, so a length outside it is refused rather
than drawn.

The files are in the inches the standards print, and a `# units: inch`
line in a header scales every value -- and the length series' keys -- to mm
once, on load (`TableFile::mmPerUnit`): nothing past the loader sees an
inch. A size is keyed as a supplier writes it (`1/4-20`), its thread is the
UNC one the thread table names (`1/4-20 UNC`, so a tapped 1/4-20 hole
engages it), and the designation writes a screw's length in inches, as a
fraction where it is one: `ASME B18.3 1/4-20 x 3/4`, `ASME B18.2.2 1/4-20`,
`ASME B18.16.6 1/4-20`. An unknown size is refused naming the ones there are.

`add_fastener {standard: "asme_b18_3", size: "1/4-20", length}` places one
(`length` in mm: 19.05 for 3/4 in.). `fit_fastener {standard: "asme_b18_3",
nut: "asme_b18_2_2"}` (or `nut: "asme_b18_16_6"` for positive-locking joints)
derives one from its hole: an inch screw's hole is
read against `clearance_hole_sizes_inch.csv`, ASME B18.2.8's close, normal
and loose drills (#0 to 1-1/2 in, from bd_warehouse, each drill written as
its diameter), keyed by nominal size (`1/4`, `#10`), to half a thousandth
of an inch (`parts::InchSizeForClearance`) -- an inch drawing's three
decimals: a rim drawn 0.281 in is the 9/32 drill (0.28125), 6 microns off
it, which the metric table's 0.005 mm would refuse. The screw is the one
its standard makes at that nominal size (one, the tables being UNC); a
`size` given is checked against the hole's fits the same way. The summary
writes the inch length (`1/4-20 x 1 — grip 24.61: ...`). A metric nut or
washer on an inch screw, or an inch one on a metric screw, is refused by
name; there is no inch washer, so an inch joint has none. A metric screw
asked for an inch hole is refused saying which inch size the hole is for
and naming the inch standards (`tests/test_actions.cpp`, "An inch clearance
hole is fitted with an inch joint"). The Fastener tool does not offer the
inch screw: its nut and washer toggles place the metric ones.

## Deriving a fastener from a hole

`ui::FitFastenerToHole` (`src/ui/FastenerActions.cpp`, declared in
`src/ui/AssemblyActions.h`), RPC `fit_fastener`:

- **The pick is a circular edge — the rim the head sits against.** A
  cylindrical face has an axis but no direction. An element name is shared by
  every placement of a part and by every part built the same way, so the pick
  carries the occurrence as well; when several placements answer to the name
  and none is given, it is refused listing them.
- **A rim may be arcs.** The faces around a hole split its rim wherever they
  meet it — a seat that was two faces before the hole was cut, a slot across
  it — so the picked edge may be an arc. `Measure::RimCircleOf` gathers every
  edge of the same body on that circle (centre, axis and radius to a
  tolerance relative to the radius) and the fit is to the whole circle. Arcs
  that do not close it are refused: "this rim is N arcs covering M°".
- **Size**: the Hole behind the rim (`drawing::FindHoleForRef`) says its
  thread if it recorded a fit; otherwise the diameter is read backwards out of
  the clearance table, and an ambiguous diameter is refused naming the
  candidates (`size` then says which, and is checked against the hole).
- **The stack** (`parts::TraverseAxis`, `src/core/parts/AxisStack.{h,cpp}`):
  a ray down the hole's axis hits nothing — the hole is a void — so the probe
  is a bundle of four rays parallel to the axis just outside the bore wall,
  which measures each plate's thickness. A body the axis crosses twice (a
  folded part) is two segments. Between two crossings a ray is classified at
  the ends of the interval as well as its middle, and an end that is not
  material is walked in to where it starts: the intersector can miss a
  crossing (a drill point's apex, grazed 1e-13 off the axis), and a blind
  tapped hole then read as solid from its mouth. Where a ray's crossings
  alternate cleanly into and out of the material (no tangent, none
  coincident), they say which intervals are material, and only those are
  classified, at their middle, with the ends walked in only where an
  interval does not start or stop at a crossing of its own (the ray's
  start, its far end): the same answer for a fraction of the
  classifications, which on the FS car were most of the attachment check
  ([what it costs](../assemblies/README.md#joints-and-attachment)). A second, on-axis ray finds
  what actually stops a screw, and comparing the two classifies the joint:

  | on-axis ray | means |
  |---|---|
  | clear | a through joint |
  | blocked at the rim itself | the edge is the end of a solid (a boss, a pin), not a hole — refused |
  | blocked inside the last part, past its face | a blind hole |
  | blocked at a part's face | that part has no hole on this axis — refused |
  | blocked in an earlier part | its hole does not go through — refused |

  A gap between plates is spanned and named in the summary, never absorbed:
  `M6x45 — grip 41: Top 12, gap 3, Bottom 26`. A gap is either an unmodelled
  gasket or a defect, and saying so is what makes the second visible.
- **Where the joint ends** is `parts::JointEnd`, shared with
  `check_fasteners` so the two agree: a blind floor, the end of a tapped
  thread the screw engages (`ThreadEndAlong`: the nearest thread, carried
  on through the regions of the same thread in the same placement that it
  runs into, because a tapped Hole through two bodies of a part threads each
  body's piece of the bore as its own region, and the first piece's end is
  the face of the next body), or a caller's bound — the
  optional second pick, or (when checking) the joint's own nut, the first nut
  along the axis and any jam nut against it. A gap longer than the longest
  screw of that size is made in also ends it, at its near side: past it is
  another part that happens to lie on the line (the pan/tilt head's block
  screws point at the camera 200 mm above the yoke), and without the bound
  the joint was sized to reach it and the nut refused as a blind hole.
- **Length.** Through: grip + washers + the nut's height (every thread of the
  nut engaged), snapped **up** to a stocked length. Blind: snapped **down** so
  the screw cannot bottom out, and refused if the hole is shallower than one
  nominal diameter of engagement. A blind **clearance** hole is refused — a
  machine screw has nothing to bite — naming the two fixes (tap it, or a nut on
  the far side); the hole asked is the one the axis stops in.
- **The joint**: `{nut, washer_under_head, washer_under_nut}` say what it is
  made of — geometry cannot imply them — and the length accounts for them. A
  nut on a blind hole is refused.
- **Countersunk** (`iso10642`): the hole must be a countersink Hole, the pick
  must be the countersink's rim (not the bore's), the countersink must be deep
  enough for the head, and no washer goes under it.
- **Second pick** (`far_end`): where the joint ends when the axis carries on
  into material the fastener does not clamp. It truncates; everything between
  the two picks is still traversed. A pick on the head's side of the rim or off
  the axis is refused. It is a hole's rim, or a point (`far_end: {at_mm}`,
  assembly frame) for a last layer with no hole yet: the point where the axis
  leaves that layer, or one in the gap past it. A coordinate rounded off a
  face is that face (within 1 mm, and a quarter of the layer); one inside a
  layer is refused naming where the layer ends. `{pattern}` and `{along}`
  have many axes and take neither.
- `dry_run` derives without placing. `FastenerFit::plan` lists every piece
  (screw, washers, nut) with its position and orientation on both paths; the
  commit walks it.
- **Through a point** (`fit_fastener {through: {occurrence, inner_path?, at_mm,
  direction?}, holes?: "require" | "drill", fit?: "close" | "normal" |
  "loose", ...}`, `ui::FitFastenerThrough`): starts at `at_mm` on a face of
  `occurrence` (default `direction`: the inward face normal) and walks the stack
  with `parts::TraverseAxis`; a point at the mouth of a hole already there,
  with a `direction`, takes the face around the hole (read just outside the
  size's widest clearance hole). Existing aligned bores on the axis are reused;
  one no wider than the screw (an M6 in a 6.0 mm bore) is refused naming it.
  With `holes: "require"` (the default), any undrilled layer refuses naming
  it, and `fit` is refused: it sizes holes, and nothing is drilled. With
  `holes: "drill"`, `dry_run` returns every layer (`layers`) as `drill`,
  `has_hole`, or `refused` without mutating. Otherwise every layer is checked
  before committing (`ExecuteFeatureBatch`), and nothing is left out of the
  joint because it cannot be bolted: a pedal's pivot whose line runs on into
  another part's smaller bore is refused, and the refusal of a layer past the
  first names the `far_end` that would end the joint before it. Bought/standard/route layers are
  refused naming the part, layers across a pattern mate refuse naming the
  pattern mate, and sheet-metal bends refuse while flat panels are cut
  square. Single-wall plates take a through `Hole` feature (`through: true`
  so thickness edits keep `check_fasteners` clean); multi-wall layers such
  as a round tube take one bounded `Hole` from entry to exit (`passes: 2`),
  started half a drill diameter outside a curved entry so its first cut is
  in air; the last layer without a `nut` gets a `tapped` hole (`length`
  snapped down inside it). A part placed more than once in the stack is
  drilled once and listed under `shared_by`. Each layer is the LEAF it lies
  in, named by its whole path (`StackSegment::innerIds`): a sub-assembly
  that places one part twice has two leaves under one root, and reading the
  root and the part alone drilled the hole in the other one's frame.
- **A row of fasteners** (`fit_fastener {along: {occurrence, inner_path?,
  edge | face, pitch_mm? | count?, edge_distance_mm?, end_distance_mm?},
  holes: "drill" | "require", fit?, ...}`, `ui::FitFastenersAlong`): lays out
  sites along a panel `edge` (`edge_distance_mm` inside the edge) or a flange
  `face` (its longer centreline), defaulting edge and end clearance to twice the
  nominal diameter (centring on a narrow flange), requiring `pitch_mm` or
  `count`, and `holes` (refused when missing, naming both: drilling a row
  through every part it crosses is not a default). Sites that cross fewer
  than two parts or whose hole + washer/bearing footprint encroaches on a
  layer edge or opening (`Measure::FacePointClearance`) are reported under
  `skipped` with a reason. With `holes: "drill"` the kept sites become a
  `HolePattern` on the owning part, copied into EVERY other part any kept
  site crosses -- a row across two brackets drills both, each layer's depth
  and tapping taken from the first site that crosses it -- and bolted with
  `FitFastenersToPattern`. With `holes: "require"` each site is a `through`
  joint of its own: a layer's own hole on the axis is the joint's, not an
  opening its footprint must clear; a site whose dry run refuses is skipped
  naming why, and a site that fails as it is placed refuses the row with
  nothing placed.
  On an `edge`, the face to drill is the one whose probe -- the screw's
  radius in from the edge, or less if the edge distance is -- finds a second
  part under it.

### Attached, and mated

- Each placed piece **rides on** an occurrence (`Occurrence::attachedTo` with
  `attachOffset`/`attachRotation`, `src/core/Occurrence.h`, format v72): the
  screw and its washer on the part the head bears on, the nut and its washer
  on the last part in the stack, so a joint that opens does not stretch a
  rigid group across it. `assembly::ApplyAttachments`
  (`src/core/AssemblySolve.{h,cpp}`) recomputes riders' `position` and
  `orientation` from their parent after every solve — composition, not a
  constraint; no solver sees it; one level only. An attached occurrence gets no
  drag gizmo (its pose is derived, so a drag would be overwritten), moves with
  its parent while that is dragged, and is deleted with its parent — a screw
  whose plate is gone would be floating hardware again. **Detach from its
  part** in the Occurrences context menu releases it, and **Attach to…**
  attaches any occurrence by picks
  ([attaching in the GUI](../assemblies/README.md#attaching-in-the-gui)).
  `attach_occurrence {occurrence, to, seat?}` attaches any occurrence to
  another where it stands, or frees it (`to: null`); `seat` names the two
  faces of `to`'s part it is seated on, or `"hole"` finds the hole under it
  as a placed fastener's is found. One undo step (`ui::AttachOccurrence`,
  which the menu's Detach and the Attach tool are too); refused, changing nothing, for an
  occurrence that is not there, itself, a fixed rider, a chain (a parent
  that rides, a rider that is ridden), a route's or spring's part and a seat
  that does not resolve. The relative placement
  is stored explicitly rather than reinterpreting `position`, so every reader
  of `position` keeps one meaning; it is quaternion arithmetic, exact for a
  rigid placement.
- **It follows its HOLE, not just its part** (format v157). A hole can move
  inside a part that does not move — a plate made thicker raises its top
  face, a bore pitch changes — and an offset fixed in the part's frame left
  the hardware where the hole used to be: on the pan/tilt head, `base_t`
  2 mm more stood twelve pieces 2 mm into the yoke. So each piece is
  **seated** on two named faces of its parent, `Occurrence::attachSeat`:
  `face`, the planar face it bears on (the head's face, or the far face for
  a nut and its washer), and `axis`, the cylinder or cone whose axis centres
  it (the bore, or a countersink's cone), with an `innerPath` into a
  sub-assembly. `assembly::SeatFrame` derives the seat's frame from them on
  every solve — origin where the axis meets the face's plane, Z the face's
  outward normal, X the parent's X projected into the plane — each face
  resolved through `ConnectorLocalFrame`, so the piece behaves as a
  concentric + coincident mate to those faces would. With a seat,
  `attachOffset`/`attachRotation` are in its frame (a washer's thickness
  under a head, the turn of a nut).
- **It follows its faces through a later modification, not a split.** A
  chamfer on the hole's rim modifies the bore and the face round it, so
  their names gain `;M<chamfer>`
  ([naming](../modeling/toponaming.md#naming-grammar)); a seat name that no
  longer resolves is followed to the ONE face whose name is it plus whole,
  unsplit `;M<tag>` steps (`ConnectorLocalFrame`'s `followModified`, which
  a mate does not ask for). The stored names are not rewritten, so undoing
  the chamfer finds them as they were. A face cut in pieces (`;M<tag>[…]`,
  [split pieces](../modeling/toponaming.md#split-pieces))
  names no one face to sit on, and the seat is lost saying which feature
  split it: on the pan/tilt head a joint-screw hole breaking out through the
  part's end split its bore in two (`feature 39 split the face into 2
  pieces`), which is the model to fix, not the seat. One split is followed:
  an AXIS whose own feature now cuts it in ordinal pieces (`4/p1/bore;M4`
  regenerating as `...;M4.0` and `...;M4.1`, the bore's seam falling
  elsewhere after the hole moved) takes its first piece, since every piece
  is the same cylinder; a face seat still refuses one.
- **Any standard part, not just a screw.** Nothing in a seat is a
  fastener's: a retaining ring against its groove's flank, a part against a
  shaft's shoulder, are the same two faces. `assembly::SeatRider` seats an
  attached occurrence on faces the caller names, keeping it exactly where it
  is; finding a fastener's hole is the one fastener-specific step.
- **Not mates, on purpose.** A fastener is a zero-DOF leaf: as mates, every
  piece would add rows to the mechanism the solver and the Mates list read
  (four per joint, four hundred for a hundred-bolt frame), and frame
  alignment could move hardware off the pose the fit computed. The
  attachment stays a composition after the solve. A seat's frame is cached
  on the rider against its part's regeneration (`InstanceId`, `Version`),
  and a face many riders share is resolved once per solve: 144 pieces in
  36 holes of one plate re-seat in about 6 ms after the plate regenerates
  and 0.01 ms when it has not.
- **Finding the hole** (`assembly::FindHoleSeat`): at the pose the fit
  computed, the nearest planar face of the parent square to the piece's
  axis, facing it, with a circular edge centred on that axis; and a coaxial
  cylinder running into the material from that plane (a counterbore's floor
  has two), else any coaxial cylinder in it, else a cone. Both are faces
  the axis passes, so only the faces whose boxes the axis line crosses are
  asked what they are (`CADShape::FacesNearLine`,
  [face lookups are indexed](../modeling/README.md#face-lookups-are-indexed)):
  asking every face of every part under the parent kept one screw in a plate
  beside a 71,000-face vendor import searching for minutes, on the frame.
  `ui::AddFastener` seats every attached piece this way
  (`assembly::BindRiderToHole`); one placed off any hole rides its part's
  frame, says why in `attach_warning`, and `fit_fastener` lists it in
  `warnings`.
- **Off a hole, on a part inside a sub-assembly** (format v292). A piece
  with no hole under it whose parent places a sub-assembly still sits on
  ONE part of it: the part whose box holds the piece's origin (the
  smallest, when several do -- a clip on a wheel inside its housing's box
  is on the wheel). It rides that part's frame, `attach_inner_path` [its
  path] beside `attach_offset` (in that part's frame; no `attach_seat`),
  through `assembly::InnerPartFrame`, so a flexible placement that moves
  the part moves the piece too, in the solve and at every sample of a
  study, as a seated one does
  ([flexible sub-assemblies](../assemblies/README.md#flexible-sub-assemblies)).
  Its `attach_warning` names the part ("rides Wheel in Corner at a fixed
  offset: ..."), and a path that no longer resolves is an `attach_error`,
  as a lost seat is.
- **A seat that no longer resolves** — its face deleted, or renamed by a
  later feature — is an error ON THAT PIECE, never a silent stay-put: it is
  left where it last stood, its `attach_error` says which face and why (with
  the near-miss names a mate would offer), the solve counts it
  (`errored_attachments` and `attachment_errors` in `solve_assembly`), the
  Occurrences row reads "hole lost", and `check_fasteners` lists it.
- **Files from before v157** carry offsets in the part's frame and load
  unchanged. The first solve of the assembly in a session
  (`assembly::BindRidersToHoles`, from `ui::SolveActiveAssemblyReport`)
  seats each such piece in the hole under it at the pose its offset gives;
  one with no hole there keeps its offset and its `attach_warning`.
- Placing also adds a **fastened mate named `Bolted`** across every interface
  the joint spans (consecutive parts along the axis, hardware excluded), for
  every bolt, anchored on the two touching faces and snapped to each face's
  rim of the hole (`snapEdge`: the connector's origin is the hole's centre),
  so the joint holds the HOLES in line. Anchored on the faces alone it held
  their centroids, which move against the holes when a part changes shape:
  the pan/tilt head's worm blocks missed their joints by 5 mm at a heavier
  load. A snap edge that no longer resolves (a chamfer took the rim) errors
  the mate rather than falling back to the face's centroid. Its degrees of
  freedom are measured from the parts' current poses through the solver's
  own `ConnectorLocalFrame`, so the solve that follows moves nothing. Several bolts
  across one interface close consistent loops, which the loop solver reports as
  `redundant_mates` rather than errors. The ids come back as `mates`. The
  mate is marked `bolted` (v274), which a rename keeps
  ([fasteners](../assemblies/README.md#fasteners)). An interface a
  [pattern mate](../assemblies/README.md#pattern-mates) already locates gets
  none, and the fit names that mate as `located_by`
  ([only hardware](../assemblies/README.md#fasteners-in-a-pattern)).

## Fitting a fastener: what the axis crosses

`fit_fastener` (`ui::FitFastenerToHole`) spends almost all its time deriving
the stack. Two prunes keep that proportional to what the bolt goes through:

- **Rim search by id.** An `ElementRef` names a feature, so leaves are
  filtered on `createdBy == rim.element.featureId` before `Measure::Describe`.
- **Axis traversal** (`parts::TraverseAxis`, `src/core/parts/AxisStack.cpp`)
  slab-tests the four-ray bundle, in each body's local frame, against the
  body's memoized bounds and skips bodies no ray can reach (the viewport hover
  pick's prune). On the axis itself (no hole radius) the four rays are one,
  cast once.
- **The line, not the body.** Each ray is cast at the faces its LINE passes
  (`CADShape::FacesNearLine`, [face lookups are
  indexed](../modeling/README.md#face-lookups-are-indexed)): a face whose
  box the line misses cannot be crossed, so that is the whole body as far as
  the ray can tell. And where the line's crossings, all of them and not
  only the ray's part, go in and out in turn through the inside of every
  face (starting and ending outside, no tangent, none on a face's edge),
  they say what every point on it is, with no classifier at all. Two solids
  that touch, an out and an in at one point, are allowed: a vendor import
  is full of them. A line they do not settle is split by solid
  (`cad::SolidsByFace`), each solid's crossings read on their own and the
  material taken as what is inside any of them, and a
  `BRepClass3d_SolidClassifier` is built only for a solid whose own
  crossings do not settle it, once for the four rays (a body of one solid,
  or with faces in no solid, is classified whole as before). A line lying
  IN a face is why an edge crossing unsettles it: down a plate's side it
  crosses the top and bottom at their edges, which a parity calls material
  and the classifier calls ON. `parts::BoresOnAxis` asks whether an
  undrilled bore's centre is air the same way, along the bore's own axis.
  A screw run into a 71,000-face vendor import spent 160-190 s on the main
  thread building a classifier over the whole body to refuse "no hole on
  this axis" (the import as one body), and 2-7 s as 104 bodies; both now
  answer in 0.2-1 s, what is left being the exact intersections with the
  faces on the line. `parts::AxisWorkSoFar` counts the faces cast at and
  classified, and "Axis traversal casts at the faces its line passes"
  (`tests/test_parts.cpp`) holds both to the line.
- **Bodies side by side.** The bodies the bundle reaches are cast on workers
  (`parallel::For`) when there are four or more: the rays and classifiers
  only read the shapes, and the boxes they are pruned by, the bodies' and
  their faces', are filled first, single-threaded. Segments go back in the bodies' order and the first
  body's exception by that order is rethrown, so the stack is the one a
  single thread derives ("Axis traversal casts its bodies side by side",
  `tests/test_parts.cpp`, compares them).

What remains is exact OCC ray-shape intersection: a mesh first pass would
trade exactness in the one number a fastener must get right, its length.
`parts::ThreadEndAlong` finds where tapping ends. `tests/test_parts.cpp`
("Axis traversal ignores the bodies its ray cannot reach") pins it.

## Checking placed fasteners

`ui::CheckFasteners`, RPC `check_fasteners`: every placed fastener re-derived
against the stack it is in now — too short, longer than its stack needs (a
through screw a shorter stocked length would span: its plate got thinner and
the nut followed the face in), bottoming out, spanning nothing, or no longer
in its hole ([attached, and mated](#attached-and-mated)). A hole that moves
takes the head or the nut with it, so a joint whose length changed is a
finding here rather than hardware buried in a plate.

What a placed screw HOLDS is the other question: `check_attachment` credits
it with every part its shank passes through or into, and lists a screw that
holds one part to nothing
([joints and attachment](../assemblies/README.md#joints-and-attachment)).
Nothing is stored at placement: a fastener's position and orientation are its
rim and axis, so the check re-traverses from scratch (probing past the
**loosest** clearance for its size, since a placed fastener does not know its
hole), and it checks fasteners nobody derived. This is how a length that
depends on other documents' geometry is kept honest: regeneration cannot bind
it, so it is reported. Returns `examined`, `skipped` (a standard this build
cannot size is not judged), `ok` and `findings`, each with its `kind`
(`not_in_hole`, `spans_nothing`, `nut_buried`, `too_short`, `too_long`,
`bottoms_out`, `thread_short`, and the two below). The screws are judged on
workers, each against the whole assembly as it stands, and their findings
reported in the screws' order: the answer is a single thread's
(`tests/test_pattern_fastener.cpp` compares them), and a car's 615 screws
are 21 s rather than 230.

Two findings judge the HOLES a screw runs through rather than its length,
over the layers its shank crosses, hardware left out, and before the length
rules (which would read either as some other fault):

- **`misaligned`**: a hole standing on the axis -- a bore a Hole feature
  drilled (the body's `HoleMark`, which names it and says whether it is
  tapped), or any cylindrical wall with the material outside it that goes
  all the way round (a slot's half-round end is no hole); parallel within a
  degree, crossing the shank's span, its axis within its radius plus the
  screw's of the screw's (`parts::BoresOnAxis`) -- whose own axis is off
  the screw's by more than the radial clearance it leaves round that size
  (none in a tapped hole), plus 0.01 mm. It names the `layer` and
  `distance_mm`. Only the parts the axis probe crosses are searched.
- **`no_hole`**: the shank passing through a layer's material where it has
  no hole -- material on the axis from where that part begins along it, a
  floor inside the part being a blind hole's -- naming the `layer` and
  `overlap_mm`, the run through the material.

Both come from a screw placed at coordinates (`add_fastener`) or left behind
by a redesign; a joint [filled from a pattern](../assemblies/README.md#fasteners-in-a-pattern)
stays clean while the holes move, since its pieces follow them.

### What each screw stands in

`check_fasteners {stacks: true}` also answers `fasteners`: every screw it
examined, as the same traversal found it -- what a rule about which
screws hold what reads (a race car's critical fasteners: their grade,
their type, the parts they join, the thread past each lock nut). Each is
its `occurrence` and `path`, its designation (`part`), `standard`,
`size`, `property_class` (absent on a screw with none), the `material`
its bodies are of (the placement's, else the part's), `length_mm` and
`pitch_mm` (the standard's `P`, or an inch size's threads per inch);
then `layers`, every placed part the shank crosses within its length in
order from the bearing face, `{part, hardware?, enter_mm, exit_mm}` (a
washer's or a nut's designation in `hardware`; a clevis crossed through
both ears is two layers, with whatever sits between them in its place);
its `nut`, the first along the axis (a jam nut tight against it extends
it), and `past_nut_mm`, how far the screw stands past that nut's far
face, read from the parts as placed and negative when it ends inside
the nut; and `origin`, `axis` and the world box of the screw with its
washers and nut (`box_min`, `box_max`). Nothing is stored to answer it,
so it is the joint as it stands now: a screw made shorter stands that
much less past its nut (`tests/test_pattern_fastener.cpp`).

### Thread past a lock nut

A prevailing-torque lock nut (ISO 7040, ISO 7042, the inch ASME
B18.16.6) locks in its top: the nylon insert or the deformed collar is
the last few threads of the nut, and a screw whose chamfered end
(ISO 4753; up to two pitches of incomplete thread) stops level with the
nut's face leaves that element holding nothing. So both the fit and the
check ask for two pitches past it (`parts::ThreadPastNut`): fit_fastener
snaps the length up to cover them, and check_fasteners reports a screw
long enough for its stack but standing less than that past its lock nut
as `too_short`, saying so. A plain nut holds on its full height and needs
nothing past it.

## What a bolt carries

`check_fasteners` above says whether a screw reaches; this says whether it
HOLDS, under a load (`ui::CheckBoltLoads`, src/ui/BoltLoads.cpp; the
method is `parts::EvaluateBoltJoint`, src/core/parts/BoltJoint.{h,cpp}).
Nothing in it is a literal about a joint: the strengths come from the
screw's class, the thread from its size, the stiffness from the layers it
clamps and their materials, and every row names the rule it applies. The
method is the textbook one for a preloaded joint, Shigley's *Mechanical
Engineering Design* (10th ed., chapter 8), with VDI 2230 Part 1's
tightening torque and EN 1993-1-8's minimum edge distance.

### The class

`add_fastener` and `fit_fastener` take `property_class`: `8.8`, `10.9`,
`12.9` (ISO 898-1:2013 Table 3) or `A2-70`, `A4-80` (ISO 3506-1:2009
Table 3, austenitic stainless). It is part of the spec
(`FastenerFeature::propertyClass`, saved as `property_class`, v281), so of
the part and of its designation, `ISO 4762 M8x30 - 8.8`: an 8.8 and a 10.9
of one size are two BOM rows. A stainless class makes the screw of
`stainless_steel` when no material is stated. The table is
`assets/parts/bolt_property_classes.csv` -- proof stress S_p, R_p0.2 and
R_m per class, 8.8 in its two rows (d <= 16 mm, and to 39) -- and the
stress areas A_s are ISO 898-1 Table 4's, `iso898_1_stress_area.csv`, M3
to M39 (each row checked against the standard's formula pi/4 ((d2 +
d3)/2)^2). ISO 3506-1 defines no proof stress, so a stainless row's proof
is its R_p0.2 and the row says so. Refused, before anything is placed: an
unknown class (naming the five), a class on a nut or a washer (a nut's is
ISO 898-2's, not stocked), on an inch screw, and on a size the class's
standard does not cover (A2-70 past M24). A screw WITHOUT a class is
placed as before; a load check reads it as `unchecked`, never as some
class.

### Preload

`set_fastener_preload {occurrence, preload_n | torque_n_m with friction,
friction?, clear?}` states how a screw is tightened, saved on its
occurrence as `tightening` (v281), one undo step. A torque gives the
preload by VDI 2230 Part 1's relation, M_A = F_M (0.16 P + 0.58 d2 mu_G +
mu_K D_Km / 2), with the one stated friction for the thread and under the
head (no table knows a joint's lubrication) and D_Km the mean of the head's
bearing diameter and the hole under it. A preload with a friction answers
the torque to apply. Neither stated: 0.75 of the proof load (Shigley eq.
8-31, a reused fastener), and `preload_basis` says so. Both a preload and a
torque, a torque without its friction, a friction of 1 or more and a number
not over 0 are refused.

### Loads and the rows

`check_fasteners {loads: [{screws | group: [occurrences], axial_n?,
shear_n?}], slip_friction?}` states a load on each screw listed, or on a
group shared by count. Axial pulls the layers apart along the screw; shear
acts across its interfaces, shared equally among them (a clevis's two),
and each layer bears the shear of the interfaces it stands on.
`slip_friction` is the faying surfaces' coefficient. Each loaded screw
answers its joint -- the layers and interfaces it clamps, its grip, the
joint constant C, the preload and its basis, the torque -- and its `rows`,
each `pass | fail | unchecked` with `value`, `limit`, `unit`, `bound`
(`at_most`/`at_least`) and `rule`:

| row | value against limit | rule |
|---|---|---|
| `tension` | F_b = F_i + C P against the proof load S_p A_t | Shigley eq. 8-24; ISO 898-1 |
| `separation` | (1 - C) P against F_i | Shigley eq. 8-29 |
| `shear` (per interface) | V / A on the section the interface meets -- the thread (A_t) or the plain shank (pi d^2/4) -- against 0.577 S_p | distortion energy |
| `combined` (per interface) | sqrt(sigma^2 + 3 tau^2), sigma = F_b / A_t, against S_p | distortion energy |
| `slip` (per interface) | V against mu F_m, F_m = F_i - (1 - C) P | Shigley eq. 8-25 |
| `bearing` (per layer) | F / (d t) against the layer's yield | Shigley section 8-12 |
| `edge_distance` (per layer) | e / d0 against 1.2 | EN 1993-1-8 Table 3.3 |
| `stripping` (a tapped layer) | 0.577 S_y of the layer times A_n = pi d L_e (1/2 + 0.57735 (d - d2)/P), at least the proof load | FED-STD-H28/2; the screw yields before its thread strips |

The joint is derived from the stack the screw stands in, as
`check_fasteners` derives its length: the layers its axis crosses to its
nut or into the part it threads into, washers in the grip, a placement
crossed twice (a tube's two walls) one layer. C = k_b / (k_b + k_m): the
bolt in the grip by eq. 8-17, its plain shank where the standard has one
(ISO 4014's, under the last b), and the members as 30-degree frusta from
the head's and the nut's bearing faces meeting at mid-grip, each piece of
its own layer's modulus (eq. 8-20), a tapped part reaching min(L_e, d)/2
into it (Table 8-7). Which section an interface meets is where it lies
against the plain shank. The edge distance is the least distance from the
axis to the layer's edge at mid-thickness, 24 directions round it. A
layer's material is the placement's or its body's, from the library.

### Loads from a study

`check_fasteners {loads: {study, case?}}` reads the loads off a solved
assembly study instead (`ui::StudyInterfaces`, src/ui/BoltLoads.cpp).
The study bonds the parts the bolts join -- the screws themselves left
out of it, the bonded interface standing for the joint -- and its result
carries each interface's force and moment
([interface forces](../simulation/README.md#interface-forces)). The
screws crossing one interface are a group: its force is shared by count
and its moment about the group's centroid by the elastic bolt-group rule
(Shigley section 8-12): a moment about the screws' axis as shear in
proportion to each screw's distance from the centroid, one in the plane
as tension in proportion to its distance from the axis through it, and
screws in one line carry none of a moment about that line. Each screw's
share splits into the pull along it, which is its `axial_n` (none when
the interface is pressed), and the rest, its shear across that
interface. Refused, before anything is judged: a study that is not a
linear static solid one (large deformation, a contact or a thermal load:
the element forces are then not K u), one with no result or a stale one,
one whose result carries no interface forces (no bonded group, or solved
before they were kept: run it again), and a study of several load cases
without `case`. A screw two of whose study parts meet with no shared
node between them -- they do not touch -- is `unchecked`.

A study that preloads a screw ([bolt
preload](../simulation/README.md#bolt-preload)) gives that screw its own
tension and clamp instead of a share: `tension` and `combined` read the
solved F_b, `separation` and `slip` the clamp F_m left across its
interfaces (`bolt_n`, `clamp_n`, and `study_joint_constant` (F_b - F_i) / P
beside the frustum's `joint_constant`). A screw the study does not preload
across an interface a preloaded one crosses is `unchecked`: that
interface's force carries the other's clamp.

What a row cannot read is `unchecked`, naming it: a screw with no class
(tension, shear, combined, stripping, and the default preload), a layer
with no material or no yield (its bearing; with no modulus the stiffness,
so tension, separation and slip under an axial load), slip with no
`slip_friction`, a shear on a screw that spans no interface. `rows`
counts the three verdicts, and `ok` is false while any row fails or is
unchecked. Refused before anything is judged: a screw named by two loads,
an occurrence that is not a placed screw, a load with neither force, a
force under 0, `slip_friction` outside (0, 1) or without `loads`.

## BOM and drawings

A BOM row whose part's whole feature list is one Fastener carries `standard`
and `designation` (derived, so it survives a tab rename); both go in the CSV
export and the `bom` RPC, and are empty for modelled parts. Such a part (and
a bearing, spherical bearing, rod end or retaining ring) is BOUGHT under its
designation without being told, its `part_number` the designation, unless
the part declares a [source](../assemblies/README.md#part-sources) of its
own. The
`fastener_callout` drawing dimension (assembly views only) is a leader naming
the occurrence's designation — the same string the BOM carries.

## GUI

- **Fastener tool** (`###tb_fastener` on the assembly toolbar, command
  `assembly.fastener`; `src/ui/FastenerTool.{h,cpp}`): a tool session, not a
  form. It opens in **From a rim** with the rim pick armed, and offers a mode
  switch to **Through a point** (`###fastener_mode_through`), which arms a face
  point pick (`###fastener_pick_point`), adds size buttons (`M3`..`M12`; until
  one is pressed the size follows the stack: the largest no thicker than its
  thinnest layer, so two 10 mm plates start at M10), a
  **Drill missing holes** toggle (`###fastener_drill`) with hole fit buttons
  (`close` / `normal` / `loose`), and a live per-layer breakdown (`drill`,
  existing hole, or refusal). The window offers the screw
  standards whose head stands proud as buttons labelled with what each is
  (countersunk `iso10642` is reached through `fit_fastener`), washer and nut
  toggles, and
  once a rim is picked the optional far-end pick with Clear. The derivation
  summary (or the refusal) is shown live above Place, and Place stays disabled
  until there is a fit. After Place the pick re-arms with the same options —
  holes come in patterns — and the window tallies placed and joined; Done
  ends the session. With nothing picked, Place is refused visibly. A rim on
  a hole of a [hole pattern](../modeling/holes-and-threads.md#hole-patterns)
  with a Hole on it also offers **Fill the pattern (N)**
  (`###fastener_fill_pattern`), the ghost joint in every hole, disabled
  saying why when a hole refuses
  ([fasteners in a pattern](../assemblies/README.md#fasteners-in-a-pattern)).
- **Ghost preview**: `SyncFastenerGhost`, called every frame, draws the
  planned pieces (plus translucent drill cylinders in **Through a point** mode
  for each `drill` layer) as translucent blue instances through the mesh
  renderer's ghost pass, rebuilt only when the plan or options change and
  removed when the
  session ends. It follows tool state, which no document version tracks, so it
  cannot live in the version-gated renderer resync. The offline ray tracer
  (`render_still`) does not draw it; `screenshot` does.
- The tool's pick slot is registered in the tool-session table
  (`kToolSessions`, `src/ui/FeatureEditor.cpp`) that both routes a pick and
  keeps the slot alive; `tests/test_conventions.cpp` fails if a session
  sentinel is missing from it.
- **Check fasteners** (`###bom_check_fasteners`) sits beside the Bill of
  materials in the Occurrence panel, with its findings listed under it.

## Bearings

Radial ball bearings — deep-groove, and single-row angular-contact —
generated from their designation the way a
fastener is from its standard and size: one part per designation, named
`ISO 15 6200`, filed in "Standard parts", placed as an occurrence, counted by
`bom` as a bought row (`standard` `iso15`, `designation` `6200`).
`list_bearings` answers the table itself, smallest bore first, so a part can
be sized to a bearing before one is placed: the pan/tilt head takes the first
60-series row over the shaft its load needs (`parts::BearingsFrom`).

**The table** (`src/core/parts/BearingTable.{h,cpp}`) is ISO 15's boundary
dimensions — d, D, B and the smallest chamfer r_s min — for series 618, 619,
60, 62 and 63 at bores 3 to 100 mm, typed from the standard's tables
and cross-checked against bd_warehouse's and BOSL2's bearing data (to
30 mm) and SKF's *Rolling bearings* catalogue table 1.1 and product pages
(35 to 100 mm; four printed chamfers larger than SKF's own r_a max on the
same row — 61815, 61816, 61817, 61915 — keep the ISO value, as SKF's
corrected 61815 page and Schaeffler's datasheet do). Like the
fastener tables it is a fixed scope: an unknown designation is refused
naming every one carried, and a shield or seal suffix (`6200-2Z`, `608ZZ`)
is refused naming the bare designation, since the BOM would otherwise call a
sealed bearing open. It also carries ISO 492's normal-class tolerances on
the mean bore and outside diameter (0/−8 µm on a 6200's bore, 0/−20 on a
6220's), which is what `check_fits` reads for a ring. Abutment dimensions are a supplier's, not the
standard's, and are carried from one cited catalogue
([abutment limits](#abutment-limits)); load ratings and speeds come from an
imported catalog ([catalogs.md](catalogs.md)).

**The body** (`BearingFeature`, `src/core/features/BearingFeature.{h,cpp}`,
JSON type `Bearing`, format v141) is one solid of revolution drawn as a
shielded bearing: an inner and an outer ring standing proud of a recessed
shield on each side, the four outer corners chamfered at r_s min, and the
ball space an internal toroidal void. One solid rather than rings and balls
because balls are a boolean each and hidden behind a shield anyway, two rings
would be two disconnected solids, and the void keeps the mass honest (a steel
608 weighs 12.2 g against a catalogue's 12 g, a 6200 31.0 g against 32 g).
The proportions inside the envelope (lands 0.3 of the section, shields
recessed 0.05 B, a ball space of 0.6 of the smaller of the section and B) are
drawing choices, named once in the .cpp; none is an ISO 15 dimension. It
cannot turn: a mechanism mates it rigidly to one seat and turns on the other.
Its axis is local +Z with side A on z = 0.

Its faces are named by what they are: `<id>/bore`, `/outside`,
`/inner_side_a|b` and `/outer_side_a|b` (a shaft shoulder bears on the inner
ring, a housing's on the outer), `/shield_a|b`.

### Angular-contact bearings

Series 718, 70 and 72 at bores 10 to 100 mm. ISO 15 is one plan for every
radial bearing, so an angular-contact bearing of a bore code has the d, D
and B of the 618, 60 or 62 deep-groove row (checked against SKF's tables
for 72..BE, and its super-precision tables for 70 and 718; r_s min is the
back-face chamfer, the deep-groove row's). The table generates one row per
contact angle, and **the angle is part of the designation**, as SKF and
ISO write it: `7208 C` 15°, `7208 AC` 25°, `7208 B` 40° (`list_bearings`
returns it as `contact_deg`, 0 for a deep-groove row). It decides how much
thrust the bearing takes and how a pair is arranged, so a bare `7208` is
refused naming the three, and a supplier's further code (`7208 BEP`,
`71816 CDGB/P4`: design, preload, precision) is refused naming the bare one,
as a shield suffix is. The BOM row is `iso15`, `7208 B`.

The body is the same one solid, drawn with the outer ring's land lower on
side B: **side A is the back face**, the outer ring's high shoulder, and the
bearing carries the shaft's thrust toward side A. A pair is two placements
facing each other (face to face) or away (back to back); `fit_bearing` puts
side A on the shoulder, so a bearing facing the other way is placed with
`add_bearing` and an orientation. The abutment table is SKF's deep-groove
rows only, so `check_seat` leaves an angular-contact shoulder unverified,
saying so, unless a catalog is passed.

### Abutment limits

How far a shoulder must and may reach is not in ISO 15; each supplier
publishes it. `parts::AbutmentOf` (`BearingTable`) carries, for every
deep-groove designation of the table SKF lists, the "Abutment and fillet
dimensions" of SKF's *Rolling bearings* catalogue, PUB BU/P1 17000 EN
(2018), product table 1.1 "Single row deep groove ball bearings",
pp. 260-293 — from bore 35 read from SKF's product pages, which refine
several printed values, and the row names that source
(`parts::AbutmentSourceOf`; the three whose page did not load, and the open
61920, are the print's):

| limit | judges | too far means |
|---|---|---|
| d_a min | the shaft shoulder's diameter, from below | the inner ring's side face is unsupported |
| d_a max | the shaft shoulder's diameter, from above | it reaches the shield, and leaves no ring face for a puller |
| D_a max | the housing shoulder's bore, from above | the outer ring's side face is unsupported |
| r_a max | either fillet | the ring rides up it instead of seating |

- SKF prints d_a max only for a CAPPED bearing; the open row's column is a
  dash. The body is drawn shielded, so every limit of a row is read from
  the 2Z row, or from the capped row SKF lists where it lists no 2Z (2RS1
  for 61804-61806, 61904-61906 and the 618 and 619 sizes from 35), or
  from the
  open row with no d_a max where it lists no capped one (618/4-618/9,
  61917, 61918, 61920). The row names its `variant`.
- A value SKF does not publish is absent, not invented. SKF lists no 618/3,
  619/3, 605 or 606, so those have no row, and SKF gives no D_a min for a
  deep-groove ball bearing.
- bd_warehouse's SKF-derived table (bores to 10 mm) agrees with every row
  it has; `tests/test_bearings.cpp` checks rows against the catalogue.

`list_bearings` returns each row's limits (`d_a_min_mm`, `d_a_max_mm`,
`D_a_max_mm`, `r_a_max_mm`, null where absent) so a generator models its
shoulders inside them, and `check_seat` judges against them
([fits and seats](#fits-and-seats)).

### Placing one on a seat

`ui::FitBearing` (`src/ui/BearingActions.{h,cpp}`), RPC `fit_bearing`. The
pick is the **seat**: a cylindrical face, or the circular rim where it meets
its shoulder. `parts::SeatOf` (`src/core/parts/BearingSeat.{h,cpp}`) reads it
off the part: shaft or housing bore (from the face's outward normal), its
diameter, and at each end whether a square face stops a bearing there, how
far it reaches, and any fillet into it — the bearing sits on the shoulder
plane past the fillet. A face with a shoulder at both ends or neither is
refused asking for the rim.

- **Which bearing.** A shaft takes the rows whose d is its diameter, a
  housing bore those whose D is. A Ø10 journal takes fourteen (61800, 61900,
  6000, 6200, 6300, and 71800, 7000 and 7200 at each of C, AC and B), so
  `designation` or `series` says which — a series of angular-contact rows
  still holds three angles, so only a designation names one — and several
  with neither is refused naming them; a designation of another size is
  refused naming the ones that fit. A seat that is not a stocked size is
  refused: a fit is a tolerance class on the seat, not a different diameter.
  A seat on a PRINTED part (`set_print_process`) is read at the diameter it
  prints, so a PETG housing modelled Ø32.3 for a 6002 takes the 6002 and the
  summary says "modelled Ø32.3, prints Ø32"; `check_seat` judges that printed
  diameter and reports the modelled one beside it.
- **The mate.** A fastened mate `Bearing seat` between the ring (bore to a
  journal, outside to a housing bore) and the seat, its degrees of freedom
  measured from the poses so the solve moves nothing — a fastener's `Bolted`
  mate, done the same way. The other ring is read, and mated only when
  asked: see [both rings](#both-rings).
- `dry_run` derives without placing; `candidates` lists what fits either way.

### Fits and seats

- **`check_fits`** reads a bearing ring as one side of a round mate with the
  ring's own ISO 492 band, and the ring says which side it is (the bore is
  the hole). The other side takes a class or explicit deviations; a class of
  the wrong case is refused. k5 on a journal is transition in an H7 hole and
  interference on a bearing bore, which is why the band matters. A bearing
  fit is **reported**, never judged: which ring wants the tight fit depends on
  which one turns relative to the load, and the model does not say
  ([../tolerances/README.md](../tolerances/README.md#checks)). A seat on a
  PRINTED part is read at what it prints, so a PETG housing's bore for a
  Ø22 outside is modelled Ø22.3 and the fit says so
  ([../tolerances/README.md](../tolerances/README.md#printed-parts)).
- **`check_seat {occurrence}`** (`ui::CheckSeat`) checks a placed bearing
  against the seats its rings are mated to, read with the same `SeatOf`: the
  seat is the ring's basic size, the ring sits on its shoulder (within
  0.01 mm), and the shoulder and its fillet are within the supplier's
  [abutment limits](#abutment-limits): a shaft shoulder below d_a min or
  above d_a max, a housing shoulder's bore above D_a max, a fillet above
  r_a max each FAIL, the check naming its `limit`, `source` and `variant`.
  A limit the catalogue does not print is unverified with the reason — d_a
  max for 618/4-618/9; every limit for 618/3, 619/3, 605 and 606, whose
  shoulder is then judged only to reach past the ring's chamfer and whose
  fillet against r_s min. The row used is returned as `abutment` (null for
  those four). An installed catalog (`catalog`, `revision`, `hash`,
  `designation?`) is checked against the same measurements on top. Both
  rings are checked, the one no mate reaches through the seat it sits on
  ([both rings](#both-rings)); a ring with no seat found is unverified,
  never a pass. A ring with no shoulder at the end it sits at is located
  by a retaining ring seated in a groove beside it
  ([a ring in its groove](#a-ring-in-its-groove)) — `<ring>_ring_located`
  passes and `<ring>_retainer_reach` judges the ring's installed reach by
  the same abutment limits — and with neither it is
  `<ring>_ring_located: unverified`.

### Both rings

The body is one solid, so in a mechanism it is mated to ONE seat: fastened
to the housing and to the shaft at once, it would lock the shaft to the
housing. The other ring still sits on a seat, and that seat is what is
checked:

- **`check_seat`** reads a ring no mate reaches through the cylinder under
  it: a face of another placement on the bearing's axis (within 1 µm, the
  directions within 1e-5), of the ring's sense (a shaft for the bore, a
  bore for the outside), running under the ring's width, and within 5 % or
  0.5 mm of its size, so an unrelated coaxial face (a clearance bore, a hub)
  is not taken for a seat. The nearest diameter wins, and the usual checks
  then judge it: a bore of another size FAILS the diameter rather than being
  passed over. Its entry in `seats` says `found: coaxial` with `mate: null`,
  and names the placement and face (`occurrence`, `inner_path`,
  `feature_id`, `face`).
- **`fit_bearing`** places and fastens the picked ring as before, then reads
  the other ring the same way and returns it as `other_ring` {ring, seat?,
  diameter_check?}. It does NOT mate it unless asked: in a mechanism the
  shaft already turns in the housing by a joint of its own, and a second
  joint through the bearing closes a redundant loop for the solver to
  reconcile. `mate_other: true` adds a **revolute** mate (`Bearing inner
  ring` / `Bearing outer ring`) from that seat to the ring, as placed, for an
  assembly where the bearing IS the joint. Asked for with no seat under the
  ring, it says so in its own answer (`other_mate` 0, the summary) and
  leaves the placement it was asked for first.
- **`check_fits`** reads fits off mates, so the other ring's fit is listed
  once `mate_other` (or a hand-made mate) names its seat.

### GUI

**Bearing tool** (`###tb_bearing`, command `assembly.bearing`,
`src/ui/BearingTool.{h,cpp}`): a tool session like the fastener's. It opens
with the seat pick armed (a face or an edge); once a seat is picked the
bearings its diameter takes are offered as buttons (`###bearing_des_6200`),
the summary or refusal is shown live, a translucent ghost stands where Place
would put it, and Place re-arms for the next seat.

### Tests

`tests/test_bearings.cpp` (the table against ISO 15, the abutment rows
against SKF's and the absent ones absent, the refusals, ISO 492
bands, the body's named faces and its volume by Pappus, round trip, placing
on a journal by face and by rim, a housing bore, a part-tab refusal, the BOM,
`check_fits` on a k5 journal, `check_seat` with a square shoulder inside
d_a, one below d_a min, one above d_a max, a housing shoulder past D_a max,
a fillet past r_a max, a 606 SKF does not list, and a catalog, both rings — the housing found under an unmated
outer ring, a wrong-size bore failing, `mate_other`'s revolute moving
nothing, and the answer when nothing is there), GUI `parts/a_bearing_is_placed_on_a_picked_shaft`.
Golden `v141-bearing`.

## Spherical plain bearings and rod ends

What swivels: radial spherical plain bearings and rod ends, from one cited
catalogue, SKF's *Spherical plain bearings and rod ends* (PUB BU/P1 06116/1
EN, 2013), whose rows follow ISO 12240-1 and ISO 12240-4 and were checked
against the standards' own tables (`src/core/parts/SphericalTable.{h,cpp}`;
`parts::SphericalSource()`). A fixed scope like every table here: an
unknown designation is refused naming the carried ones, a suffix (`2RS`,
`/VZ019`) naming the bare one, and a spelling without the catalogue's
spaces (`GE12E`) naming how it is written.

- **Spherical plain bearings**: ISO 12240-1 dimension series E, steel/steel,
  `GE 6 E` to `GE 80 ES` — d, D, B (inner ring), C (outer ring), dk
  (sphere), the tilt angle α, the chamfers and the catalogue's mass (table
  2.1). At d 25 and 30 SKF's dk (35.5, 40.7) is taken over ISO's reference
  35 and 40: it is the ball that is bought.
- **Rod ends**: ISO 12240-4 dimension series K (`SIKAC..M` female,
  `SAKAC..M` male, d 5 to 30, steel/bronze, tables 6.6 and 6.7) and series
  E (`SI..E(S)` female, `SA..E(S)` male, d 6 to 30, tables 6.1 and 6.3) —
  bore, ball, housing width C1, eye d2, eye centre to the shank's end h,
  thread and its length (l1 male, l3 female), the female's neck and shank,
  α, mass. **The hand is in the designation**, as the catalogue writes it:
  an L in the prefix is the left-hand thread of the same size and pitch
  (`SILKAC 8 M`, `SAL 20 ES`), so a tie rod's two ends are two BOM rows.

### Two pieces and a swivel

A swivel is two pieces, so each is its own generated part and its own
occurrence: the **outer** — a bearing's outer ring (`SphericalBearing`), a
rod end's housing (`RodEnd`) — and the **ball**, the inner ring
(`SphericalInnerRing`, named by the designation it belongs to). They are
joined by a **ball mate `Swivel`** at the sphere's centre, a = the ball,
b = the outer, its **cone the catalogue's α** ([mate
limits](../assemblies/README.md#mate-limits)): a tilt inside it stands, one
past it is outside the cone and said so. One solid could not swivel: a pin
through its bore would clash with it the moment the housing tilted. So the
pin is mated to the ball's bore, the housing to its rod, and the housing
tilts about the ball with nothing overlapping (the ball is drawn 0.01 mm
under its seat on the radius, `swivel::kBallClearance`, which keeps two
coincident spheres out of a contact check's booleans).

Every piece is built with the sphere's centre on the origin and the bore
axis on +Z, and a rod end's shank along +X to its end face at x = h. Faces:
`<id>/sphere` (the ball, or its seat), `/bore`, `/outside` (an outer ring,
or the eye), `/side_a|b` (z < 0, z > 0), `/thread`, `/shank_end`. The
drawing leaves out what the catalogue does not dimension or a contact check
does not need — wrench flats, the grease nipple, lubrication grooves, the
ball's chamfers — and a male shank's neck between eye and thread is drawn
at the thread's minor diameter, the catalogue giving none. Steel: a
GE 12 E's two pieces weigh within 15 % of its catalogued 17 g, and a rod
end is HEAVY — a SIKAC 8 M 64 g against 43 g — because a female shank is
drawn round at its d4 max, without its wrench flats.

**The BOM** counts what is bought: a bearing or rod end is one row
(`standard` `iso12240-1` or `iso12240-4`, `designation` `GE 12 E` or
`SIKAC 8 M`), its ball folded into it — no row of its own, its mass in the
row's unit mass. A ball whose bearing is not placed is listed as a part of
its own, so nothing goes missing from the mass.

`add_spherical_bearing` and `add_rod_end` {designation, position?,
orientation?} (`ui::AddSphericalBearing`, `ui::AddRodEnd`,
`src/ui/SphericalActions.{h,cpp}`) place both pieces and the swivel where
told — one undo step, refused on a part tab and for an unknown designation
before any tab is made. `list_spherical_bearings {min_bore_mm?}` and
`list_rod_ends {thread?, male?, right_hand?, min_bore_mm?}` answer the
tables.

### Rod ends

A rod end's shank carries its thread as a **thread region of its hand**
(`ThreadRegion::rightHand`, `core/Feature.h`): external on a male, the
tapped bore on a female, the catalogue's thread length. It engages a tapped
hole or a Thread feature with engagement of the same thread AND hand, so
the overlap is relieved as a screw's is (a tapped bore at whatever size its
table drilled: [thread engagement](../modeling/holes-and-threads.md#thread-engagement)),
and clashes with any other — a
left-hand shank in a right-hand hole is an interference of the thread's
overlap. A Thread feature stamps its hand (`hand`), a tapped Hole and a
generated screw are right-hand; the geometry cache carries the hand
(`kGeometryFormat` 8).

`fit_rod_end {thread, designation?, series?, dry_run?}` (`ui::FitRodEnd`)
screws one into a picked threaded face, `thread` {feature_id, element,
occurrence?, inner_path?} naming a face that carries a thread region:

- **Which**: an internal thread takes a male rod end, an external one a
  female, of the same thread and hand. Several fit (a tapped M8 LH hole
  takes `SALKAC 8 M` and `SAL 8 E`), so `designation` or `series` (`K`,
  `E`) says which, and neither is refused naming them. A designation of
  another size, gender or hand is refused naming the ones that fit
  (`SAKAC 8 M is right-hand, and this is a tapped M8 left-hand thread`).
- **Which way in**: the thread's open end, found by probing just past each
  end of it — outside a hole's wall, or on a stud's axis — for air. A
  thread open at both ends, or neither, is refused (place it with
  `add_rod_end`).
- **How far**: the shorter of the two threads (`engagement_mm`), from the
  open end, the shank's +X along the thread.
- **Held**: a fastened mate `Thread` between the shank's thread and the
  picked face, as placed, so the solve moves nothing; the swivel is
  `add_rod_end`'s.

`tests/test_spherical.cpp`: both tables against the catalogue rows and
their refusals, every rod end's thread one the thread tables know, the
bodies against their rows (an outer ring's volume against the ring less its
chamfers and the sphere's zone, a housing's eye, shank end and thread, the
thread region's hand and length), round trip, two pieces and a swivel
placed and one BOM row per designation with the ball's mass in it, a rod end
on a grounded pin tilted 10° within its 14° (the ball stays on the pin,
nothing clashes) and 20° outside it, `fit_rod_end` on a tapped M8 LH hole
(the candidates, a RH, an M10 and a female refused, the placement, the
thread engaged), a RH shank in a RH hole engaged and in a LH hole a clash,
and a face with no thread refused. Golden `v245-spherical-parts`.

## Retaining rings

DIN 471 rings for shafts and DIN 472 rings for bores, and the groove each
sits in — what locates a bearing ring on the side its shoulder does not.

**The table** (`src/core/parts/RetainingRingTable.{h,cpp}`) is typed from
Seeger-Orbis's data charts, "Seeger-Rings for shafts A3 - A56 / DIN 471"
and "Seeger-Rings for bores J8 - J58" and "J60 - J150 / DIN 472" (the
Seeger catalogue's sections 10 and 11, the datasheet PDFs on
seeger-orbis.com): DIN 471 sizes 3 to 56, DIN 472 sizes 8 to 72 (the
outside diameters of the bearings to 30 mm bore). Per
size, the ring — thickness s, free diameter d3 (a 471 ring's inside, a 472
ring's outside), lug height a, section b, lug hole d5 — and the groove —
diameter d2, width m (min), depth t, edge distance n (min). A fixed scope:
a size it does not carry is refused naming the nearest and the full list
("no DIN 471 ring for a Ø43 shaft — the nearest carried are 42 or 44"),
and a standard other than `din471` or `din472` is refused naming both.

**The ring** (`RetainingRingFeature`,
`src/core/features/RetainingRingFeature.{h,cpp}`, JSON type
`RetainingRing` {standard, size}, format v156) is SIMPLIFIED: a flat annulus
s thick at the FREE diameter with the table's section b — no opening and no
lugs, whose angular extent the table does not give. A 471 ring's inside is
d3, its outside d3 + 2b; a 472's outside d3, its inside d3 - 2b. Free, a 471
ring is smaller than its groove (d3 < d2; that grip is what holds it), so in
its groove the drawn ring overlaps the floor by (d2 - d3)/2. Axis +Z, side A
on z = 0; faces `<id>/bore`, `/outside`, `/ring_side_a|b`. Steel.

`add_retaining_ring {standard, size, position?, orientation?}`
(`ui::AddRetainingRing`, `src/ui/RetainingRingActions.{h,cpp}`) places one
where told, as `add_bearing` does: one generated part per spec, named
`DIN 471 25x1.2`, in "Standard parts", refused on a part tab and refused
before a tab is made for an unknown size. `bom` counts it as bought,
`standard` `din471`, `designation` `25x1.2`. `list_retaining_rings
{standard, min_size_mm?}` answers the table, groove included.

### The groove

`RetainingRingGrooveFeature` (`src/core/features/RetainingRingGrooveFeature.{h,cpp}`,
JSON type `RetainingRingGroove`, v156) cuts the groove in a part:

- `face`: a cylindrical face — a shaft takes `din471`, a bore's wall
  `din472`, read from the face's normal like a Thread's. `standard?` may
  name it; the other one is refused.
- `from`: a circular edge at ONE END of that face, the side of what the
  ring holds — the rim where a journal meets the shoulder its bearing sits
  on. `offset` (+`offset_expr`) is the distance from it into the face to
  the groove's NEAR flank, the one the ring bears on: the bearing's width,
  for a bearing held between the shoulder and the ring.
- On a PRINTED part (`set_print_process`) the face is read at the size it
  prints, as `fit_bearing` reads a seat — a PETG journal for a Ø25 ring is
  modelled Ø24.9 and takes the Ø25's groove — and the floor is cut where
  it prints at d2.
- The groove is the row for the face's diameter: d2 deep, m wide. Refused,
  never adjusted, when the face's diameter is not a carried size, the
  groove runs off the face, or less than the edge distance n is left past
  it — the land that carries the ring's thrust toward the free end; the
  refusal says the largest offset that fits.
- Faces `<id>/groove_floor`, `/groove_flank_a` (the near flank) and
  `/groove_flank_b`, roles `groove_floor` and `groove_flank`.

So a journal for a bearing located by a ring is B + m + n long past its
shoulder at least, and `list_retaining_rings` gives m and n before anything
is cut.

### A ring in its groove

`fit_retaining_ring {groove, dry_run?}` (`ui::FitRetainingRing`,
`src/ui/RetainingRingActions.{h,cpp}`) puts the ring a groove takes into
it. `groove` names any face of a `RetainingRingGroove` (its floor or a
flank) on a placed part, with the `occurrence` (and `inner_path`) it is on;
a name several placements answer to is refused naming them.

- **Which ring** is the groove's: the standard and size it was cut for
  (DIN 471 in a shaft, 472 in a bore). It is added as a bought part
  (`add_retaining_ring`'s one part per spec).
- **Where.** It is attached to the grooved placement and **seated** by
  `assembly::SeatRider` on the groove's faces by name
  ([attached, and mated](#attached-and-mated)): `groove_flank_a` is the
  face, `groove_floor` the axis, and its `ring_side_a` lies on the flank,
  the ring standing in the groove off it (the flank's outward normal is the
  seat's Z, and the ring's +Z runs from side A). So it follows the groove
  when the part changes — a journal made longer, a groove's offset — and a
  groove that is deleted leaves it in error, as a fastener's lost hole
  does. One ring to a groove: a second is refused naming the first.
- **Its grip is not a clash.** Drawn at its free diameter, a 471 ring's
  inside (d3) is under the groove's floor (d2), so the ring overlaps the
  shaft by (d2 - d3)/2 over its thickness — which is what holds it. Both
  features stamp a `RingGrip` on their body (`core/Feature.h`: the groove
  on its floor, the ring on the face that grips — a 471's bore, a 472's
  outside), as a Thread stamps the `ThreadRegion` a screw may engage, and
  `Measure::ContactBetween` relieves EXACTLY that annulus: between the ring's
  grip face and the floor, over the ring's thickness, and only for a ring
  and a groove of the same standard and size, on one axis, the ring inside
  the groove's width. Anything else either overlaps is still a clash: a
  ring half a millimetre out of its groove, or a ring of the next size in
  it. It is geometry, not a flag on the pair, so it holds wherever contact
  is asked — `interference` (a named pair reports `ring_grip_pairs` and
  `ring_grip_volume_mm3`), the exact sweep, `contact_report`, an exact motion
  study (which bypasses its contact cache for a body with grips, as for
  threads) — and needs no assembly: the seat is how a ring gets there, the
  grip is why it may be there. It is the same designed-overlap step that
  relieves a press fit
  ([designed overlaps](../inspect/README.md#designed-overlaps)): a ring has
  no tolerance to read, so its grip is stamped rather than inferred from
  bands. The mesh mode of a sweep has no grips and
  reports the overlap, as it does a thread. The geometry cache carries the
  grips (`kGeometryFormat` 5), so a reopened project relieves them too.
- **It locates a bearing.** `check_seat` reads a bearing ring that has no
  shoulder at the end it sits at as located by a ring seated (attached,
  its seat resolving) in a groove of the seat's own placement — 471 on the
  shaft for an inner ring, 472 in the bore for an outer — on the bearing's
  axis, beside the ring within the groove's float (m - s, plus 0.01 mm).
  The seat's entry names it (`retainer` {occurrence, designation, gap_mm,
  reach_mm}); `<ring>_ring_located` passes, and `<ring>_retainer_reach`
  judges the ring's reach as installed — its inside on the floor, d2 + 2b
  for a 471, d2 - 2b for a 472 — against the same
  [abutment limits](#abutment-limits) as a shoulder: d_a min to d_a max on
  a shaft, D_a max in a housing. A DIN 471 25 reaches Ø29.9, inside a
  6005-2Z's 28.2 to 31.9.

`tests/test_retaining_rings.cpp`: the table against the charts at several
sizes and against itself (t is half of d1 - d2 on every row), the refusals,
both rings' bodies and named faces, a groove cut on a Ø25 shaft from the
shoulder and from the free end (its floor, flanks and removed volume), a
groove in a Ø47 bore, every groove refusal, round trip, and placing and
counting rings in an assembly; a ring fitted into its groove (pose,
seat, a second refused, a face no groove made refused, following the groove
when its offset changes), its grip relieved in its groove and not half a
millimetre out of it or at another size, a groove on a printed shaft, and
`check_seat` reading a seated ring as locating a 6005's inner ring (and not
once its seat is lost). Golden `v156-retaining-ring`.

## Hose clamps

DIN 3017-1 form A worm-drive hose clamps: what holds a hose on its barb.

**The table** (`assets/parts/din3017_1.csv`, read by
`src/core/parts/HoseClampTable.{h,cpp}`) is typed from DIN 3017-1:1998-05,
Tabellen 3 and 4 (9 mm band) and 5 (13 mm band), 8-12 to 140-160 mm, 37
sizes. Per size: the clamping range d, band width b1 and its thickness s1
(a range), the housing's width b2 and height h1 (maxima), the worm
screw's hex s2, and the installation and proof torques. The standard's
2021-09 edition has replaced this one and could not be read; a catalogue
of the same clamps (NORMA's TORRO) sells a 12 mm band where the 1998 text
has 13, and the table is the standard's. A fixed scope: a size it does not
carry is refused naming the nearest and the list, never interpolated. The
standard gives no masses, so a clamp weighs what its drawn steel does.

**The clamp** (`HoseClampFeature`,
`src/core/features/HoseClampFeature.{h,cpp}`, JSON type `HoseClamp`
{size, clamp_d_mm}, v288) is SIMPLIFIED: the band, b1 wide and s1 (the
range's upper value) thick, its inside on `clamp_d_mm` -- the diameter it
is closed on, within its range, refused outside it -- and the housing as
an envelope b2 by b2 by h1 on +X, the two housing sizes the standard
bounds (it does not give the housing's length round the band), hollow
along the band with walls s1 thick, as the stamped housing is. No screw,
no slots, and one turn of band with no overlap: its mass is the drawn
steel's, an estimate, since the standard states none. Axis +Z, the band
centred on z = 0; faces `<id>/bore` (the band's inside) and `/outside`,
as a ring's. Steel. One generated part per size AND diameter
("DIN 3017 A 20-32x9 on 25"), since a clamp closed on 25 mm is not the
same solid as one closed on 30; the BOM row is the clamp, `standard`
`din3017-1`, `designation` `A 20-32x9`, so both count in one row only
when they are closed on one diameter. Like every standard part it keeps
its hand in a mirrored unit and takes no drill.

`add_hose_clamp {size, clamp_d_mm, position?, orientation?, name?}`
(`ui::AddHoseClamp`, `src/ui/HoseClampActions.{h,cpp}`) places one where
told. `fit_hose_clamp {route, node | end, band_mm?, dry_run?, name?}`
clamps a HOSE's end stop: the hose's `od_mm` picks the range with the
smallest upper end that holds it, of `band_mm` (9 or 13) or the
narrowest band carried, the band is closed on that diameter, and the
clamp is placed on the run's axis, its centre one band width in from the
port -- inside the stop's stub, which must be at least that long. It is
refused, placing nothing, for a route that is not a hose, a node that is
not an end stop, a hose no range holds (naming the nearest), a band the
table has not, and an end that already has a clamp; a placement is one
undo step. `route_report`'s `clamp` rows then judge every hose end
([checks](../assemblies/routing.md#checks)): unchecked with no clamp,
failed when the hose has outgrown the clamp's range or the band is
closed on another diameter. `list_hose_clamps {fits_od_mm?, band_mm?}`
answers the table.

`tests/test_hose_clamps.cpp` (`[hose_clamp]`): the table against the
standard's rows, the refusals naming the nearest, the clamp's band and
housing against its row, a hose between two barbs clamped at both ends
on its axis (one BOM row of two, bought, weighed), a second clamp, a
foreign band and a node that is no end refused changing nothing, and both
clamps failing once the hose grows past their range. Golden
`v288-hose-clamp`.

## RPCs

`list_bearings {series?, min_bore_mm?}` (the table's rows, smallest bore
first, each with its contact angle and abutment limits: what a generator
sizes a journal, its shoulder and a housing from before anything is
placed), `add_bearing
{designation, position?, orientation?}`, `fit_bearing {seat,
designation?, series?, dry_run?}`, `check_seat {occurrence, catalog?,
revision?, hash?, designation?}`; `list_retaining_rings {standard,
min_size_mm?}`, `add_retaining_ring {standard, size, position?,
orientation?}`, `fit_retaining_ring {groove, dry_run?}`;
`list_hose_clamps {fits_od_mm?, band_mm?}`, `add_hose_clamp {size,
clamp_d_mm, position?, orientation?, name?}`, `fit_hose_clamp {route,
node | end, band_mm?, dry_run?, name?}`;
`list_spherical_bearings {min_bore_mm?}`, `add_spherical_bearing
{designation, position?, orientation?}`, `list_rod_ends {thread?, male?,
right_hand?, min_bore_mm?}`, `add_rod_end {designation, position?,
orientation?}`, `fit_rod_end {thread, designation?, series?, dry_run?}`;
`add_fastener {standard, size, length?, drive?, property_class?,
position?, orientation?}`
(places where told), `fit_fastener {rim | pattern | through | along, standard?,
drive?, size?, property_class?, nut?, washer_under_head?, washer_under_nut?,
washer?, far_end?, holes?, fit?, dry_run?}` (`pattern` {occurrence, inner_path?, feature_id} fills
every hole of a hole pattern:
[fasteners in a pattern](../assemblies/README.md#fasteners-in-a-pattern);
`through` {occurrence, inner_path?, at_mm, direction?} traverses a stack from a
face point and optionally match-drills missing layers; `along` {occurrence,
inner_path?, edge | face, pitch_mm? | count?, edge_distance_mm?,
end_distance_mm?}, with `holes` required, places a row into a new
`HolePattern` copied across layers),
`check_fasteners {loads?, slip_friction?}` ([what a bolt
carries](#what-a-bolt-carries)), `set_fastener_preload {occurrence,
preload_n? | torque_n_m?, friction?, clear?}`, `bom`
(`src/remote/RemoteAssembly.cpp`).

## Tests

`tests/test_parts.cpp` (the tables, their shapes and refusals, the generated
geometry against the rows — an M6x20 ISO 4762 volume computed from head +
shank − socket; ISO 4014's thread region over its last b, its b at each
length band and its refusal at or under b, and its own lengths; the
clearance table against ISO 273; an inch hole's nominal size, the inch
fits, the B18.2.2 plain nut and the B18.16.6 nylon-insert lock nut (all
Type NM and NE sizes scaled by 25.4 mm/in and verified taller than
B18.2.2); ASME B18.3's 1/4-20 row in mm, its refusal, its inch length
series and a 1/4-20 x 3/4 measured against Table 1), `tests/test_actions.cpp` (`[parts]`: one part per spec and
the part-tab refusal, the four derivation cases, whole joints with washers and
nut, a second pick, a thread ends a joint, a thread run on through two
bodies of a part, countersunk screws, a bolt mates
the parts, riders, a rim on two placements, pieces following holes that
move — a plate thickened and thinned, bores moved, a pre-v157 rider seated on
its first solve, a suppressed hole's error, a 13.5 mm hole fitted as an
M12 and an M20x180 ISO 4014, an inch joint through a 0.281 in hole, and
`min_radius` leaving a covered rim out), `tests/fastener_stack_smoke.py`
(`fit_fastener` and `check_fasteners` agree on where a joint ends),
`tests/test_drawing.cpp` (`fastener_callout`),
`tests/drawing_frames_smoke.py` (an ASME B18.3 screw placed, refused at an
unknown size, and BOUGHT in a parts list),
`tests/test_faceselector.cpp` (a head-on rim pick takes the near rim),
`tests/test_pattern_fastener.cpp` (a pattern filled, `no_hole`,
`misaligned`, the fastener mate's mark), `tests/test_actions.cpp`
(`fit_fastener` through plates/round tube/sheet metal/shared part/refusals,
the same joint a rim pick on the drilled hole derives, one undo step, a
sub-assembly's second placement, a bore no wider than the screw;
`fit_fastener` along an edge -- the exact sites, pitch and edge distance --
a narrow flange, a row across two brackets and a row refused at its last
site), `tests/fastener_stack_smoke.py`
and `tests/refused_calls_smoke.py` (RPC `through`/`along` parity and refusals),
GUI `parts/a_fastener_is_placed_by_picking_a_rim` (arm, refuse, pick, far end,
ghost count tracks the options, place, joined, check),
`parts/a_bolt_through_a_point_drills_its_stack` and
`parts/fill_the_pattern_places_every_screw`.
`tests/test_bolt_joint.cpp` (`[bolts]`, the method against hand numbers:
ISO 898-1's stress areas against its formula, the classes and their
refusals, VDI 2230's torque for an M8, Shigley's closed-form member
stiffness against the frusta, a four-bolt group under a torque and a
bending moment and a collinear row, an M8 8.8 in single shear through the
thread and the shank, tension and separation, slip either side of its
limit, a 2 mm layer failing bearing, edge distance, a tapped layer
stripping and holding, a screw with no class unchecked) and
`tests/test_bolt_loads.cpp` (a placed joint's derived stack, grip and
joint constant under a stated load, a torque's preload and its undo, the
refusals, and the study path: two plates pulled apart carry the pull
across their bonded interface, shared equally by their two bolts, and a
stale result is refused; and a `fasteners` requirement through
`check_requirements`: a stated load that slips fails naming the row, one
that holds passes and goes stale when a tightening is stated, unchecked rows
fail it unless `allow_unchecked`, and loads from the study solve it first and
go stale when its load is edited). Goldens
`v69-fastener`, `v70-fastener-kinds`, `v266-fastener-iso4014`,
`v281-fastener-class`, `assembly/v157-attach-seat`,
`assembly/v281-fastener-preload`.

## Not built

- Phillips/Pozidriv drives (the Phillips table is vendored but unused);
  inch hardware beyond ASME B18.3's socket head cap screws, B18.2.2's
  hex nuts and B18.16.6's nylon-insert lock nuts: an inch hex bolt (ASME
  B18.2.1's hex cap screw, partly threaded by its own LT = 2D + 1/4 rule),
  all-metal inch lock nuts, inch washers (B18.21.1 / B18.22.1), UNF screws
  and nuts, plain machine-screw nuts below 1/4 in (B18.6.3), inch sizes in
  the Fastener tool, and an inch clearance fit on the Hole feature.
- Modelled helical threads on generated fasteners (their thread is
  cosmetic; a `Thread` feature on a part can model one).
- Extrusions, motors, o-rings as generated parts; a searchable parts
  browser.
- Rubber-lined P-clips (DIN 3016-1) and 37 degree flare adapters (SAE J514,
  AN / JIC): no copy of either table could be read whole -- the P-clip's
  hole and lug, the adapter's hex per dash size -- so neither is carried.
  A hose clamp's worm screw and band slots, ranges past 160 mm, the
  standard's 2021 edition, and the W2 to W5 stainless grades as their own
  material.
- Bearings past 100 mm bore, and other kinds (roller, thrust, double-row);
  shield and seal variants as their own designations; a bearing whose rings
  turn; abutment limits for angular-contact bearings; `fit_bearing`
  choosing which way an angular-contact bearing faces.
- Spherical plain bearings of other series (ISO 12240-1 G, C, K; the
  GEH/GEG rows) and maintenance-free rod ends (SIKB..F); a
  `fit_spherical_bearing` on a seat; the ball deleted with its outer (they
  are two occurrences, and deleting one leaves the other); a GUI tool for
  either.
- DIN 471/472 rings past 56 and 72 mm, which the bearings from 35 mm bore
  would need.
- A retaining ring's opening and lugs; DIN 6799 (E-clips) and heavy-duty
  rings; a ring tool in the GUI (`fit_retaining_ring` is an RPC); a grip
  carried through a pattern of grooves (a Pattern copies a body's threads,
  not its ring grips).
- Folding hardware in the Occurrences tree.
- A ghost on hover before the rim is picked.
- Attachment chains (an attached occurrence's parent is never itself chased)
  and attaching anything other than fasteners through the GUI
  (`attach_occurrence` is the RPC).
