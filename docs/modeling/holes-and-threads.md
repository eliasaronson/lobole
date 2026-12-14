# Holes and threads

A hole records what it is **for**, not only how wide it is, so the drawing, the
fastener derivation and the interference check can read the intent instead of
reverse-engineering a diameter. A thread is an annotation on a cylindrical
face, cosmetic by default; a modelled one cuts the real helical groove.

## Hole

`HoleFeature` (`src/core/features/HoleFeature.{h,cpp}`), JSON type `Hole`.

- **Centres** come from a sketch (`sketch_id`): its points, and the centres of
  its circles and arcs; coincident centres merge. Circles count so a hole can be
  placed on another body's hole without copying coordinates — project the
  other body's hole edge into the sketch (`project_geometry`, or `external` on
  the Sketch) and the projected circle is the centre. The hole drills along the
  sketch plane's −normal.
- **Kinds** (`hole_kind`): `simple`, `counterbore` (`cb_diameter`, `cb_depth`),
  `countersink` (`cs_diameter`, `cs_depth`). `depth`, or `through` to pierce
  every body below. `diameter` and `depth` are expressions.
- **Every body down the axis.** The hole drills from its sketch plane along
  the axis into every body it meets, to its depth or through all, whether it
  starts on a face, inside a body or in the air above one, and whichever
  body that is: a tapped hole through a hub's bolting ring into the flange
  under it bores both, and one started 0.5 mm under a holder cuts the
  holder. Each body keeps its own piece of the bore, named and marked as the
  Hole's. A hole that meets no material is the empty-space warning below,
  not a quiet no-op.
- **Fit** (`fit: {thread, kind, pitch?}`, kinds `close|normal|loose|tapped`):
  when present, `diameter` is **derived** in `Execute` from the vendored tables
  (`parts::HoleDiameter`, `src/core/parts/FastenerTable.{h,cpp}`) — a
  clearance from `clearance_hole_sizes.csv` (ISO 273), a tap drill from
  `tap_hole_sizes.csv` keyed by thread and pitch (`M6-1`), because the drill
  depends on the pitch. `pitch` 0 means coarse, read from the ISO 4762 table
  (`parts::CoarsePitch`) rather than tabulated twice. Deriving in `Execute`
  rather than at the call site is what makes it survive undo, reload, a
  configuration override and an expression on the thread. A thread or fit the
  tables do not carry is refused; nothing is interpolated or rounded to a
  neighbour. A hole without a fit behaves and serializes as a plain diameter.
- **A printed part's clearance fit** is the size the hole must come out at,
  so on a part with a print process
  ([printed parts](../tolerances/README.md#printed-parts)) it is modelled at
  that size plus the process's hole allowance: M6 normal is Ø6.6 in steel
  and a Ø6.8 model in PETG. A tapped hole keeps its tap drill. The regen hash
  folds the process into these holes and [printed](#printed-holes) ones
  alone, so setting or clearing it rebuilds them and nothing else.
- **A unified thread taps too.** `fit: {thread: "3/8-16 UNC", kind:
  "tapped"}` drills the unified table's own tap drill (5/16" here, see
  [Thread standards](#thread-standards)), because the vendored tap table is
  metric only. The TPI is part of the designation, so a `pitch` that differs
  from it is refused. A clearance fit for a unified size is refused: the
  clearance table is metric.
- **A tapped fit threads the bore.** `RecordTapping` adds an internal thread
  region on every piece of bore the hole cut, so a screw in it engages rather than
  reading as interference (see [Thread engagement](#thread-engagement)), and a
  fastener joint ends at the end of that thread. It also writes the thread on
  the body (a `ThreadMark`: the table's thread at the fit's pitch,
  right-handed, no class), which is what a CAM thread mill reads
  ([thread mill](../cam/operations.md#thread-mill)).
- **A drill's point** (`drill_point_deg`, the included angle). A blind
  hole's floor is modelled as the drill that makes it leaves it: a cone
  under the full-diameter `depth`, its face named `<id>/p<entity>/point`
  (role `point`). Absent, it is derived from what makes the hole: a hole
  with a fit is drilled to a drill table's size, and those tables are ISO
  235 jobber drills, whose point is 118 degrees; a plain diameter says
  nothing about how it is made and keeps a flat floor. 180 states a flat
  floor (a hole bored with an end mill), and anything outside 30 to 180 is
  refused. A through hole has no floor, and neither has a hole drilled on
  into a pocket or out of the far side: no cone is cut where the floor is
  in air, which would only rename the faces it touches.
- **Thread depth** (`thread_depth`, + `_expr`, mm from the mouth; a tapped
  fit only, refused on any other hole and deeper than the hole). A tap's
  lead cuts no full thread, so a blind tapped hole is threaded short of its
  floor: absent, the depth less three pitches, the lead of the blind-hole
  tap (ISO 8830 / DIN 2197 form C, 2-3 threads) -- an M6 drilled 12 deep is
  threaded 9; a through hole is threaded through. A hole too shallow to
  leave a pitch of full thread above that is threaded to its floor and
  warns. The depth is measured from the hole's start, its sketch plane
  (the mouth when it starts on the face). The Hole's `ThreadRegion` and
  `ThreadMark` carry the length, so a screw that runs past the thread
  clashes, the callout states the thread's depth before the drill's, and a
  thread mill stops there. Through several bodies each body's region is its
  share of the one thread, from where its piece of the bore begins to where
  the thread ends, and a piece wholly past the end is drilled, not
  threaded.
- **On the body.** Every bore a Hole cut is written on its body as a
  `HoleMark` (the bore, the Hole's id and name, diameter, depth, through,
  the point it has, a tapped fit's thread), transient like a `ThreadMark`
  and carried in the baked geometry: what a CAM drill reads of the floor
  ([drill](../cam/operations.md#drill)) and what the job's list of holes it
  does not cut is made from
  ([simulation](../cam/simulation.md#what-the-job-does-not-cut)).
- **Patterned.** A pattern of a Hole gives each copy's bore the seed's
  `HoleMark`, `ThreadMark` and `ThreadRegion` (`PatternFeature.cpp`,
  `CarryMarks`), so a patterned tapped hole is drilled to its point,
  threaded, listed as uncut and relieved for a screw like the seed; so does
  a pattern of a body a hole is in, which fuses new bodies. A mark holds the
  face's name and no geometry, so the copy's is the seed's on the copy's
  face; a mirrored copy keeps the seed's hand, as a tap cuts right-handed on
  either side (`[cam][pattern]` in `tests/test_cam_honest.cpp`).
- **Empty-space warning.** A hole checks, per centre, whether its axis passes
  through a non-reference body anywhere down the bore (clipped to the bodies'
  bounding box). The axis is split where it crosses each body's faces and the
  middle of each piece classified, so a thin plate anywhere along a long
  through bore is found; centres that meet no material are listed in the
  feature's warning.
  Some centres missing is the case nothing else reports — the cut still
  removes material elsewhere. The warning reminds that sketch coordinates are
  measured from the sketch plane's origin.
- Reference (Derived ghost) bodies are never drilled.
- **Turns with its part.** A bore's cylinder, its counterbore, countersink
  and drill point are built about the hole's own frame (the sketch plane's
  u, v and normal, or the pattern's joint frame), so their seams sit where
  they did when the part is turned: built about the world's axes, a bore
  through an edge of a turned part split into another number of faces
  (`HoleFeature.cpp`, `ToolAxes`; `tests/fuzz/cases/moved-2.jsonl` and
  `moved-22.jsonl`, replayed with the turned copy by `fuzz_corpus_smoke`).

GUI: the Hole tool (`###tb_hole`: pick a flat face, click the centres). The
editor's **Drilled for** combo lists the clearance table's own sizes (so it
cannot offer a size the lookup would refuse) and a **Fit** combo; under a fit
the diameter row is read-only, since the next regeneration would overwrite it.

## Hole patterns

`HolePatternFeature` (`src/core/features/HolePatternFeature.{h,cpp}`), JSON
type `HolePattern`: a joint's hole layout, drawn once in the part that owns
the joint. Reference geometry, like a Frame — it cuts nothing; a
[Hole on it](#a-hole-on-a-pattern) does, and a mating part carries a
[copy of it](#a-copy-from-another-part). A
[pattern mate](../assemblies/README.md#pattern-mates) places a part by its
holes: two patterns' joint frames brought face to face, the layouts checked
to line up; `fit_fastener {pattern}`
[fills every hole](../assemblies/README.md#fasteners-in-a-pattern) with
hardware alone; `fit_fastener {through}` with `holes: "drill"` cuts a `Hole`
through un-drilled layers along an assembly ray; and `fit_fastener {along}`
lays out a row along an edge or flange, creates a `HolePattern` (`points_mm`)
on the owning part, copies it into each crossed layer, cuts the `Hole`
features, and fills the row.

- **Anchor.** `anchor: {face: {feature_id, element}}`, a flat face, or
  `{frame: id}`, a Frame, DatumPlane or DatumAxis (`datumframe::Find`; over
  the RPC the frame may be named, and a name or id that is none of those is
  refused listing the part's; a Frame a Template instance publishes is one,
  by id, name or `{instance, name}`:
  [published frames](templates.md#published-frames)). A face that is not flat is refused naming
  what it is ("is cylindrical"); one a later feature split is refused
  saying to anchor on a Frame; a mesh body's face is refused. Flat
  lofted or B-spline faces (`GeomLib_IsPlanarSurface`) and circular spline
  edges on them (`CADKernel.cpp` `TryCircleEdge`) are recognized alongside
  analytic planes and circles, so pattern anchors and hole-rim selection work
  on flat lofted shells too (`tests/test_pattern_fastener.cpp`).
- **The joint frame** is what everything reads. On a face it is the frame a
  joint mate's connector stands on (`datumframe::JointFaceFrame`, the one
  function `assembly::ConnectorLocalFrame` uses for a joint): the part
  origin projected onto the plane, X the face's in-plane axis
  (`CADShape::FacePlane`), Z its outward normal, out of the part — so
  drilling the pattern's own holes through the face, which moves its
  centroid, does not move the frame. The face is followed through later
  modifications (`assembly::FollowedFace`). On a Frame it is the Frame's own
  axes. `origin_mm: [u, v]` moves it on the anchor and `rotation_deg` turns
  it about Z; each takes an expression.
- **The holes**, exactly one of:
  - `sketch_id`: a sketch **on** the anchor (its plane parallel to the
    anchor and in it; refused with the angle or the gap otherwise). Its
    points and the centres of its circles and arcs, as a Hole reads them,
    each hole's id the entity's. They are read in the anchor's frame and
    move with `origin_mm` and `rotation_deg`, as points do.
  - `points_mm: [[u, v], ...]` in the joint frame, each coordinate with its
    `points_mm_expr` text; the ids are the indices.
  Ids are how the two sides of a joint will name the same hole. Two centres
  closer than 1e-6 mm, or none, are refused.
- `thread` (optional, `"M5"`): the fastener the joint is for, refused when
  the clearance table lacks it. Without one (dowels) each Hole states its
  diameter.
- A Pattern or Mirror of a HolePattern is refused (`PatternFeature`): its
  layout is its own points. Pattern the Hole drilled on it instead.
- It is a datum (`IsDatum`), executed on a baked open too.
- `get_state`'s row carries `holes: [{id, position, axis}]` in part
  coordinates (`axis` the joint frame's Z) and `joint_frame: {origin, x, y,
  z}`; `thread` is in the feature's own keys.
- Over `add_feature` and `modify_feature` a pattern, and a Hole on one, is
  built on a copy first: one that fails is refused with its own error, the
  document unchanged.

### A hole on a pattern

`Hole {pattern: <id>}` in place of `sketch_id` (both, or neither, is
refused) drills each hole of the pattern along the joint frame's −Z, into
the part, through every body below as any Hole does — so one pattern spans
several coplanar bodies. Its faces are named by the pattern's hole ids
(`<hole>/p<id>/bore`). On a pattern with a thread, `fit: {kind}` takes the
pattern's thread (`HoleFeature::FitThread`, what the callout, the fastener
derivation and the print allowance read), and a different `fit.thread` is
refused naming the pattern's; each part still chooses its own hole —
clearance class, tapped, counterbore, printed. The empty-space warning
reports a centre that meets no material.

### A copy from another part

The same feature with `source: {part, pattern}` (and `source_name`) in
place of the holes: the mating part's side of the joint. `sketch_id`,
`points_mm` and `thread` are refused beside a source.

- **Its own anchor.** `anchor`, `origin_mm` and `rotation_deg` are this
  part's: the copy stands on this part's meeting face or Frame, at numbers
  of this part. On a face both `origin_mm` and `rotation_deg` are required,
  refused by name when absent — where the layout lands on a large face is
  the design's decision, and nothing derives it from the part alone.
- **`facing`** says how this anchor meets the source's: `opposed`, two faces
  touching with their normals against each other (a face anchor is always
  this, and `same` on one is refused), or `same`, both parts carrying the
  same joint Frame (as skeleton modelling gives them): the copy's joint frame
  is then the Frame turned over about its X, so it points out of this part
  as every joint frame does. On a Frame anchor it is required, refused
  naming the two.
- **`snapshot`**: the source's holes as `{id, u_mm, v_mm}` in the SOURCE's
  joint frame, its `thread`, and `source_key`. Execute reads the snapshot
  and never the source: each point goes into this part's joint frame with v
  negated, because the two frames face each other. So a fastened, flipped
  mate of the two joint frames at zero offsets puts every hole of the copy on
  its hole of the source, with the ids paired. The copy is in the meeting
  face's frame by construction; no placement is read. Its `thread` is the
  source's, and a Hole on it takes it as on any pattern.
- **It keeps up like a [Derived](derived.md#copies-that-keep-up)** —
  `follow` (default true), the same gates, the same `links_updated`, the
  same verbs (`update_derived`, `set_derived_follow`, Break link) and the
  same staleness, transitive, `null` when the source is not loaded
  (`derived::IsLink` and the link functions beside it are what the gate, the
  cycle walk and the verbs read for both kinds). Its content key
  (`derived::PatternKeyOf`) is over the hole ids, their points and the
  thread: moving a point, adding a hole or changing the thread makes it
  stale, and the next gate retakes a following copy and regenerates the
  Holes on it. Moving the source's `origin_mm` (or its anchor) moves its
  joint frame and not the points in it, so it is no change: the copy's holes
  stay where its drawing has them, and the mate moves the part.
- A copy of a copy is allowed (a spacer between tab and panel): its points
  are the source's turned back again. A cycle is refused
  (`derived::WouldCycle` counts a pattern link as an edge), and the file
  loads and regenerates with the source absent (golden
  `v271-hole-pattern-copy`).
- The source's active configuration is the one taken. A pattern that
  differs per configuration would need the `configuration` field a Derived
  has; it is not built.
- **On a curved skin** the pattern stands on a Frame (a body panel's, in
  the panel's plane): the holes are drilled along the Frame's Z, and the
  pattern mate's face contact is the Frames', not checked against the skin.
- **Mirrored leaves.** `ui::PatternOfRim` and `ui::FitFastenersToPattern`
  (`src/ui/FastenerActions.cpp`) resolve mirrored occurrences with
  `assembly::HandedPoint` and read rim geometry off the unmirrored
  document so mirrored occurrences and chained mirrored leaves mate and fill
  cleanly (`tests/test_pattern_fastener.cpp`).

**Made from where the parts stand, once.** During an in-context edit
`derive_pattern {occurrence, pattern, face, name?}` adds a copy of a
neighbour's pattern on a flat face of the edited part
(`ui::PatternFromPlacement`): `origin_mm` and `rotation_deg` are read off the
current placement and stored as numbers, `facing` opposed. Refused outside an
in-context edit, on an occurrence that is no neighbour, a pattern it has not,
a mirrored neighbour (its holes as placed are the mirror image of its
pattern), and a face not parallel to the pattern's anchor plane (within
0.5°, naming the angle) or not within `attach::kJointTouchMm` of it (naming
the gap). After that the copy is the part's own numbers: moving the
neighbour in the assembly moves nothing in the part.

Over `add_feature` / `modify_feature` the handler takes the snapshot through
the project (`ui::PointPatternAt`); `modify_feature` keeps the snapshot it is
sent back with unless the source changed. `get_state`'s row carries
`stale`, `stale_reason` and `follow` as a Derived's does, and
`check_geometry`'s `stale_derived` lists a stale copy.

### In the GUI

**Hole pattern** (`###tb_hole_pattern`, beside Hole) is the Hole tool's flow
on an anchor: pick a flat face in the viewport, or a Frame or datum plane in
the tree (a base plane is refused — no joint shares one), or start it with a
Frame already picked; a Frame a Template instance publishes is one too, its
row under the instance's ([published
frames](templates.md#in-the-gui)), and one whose instance is suppressed or
did not build is refused in the tool's window
(`ui::HolePatternOnFrame`), click the centres
on it (the tool makes the sketch), and Enter. The pattern goes in as the
preview's companion and a through Hole on it is the preview; the window
offers the thread from the clearance table's sizes — derived at first as the
size whose normal clearance is nearest the Hole tool's own first diameter —
and the hole's fit. Accept adds both as one undo step. On a part with no
flat face and no Frame the tool refuses where its pick would be and changes
nothing (`defaults/hole_pattern`). A pattern is drawn as a centre mark and a
short axis per hole, with its joint frame's triad. The editor shows the
anchor, the origin and turn, the thread, the points and the Holes standing
on it.

**From another part**, the tool's second mode: while it waits for the
anchor pick, its window lists the project's patterns by part
(`ui::PatternSourceCandidates`; in an in-context edit, the neighbours'),
each with its hole count. With one chosen, the pick copies it instead of
starting a layout (`ui::BeginPatternCopy`): on a face, the copy's origin is
where the face was clicked, and the viewport's turn handle (an arc about the
joint frame's Z, through the farthest hole) turns it; on a Frame row, the
window asks for the facing and the copy fails until it is said. In an
in-context edit the click on the touching face places the copy from where
the neighbour stands, with nothing more to set, and a face that does not
touch is refused with the gap or the angle. Either way the copy goes in as
the companion and a through Hole on it is the preview — at the copy's
thread, normal clearance, or, for a pattern with none, the diameter the
source drills it at — and Accept adds both as one undo step. A copy's tree
row is tinted as a Derived's, amber when stale, with Update from source,
Follow source and Break link; its editor shows the source, the stale line,
Follow source, Update from source, the anchor, the origin and turn, the
facing on a Frame, the thread it carries, and the Holes standing on it.

### Printed holes

A hole across the print direction prints its roof as a ceiling that sags.
`printed: teardrop` raises the roof to a 45-degree point; `teardrop_flat`
cuts the point off in a flat on the round's top, raised until it is no wider
than the process bridges (`printfit::MaxBridgeMm`: 10 mm for FDM PLA and
PETG, 5 for [TPU](../tolerances/README.md#tpu)): on a small hole the flat
sits on the round's top, on a large one higher, where it is that wide.

- **The section** is three quarters of the round under its 45-degree
  tangents and the kite from the centre to the point, `(3/4)·π·r² + r²`
  (a flat takes the tip's `h²` off it). Every point of the round under the
  tangents is kept, so a pin in it bears on the whole of its lower round,
  and the point is air over it: the clash check sees no overlap there.
- **The point is up the part's print direction**: the part's print
  settings' `direction` (`set_print_settings`, unset +Z), in the part's
  frame (`RegenContext::printUp`). A part printed on its side points its
  teardrops sideways in the model and up on the bed. The regen hash folds
  the direction into printed holes only, and setting it rebuilds them.
- **Refused**, naming why: on a part with no print process (a teardrop is
  printing's), on a hole whose axis is within 45° of the print direction
  (it prints its own roof), and with a countersink. A counterbore is pointed
  as its bore is. An unknown spelling on load names the three accepted.
- **Faces by role**: the round is `bore`, the flanks and the flat `roof`
  (`<id>/p<entity>/roof`, `roof.1`, ...).
- `check_print`'s overhang passes a teardrop hole (its flanks read 45.000)
  and fails the round one.
- **GUI:** the Hole editor's *Printed* combo (Round, Teardrop, Teardrop,
  flat).

**Drawings.** `drawing::FormatHoleCallout` (`src/core/drawing/DrawingCallout.cpp`)
writes `Ø4.5 THRU` / `Ø4.5 DEEP 6` plus counterbore/countersink. A clearance
fit appends its intent (`Ø3.4 THRU, M3 NORMAL CLEARANCE`, named even when it
is normal); a tapped fit leads with the thread instead of the tap drill
(`M3 THRU`), because the drill is not what gets made. `drawing::FindHoleForRef`
finds the Hole behind a projected circle from the feature ids in its element
name, cross-checked against the bore, counterbore and countersink radii.

**Fasteners** read the fit: `fit_fastener` asks the hole for its thread before
falling back to reading the diameter backwards out of the clearance table, a
blind clearance hole is refused as having nothing for a screw to bite, and a
countersunk screw needs a picked countersink rim deep enough for its head (the
parts area).

## Thread

`ThreadFeature` (`src/core/features/ThreadFeature.{h,cpp}`), JSON type
`Thread`: `face` (a cylindrical face by `ElementRef`), `designation` (`M8`,
`M8x1`, `3/8-16 UNC`, optionally with a class suffix, or free text), `pitch`,
`thread_class`, `length` (0 = the whole face), `modeled`, `hand` (`right` or
`left`, absent = right), `flank_angle_deg` (absent = 30,
[below](#flank-angle)), `allow_engagement`, `minimum_engagement`.

- **Cosmetic** (the default). The body is untouched; volume, STEP, mass and
  CAM see no thread. Each regeneration resolves the face, checks it is
  cylindrical, infers internal or external from the face normal, checks a
  known designation fits the face's diameter, and computes an overlay the
  UI draws: dashed circles at the thread depth (minor diameter on a boss,
  major inside a hole, from the pitch by the ISO 68 profile) and crest
  lines. A missing or non-cylindrical face is a feature error.
- **The designation** is resolved against the tables below. One that names
  a series we carry — an `M` size, a size-TPI pair such as `1/4-20`, or a
  `UNC`/`UNF` suffix — and is not a row is **refused**, naming the rows that
  are (`1/4-20` alone is refused with "did you mean '1/4-20 UNC'?": the
  series is not guessed). Any other text is a custom thread that keeps its
  typed pitch.
- **The pitch of a table thread is its row's.** Leave `pitch` out (it is
  read as the row's) or give exactly that; another is **refused**, naming the
  row's pitch and, when a row of the same diameter has the one given, that
  row (`M8` with `pitch: 1` is refused for `M8x1`, the fine pitches being
  rows of their own), never quietly replaced by the table's
  (`threads::PitchError`). A custom thread needs its pitch: one without is
  refused, never given a default.
- **One check refuses a thread before it is stored.**
  `ThreadFeature::WhyRefused` is every check that needs no face: a
  designation that claims a series and is not a row ("M8 printed" and "M8
  printed nut" alike), a pitch that is not the row's, a custom thread
  without one, a class suffix the series lacks (or one that disagrees with
  `thread_class`), a flank angle out of range. `add_feature` and
  `modify_feature` refuse with it before anything is committed, the GUI's
  Accept refuses with it (`WhyIncomplete`), and regeneration makes it the
  feature's error -- so a saved file that contradicts itself opens and says
  which feature and what it accepts. A refused thread is never stored, so
  no report describes one as a thread of Ø0. What needs the face -- a
  `thread_class` on the wrong side, a designation that does not fit the
  face's diameter -- stays the feature's regeneration error, named in the
  call's `regen`. The editor shows a stored pitch that is not the row's as
  it is, with *Use the table's*.
- **The class** (`thread_class`, or the designation's suffix: `M8-6g`,
  `3/8-16 UNC-2B`) must be one the series has on the face's side: ISO 965
  `6g`, `4h`, `6h`, `4g`, `8g`, `6e`, `6f` external and `6H`, `4H`, `5H`,
  `7H`, `8H`, `5G`, `6G`, `7G` internal; unified `1A`/`2A`/`3A` external
  and `1B`/`2B`/`3B` internal. `2B` on a boss is refused as the internal
  class it is, and a suffix and a `thread_class` that disagree are refused
  rather than one winning. A class drives no geometry: a modelled thread is
  the basic profile. On a custom thread it is not checked, and the feature
  warns so.
- **On the body.** Every regeneration writes the thread on the body it is
  on (`Body::threads`, a `ThreadMark`: the face, the canonical designation,
  major diameter, pitch, class, hand, side, length and whether it is
  modelled), transient like a bend. It is what a consumer that has only the
  bodies reads -- the CAM thread mill -- rather than guessing a thread back
  from a diameter. A Thread on a tapped Hole's bore comes after the Hole's
  own mark and is the one read. Unlike a `ThreadRegion` it claims nothing
  about engagement. A later feature that MODIFIES the face (a chamfer on the
  hole's mouth) renames it, `;M<tag>` appended, and after every feature a
  mark (and a `ThreadRegion`) whose face no longer resolves follows it to
  the one face whose name extends its own (`FollowModifiedFaces`,
  `Document.cpp`); a face split in two is not followed, and the thread mill
  then says the face carries no thread.
- GUI: `###tb_thread`, then pick a cylindrical face; the pick sizes the
  designation to the ISO metric coarse size whose major diameter (a boss)
  or tap drill (a hole) is nearest the face's diameter. The editor has the
  designation combo (both tables, then Custom), the class combo (the
  series' classes for the face's side), **Modeled** and **Hand**.
- Drawing notes can read a thread's `feature_<id>_pitch`, `_major` and
  `_tap_drill` (and a hole's `_diameter`, `_depth`) as note variables.

## Thread standards

`src/core/ThreadStandards.{h,cpp}`, namespace `threads`: rows of
`{designation, majorDia, pitch, series, tapDrill}` in millimetres.

- **ISO metric** (ISO 262): the coarse series M1.6 to M30 and the common fine
  pitches. `TapDrill` is D − P (M8 → 6.75).
- **Unified** (ASME B1.1): UNC `#1-64` to `1-8` and UNF `#0-80` to `1-12`,
  entered in the units their standard uses (inches, TPI) and converted once.
  Each row carries the 75%-thread tap drill a shop chart gives — a number,
  letter or fractional drill (1/4-20 → #7, 5.105 mm; 3/8-16 → 5/16",
  7.938 mm) — which D − P only approximates.
- Both series share the 60° basic profile (ISO 68-1 = the UTS profile), so
  `MinorDiameter` (D − 1.0825·P; M8 → 6.647, 3/8-16 → 7.807) and everything
  derived from D and P serve either.
- `Resolve` accepts each row's own spelling, a metric coarse thread with its
  pitch written out (`M8x1.25` is `M8`), a number size without its `#`
  (`10-32 UNF`), and any of these with a class suffix. `Lookup` is the same
  without the error, for callers that only ask "is this a known thread".

## Pitch-diameter bands

A class is a band of pitch diameters the thread may be made to
(`threads::PitchDiameterBand`, `src/core/ThreadStandards.cpp`): what a thread
mill aims its last pass at (the middle) and what the verifier holds the cut
thread to. Computed from the standards' own formulas, so every row and every
class has one, rather than tabulated:

- **ISO 965-1** (metric): `Td2(6) = 90 P^0.4 d^0.1` um, `d` the geometric
  mean of the nominal diameter's range (5.6 to 11.2 mm for an M8);
  `TD2(6) = 1.32 Td2(6)`; grades 3 to 8 scale both by 0.5, 0.63, 0.8, 1,
  1.25, 1.6. The fundamental deviation is 0 for H and h, `+(15 + 11P)` um for
  G and `-(15 | 30 | 50 + 11P)` for g, f, e. Internal: `[D2 + EI, + TD2]`;
  external: `[d2 + es - Td2, d2 + es]`. M8 6H is 7.188 to 7.348.
- **ASME B1.1** (unified), in inches: the 2A tolerance
  `0.0015 D^1/3 + 0.0015 (9P)^1/2 + 0.015 P^2/3`; 1A x 1.5, 3A x 0.75, 1B
  x 1.95, 2B x 1.3, 3B x 0.975. Every B class starts at basic; 1A and 2A sit
  an allowance of 0.3 of the 2A tolerance below it, 3A at it. 3/8-16 UNC-2B
  is 8.494 to 8.645 mm.

Basic pitch diameter is `D - 0.649519 P`. The published tables round each
term, and these land within a few hundredths of a millimetre of them at worst
(3/8-16 2B's maximum is 8.639 in the table; M8 6g's minimum 7.042 against
7.038). An empty class is not a class: a caller that has none says which it
aims at (`DefaultClass`: 6H/6g, 2B/2A), and a class of the other side or
series is refused.

## Modelled threads

`modeled: true` cuts the thread's groove from the body. It stays opt-in: a
helical sweep-cut is the slowest boolean the kernel does, and most parts
only need the callout.

- **The groove** is the space between two teeth of the basic profile
  (H = √3/2·P, or another [flank angle](#flank-angle)'s), drawn in the
  half-plane through the axis. External: the root
  flat P/4 wide at the basic minor D/2 − 5H/8, the flanks opening outward to
  P/10 past the face. Internal: the root flat P/8 at the major D/2, the
  flanks opening inward to P/10 inside the wall (a tapped hole's wall is the
  tap drill, so the crests are the drill's). D is the table's; a custom
  thread takes the face as the major on a boss and as the basic minor in a
  hole. The groove is capped at 0.95 P wide so neighbouring turns never
  touch.
- **A modelled thread never resizes the hole it is on.** A table thread in
  a hole under its basic minor diameter would have its teeth fill part of
  the bore, so it is refused naming the drill a tapped hole for it takes:
  "this 6.3 mm hole is too narrow for a modelled M8 thread (…); drill 6.8
  mm for M8".
- **Nor the shaft.** A table thread on a boss over its basic major
  diameter would have the groove's crests turn the boss down, so it is
  refused naming the major: "this 14.6 mm shaft is too thick for a
  modelled M14 thread (…); make the shaft 14 mm for M14". The major is the
  limit for every class: ISO 965-1's external deviations (e, f, g, h) and
  ASME B1.1's 2A and 3A allowances are all at or under zero, so an M14x2
  6g shaft is 13.682 to 13.962 mm and a 6h one at most 14. A shaft under
  the major cuts, its crests truncated. A cosmetic thread still only has to
  fit the face roughly, and a custom thread takes the face as its major.
- **The helix** (`src/core/HelicalSweep.{h,cpp}`) is one edge per
  turn on a cylinder: one B-spline over many turns loses accuracy turn by
  turn. It starts a quarter turn off the face's seam. `HelixEdge` is also
  the Curve3D helix's builder.
- **The sweep** is `MakePipeShell` with the axis as a fixed binormal
  (`SweepFrame::Binormal` in `SweepProfileAlongSpine`): the exact screw
  motion, which keeps the section in the axial plane. Frenet on OCC's
  approximated helix tilts the section as it goes; it is only the fallback.
  A solid that comes out inside-out is reversed.
- **The ends.** An end that is the face's own end and opens onto air (asked
  of the body over two pitches past it, at four angles) is left open, and
  the groove runs out through it. An end against material — a boss's
  shoulder, a blind hole's floor — or a `length` that stops mid-face is cut
  square: the tool is clipped there by a cylinder. There is no runout. A
  square end on a shoulder (or a blind hole's flat floor) has the tool's end
  lying on that face, so the cut draws the groove's footprint there: arcs
  that split the plane into coplanar pieces and bound no volume. The cut
  merges them away (`MergeFootprint`): a `ShapeUpgrade_UnifySameDomain`
  restricted to the planar faces the cut made, across edges with such a
  face on both sides, every other edge kept. Its history is composed onto
  the boolean's (`topo::RefineResult`) before anything is named, so the
  shoulder is one face named as the shoulder (`<shoulder>;M<thread>`) and
  every other face is named exactly as the bare cut names it. A whole-body
  `Refine` is not needed, and would name every face afresh.
- **The cut** is one checked subtract on the face's own body
  (`CheckedBooleanNamed`), with the tool's faces named as a primitive's
  (per-flank naming is not done). Any failure — a groove whose root would be
  outside the boss, a sweep or a boolean the kernel refuses — is the
  feature's error, named in the `regen` of the call that made it: the body
  stays as it was and the overlay stays drawn, but nothing reads it as a
  thread -- it puts no thread on the body, and a printed part's thread
  report says the groove was NOT cut. The SDK's `Part.thread(...,
  modeled=True)` refuses one (SdkError, naming why) and undoes it, since a
  script that never reads `regen` would carry on with a part that cannot
  screw together (`tests/regen_honesty_smoke.py`, which also builds the
  clock's case: a relief beside the thread at exactly its root radius,
  which cuts). A cut that succeeds sets `overlay.cut`, and the UI draws no
  convention over the real flanks.
- **`HelicalSweep`** takes an axis frame, a span, a lead, a number of
  starts, a hand and any closed axial profile, and returns the swept tool,
  so a worm is the same call with a gear's axial profile
  ([worm-gears.md](worm-gears.md)). `pinPhase` pins the phase by a height
  at the frame's X instead of a start angle, which is how a worm's tooth
  is put where its wheel expects it.
- **Cost**, on this machine: an M8×1.25 through a free 20 mm boss (16
  turns, both ends open) about 2.6 s; a 3/8-16 UNC through a 10 mm plate
  about 0.6 s; an M8 12 mm on a shoulder (one end squared) about 1.7 s. The
  sweep itself takes tens of milliseconds; the time is the checked cut, and
  the clip where an end is squared.
- **Printed.** On a part with a print process the basic profile prints
  tight, so `add_feature`/`modify_feature` on a Thread return `print`: what
  it should be modelled at, as a custom thread on the face that gives it
  ([../tolerances/README.md](../tolerances/README.md#printed-parts)).
- **Checked by volume.** A cutter that is screw-invariant and passes through
  both ends of a length L removes exactly 2π·r̄·A·L/P (Pappus holds for the
  screw motion), with A and r̄ the groove section's area and centroid radius
  inside the blank. The tests assert that to 0.5%.

### Flank angle

`flank_angle_deg` (half the thread angle, from the plane normal to the
axis; absent = 30, the ISO/UTS 60-degree profile) gives a **custom**
thread another basic profile. The fundamental triangle is
H = P / (2 tan a), the depth stays 5H/8 (`threads::BasicDepth`), and the
flats stay P/8 and P/4 (a flat k·H from the apex is k·P wide whatever the
angle). The groove, the overlay's depth circle, a custom thread's major
from a bore, the printed report (`PrintedThreadFor`) and the body's
`ThreadMark` all follow it.

- **Why: printing.** A 60-degree flank lies 30 degrees off horizontal, so a
  thread printed with its axis vertical overhangs 60 degrees from vertical
  on whichever flank faces down. At 45 every flank is at the usual
  printable limit and needs no support; `generators/jar/` cuts one.
- **Refused**, naming what would do: another angle on a table designation
  (an `M8` is the standard's profile: a different angle is a custom
  thread), and an angle outside 15-60 degrees. A value that is not a number
  is refused on load.
- **A thread mill refuses it.** The mill's form is the 60-degree profile;
  milled into another angle it cuts the wrong groove
  ([thread mill](../cam/operations.md#thread-mill)).
- GUI: a **Flank angle** row under the pitch, for a custom thread only.

### What a helical sweep gets wrong in OCC

Every OCC thread we read (FreeCAD's hole and helix, the Fasteners workbench,
freecad.gears, bd_warehouse) sweeps one profile along a helix, and each
works round the same failures. The choices above are those workarounds:

- **Many turns on one edge.** `BRepLib::BuildCurve3d` approximates the
  whole helix as one B-spline, which degrades turn by turn: one edge a turn.
- **Frenet on the approximated helix.** Its 3D curve is only C1, so the
  frame drifts and the last section tilts: the binormal frame.
- **Neighbouring turns touching.** A profile P tall or more meets the next
  turn and the solid is invalid: the 0.95 P cap.
- **Faces coincident with the body.** A cutter that ends on the surface it
  cuts leaves the boolean a coincident face: the P/10 overshoot.
- **Open ends.** Run the helix past an open face and let the boolean trim
  it; a blind end needs a trim of its own (square here; a cone, a fade or
  a DIN 76 runout elsewhere).
- **An inside-out solid.** Classify a point at infinity and reverse the
  solid when it reports IN.
- **The seam.** A cutter end face in the target cylinder's seam plane makes
  the boolean intersect along the seam edge: the quarter-turn offset.

Those libraries, and the others the threads, worm gears and printed fits
draw on (cq_gears, BOSL2, FreeCAD CAM), are GPL, LGPL, BSD and Apache, and
this repository is AGPL: take their numbers and formulas, not their code.

## Thread engagement

Exact interference between two bodies normally counts every overlap. A pair of
matching threads is allowed to overlap over their common span, when both sides
declare it:

- an **internal** thread region comes from a `Thread` with `allow_engagement`
  on a hole wall, or from a Hole with a tapped fit;
- an **external** one from a `Thread` with `allow_engagement` on a boss, or
  from a generated fastener's shank.

`Measure` (`src/core/Measure.cpp`, `ThreadSpans` / `RemoveThreadEngagement`)
relieves only the common cylindrical span of an internal/external pair with a
known designation, the same major diameter and pitch, a face of a thread's
size (an external one at its major diameter; an internal one anywhere from
its basic minor diameter up to its major, because the tap drill is a table's
choice -- a tapped Hole drills the tap maker's 6.8 for M8 where `TapDrill`
says 6.75, and a check that took only one of them left every tapped Hole's
bore unrelieved), coaxial axes,
and an overlap of at least the larger of each side's `minimum_engagement` and
one pitch. The overlap is the screw's with the whole THREAD, carried on
through the coaxial regions of the same thread on that side it runs into
(`ThreadRun`): a tapped Hole through several bodies leaves one region a body,
and a body thinner than a pitch (a 0.3 mm copper plate over the holder it is
tapped through with) is engaged by the thread it is a piece of, not refused
as too little on its own. Anything else — an unknown designation, a stale face, a wrong axis,
diameter or pitch, too little overlap — gets no relief, and any other
intersection between the same two bodies is still a collision. Interference
reports expose `engaged_thread_pairs` and `thread_engagement_volume_mm3`. Mesh
collision is geometric only and applies no relief.

## Tests

`tests/test_hole.cpp` (kinds, a bolt pattern from one sketch, the
empty-space warning, a blind tapped hole's point and thread depth by volume
and on its body, stated values saved and loaded, the refusals), `tests/test_thread.cpp` (metric and unified table
lookups and their refusals, cosmetic volume unchanged, bad faces, engagement
relief, a tapped hole is threaded and takes a unified thread, a tapped
hole started in the air through a thin plate into a block bores and threads
both as one thread and relieves a screw in both, modelled
threads: an M8 in either hand by the Pappus volume and by following the
groove, a shoulder left whole and left one face with no stray edges and
its other faces' names kept, a 3/8-16 UNC-2B in a tapped wall, a failure
that keeps the body, a table thread at another pitch refused naming the
row that has it, a pitch read from the row when absent),
`tests/refused_calls_smoke.py` (the same refusals over `add_feature` and
`modify_feature` change nothing), the GUI case `thread/modeled_checkbox_cuts_the_groove`,
`tests/test_parts.cpp` (the hole tables, fits and their refusals),
`tests/test_cam_thread.cpp` (the pitch-diameter bands against the tables,
and a tapped hole's thread on its body),
`tests/test_derived.cpp` (a hole on a projected derived hole edge),
`tests/test_hole_pattern.cpp` (a Hole on a pattern cuts where its bores are
measured, a pattern's origin on a variable moves them, a pattern on the face
its own holes pierce regenerates to the same holes in the frame a joint mate
on that face stands on, a sketch layout read in the anchor's frame, a pattern
on a Frame, the refusals, the round trip), `tests/test_pattern_copy.cpp`
(a copy lines up with its source by construction -- bores measured, the
parts placed as the flipped fastened mate places them -- on faces and on a
Frame both parts carry; it regenerates with the source absent and
round-trips; its refusals; a moved hole retaken at the gate, the source's
origin no change, follow off stale until update, a broken link frozen; a
copy of a copy stale while its source is behind),
`tests/pattern_copy_smoke.py` (the RPC end to end: refusals, a moved hole
answered as `links_updated` by the next call, stale and `update_derived`,
`derive_pattern` in context under the neighbour's holes, a face off the
joint refused with the gap, disk), the GUI cases
`pattern/tool_makes_a_pattern_and_its_holes`,
`pattern/copy_from_a_neighbour_lands_under_it` and `defaults/hole_pattern`,
`tests/test_drawing.cpp` (hole callouts), goldens `v36-thread-rib` and
`v71-hole-fit`, `v140-modeled-thread`, `v149-hole-point`,
`v270-hole-pattern` and `v271-hole-pattern-copy`.
