# Drawings

2D drafting output: sheets of hidden-line projected views of a part or an
assembly, with driven dimensions, callouts, notes and a title block, exported
as PDF, SVG or DXF. The workflow, in the GUI and over RPC, is in
[guide.md](guide.md); this page is how it works.

## The model

A drawing is the third document kind, `DocKind::Drawing`, beside parts and
assemblies (`DrawingDocument`, `src/core/drawing/DrawingDocument.h`). It
neither runs features nor places occurrences; it projects other documents
onto its sheets ([sheets](#sheets)). A project holds any number of drawings.

- **Sheet** (`Sheet`): a name, a size (`a4`, `a3`, `a2`, `a1`, `a0`, `letter`, case-insensitive),
  `landscape`, and a title block (`project`, `document`, `material`,
  `scale`, `author`, `date`, `notes`). The border margin (10 mm) and
  title-block rectangle (160 × 48 mm, eight 6 mm rows, bottom-right) come
  from `ChromeOf`, the one source the viewport, both exporters and the
  validator share; the rows themselves from `DrawingExport::TitleBlockRows`.
  A blank MATERIAL is the first view's part's material grade (`6082-T6`
  from `aluminum_6082_t6`; a generic material prints its name, `ALUMINUM`,
  which says no grade was chosen —
  [grades](../rendering/materials.md#grades)), a blank SCALE its
  scale (`2:1`, with `UNLESS SHOWN` when another view differs), filled by
  `ui::DrawingSheetForOutput` for the screen and the file alike; anything
  else (a plate's thickness and standard) is typed. NOTES carries the
  general tolerance. A misspelt title-block key is refused.
- **Views** (`DrawingView`): a source document by stable project-document id
  (part or assembly — a rename cannot break a view), a named orientation, a
  scale and a sheet position in mm (each may be an expression:
  [numbers that are expressions](#numbers-that-are-expressions)), `showHidden`,
  `quality` (`exact` or `fast`), `hidden` occurrences or bodies
  ([leaving bodies off a view](#leaving-bodies-off-a-view)), a part
  `configuration`, a `rotation_deg`, `baseViewId` for a projected child, a
  `section` and a `detail` (below), or a `harness`: a route laid out flat
  ([harness views](#harness-views)).
- **Dimensions** (`DrawingDim`): a kind, a view, one or more `ProjRef`s and a
  label offset in sheet mm.
- **Notes** (`DrawingNote`): text at a sheet position, optionally with a
  leader to projected geometry, or a generated table; drawn as text, a
  balloon, a datum feature symbol or a feature control frame (`style`).

Views, dimensions and notes share one never-reused id counter; sheets have
their own. Undo is a
full-document snapshot stack (`DrawingHistory`, `ui::SnapshotDrawing`).
Unknown sheet sizes, orientations, dimension kinds and note tables are
refused by name, on load and over RPC.

**Measured values are derived, never stored, and projected geometry is
derived and kept only as a cache.** A saved drawing is its setup:
`drawings/<name>/index.json` with `kind: "drawing"`, the sheets inline and
notes inline, and one file per view (`views/`) and per dimension (`dims/`)
in the directory format (`src/core/io/Serialization.cpp`); beside each view,
its last projection, keyed by the hash of its inputs
([saved projections](#saved-projections)). Opening a drawing installs a
view's saved projection when its inputs still hash the same and projects
the rest, off the frame.

### Sheets

A drawing is an ORDERED list of sheets (`DrawingDocument::GetSheets`), at
least one; a new drawing has "Sheet 1". Each has its own size, orientation
and title block, and a name unique in the drawing (a blank one is given the
next free "Sheet n"; a taken or blank rename is refused, naming the sheets
there are). A view names its sheet (`DrawingView::sheetId`), and so does a
free note; a dimension, or a note on a view, is on its view's sheet
(`SheetOf`). The lists of views, dimensions and notes stay flat, so every id
lookup is the same with one sheet or ten.

- **The active sheet** is the one the GUI shows and the one a view or free
  note that names no sheet is added to. It is session state, not saved:
  a drawing opens on its first sheet.
- **Operations** (`AddSheet`, `RemoveSheet`, `MoveSheet`, `RenameSheet`,
  `MoveViewToSheet`). A sheet is added after the active one unless an index
  is given. Removing a sheet removes its views, their dimensions and every
  note on it, and the last sheet is never removed. A view moves with
  every view folded from it, transitively; a folded child alone is refused
  (it stays aligned to its base, on the base's sheet).
- **The title block numbers the sheet**: the UNITS row's right half reads
  SHEET `n / N`, filled from the order at output, never typed.
- **Placement and checks are per sheet.** A view placed, a dimension's or a
  note's free spot, a detail's position and the validator's overlaps and
  off-paper checks look only at what is on the same sheet; an issue
  carries its sheet (and with more than one sheet its detail starts
  `sheet 'Name':`). Balloon and weld-note layout run over the views of one
  sheet. Units, datum letters and section letters are the drawing's: a
  section's letter is unique across sheets, and its cutting plane is drawn
  on its base view, wherever that is.
- **On disk** the drawing's `sheets` array, in order, replaced the one
  `sheet` object; a file with `sheet` loads as one sheet, "Sheet 1", holding
  everything ([format](../versioning/format.md)).

### Orientations

The seven orientations — `front`, `back`, `left`, `right`, `top`, `bottom`,
`iso` — come from the one named-view table `conv::kNamedViews`
(`src/core/Conventions.h`) through `OrientationAxes`, so a drawing's front
is the view cube's front and the `view` RPC's. The world is Z-up with front
looking along +Y (the camera sits at −Y). Top and bottom are rolled so the
part's front edge is at the bottom of the sheet, which is what lets a top
view sit directly above its front view. `tests/test_drawing_hlr.cpp` checks
the orientations against the model's up axis.

### Rotation

`rotation_deg` turns a view on the sheet, counter-clockwise about its own
view direction (`ViewAxes`, which every projection of a view goes through
instead of `OrientationAxes`). It is for a part modelled lying down — a
turned piece along X draws upright as its front view at 90 — without a
rotated copy of the model. It turns the picture, not the view: a front view
at 90 still looks along +Y, and a child folds from it only along an axis the
two still share. The panel's view row offers 0/90/180/270
(`Rotate`); `add_drawing_view` and `set_drawing_view` take any angle.

### Section views

A view with a `section` {`point`, `label`} is cut by the plane through
`point` (world mm, the source's frame) square to the view's own direction:
what lies between the reader and the plane is taken away
(`drawing::CutBody`, `src/core/drawing/DrawingSection.{h,cpp}`, a
non-destructive boolean against a box on the reader's side), and the rest is
projected as any view is. The cut is per body, in its own frame, and kept
while body and plane are the same (`drawing::CutCache`,
`src/core/drawing/ViewProjection.h`, 1024 entries, held by `AppState` and
taken by the projecting job like the projection cache): a new cut every
update would also be a new shape to the projection cache, and a head's two
assembly sections re-cut 120 bodies per update until the cache held them
all. The cut runs on the job's own copy of each body, never the document's.

The cut's elements are not the source's, but a dimension still names the
source's: `SectionCut` maps each of its edges and faces back to the source
edge or face it is (a shortened edge is still that edge), and an edge the
plane made to the face it was cut out of — the wall of a bore in section is
named by the bore's face, as its silhouette would be, so a `diameter` across
the two walls resolves. A body wholly in front of the plane is left out.

On the section itself, the faces the cut exposed are hatched (thin lines at
45°, 2.5 mm on the sheet, alternating direction from part to part so two
parts that touch read as two; `drawing::HatchRegion`, even-odd) and the view
is captioned `SECTION A-A`. Every other view of the same source that sees the
plane edge-on draws it as a cutting-plane line — a chain line, thick at its
ends, arrows pointing the way the section looks, the letter at both ends —
once: on the view the section folds from when that view sees it, else on
each that does. All of it is `SheetView::extras`, the `SheetGraphics` the
viewport and both exporters draw the same way.

### Detail views

A view with a `detail` {`view`, `center` [x, y, z] world mm, `radius_mm`,
`label`} draws part of another view larger: what the PARENT projects — its
source, orientation, turn, section, hidden occurrences or bodies and configuration,
read at every update, so an edit to the parent carries over — at the
detail's own scale, kept inside the circle about `center`
(`EffectiveView`, `ClipToDetail` in `ui/DrawingActions.cpp`). The
circle is a world point and a model radius, like a section's point, so it
stays on its feature when the parent moves or is rescaled; the detail's
`position` is where the circle's centre lands on the sheet
(`DrawingFoldedPosition`). Curves are clipped at the circle (a circle cut
by it is an arc, `closed` false, so it marks no centre), the hatching and
thread lines with them, and the projection is the parent's kept one, so a
detail projects nothing of its own: it is assembled, and lands with its
parent. The detail draws its boundary in thin line and is captioned
`DETAIL B (5:1)`; the parent draws the circle and its letter
(`DetailCircles`). A detail of a section is captioned as the detail.

Its dimensions measure the part as any view's do (the value divides by the
detail's scale). `add_drawing_view {detail, scale, position}` refuses the
parameters that are the parent's (`source`, `orientation`, `section`, ...),
a detail of a detail, and a radius of 0; `label` defaults to the sheet's
next free view letter (`ui::NextViewLetter`: A to Z without I, O and Q,
skipping those its sections and details use).

### Threads

A thread nothing modelled — a Thread feature's cosmetic thread, a Hole's
tapped fit, both written on the body as `ThreadMark`s — is drawn by ISO
6410's convention in thin line (`ThreadDecorations`, `ui/DrawingActions.cpp`):
seen down its axis, three quarters of a circle at a tapped hole's major
diameter (a screw's root) wherever the drilled rim shows; seen from the side,
two lines along the threaded length — solid where a section cuts the thread
open (the hatching stops at the drill, the thick line), dashed where the hole
is hidden, and left off when the view hides hidden lines. A modelled thread
draws its own geometry instead.

### Leaving bodies off a view

A view's `hidden` leaves things off THIS sheet, which is not hiding them in
the model: one sheet can drop the springs and another keep them. On an
assembly view it names occurrences (by id or name). On a part view it names
bodies, by body name or by the id of the feature that created one, and
stores the feature ids (`DrawingView::hidden`, the same id list, so no
format change): the ground a house stands on, or a fixture modelled beside a
casting, is a body the model needs and the sheet does not, and leaving it
off used to take a configuration that suppressed it.

- A name is resolved when the view is set, against the bodies of the part
  as the view draws it (its `configuration`), and an unknown one is refused
  naming the bodies that exist (`ResolvePartBodies`). A feature that created
  several bodies leaves them all off.
- `AppendBodies` skips the hidden bodies, so the projection's input hash
  and the kept-projection equality (`SameProjectedDefinition`) both see the
  change, and the title block's derived MATERIAL reads only what is drawn.

### Mesh bodies

A mesh body -- a [swept volume](../assemblies/README.md#reading-an-envelope),
a scan -- has no edges for the projection to trace, so a view draws it
from its triangles: the outline of their shadow on the view's plane
(`mesh::Outline`, the union of the projected triangles through manifold's
`CrossSection`), and in a section view its cut by the section plane
(`mesh::Slice`). Both are drawn in the phantom line type (long dash, two
dots, `kPhantomDashMM`), the drafting line for the space something else
occupies, with no hidden lines and nothing for a dimension or a balloon to
attach to. A reference mesh body is drawn; a reference B-Rep is not. They
are added when the sheet view is assembled (`MeshCurves` in
`src/ui/DrawingActions.cpp`), never saved with the projection, and a view
of nothing but mesh bodies projects no B-Rep at all. `hidden` leaves one
off as it does any body.

### Exploded views

A view of an assembly with an `exploded_view` (the id of one of its
source's exploded views, [named display offsets](../assemblies/README.md#exploded-views))
draws every occurrence moved by its step at full factor
(`ExplodedOffset` in `GatherSourceBodies`, `ui/DrawingActions.cpp`): a
top-level occurrence's step moves its whole subtree, and inside a flexible
placement a part's own step adds to it, as on the model tab. It is the
sheet's choice, not the model's: the model tab's slider and its active view
do not reach a sheet, so one sheet draws the assembly whole and exploded
side by side. The offsets are inputs to the projection (the bodies'
placements), so editing a step makes the view stale and projects it again.

`add_drawing_view` and `set_drawing_view` take it by name or id (`null` or
0 clears it); one the source does not have is refused naming those it does,
and a part view refuses it. A detail draws its parent's. The parts list and
the balloons are the assembly's either way, so an exploded view is where
`layout_balloons` usually puts them: it draws most of each part in solid
line. There is no caption of its own and no trail lines; set from RPC only.

### Projected children

A view with a `baseViewId` folds from its base: when the two views map the
same world direction to sheet X, the child's X is locked to the base's, and
likewise for Y (`ui::DrawingFoldedPosition`). Front and top share X; front
and right share Y; iso shares neither and is placed freely. The coordinate
along the fold axis is the child's own.

### Harness views

A view with `harness: {route, root}` draws route `route` of its source
assembly (a hose or a cable, its branching tree:
[../assemblies/routing.md#branching](../assemblies/routing.md#branching))
FLAT, the way a harness board is drawn: laid out from its end `root`, every
segment at its true length, as its solve measured it along the run
(`src/core/drawing/HarnessLayout.{h,cpp}`). It projects nothing: it is
drawn from the route's solve whenever the sheet is assembled, so it follows
the route (a moved clip, a wire added) at the next update, and costs a
layout, microseconds.

- **The layout, in branches**: a branch is a chain between two nodes that
  are not a run's middle (an end or a breakout), drawn straight, its clips
  and vias ticks across it at their true distances (a clip's tick the
  longer). The root's branch leaves along +X. At a breakout the run goes on
  straight along its trunk (the other of the first two segments the route
  lists there, when it came in on one of them; else the child with the most
  ends), and the other branches fan out to either side, 45 degrees off the
  trunk where their room allows.
- **None cross**: the whole tree is drawn inside a wedge of 80 degrees
  either side of +X, and at every breakout each branch beyond it gets its
  share of the wedge it is in -- by how many ends lie beyond it -- with the
  branches on the trunk's right taking theirs below the incoming direction
  until the next would pass it, the rest above. A branch's direction lies
  strictly inside its share, and every point of a subtree lies within its
  share's cone from the breakout, so two subtrees can meet only at the
  breakout they leave, however long their branches. The same tree lays out
  the same, bit for bit.
- **What it writes**: each branch as a line as wide as its bundle at the
  view's scale (a hairline at least); each segment's length under its line
  where the number fits along it; each branch's name -- the route part's
  body name, `to <node>` -- its bundle Ø and, when it has clips, its whole
  length over it; a dot and the name at a breakout, in the widest gap
  between its runs; a box with its name at every end (its connector); and
  the caption `HARNESS <route>, FLAT FROM <root>` under it.
- **No word lands on another**, nor on a run or a box (a separating-axis
  test of each turned word box against what is already drawn, runs first,
  then the connectors, the breakouts' names, the branches' names and the
  lengths): a connector's box stands further out along its run with a line
  to it; a breakout's name goes further out in each gap in turn, with a
  leader that may cross a run, as a drafting leader does; a branch's name
  goes under its run or further along it. A word with nowhere to stand is
  left off, which happens to lengths and names in a tight knot of short
  branches at a small scale: the wire table still carries every length
  that is cut.
- **Its tables**: a note with `table: "wires"` on a harness view is its
  loom's wire table, `WIRE`, `FROM`, `TO`, gauge (mm²), `COLOUR`, `CUT mm`
  (its path's segments plus each end's `internal_mm`, the cut list's
  length) and `PART NO.`; `table: "spools"` its spool summary, per wire
  type, gauge, colour and part number the pieces, their length together and
  their mass, then the sleeve over every branch, its length and mass, and
  the bundle's range of diameters and its fill. Both are read from the
  route's solve each time they are resolved, as a parts list is from its
  assembly, and stand on their bottom-right corner.
- **Placing it**: `add_harness_view {route, root, source?, scale?,
  position?, tables?, name?}` and the Add view window's Harness section
  (`ui::AddHarnessView`, `src/ui/HarnessDrawing.{h,cpp}`) add the view and,
  for a loom, its wire table standing on the title block with the spools
  above it (or beside it, when the two do not stand one above the other),
  in one undo step. The scale, unless given, is the largest standard scale
  at which the drawing -- its words included, which keep their size --
  fits the sheet left of the tables and the title block (with no tables,
  the larger of that and the width above the title block); the view is
  centred there, its `position` the root's place. It is placed as if the
  sheet were its own: a harness wants a sheet of its own, and
  `check_drawing` reports anything it lands on.
- **Refused**, changing nothing: a rigid route (a hard line's drawing is
  its bend table), a root that is not an end (naming the ends), a wire
  table taller than the sheet's room above its title block (naming the
  smallest sheet size that holds it). A harness view takes `name`,
  `position` and `scale` from `set_drawing_view`; what it does not read
  (`section`, `hidden`, `rotation_deg`, ...) is refused. A route gone from
  its assembly, or one that does not build, is the view's error and its
  last drawing stays.

## Numbers that are expressions

A view's numbers take expressions of the project's variables, and keep
them ([variables](../variables/README.md#numbers-that-are-expressions)):
`DrawingView`'s `scale`, `position` [x, y] (sheet mm), `rotation_deg`, a
section's `point` and a detail's `center` [x, y, z] and `radius_mm`, and a
feature control frame's `tolerance_mm`. `DrawingDocument::VisitExprs`
hands each out with its owner (`view 'Front'`, `note 4`) and its path in
the drawing's JSON (`views/0/scale`, `views/2/detail/center/1`); each text
is written beside its number as `<key>_expr` (`position_expr` a text per
coordinate, `""` for a number). What stays a number, with its reason, is
listed in `tests/test_drawing_exprs.cpp`'s probe: ids, a dimension's
references, and where a dimension's label or a note stands, which a drag
and the layouts place.

- **Scope.** The project's variables: a drawing draws several parts and
  assemblies, so no one part's are in reach. A lone drawing resolves
  against an empty table, and a bound number there is its view's error.
- **Recompute.** `ui::SyncProjectScope` evaluates every open drawing
  (`drawing::EvaluateExprs`); one whose values moved changes version and
  the one in front is updated, so a scale bound to a variable rescales its
  view. A value that cannot stand (a scale or a detail radius not above 0)
  leaves the view at its last good numbers and is the drawing's
  `ExprProblems()`, which the variable edit's own `regen` answers as
  `drawings: [{drawing, failed: [{owner, id, error}]}]`.
- **RPC.** `add_drawing_view` / `set_drawing_view` take `scale_expr`,
  `position_expr`, `rotation_deg_expr`, `section: {point_expr}` and
  `detail: {center_expr, radius_mm_expr}`; `add_drawing_note` `fcf:
  {tolerance_mm_expr}`. Each is evaluated over the project's variables when
  the call arrives and refused naming the key when it does not evaluate.
  `list_drawing_views` and `list_drawing_notes` answer the texts.
- **GUI.** A view's Scale menu holds a field for any scale, which keeps an
  expression typed into it; a scale or a turn picked from the menu is a
  number and unbinds it.

## Projection (HLR)

`drawing::ProjectView` (`src/core/drawing/DrawingProjection.{h,cpp}`) runs
OpenCASCADE hidden-line removal over all the view's bodies at once, so
occlusion is global. Two modes, chosen per view and never substituted for
each other:

- **`exact`** (default): `HLRBRep_Algo` on the curves. Every output curve
  carries a `SourceRef` to the 3D edge that produced it, which is what a
  dimension attaches to. Conics stay symbolic (`curveType`, `conicCenter`,
  `conicRadius`, and `closed` for a full sweep, which is how a bore rim is
  told from a corner fillet); other curves are discretized at 0.05 mm
  deflection in model space.
- **`fast`**: the same algorithm over the shapes' triangulations. Orders of
  magnitude cheaper and a *look*: polylines with no source references, so
  nothing on it can be dimensioned.

**Silhouettes** are the curves a projection creates (a shaft's side view).
A curve is a silhouette when it resolves to no model edge — by identity,
then by shared stored curve and location, because the outliner splits input
edges. HLR's `OutLine` flag is not the signal: it is also set on a face's
real edges when the face is seen edge-on. A silhouette's generating face is
the HLR face whose wire blocks contain it, and it is referenced as that face.

A **seam** — where a closed surface's parameters wrap, a model edge that is
no edge of the part — is drawn only where it lies on its face's horizon,
and is then that face's silhouette, named by the face (`SeamFace` in
`DrawingProjection.cpp`). So a cylinder's two side lines are one face's two
silhouettes whichever side carries the seam, and a seam seen across its face
(a chamfer cone's, from above) draws nothing rather than a tick.

Exact HLR is priced by **surface complexity, not part count**: `Hide()`
intersects every projected edge against every face, and a swept B-spline
surface (a spring, a pipe, an imported driver) is orders of magnitude dearer
than planes and cylinders. Sixteen bored boxes are milliseconds a view; one
four-turn helical spring is seconds; one or two such parts can be nearly all
of an assembly view. The levers are `hidden` (leave occurrences, or a
part's bodies, off this view), `quality: "fast"`, and `update_drawing {budget_s}`, which bounds the
whole update: a view still running when the budget is spent stops, keeps its
previous curves and says so. OCC's `Hide()` has no cancel hook, so the
projection drives HLR pairwise itself to be stoppable. Failures are caught
per view; a failed view keeps its last good geometry and an error string.

The projection is split so that the expensive half runs off the main
thread: `drawing::ProjectView` needs only its input shapes, while
`AssembleSheetView` (`src/ui/DrawingActions.cpp`), which maps the curves back
to stable element names, needs the live documents and the sheet layout. The
worker projects deep copies, which give the same curves and edge names
(`tests/test_drawing_hlr.cpp`), never the documents' own shapes: `fast` HLR
meshes what it reads, writing triangulation into the shared faces
([projection off the frame](#projection-off-the-frame)).

### Projection off the frame

A view is two halves: its **projection** (the cut, if it is a section, and
the HLR -- the dear half, seconds to minutes) and its **assembly** onto the
sheet (`AssembleSheetView` and the decorations: placed, scaled, turned, its
curves joined to element names; milliseconds). Each view keeps its
projection (`DrawingProjectionState::kept`, stashed with its tab's renders),
so anything that only moves a view on the sheet assembles it again and
projects nothing: a scale, a turn (a projection turned in the view plane is
exact, `drawing::TurnedTo`, so `up` is not an input), a fold, a delete, a
detail added (it draws its parent's projection).

Projecting runs on a `drawing` job (`src/ui/DrawingJob.{h,cpp}`;
[long operations](../ui/long-operations.md#drawings-projection-off-the-frame)), and the GUI
never projects on the frame: switching to the pan/tilt head's sheet held the
app for 43.7 s in one frame, and reopening a project saved on it held it for
23 s after the open modal closed.

- `ui::RequestDrawingUpdate` is the GUI's entry point (a tab shown for the
  first time, an opened project's drawing tab, Update views, a view added).
  On the main thread it gathers each view's bodies and compares what the view
  would project now (`drawing::ProjectionInputs`, core/drawing/ViewProjection.h)
  with what its kept projection was projected from: unchanged, it is
  assembled at once; changed, it becomes a work order for the job, handed
  the worker's own **deep copies** of the source shapes
  (`CADShape::DetachedUnlocated`, memoized per shape identity and revision in
  `DrawingShapeMemo`, so the next update hands over the same copies and the
  projection cache keeps hitting). The documents' own shapes are never
  touched off the frame: `fast` HLR meshes what it reads and a section's cut
  is a boolean.
- One job per view: its worker hashes the inputs, cuts and projects, with
  the job's `cancel` wired to the projection's `cancelled` and its progress
  (pairs done over pairs owed) to the job's fraction; its `finish` lands the
  view (assembles it, records the source version it was asked for) and
  starts the next. So views appear one at a time. The run takes the
  `ProjectionCache` and the `CutCache` from `AppState` for its life and hands
  them back when the last view lands, so the main thread never touches them
  while a worker does. One run at a time; an update asked for meanwhile is
  owed and asked for when it ends.
- A run lands on the tab it was for, found by slot id: on a stashed tab the
  projection is kept and the view assembled when the tab is shown again
  (`DrawingTabShown`), and on a closed tab it is dropped. A view whose source
  moved while it projected lands **stale**, drawn as it was projected
  (naming nothing when the source no longer has the bodies it was projected
  from) until it is updated.
- **Meanwhile** a view keeps its last geometry under a "projecting..." badge,
  and one with none draws a **placeholder**: a dashed frame at its source's
  bounds seen along the view, at its scale and place, captioned with its
  name. The progress bar is the one every long operation draws
  (`DrawJobProgress`), on the drawing panel's view list rather than in a
  modal, so the sheet stays usable; it says which view and which pair.
  A dimension on a view still projecting is **pending**, drawn as such and
  reported `pending` by `check_drawing`, never `dangling_dim`; Lay out
  balloons is disabled until the views it goes round have landed.
- **Cancel** (the bar's button, or `cancel_background_job {kind:
  "drawing"}`) keeps every view that landed; the rest keep their last
  geometry or placeholder and say "projection cancelled — Update views to
  project", and the self and pair visibility already worked out stays in the
  cache, so the next update starts where this one stopped.
- **Adding a view** places it at once by its source's bounds and again by
  its projection's when that lands (`AddDrawingViewPlaced`), one undo step
  either way. **File > Export** writes at once when nothing needs projecting
  and otherwise when the last view lands (`ExportActiveDrawingWhenProjected`):
  an export never writes a stale or half-projected sheet.

`UpdateDrawingRendersNow` is the same update, waiting: it joins a run in
flight, then projects what is owed inline, for the callers that may wait --
an RPC in a `batch` or on `--headless`, a test. `test_conventions.cpp` fails
on a call to it from any file under `src/ui` but `DrawingActions.cpp` ("the
frame never waits for a drawing's projection"). The GUI suite projects
inline (`drawingDeferProjection` off, the `camDeferPasses` precedent);
`drawing/a_slow_drawing_tab_does_not_stall_the_frame` turns it back on.

### Requests that wait

The drawing RPCs still answer with complete results, but they are
**parked** while the projection runs on the
worker (`remote::ParkDrawingRequest`, the CAM requests' mechanism,
[architecture.md](../architecture.md#requests-that-wait)): the frame keeps drawing and other
connections are answered.

- `update_drawing`, `check_drawing` (with `update`, the default) and
  `export_drawing` ask for the update on a `drawing` job and are answered
  when it lands, from the views as they landed -- a view that ran out of
  `budget_s` or failed is not projected again inline.
- `add_drawing_view` (auto-placed) and `set_drawing_view` have the view they
  are about to add or change projected first, into the projection cache
  (`ui::PrefetchDrawingView`), and are dispatched when that lands, so the
  handler's own projection is a cache hit; `layout_balloons`,
  `layout_weld_notes` and `set_weld_note` wait for the update; `remove_drawing_view` waits only for a run in flight.
- `update_drawing {async: true}` answers at once with the views as they are
  (a projecting one marked `projecting`) and the job's id, for a client that
  would rather poll `background_jobs`. A cancel refuses a waiting request.
- Inside a `batch`, and on `--headless`, the handlers call
  `UpdateDrawingRendersNow`: no frame is held there.

### Saved projections

A reopened, unchanged project draws at once. A drawing's directory form
keeps each view's last projection beside its definition (v162,
[format.md](../versioning/format.md)):

```
drawings/<name>/views/<id>-<slug>.projection.json   input_hash, bin_bytes, array refs
drawings/<name>/views/<id>-<slug>.projection.bin    f32 points, u16/u32 indices
```

written with the `ResultArrayWriter` a study's result uses
(`src/core/io/SerializeDrawingProjections.cpp`), float because it is
derived bulk data (a conic's centre and radius stay double: a dimension
reads its value off them). What is stored is the projection, not the
sheet view: placement, scale, turn, folding and element names are
re-derived on assembly from the live documents, which is cheap and is the
half that must stay current anyway. A section view's projection carries
each cut body's loops and edge origins. The documents hold them as
`DrawingDocument::SavedProjections` -- derived, not part of the drawing's
version.

**Keyed by the inputs' hash.** `drawing::ProjectionInputHash` is
`inputhash::Hasher` over exactly what the cut and `ProjectView` read: per
body in gather order its exact B-Rep (`Hasher::Shape`, the geometry as a
reopened project reads it back), its placement and its group; the view
direction (not `up`, see above); the mode, deflection and hidden lines; the
section; and the OCC version and `drawing::kProjectionRevision`. The B-Rep
hash is what guarantees a stored curve's edge index still names the same
edge; a version counter does not survive a reopen. `kProjectionRevision`
is held honest by a test that projects a fixed fixture and compares its
digest with a recorded (revision, digest) pair: changing what
`ProjectView` returns without bumping it fails
(`tests/test_drawing_hlr.cpp`).

On open the saved projections load as **candidates**. The first projecting
job hashes each view's inputs on the worker, over the same copies it would
project; a match is installed with no HLR, a mismatch (a foreign hash, an
edited part, another build's revision) is discarded and that view projects
-- never refused. The hash is never computed on the frame. A save writes a
view's files only when their bytes differ (and only for a projection whose
inputs were hashed), an autosave writes none (its sidecars are the
single-file form, which carries none), and the project's history keeps none
([versioning](../versioning/README.md#saved-results-stay-out-of-the-history)). A
projection file that does not read (a torn bin) is dropped and the view
projects; the open reports it as a derived drop
([a lossy load](../versioning/README.md#a-lossy-load)).

### Staleness and updates

Each projected view records its source's version (`DrawingSourceVersion`).
When the source changes the view is **stale** until updated. Projection is
explicit — `update_drawing`, the toolbar's Update views — and also runs when
a drawing tab is shown for the first time, when a project is opened on one,
and when a view is added with automatic placement. It never runs per frame,
and in the GUI never on the frame.

An export brings the views up to date first, so an exported file cannot be
stale, yet nothing is projected for an unchanged view: what it would project
is compared with what its kept projection was projected from (each view's
leaf shapes, placements and revisions), and an equal one is assembled.

### The incremental projection cache

`drawing::ProjectionCache` (session-local, owned by `AppState`, cleared when
the project is replaced) makes repeated and incremental updates cheap; first
projection costs the same as uncached.

- A **complete view result** is kept in model coordinates, visible and
  hidden curves both. Placement, scale, folding and joining curves to
  `ElementRef`s happen afterwards (`src/ui/DrawingActions.cpp`), so moving or
  scaling a view, editing annotations, or toggling hidden lines does no HLR
  work.
- On a miss in exact mode a fresh OCC algorithm rebuilds outlines, then
  **self-visibility** per body and **directed pair visibility** per body pair
  are replayed from the cache where their keys match. A missing pair starts
  from the body's self-visibility, independent of other occluders, and hidden
  intervals are merged through OCC's tolerance-aware edge status, so removing
  a body reveals edges again.
- Keys hold shape identity (`IsEqual`), revision (`Document::Version()`),
  exact placement, view axes, mode and deflection. Every update gathers the
  current leaf shapes and placements, so a nested part edit invalidates even
  when the root assembly's version did not move. Source ids are rebound to
  the current input list; a positional attribution is never replayed. Local
  edge signatures (bounds, tolerances, curve type, sampled points) are
  checked before intervals are replayed.
- Bounds: 16 complete views and 4,096 visibility entries within a 64 MiB
  payload budget, most-recently-used first; visibility entries are evicted
  before views. The accounting excludes OCC geometry held by shape handles,
  so it is not a process-memory cap.
- Cancellation never publishes a completed view; finished self/pair entries
  stay reusable.

The cache is single-threaded: a `drawing` job holds it while it projects,
and the views of a sheet project one after another. Its keys are the job's
shape copies, which the shape memo hands out again while their source is
unchanged, so the cache hits from one update to the next.

### What a view costs

The projection times its self and pair work per `InputBody::groupId` (the
occurrence, set by the drawing actions) and returns
`Stats::costBySource`. **A pair's cost counts for both of its members**,
because the question is "what would leaving this one out save", and leaving
out either member avoids that pair. So the shares overlap and can sum past
the total; they are not normalised. Pairs inside one occurrence (an imported
part made of several solids) are charged to that occurrence once.

`list_drawing_views` reports each view's `cost` (`outline_ms`, `hide_ms`,
`self_ms`, `pair_ms`, call and hit counts, `projection_hit`, `cache_bytes`,
and `by_occurrence`, dearest first, named in the ids `hidden` accepts). A
cached re-projection reports zero, which is what it spent. When a view took
over a second and one occupant carried at least half of it, `warnings` names
it and the two parameters that act on it (`hidden`, `quality`).
`add_drawing_view` in its auto-placed form returns `cost_ms`,
`by_occurrence` and the same warning.

## Dimensions and annotation

A dimension references projected geometry through `ProjRef {viewId,
occurrenceId, edge | silFace, end, extreme}`: a sharp or smooth edge by its
source edge's `ElementRef`, a silhouette by its generating face's,
`occurrenceId` for an assembly source, `end` 0 for the whole edge or 1/2 for
an endpoint, or `extreme` (`left`, `right`, `top`, `bottom`) for the curve's
point furthest toward that side of the sheet. That last is the top of a
curved outline — a knight's head, a dome — which is neither end of its curve
nor its midpoint; `list_drawing_geometry` gives each curve's `bbox` so a
caller can see where it reaches.
`drawing::ResolveDim` (`src/core/drawing/DrawingDimension.{h,cpp}`) matches
the refs against the view's current curves on every update and measures. A
reference that no longer resolves is **dangling**: flagged, drawn in the
error style in the viewport, left out of the export, and never rebound to a
different edge.

Dimensions are **driven**: measurements, read-only. There is no driving a
model from the sheet. Kinds: `distance`, `distance_x`, `distance_y`,
`radius`, `diameter`, `angle`, and three callouts whose text comes from the
model:

- `hole_callout`: the `HoleFeature` that drilled the picked circle.
- `pattern_callout`: two or more picked circles, their count and uniform
  pitch.
- `fastener_callout` (the toolbar's Part note): the standard part an
  occurrence's Fastener feature describes ("ISO 4762 M6x50"). Assembly views
  only.

A `diameter` dimension carries the tolerance the model records for that bore
(`Ø20 H7 (+0.021/0)` — a class with its ISO 286 limits, which are what a
shop holds — or an explicit `+0.05/-0.02`), read from the part, so it
follows edits; a `radius` does not, because an ISO class states how a
diameter may vary. See [../tolerances/README.md](../tolerances/README.md).
On a circle it is radial; on two parallel lines of one ref — a shaft's
silhouettes, a bore's walls in section — it is a LINEAR dimension across
them with a Ø, its line moved along the walls by the offset's component
along them.

A tapped `hole_callout` reads the thread the hole's bores carry
(`FindThreadForHole`): its designation and class, how deep it is threaded,
and the drill under it — `3/8-16 UNC-2B DEEP 12.7, DRILL Ø7.94 DEEP 12.7`.

Text goes through `core::FormatLength` / `FormatAngle` in the **source
document's units**: a drawing of an inch part is an inch drawing. Lengths
are written to a fixed number of decimals for the unit (mm 2, in 3) and a
deviation to one more (`core::FormatDeviation`) — three significant figures
wrote a 37.34 hole spacing as 37.3. Lengths carry no suffix, so the title
block's UNITS row (`core::UnitsLabel`) states what the bare numbers are;
angles keep `°` (or `rad` on a radians document). The sheet takes its units
from the first view's source (`ui::ActiveDrawingUnits`); a sheet mixing unit
systems gets that one.

A linear value — `distance`, `distance_x`, `distance_y`, and a Ø across
two lines — is written along its dimension line, above it, readable from
the bottom or the right of the sheet (ISO 129-1, method 1): a vertical one
is turned 90° and stands left of its line, and none breaks its line
(`ResolvedDim::aligned`, `textAngle`; `drawing::AlignedLabel`). Its box —
what placement avoids and `check_drawing` judges — is the turned text's
(`DimLabelBox`, from the four corners `DimTextQuad` gives), and its
knockout is turned with it. A radius, an angle and a callout keep a
horizontal value at their leader's end. `SheetText` carries the turn, so
the viewport (`AddTurnedText`), the SVG (`rotate`) and the PDF (a text
matrix) set it the same way.

A dimension without an `offset` is placed clear of the views, the title
block and the labels already on the sheet. A Ø across two lines is placed
as the linear dimension it is: its line square to the walls, beyond the
view along them on the side their ends reach nearer, in lanes outward
until its value is clear. Every circle seen whole
(`HasCentreMark`: visible and closed — an arc of a circle mostly hidden
marked a centre in empty air) gets a centre mark, drawn by the same rule in
the viewport and both exporters. A label is centred on its position, its
text knocked out of what it sits on (`TextKnockout`), and a leader stops at
the side of the text facing it (`LeaderEnd`) rather than running through
the words to their centre.

**Notes** are text with `{{expression}}` resolved against project variables
(or the source part's, with a view), and an optional leader to a projected
edge. A note with `table: "bends"` is a **bend table** of its view's part,
regenerated at every resolve in the configuration the view draws: one row per
bend with angle, inside radius, K factor and bend allowance, plus UP or DOWN
when the view looks square onto a flat blank — UP is relative to the side the
view looks from. The DXF writer answers the same question from the side the
first flange was picked on, so the two can label a crease differently
(`src/core/io/ExportDxf.h`). A view of a flat blank also draws its bend
lines as chain lines. See [../sheetmetal/README.md](../sheetmetal/README.md).

### Dry runs

`add_drawing_view`, `add_drawing_dim` and `add_drawing_note` take `dry_run:
true`, which answers what the call would have answered and adds nothing:
a view's fitted `scale` and `position` (every view answer carries them now),
a dimension's `value`, `text` and placed `offset`, a note's own answer;
plus `issues`, the rows `check_drawing` (on the renders as they are) gains
because of it: off the border, over another view or the title block, a
dangling reference. No undo step is made and the sheet is as it was, its
version included, so a clean sheet still reads clean.

It is the call itself, run and then taken back (`DryRunDrawingAdd` in
`RemoteDrawings.cpp`): the sheet's document, its undo history and the
renders of what the call added are put back. So the answer is the real
call's by construction, which a second placement path could not promise.
The price is the real call's: an auto-placed view is measured, so
projected, as it is when added; a view given its `scale` and `position` is
projected for the dry run so its overlaps are known. `drawing_smoke` holds
each dry run to the sheet it leaves (views, dimensions and notes as they
were, and one `undo` taking back the edit before it) and to the call made
for real answering the same values, and a view asked for over another
naming the overlap.

### Parts lists and balloons

A note with `table: "bom"` on an ASSEMBLY view is its parts list: one row
per part the view draws — `ITEM`, `QTY`, `PART`, `KIND` (`BOUGHT`, the
process that makes it -- `MACHINED`, `PRINTED`, `SHEET`, ... -- or
`UNSOURCED`: the part's [source](../assemblies/README.md#part-sources)), `MATERIAL` (its
grade, `6082-T6`, or a generic material's name), unit `MASS g` as made (a
printed part's printed mass, its walls, shells and infill; two decimals
under 10 g) — from `ui::ComputeBomOf` over the source's leaves less the
view's `hidden` occurrences (so the camera a head carries is not listed as
part of the head). Any note whose text holds tabs is a ruled table (rows by
`\n`, cells by `\t`, a row with no tab spans it), standing on its
bottom-right corner at the note's position — on the title block.

A note with `style: "balloon"` and no text, its leader on an occurrence of
an assembly view, shows that occurrence's item number in the sheet's parts
list of the same assembly (else in the view's own), so a balloon and its row
cannot disagree; one pointing at an occurrence the list leaves out is
refused. It is drawn as the number in a circle with a dot on the part. A
`style: "datum"` note is a datum feature symbol: its letter in a box, the
leader ending in a filled triangle on the feature. A leader ref may name an
`extreme` or an `end`, and an extreme is honoured on a circle too (a balloon
on a bearing seen end-on landed in its bore). Both, and tables, are
`NoteGraphics` — the one description every surface draws. The table is
computed once per set of leaves (part, version, configuration, material,
hand, occurrence): seventeen balloons on a 60-part head each re-ran the masses.

A [mirrored occurrence](../assemblies/README.md#mirrored-occurrences) is drawn
as what it is -- an assembly view projects its reflected bodies at its rigid
placement -- and listed as its own row, the other hand's name in `PART`. A
part drawing is of the part as modelled: when an assembly places the part
mirrored, the sheet's title-block notes carry the shop's "`<part>` shown,
`<part> (mirrored)` opposite hand" (the part's `hand_names` when it has
them) instead of a second view (`ui::DrawingSheetForOutput`).

### Balloon layout

`layout_balloons {views}` (`ui::LayoutDrawingBalloons`) puts a balloon on
every row of the sheet's parts list, round the views it is given:

- **Which view.** Each row on the view that draws the most of it in solid
  line, among its occurrences.
- **Where the leader ends.** On a visible edge of the part: points its
  refs resolve to — a line's middle, a curve's ends, its four extremes —
  that lie on a VISIBLE piece of that edge and at least 0.8 mm from any
  other part's lines, since a dot where two parts meet says neither (a
  screw in its washer has no such point: then 0.3 mm, then any visible
  point). An end costs more than a middle (a vertex is shared).
- **Where the balloon goes** (`drawing::LayoutBalloons`,
  `src/core/drawing/DrawingBalloons.{h,cpp}`). Slots on three rings round
  the view's box, a balloon's width apart, kept where a balloon touches
  nothing else: the other views, the title block, tables, every label and
  the balloons already placed. The parts and the slots are matched in the
  order they go round the view (the cheapest monotone match over every
  rotation of both orders), each part's anchor re-picked nearest its
  balloon, and then any two leaders that cross, or a leader through
  another balloon, swap balloons. Swapping two crossing segments shortens
  their total, so the untangling ends.
- The balloons already on those views are replaced, so it runs again
  after the model moves; one undo step. It answers `placed`, `unplaced`
  (a row no view shows an edge of clear of its neighbours) and
  `crossings`, which is 0 when it succeeded.

`check_drawing` reports any two balloon leaders that cross
(`balloon_leaders_cross`), however they were placed.

### Weld notes

An assembly's weld joints ([joints](../assemblies/README.md#joints-and-attachment))
go on its drawing as weld symbols, ISO 2553 style (system A): a note of
style `weld` naming its `joint` mate by PATH -- the placement ids down to
the document that holds it, then the mate's id (`[id]` for the assembly's
own). Everything it says is read from the joint whenever it is resolved, as
a balloon's number is from the parts list, so `set_mate {joint}` redraws it
with no new layout:

- **What it draws.** An arrow line to the weld's toe, a reference line, and
  on it the elementary symbol of the joint's
  [weld](../assemblies/README.md#a-welds-size): a fillet's triangle, a
  square butt's two bars, a single-V's V, a single-bevel's upright and
  slant, a plug's box open on the line or a spot's circle, the throat
  (`a4`) before it and the length after (none: all along). Welded on one side, the symbol hangs under the line
  (the arrow side) with the dashed identification line over it; on both
  sides it stands on both and there is no dashed line. A joint that states
  no weld draws the bare reference line: welded, size not stated.
  `drawing::NoteGraphics`, so the viewport, SVG and PDF draw one symbol.
- **Where its arrow ends.** On the weld's toe: the joint's toe lines are
  each boundary edge of one side's face that lies on the other side's face
  all along it (within 0.1 mm, `attach::WeldToes`) -- for an upright welded
  to a plate, the edges of the upright's foot. Projected onto the view, the
  arrow may end on any point of either part's visible lines that lies on
  one: from the front the plate's top edge stands in front of the
  upright's foot, and the point where the upright's side meets it is the
  toe. The edge must pass through the toe in the model there, not only on
  the sheet: from the top, the upright's top outline is drawn over its foot
  and is not the weld, so a view that cannot see a toe says so. It is an
  ordinary note leader on that edge, so it follows the model
  as every leader does. On an [exploded view](#exploded-views) the parts
  stand apart, so each side's edges are read against the toe moved by
  that side's own offset: the arrow lands on an upright's foot where the
  upright stands, or on the plate's top where the foot was.
- **Placing them.** `layout_weld_notes {views}`
  (`ui::LayoutDrawingWeldNotes`) puts one on every weld joint mate of the
  views' assembly -- its own and every placed sub-assembly's, once per
  placement (`attach::JointMates`) -- on the view that draws the most of its toe visibly, on the same
  rings round the view as balloons (`drawing::LayoutBalloons`, each note a
  balloon as wide as it is). The weld notes on those views are replaced; a
  joint no view shows a toe of is `unplaced`, saying so (hidden by the
  view, behind another part, or seen end on). In the GUI, **Lay out weld
  notes** in a view row's menu.
- **Hiding one.** `set_weld_note {view, joint, shown: false}` (`joint` an
  id, or a path) removes it and lists the joint's path in the view's
  `hidden_welds`, so a later layout leaves it
  off; `shown: true` places it again. `add_drawing_note` refuses the style:
  a weld note is a joint's.
- **Listing them.** `list_drawing_notes` gives each with its `joint` and
  its words as `resolved_text` ("a4 fillet, 60 long, both sides").

A weld inside a placed sub-assembly is noted by its path, but its leader
is read through the placement's own lines, which do not tell its leaves
apart: a leader cannot name a leaf inside it, so such a weld may be
`unplaced`. A weldment's welds go on its own drawing, as they usually do. Joints of other
kinds (braze, bond, press, clamp, clip) draw no symbol.

### Feature control frames

A `style: "fcf"` note is a feature control frame (ISO 1101; ASME Y14.5
draws the same symbols): `fcf` {`symbol`, `tolerance_mm`, `diameter`,
`modifier`, `datums`} (`FeatureControlFrame`, `src/core/GeometricTolerance.h`,
which the part's own frames share). The
fourteen symbols — straightness, flatness, circularity, cylindricity,
profile of a line and of a surface, parallelism, perpendicularity,
angularity, position, coaxiality, symmetry, circular and total runout —
each say what the frame may carry (`GeoSymbolRules`, one table): a form
tolerance takes no datum, orientation, coaxiality, symmetry and runout
need one, position and profile may stand alone; a Ø zone only where the
feature can be an axis, a material modifier (Ⓜ, Ⓛ) only where it can be a
size. `ValidateFcf` refuses anything else, and at most three datums, each
once.

**The datums are datum features.** A `datum` note's text is its letter:
one capital, not I, O or Q (ISO 5459: they read as 1, 0 and 0), once per
sheet. Every letter a frame names must be one of them, or the frame does
not resolve (`ResolveDrawingNote`, naming the datums the sheet has), and
removing a datum a frame names is refused naming the frame.

It is drawn as the ruled frame, two lines of lettering tall: the symbol as
line work (the PDF's Helvetica has no glyph for any of them), the
tolerance with its Ø and its circled modifier, then one compartment per
datum, primary first, knocked out of what it stands on (`NoteGraphics`).
With a `ref` it stands at its position with a leader from the end nearer
the feature, an arrow on it; with `dim` (a dimension id) it is stacked
with that dimension's value and has no leader -- under a leader's value,
over a value written along its line -- which is how a tolerance on a
feature of size (a hole pattern's position, a seat's perpendicularity) is
written. A frame's tolerance is written in the source's
units to a deviation's decimals (`0.02`).

### A note on a model frame

The part itself may hold datum features and feature control frames
([geometric tolerances](../tolerances/README.md#geometric-tolerances)), and
a `datum` or `fcf` note on a view of that part may draw one of them:
`add_drawing_note {style, view, gdt}`, `gdt` its id (list_tolerances).
Its letter or frame is then the part's, read again whenever the note is
drawn (`ui::ResolveDrawingNote`), so a zone edited on the part redraws the
note, and the note's own `text`/`fcf` are kept only as what it showed last
(a different `text` or any `fcf` beside `gdt` is refused). A note whose id
is gone from the part does not resolve, saying so. The sheet's own rules
still hold: a frame drawn from the part names datums the sheet must carry
as `datum` notes. A note without `gdt` is drawn as before (format vNEXT;
golden `drawing/vNEXT-gdt-note`).

`check_drawing` (`src/core/drawing/DrawingValidate.cpp`) reports stale
views, dangling dimensions, views off the border or over the title block,
overlapping views and labels, notes out of bounds, a frame naming a datum
the sheet lacks, and crossing balloon leaders, with a receipt. A
label sits ON a view when it crosses a line the view draws or lies inside
its outline (a line found every way from its centre) — not merely inside its
box, which flagged every callout beside a round part; inside a section it
stands on knocked-out hatching, which is how a section is dimensioned.

### In the GUI

The datum, frame and detail sessions and the balloon layout
(`src/ui/DrawingAnnotate.cpp`, [guide.md](guide.md#in-the-gui)) are the
tool window plus direct manipulation on the sheet: a click on a projected
curve (or, for a frame, on a dimension's value) is the pick, a drag moves
the symbol or the detail, and a press-and-drag on a view is a detail's
centre and radius. They refuse what the RPC refuses by asking the same
functions -- `ui::WhyDrawingNoteRefused` (a datum letter, `ValidateFcf`, the
leader and the datums `ResolveDrawingNote` resolves) and
`ui::WhyDetailRefused` -- which `add_drawing_note` and `add_drawing_view`
call too. Their defaults come from what they act on: a frame's zone is ISO
2768-2 class K for the picked feature's length (`ui::DefaultGeoTolerance`),
a detail's scale the largest standard one at least twice its parent's that
keeps the circle within a third of the sheet (`ui::DefaultDetailScale`),
and a symbol or a detail stands on the first spot clear of the views, the
title block, the labels and the border (`ui::AutoNotePosition`,
`ui::AutoDetailPosition`, over the same avoid list dimension placement
uses).

## Export

`DrawingExport::WriteSVG`, `WritePDF` and `WriteDXF`
(`src/core/drawing/DrawingExport.cpp`, `DrawingDxf.cpp`)
are hand-written, GUI-free, and consume the same projected structures as the
viewport (one `SheetOut` a sheet: the sheet, its number and the count, its
views, dimensions and notes), so export is testable headless without
rendering. **A PDF is every sheet, one page each** at the sheet's own size;
an SVG or a DXF is one sheet a file, so a drawing of several sheets writes
`<stem>-<n>.<ext>`, n its place in the order, and one sheet writes the path
as given. `export_drawing {sheet}` writes that one sheet to the path in any
format, and the answer lists the `files` written. SVG uses mm user
units, polylines and `<text>`; PDF is vector pages with base-14
Helvetica in WinAnsi (all of Latin-1, so Ø, °, × and a Swedish or German
caption's letters, plus the dashes; anything else is `?`), centring text by Helvetica's
widths (`drawing::TextWidthMM`, which also sizes a table's columns), and
turning a line of text with a text matrix (the SVG with `rotate`). A
`SheetGraphics` knockout is filled white before the rest of it. Both
write the border, the title block, visible and hidden line work, every
view's `extras` (hatching, cutting planes, captions, threads), dimensions,
notes with their balloons, datums and tables, and centre marks. `export_drawing {path}` and the toolbar's Export share
`ui::ExportActiveDrawing` (the GUI's through `ExportActiveDrawingWhenProjected`,
which writes once the views have landed); the format is chosen by extension and anything but
`.svg`, `.pdf` or `.dxf` is refused.

### DXF

A sheet as a DXF (`DrawingExport::WriteDXF`, `src/core/drawing/DrawingDxf.cpp`)
is for a CAD or CAM program to read the line work, so it is drawn as the
sheet is, in sheet millimetres (`$INSUNITS` 4, `$MEASUREMENT` 1), the paper's
lower-left at the origin, in model space. It is AutoCAD 2000 (`AC1015`), the
oldest version with a table of handles and owners that every current reader
takes; written here, a few hundred lines with no library (the flat pattern's
R12 writer, `src/core/io/ExportDxf.cpp`, is the same idea one version
older).

- **Edges as exact entities where they are exact**: a straight edge is a
  `LINE`, an edge on a circle seen square-on a `CIRCLE` or an `ARC` (every
  sampled point within 1e-5 of its radius of the circle), anything else —
  an ellipse, a spline, a silhouette — an `LWPOLYLINE` through the points
  the viewport draws.
- **Layers by kind**, each with its colour and line type: `VISIBLE`,
  `HIDDEN` (`DASHED`), `CENTER` (centre marks and lines, `CENTER`),
  `PHANTOM` (bend lines and phantom line work), `DIMENSIONS`, `TEXT`,
  `ANNOTATION` (leaders, balloons, frames, hatching, cutting planes),
  `TITLE` and `FRAME` (the paper's edge and the border). The line types'
  dashes are the ones the SVG and PDF draw.
- **Dimensions are exploded**: lines, filled arrowheads (`SOLID`) and
  `TEXT`, on `DIMENSIONS`. A `DIMENSION` entity would measure the sheet —
  a 2:1 view's 10 mm reads 20 — unless it carried a scale factor per view,
  and every reader draws it from its anonymous block anyway; exploded, it
  reads exactly as the PDF does, tolerances and all.
- **Text** is `TEXT` in the `Standard` style, centred where the PDF centres
  it; Ø, ° and ± as TEXT's own `%%c`, `%%d` and `%%p`, which every reader
  draws, and anything else outside ASCII as `\U+XXXX`, so no code page is
  guessed.
- **One file a sheet**, not paper-space layouts: a sheet's paper is its own
  size, the reader opens what it is given, and a DXF of a drawing's third
  sheet is the third file.

`drawing_sheets_smoke` reads it back with ezdxf, which must audit it clean.

## Where the code is

| | |
|---|---|
| model, enums, sheet chrome | `src/core/drawing/DrawingDocument.{h,cpp}` |
| HLR, cache, cost | `src/core/drawing/DrawingProjection.{h,cpp}` |
| a view's inputs, their hash, the cut cache, a projection turned | `src/core/drawing/ViewProjection.{h,cpp}` |
| a saved projection's files | `src/core/io/SerializeDrawingProjections.cpp`, `Serialization.cpp` (the directory form) |
| the `drawing` job | `src/ui/DrawingJob.{h,cpp}` |
| section cut, hatching | `src/core/drawing/DrawingSection.{h,cpp}` |
| balloon layout (and weld notes') | `src/core/drawing/DrawingBalloons.{h,cpp}` |
| a harness view's layout, graphics and tables | `src/core/drawing/HarnessLayout.{h,cpp}`; placing it, `src/ui/HarnessDrawing.{h,cpp}` |
| dimension and note resolution, bend tables | `src/core/drawing/DrawingDimension.{h,cpp}`, `DrawingCallout.{h,cpp}` |
| sheet-space render structures | `src/core/drawing/DrawingRender.h` |
| validation | `src/core/drawing/DrawingValidate.{h,cpp}` |
| SVG / PDF | `src/core/drawing/DrawingExport.{h,cpp}` |
| DXF | `src/core/drawing/DrawingDxf.cpp` |
| update, placement, folding, export glue | `src/ui/DrawingActions.{h,cpp}` |
| panel, sheet viewport, dimension picking | `src/ui/DrawingPanel.cpp`, toolbar in `src/ui/Toolbar.cpp` |
| datum, frame and detail sessions, balloon and weld note layout from the GUI | `src/ui/DrawingAnnotate.cpp` |
| RPCs, and the requests that wait | `src/remote/RemoteDrawings.cpp` |

## Tests

- A mesh body's view: `tests/test_motion_sweep.cpp` (`mesh::Outline` of a
  turned box and of a ring, its hole a second loop) and
  `tests/swept_clearance_smoke.py` (an envelope's view, its extents the
  body's box).
- `tests/test_drawing_hlr.cpp` (`[drawing][hlr]`): every curve of a box
  traced to a source edge, silhouettes attributed to their face, blind-bore
  hidden lines, instances hiding each other, closed conics, cost attribution
  per source, orientations against the up axis. `[hlr-cache]`: source
  rebinding, hidden-line filtering without HLR, movement, removal and
  reordering, coincident instances, view changes, cancellation, poles and
  rotated occluders — each compared against uncached recomputation curve by
  curve. The `kProjectionRevision` guard (a fixed fixture's digest recorded
  beside the revision), what the input hash covers (a reopened shape's copy
  hashes as the regenerated one's; `up` is not an input), and a projection
  turned on the sheet against the turned view's. Manual benchmarks:
  `[hlr-cache-benchmark]`, and
  `[hlr-project-benchmark]` with `LOBOLE_HLR_PROJECT=<copy of a project>`.
- `tests/test_drawing.cpp` (`[drawing]`): model ids, round-trips and
  goldens (v162: saved projections load as candidates, a foreign hash
  included, a torn bin dropped, none in the single-file form), formatters, dimension resolution and callouts, SVG and PDF output
  (parsed, never byte-compared, since HLR discretization is not stable across
  OCC versions), layout validation, auto-placement, note expressions,
  refusals of unknown enums.
- `tests/test_drawing_sheets.cpp` (`[drawing][sheets]`): sheets added,
  reordered, renamed, removed with what is on them and refused by name; a
  view moved with its folded family; both file forms; a one-sheet file read
  into "Sheet 1"; files naming a missing sheet refused; the
  `v297-sheets` and `vNEXT-gdt-note` goldens (a `gdt` on a plain note
  refused); overlaps only within a sheet; the title block's
  SHEET n / N; a three-sheet PDF as three pages at three sizes; and a
  projected rounded plate's DXF read back by the sketch importer
  (`dxfimport::Read`) as four `LINE`s, four quarter `ARC`s and a `CIRCLE`
  at the view's coordinates, an ellipse as its polyline's points.
  `tests/drawing_sheets_smoke.py`: the sheet RPCs and their refusals, a PDF
  page a sheet, an SVG and a DXF file a sheet, and the DXF read by ezdxf
  (an independent reader): audited clean, R2000 in mm, its layers, one
  entity on `VISIBLE` for each visible edge `list_drawing_geometry`
  reports, at its coordinates, the Ø on `DIMENSIONS`; a reopen and undo of
  a removed sheet. GUI: `drawing/sheet_tabs`.
- `tests/test_drawing_sheet.cpp` (`[drawing]`): a section cut names its
  edges by the source's (the bore's walls by its face), even-odd hatching,
  seams as silhouettes, balloons/datums/tables as `NoteGraphics`, leader
  ends, the tapped callout with its thread, class limits, a Ø across two
  walls, an extreme on a circle, centre marks, the label-on-view rule, the
  title block's rows, the v147 golden and its refusals; a weld note's
  symbol on one side, both and none, and the v254 golden and its
  refusals.
- `tests/test_drawing_frames.cpp` (`[drawing]`): what each symbol may
  carry and every refusal, a frame's compartments and its leader, aligned
  values (their turn, their box, the exporters' rotate and text matrix), a
  Ø across two walls placed along them, the balloon layout on a case a
  column per side tangles, crossing leaders reported, the v151 golden and
  its refusals.
- `tests/drawing_frames_smoke.py`: datum features and the frames naming
  them (a missing datum, a datum named twice or a frame's datum removed
  refused), a frame under a Ø, a detail of a section, a vertical value
  turned, balloons laid out with none crossing and laid out again, an
  ASME B18.3 screw BOUGHT and a 6082-T6 grade in the list and the title
  block, a datum and a frame drawn from the part's own (`gdt`) redrawn when
  the part's zone is edited, and a reopen.
- `tests/weld_notes_smoke.py`: two uprights welded to a plate, a weld
  note on each from the front with its leader on the toe and its words the
  joint's, a `set_mate {joint}` read with no new layout, one hidden and kept
  off and shown again, the top view that cannot see a toe saying so, the
  SVG's numbers, and the frame placed in a machine noted by path.
- `tests/drawing_sheet_smoke.py`: a section view, its Ø across the walls
  with class and limits, a datum, the title block, a parts list numbered
  for its balloons with a hidden occurrence left out, export, a reopen
  whose views come back projected without HLR, a part view that leaves a
  body off by name and by feature id (and refuses a misspelt one), and
  `render_still` on a drawing tab naming the tab.
- `tests/test_harness_drawing.cpp` (`[route][drawing][harness]`): every
  segment laid out at its true length from its root, the trunk straight and
  a branch 45 degrees off it, the same input laid out the same; no two
  segments crossing and every wedge inside its parent's on a star of eight
  (one 2 m long), a trunk with a side tree at every breakout and a deep
  binary tree of uneven lengths; a root that is not an end refused naming
  the ends; a loom's wire table and spools from its solve (cut lengths with
  a connector's inside length, the sleeve over all of it), a rigid route and
  a loom without wires refused; a harness placed on an A3 with its tables,
  its standard scale, clear of the tables and the title block, each branch
  drawn at its length times the scale, exported to SVG and PDF with its
  lengths, names and tables, refusals changing nothing, one undo step; the
  v264 golden and its refusals. GUI: `routes/harness_drawing_from_add_view`
  (the Add view window's Harness section, one undo step).
- `tests/test_flat_drawing.cpp`: a view draws its configuration, a dimension
  across a blank reads the developed length, bend tables.
- `tests/test_actions.cpp`: layout reuse and nested-part invalidation through
  the drawing actions; the `drawing` job's headless twins (its sheet is
  `UpdateDrawingRendersNow`'s curve for curve, a run that lands after a tab
  switch writes its own tab, a source moved mid-run lands stale, a spent
  budget and a cancel keep the last geometry, a turn and a scale assemble
  with no HLR, an added view placed when it lands, one undo step); and a
  saved drawing reopened drawn from its saved projections with no HLR, a
  foreign hash projected again, an edited part missing only its views.
- `tests/test_drawing.cpp`'s v203 golden: a view's `exploded_view`
  round-trips and an id that is none is refused; `drawing_assembly_smoke.py`
  draws an exploded view beside the assembled one at its offset, refuses an
  unknown one and one on a part, and clears it.
- `tests/drawing_smoke.py`, `drawing_assembly_smoke.py`,
  `drawing_quality_smoke.py`: the RPC chain headless (create, views, update,
  dimensions, dangling after an edit, cost reporting, `fast`, `hidden`,
  `budget_s`, export).
- GUI: `drawing/a_slow_drawing_tab_does_not_stall_the_frame` (a spring's
  sheet, never shown, clicked: the view is still projecting after the
  click, no frame of the click or of the projection costs a quarter of the
  projection's own time (measured under the same load, so a busy machine
  moves both), the placeholder is drawn meanwhile, and the view lands having
  cost a second or more -- on main the click itself held the frame for the
  whole projection), `drawing/a_cancelled_projection_resumes`
  (the bar's Cancel, the placeholder kept with the error, Update views);
  `drawing/build_a_drawing_by_clicking`;
  `drawing/datum_and_frame_by_clicking` (a datum and the frames naming it
  by clicking, the derived zone, a refusal shown with Accept off, a frame
  under a dimension from its row and by its value, one undo step),
  `drawing/detail_view_by_press_and_drag`,
  `drawing/balloons_from_the_view_row`,
  `drawing/weld_notes_from_the_view_row`, and
  `defaults/drawing_sessions_wait_for_a_pick`.

## Not done

- Broken, crop, offset-section and half-section views. A
  section plane is square to one of the seven orientations; a detail's
  boundary is a circle.
- Surface-finish symbols; the U and J butts, a weld table, and weld notes
  on joints inside a placed sub-assembly (draw them on the weldment's own
  drawing); a datum target; a frame's composite
  (two-row) form, projected zones and datum modifiers; templates and
  styles (one ISO-style look, 3.5 mm text).
- Balloons placed round several views at once as one problem: each view's
  ring is laid out in turn, clear of the ones before.
- DXF `DIMENSION` entities a reader could edit (they are exploded); a
  drawing as one DXF with a paper-space layout a sheet.
- Copying a view to another sheet (it moves); a view on one sheet folded
  from a view on another.
- Dragging a view on the sheet in the GUI, and folding a child or cutting a
  section from the GUI (`base_view` and `section` are RPC-only); adding free
  text notes in the GUI (the GUI adds bend tables, datums, frames and
  balloons); dragging a note once it is placed.
- Numbering bend lines to match the bend table's rows.
- A cam's lift diagram, or a table of a CamProfile's motion generated from
  the feature as the bend table is from a sheet-metal part: a cam's
  drawing writes its motion and lift as typed tables (the woodcutter's,
  [its README](../../generators/woodcutter/README.md#drawings-and-the-bill)).
- Trail lines on an exploded view, and an exploded view set from the GUI.
- Parallel projection of a sheet's views; reuse of cached visibility across
  differently placed instances of one shape.
