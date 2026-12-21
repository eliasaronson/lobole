# Sketching

A sketch is a 2D constraint-solved drawing on a plane. Extrude, revolve and
loft consume its closed profiles, sweep its open paths, and the Hole tool its
points. It is a
`Feature` in the history (`SketchFeature`), contributes no bodies itself, and
is solved by a vendored copy of FreeCAD's PlaneGCS (`deps/planegcs/`).
Coordinates are plane-UV millimetres. Angles are radians in the model and
in the file; the UI and expressions show degrees.

## Where the code is

| what | where |
|---|---|
| data model, entity ops (add/delete/split/trim/trim along a path/mirror/fillet/pattern/offset, derived ops, images), the first-dimension rescale | `src/core/features/SketchFeature.{h,cpp}` |
| PlaneGCS adapter, drag sessions, DOF diagnosis, value edits (continuation), `JudgeAddition` | `src/core/sketch/SketchSolver.{h,cpp}` |
| the curvature equation of a G2 joint, a `GCS::Constraint` of our own | `src/core/sketch/ConstraintEndCurvature.{h,cpp}` |
| Smooth, the derivative equations of a spline joint, the same | `src/core/sketch/ConstraintSplineJoint.{h,cpp}` |
| orientations a value edit must keep, `MeasureDimension` (pure geometry) | `src/core/sketch/SketchOrientation.{h,cpp}` |
| loops, open ends, OCC wires/faces/prisms/revolves, offset, projection of model faces/edges | `src/core/sketch/SketchProfile.{h,cpp}` |
| a section into a sketch: the cut of mesh and B-Rep bodies, its fits | `src/core/sketch/SketchSection.{h,cpp}`; the pieces fit in `src/core/sketch/SectionPieces.{h,cpp}`, tracing and `section_fit` in `src/core/sketch/SectionTrace.{h,cpp}`; the Section tool's "To sketch" and "Trace" in `src/ui/SectionToSketch.{h,cpp}` |
| text labels: fonts, glyph layout, box corners | `src/core/sketch/SketchText.{h,cpp}`, the Hershey data `src/core/sketch/HersheyRomanSimplex.inc` |
| snap/auto-constraint inference (pure, camera-free) | `src/core/sketch/SketchInference.{h,cpp}` |
| box-select hit test (pure) | `src/core/sketch/SketchSelection.{h,cpp}` |
| which corner a click means (`CornerAt`), the fillet of two curves and the largest that fits (pure) | `src/core/sketch/SketchFillet.{h,cpp}` |
| where a curve is crossed (`Crossings`), the nearest point of it, the pieces a cut makes (pure) | `src/core/sketch/SketchSplit.{h,cpp}` |
| serialization | `src/core/io/SerializeFeatures.cpp` (`EntityFromJson`, `ConstraintToJson`, `DerivedOpToJson`, the sketch arm of `FeatureToJson/FromJson`) |
| viewport interaction, Escape ladder | `src/ui/SketchInteraction.cpp` (`HandleSketchViewport`) |
| drawing tools, commits, drag sessions, copy/paste | `src/ui/SketchTools.cpp` |
| picking | `src/ui/SketchPick.cpp` |
| constraint/construction/delete ops, the Driven toggle, DOF status | `src/ui/SketchOps.cpp` |
| dimension tool, dimension drawing and inline editor, glyphs | `src/ui/SketchDimensions.cpp`, `src/ui/SketchDimensionDraw.cpp` |
| entity colours and line primitives | `src/ui/SketchOverlay.cpp` (`BuildActiveSketchPrimitives`) |
| prompt pills | `src/ui/SketchToolOverlay.cpp` (`DrawToolPrompt`, `SketchToolPrompt`) |
| tool-window sessions, Operations list | `src/ui/SketchToolbar.cpp` |
| key bindings | `src/core/io/Keymap.cpp` (`kDefaults`), `src/ui/Commands.cpp` |
| RPCs | `src/remote/RemoteModeling.cpp` |
| reference-image import/actions, renderer | `src/ui/ImportActions.{h,cpp}`, `src/render/UnderlayRenderer.{h,cpp}`, `src/shaders/underlay.{vert,frag}` |
| DXF and SVG into a sketch: the readers, the shared affine/snap layer, the action | `src/core/io/ImportDxf.{h,cpp}`, `src/core/io/ImportSvg.{h,cpp}`, `src/core/io/SketchImport.{h,cpp}`, `ui::ImportSketch` in `src/ui/ImportActions.cpp` |

## Data model

### Plane

`SketchFeature::plane` is stored as a baked value. When `faceRef` is set the
sketch is attached to a body face and `Execute` re-derives the plane from the
resolved face every regeneration; when `planeRef` names a datum plane,
another sketch (its plane) or a Frame (its XY plane, X as U) earlier in the
history the plane is refreshed from it -- a datum plane fitted to a scan
([datums on a scan](../modeling/README.md#datums-on-a-scan)) among them,
which is how a sketch stands on a scan's flat. A reference that is gone,
suppressed or itself in error is a regeneration error naming it, never a
fall-back to the last plane; a feature built on a failed sketch (Extrude,
Revolve, Loft, Rib, Hole, Normal Cut, Jog, Fold, Base Flange, Sweep's profile)
fails with it, naming it, rather than building on the plane and profile
the sketch held before. The last two kinds are what a primitive placed on a sketch or a
frame attaches by ([../modeling/README.md](../modeling/README.md#primitives)).

The plane is an origin, a normal and a `uAxis`; V is normal × uAxis, and
sketch UV is measured from the origin. A positive extrude runs along the
normal, so which way the plane faces decides which way a feature grows. The
SDK's `Plane.xy/xz/yz` helpers take `flip=True` for the opposite-facing plane;
their axes are tabled in
[the SDK guide](../scripting/sdk.md#the-principal-planes).

**The plane and everything on it are double precision**, like the rest of the
model ([../conventions.md](../conventions.md#the-model-is-double)), from the
document through the solver to OpenCASCADE: `SketchPlane` holds `glm::dvec3`,
every entity coordinate is a `glm::dvec2`, and JSON reads and writes them as
the doubles they are. A feature starts on its plane, so a value rounded here
becomes a face microns off the one it was meant to meet: through float, a
plane typed at z = 13.4 was 13.39999962, a pocket cut from it kept a 0.4 µm
skin over itself, and an expression-driven sketch re-solved from a rounded
seed on every regeneration. Float appears only where a value is handed to the
renderers (`GetPlaneMatrix`, the overlays) or read off the screen (a pick
widens into the sketch). A plane built from a face takes the B-rep face's
frame (`CADShape::FacePlane`), never the render mesh's. A frame that is
already orthonormal is kept bit for bit, so a plane saves and loads unchanged.

### Entities

`sketch::Entity` is a variant of:

| type | fields | JSON `type` | solver treatment |
|---|---|---|---|
| `Point` | `p` | `point` | one free point |
| `Line` | `a, b` | `line` | two free points |
| `Circle` | `center, radius` | `circle` | centre point + radius |
| `Arc` | `center, radius, startAngle, endAngle` | `arc` | centre, start, end points + radius + angles, tied by `addConstraintArcRules` |
| `Ellipse` | `center, rMajor, rMinor, rotation` | `ellipse` | `GCS::Ellipse` (centre, focus, minor radius); axis ends are points tied to it ([below](#ellipses-and-splines)) |
| `EllipseArc` | ellipse + `startParam, endParam` | `ellipse_arc` | `GCS::ArcOfEllipse`: the ellipse plus start/end points and params, tied by `addConstraintArcOfEllipseRules` |
| `BSpline` | `poles, degree, knots` | `spline` | `GCS::BSpline` over the poles (each a free point), knots and weights fixed |
| `Text` | `anchor, text, font, height, angle, halign, valign, spacing` | `text` | the anchor a free point; the glyphs rigid; the box corners ride the anchor ([Text](#text)) |

Every entity also has `id` and `construction`. Rules that hold everywhere:

- **Arcs (and elliptical arcs) are counter-clockwise always.** `endAngle` is
  normalized so the CCW sweep lies in (0, 2π). OCC's form is produced only
  when a wire is built, so no CW flag exists anywhere in the model; every
  transform (`ReflectEntity`, which flips winding and swaps the ends) keeps
  the invariant.
- **A B-spline is non-rational and clamped, on its own knots.** Weights are
  not stored; knots are, when they are not clamped-uniform
  ([Representation](#representation)). Degree is cubic, reduced to poles−1
  for short splines. Poles are capped at 255 because `PointRef::which` is a
  `uint8_t`.
- **Rectangles are not a primitive.** `AddRectangle` emits four lines, four
  corner coincidents, two horizontal and two vertical constraints, so every
  side is editable and trimmable. `AddRectangleCentered` adds a centre point.
  A `rect` entity (`c1`, `c2`) sent to `add_feature`, or left in an old
  file, is expanded the same way on load, `construction` and all; it has its
  own `describe sketch_entity_types` row but never appears in `get_state`.
- **Construction** geometry drives constraints and snapping but is excluded
  from profiles and paths, and draws dashed.

### Entity ids

Every entity carries a stable **id**; constraints, derived ops and selections
refer to ids, never list indices (which shift on insert/delete).
`AddEntity` mints the id with `MintEntityId`: a hash of the entity's own
geometry (its kind, coordinates, radii, angles, text), non-zero, below the
datum block, and retried against the sketch's own entities. Not a per-sketch
counter, because a face's stable name is `<feature>/g<entityId>` (see
`BuildPrismNamed`): two people editing one sketch separately would both mint
the next counter value, and a duplicated id makes a face name — and every
fillet, mate or drawing dimension keyed on it — ambiguous while the document
rebuilds without complaint. Not random either, because then the same calls
built different models: the faces' names, and with them the order the
kernel met the edges in, changed run to run, and a `--record` session that
named a primitive's edge could not be replayed. The same geometry drawn
again mints the same id, which is the same edge. A sketch that arrives with two entities sharing
an id is **refused on load**. `IndexOfEntity(id)` is a linear scan (sketches
are small, and a cached map is a desync risk).

`PointRef {entity, which}` addresses a point: Line 0 = `a`, 1 = `b`; Circle
and Ellipse 0 = centre; Arc and EllipseArc 0 = centre, 1 = start, 2 = end; Ellipse
and EllipseArc 3/4 = the major-axis ends (+û, −û), 5/6 = the minor-axis
ends (+v̂, −v̂); BSpline k = pole k; Text 0 = anchor, 1..4 = the box corners (bottom-left,
bottom-right, top-right, top-left). `kWholeEntity` (0xFF) marks a *selection* of the whole
entity; constraints never use it.

### Text

A `Text` entity is a one-line label (v137): ONE entity whose glyphs are
regenerated from its fields by `sketch::BuildTextGeometry` and never saved.

| field | meaning |
|---|---|
| `text` | UTF-8, one line: a newline is refused |
| `font` | a bundled font by name: `sans` (outline, Liberation Sans) or `hershey` (single stroke, Hershey Roman Simplex); any other name is refused, listing these |
| `height` | the CAP height, mm, measured once per font from 'H' |
| `anchor` | the point the label is placed by, and its only solver unknowns |
| `angle` | radians CCW from +U (the baseline's direction); `angle_deg` in JSON and expressions |
| `halign` / `valign` | `left`/`center`/`right`; `baseline`/`bottom`/`middle`/`top`, from the FONT's ascender and descender, never the string's ink, so a row of labels lines up |
| `spacing` | extra mm between characters |

The label's **box** runs from the pen's start to its end (the advance of the
whole string, kerning and spacing included) and from the font's descender to
its ascender. Its corners are `which` 1..4: solver points tied to the anchor
by fixed offsets, so the solver reads them but never moves one relative to
the others. Dimensioning a corner, or making it coincident with something,
places the label. The expression fields are `x`, `y` (the anchor), `height`,
`angle_deg` and `spacing`.

**Fonts are bundled, never the system's**, so a document builds the same on
every machine:

- **Outline** glyphs come from OpenCASCADE's `StdPrs_BRepFont` (FreeType,
  `TKService`, linked explicitly), initialised on the TTF under
  `share/lobole/fonts/` (`deps/fonts/` in the tree; `DataDir()`), never by
  a font-manager name. OCC's unicode-subset fallback is switched OFF (it
  would borrow a missing glyph from a SYSTEM font), and every character is
  checked with `HasSymbol` first: a missing glyph is refused, naming it.
  Composite-curve mode stays off, so every segment is a line or a 3/4-pole
  Bezier, which is exactly the sketch's clamped B-spline of degree 2/3:
  nothing is flattened. Glyphs are placed by their advance, with kerning from
  the font's `kern` table; there is no shaping (no ligatures, no complex
  scripts). The bundled Liberation Sans has no overlapping contours
  (profiles refuse partial overlap), which a test checks for every printable
  ASCII glyph.
- **Single stroke**: the original Hershey Roman Simplex data (the
  `rowmans.jhf` records, attribution in `LICENSES/Hershey.txt`), embedded and
  decoded from its `'R'`-offset pairs (Y down). Printable ASCII only. Its
  contours are OPEN polylines, for engraving.

A label that cannot be laid out (unknown font, missing glyph, empty text) is
its sketch's regeneration error, named. Mirroring a label mirrors its anchor
and direction but not its letters: a mirrored label still reads.

### Datum geometry

The origin and the two axes are always available as references without being
entities: `kOrigin`, `kAxisX`, `kAxisY` live in a reserved id block
(`kDatumBase` = 0xFFFFFF00) above any minted id. The solver registers them as
fixed points and lines on every load, so a constraint to a datum id (coincident
to origin, point on an axis, symmetric about an axis, two-point H/V to origin)
needs no special case, and they serialize as ordinary ids. `IndexOfEntity`
returns `SIZE_MAX` for them, so **any code resolving a ref by index must test
`IsDatum` first** and use `DatumPointUV` / `DatumAxisEndpoints`.

### Constraints

`sketch::Constraint {kind, a, b, c, value, labelOffset, valueExpr, driven}`.
Kinds (JSON strings in brackets):

- Relations: Coincident [`coincident`], Horizontal [`horizontal`], Vertical
  [`vertical`], Parallel [`parallel`], Perpendicular [`perpendicular`], Equal
  [`equal`], Tangent [`tangent`], PointOnLine [`point_on_line`], Symmetric
  [`symmetric`], Midpoint [`midpoint`], Fixed [`fixed`], Concentric
  [`concentric`], Collinear [`collinear`], Curvature [`curvature`, G2:
  [below](#curvature-continuity)], SplineJoint [`smooth`, C2:
  [below](#smooth)].
- Dimensions (`IsDimension`; carry `value`, an optional expression, and a
  label position): Distance [`distance`], DistanceX [`distance_x`], DistanceY
  [`distance_y`], DistancePL [`distance_pl`, point-to-line], Radius
  [`radius`], Diameter [`diameter`], Angle [`angle`], ArcLength
  [`arc_length`, [below](#arc-length)].

Notes on how they map to PlaneGCS (`Solver::Load`):

- Horizontal/Vertical take one line, an ellipse or elliptical arc (its major
  axis, ends 3–4), or two points (`a`, `b`) — the two-point form is what
  alignment inference emits.
- PointOnLine is point-on-CURVE: `b` may be a line, circle, arc, ellipse,
  elliptical arc (its whole ellipse, as an arc's is its circle) or spline.
- Symmetric uses `c` as the symmetry line (or a point).
- Fixed holds a point's parameters out of the unknowns; it adds no equation.
- Concentric is a coincident of the two centres; Collinear is Parallel plus
  a point-on-line.
- Tangent's side (which side of the line the curve sits on) is taken from the
  current geometry at load, so a solve never flips a circle across its line.
- Two curves that meet at an end (a Coincident joins an end of one to an end
  of the other — every fillet, every slot, a spline running into a line;
  ends are a line's 0/1, an arc's or elliptical arc's 1/2, a spline's first
  and last pole) are tangent THERE, as an angle at that point
  (`addConstraintAngleViaPoint`, 0 or π as the geometry already is), not
  the centre-to-line distance. Held exactly, the distance form and "the
  shared end lies on the arc" are the same equation to first order, so every
  fillet read as one redundant constraint and a phantom DOF. A spline's
  tangent at an end is its end leg (pole 0→1, or the last two).
- Without a shared end, Tangent takes a line and a circle/arc (signed
  distance), a line and an ellipse/elliptical arc
  (`addConstraintTangent(Line&, Ellipse&)`, unsigned: a line cannot cross
  an ellipse without cutting it, so it keeps its side), or two circles/arcs
  (inside or outside as they are at load).
- A spline and a line, circle or arc with no shared end are tangent where
  the spline's END LIES ON the other curve: a point-on-curve holds it there
  (dragging the end onto the curve makes one), and Tangent turns the end leg
  to the curve's tangent at that point (`addConstraintAngleViaPoint`, 0 or
  π as it already is) -- a spline leaving a round without an arc's end to
  join. With no end on the curve it is refused, saying to put one there
  ("the spline's end is not on the circle: ..."). The GUI's Tangent takes
  the two curves; the end on the curve is found.
- Angle is stored in **radians**; its expression is written in degrees
  (`VisitExprs` converts).
- Radius/Diameter accept circles and arcs; Equal two lines, two
  circles/arcs, or two ellipses/elliptical arcs (both radii); Concentric any
  two of circle, arc, ellipse, elliptical arc.

An unknown kind string is refused on load (`ConstraintKindFromString`), never
read as some default kind.

#### Curvature continuity

Curvature [`curvature`] (G2) joins two curves that a Coincident already
joins end to end, at least one of them a spline, so the joint shows no kink
in a reflection or in a fillet that follows it. It loads as the tangent at
the shared end (the angle form above) plus ONE curvature equation:

- **spline–line**: the spline's curvature at the end is zero, which with the
  tangent puts its third pole on the line — `addConstraintPointOnLine`.
- **spline–arc**: the spline's end curvature times the arc's radius is ±1.
- **spline–spline**: the two end curvatures are equal.

The sign is read from the geometry at load, as the tangent's 0 or π is: each
curvature is taken reading away from the joint, opposite for curves that
leave it in opposite directions (the smooth case) and equal for curves that
leave it together. A clamped spline's signed curvature at an end is
`κ = c (d0 × d1) / |d0|³` with `d0`, `d1` its first two legs from that end
and `c` a constant of the knot spacing there (`EndCurvatureFactor`); the
equation, with its analytic gradient, is `ConstraintEndCurvature`
(`src/core/sketch/`), a `GCS::Constraint` of our own added through
`System::addConstraint`, so the vendored PlaneGCS is not modified for it
(`THIRD_PARTY.md`). It is refused, naming why, for two lines (use
collinear), a line and an arc (G2 would need the arc's radius infinite), two
arcs (they would be one circle), a degree-1 spline (a polyline has no
curvature to match) and two curves that share no end. The GUI command sits
beside Tangent in the "more constraints" flyout (`G2` glyph) and REPLACES a
Tangent already between the same two curves, which it includes.

#### Arc length

ArcLength [`arc_length`] dimensions a circular arc by the length along it,
r × sweep in mm, loaded with PlaneGCS's own `addConstraintArcLength`.
`MeasureDimension` reports r × sweep, so value edits (with the flip guard),
driven dimensions and the label work as for any dimension. It is refused,
naming the right kind, on a line (a `distance` between its ends), a circle
(`diameter`), an elliptical arc and a spline (no arc-length form). The
Dimension tool infers it from where the label goes on an arc: outside the
arc and within its sweep is the arc length, drawn as a dimension arc
concentric with it across the sweep; inside the circle or past the arc's
ends, the radius (`PlacedArcKind`).

**Driven (reference) dimensions.** A dimension with `driven` set measures the
sketch instead of driving it. It adds no equation: `Solver::Load` dispatches
it like a driving one (so it is refused for exactly the same refs) and then
takes its equations out again, leaving its tag range empty, so it never
appears in the conflict lists or the DOF, and `FindOrientations` does not
count it as an edge. It has no input: its value is
`sketch::MeasureDimension` of the current geometry (`SketchOrientation.h`),
computed where it is read — the label, the serializer, `get_state`,
`add_constraint`'s `measured` — so it cannot go stale; the stored `value` is
not its truth. In JSON it is `"driven": true` (omitted when false) with
`value` written as the measure. The loader refuses `driven` on a kind that
is not a dimension (naming the dimension kinds), on a dimension with an
`expr`, and when it is not a boolean. Making a driven dimension driving
takes its measured value and is judged like an addition (below).

Since it has no input, no path gives it one: it is no `VisitExprs` slot, so
`check_literals` never calls its measure a literal and `extract_variables`
never offers it a variable, and a configuration — which overrides variables,
not dimensions ([configurations](../configurations/README.md)) — cannot
reach it. A dimension an expression drives cannot be made driven with the
expression kept (the loader, `add_constraint` and the GUI toggle all refuse
it), so an override never lands on a driven dimension. Drawings never read
sketch dimensions; their dimensions are measured from the projected view
and are all driven anyway ([drawings](../drawings/README.md)).

#### Refusals

A constraint the solver cannot represent — a radius on an ellipse, a
tangent between a circle and a spline whose end is not on it, a ref to a point an entity does not
have — is never added to nothing. `Solver::Load` records each one with the
reason and what its kind takes (`UnsupportedConstraints()`); the dispatch IS
the validator, so what is refused and what is solved cannot drift apart.
`add_constraint(s)` refuses with that text and leaves the sketch as it was;
the GUI's constraint commands show it ("Not added: …") and add nothing; a
sketch LOADED with one (hand-written JSON, an older build) carries a
regeneration warning naming the constraint, because it solves as if absent
while the sketch looks constrained.

**A constraint that constrains nothing is refused.** Every add goes through
`sketch::JudgeAddition(before, after)` (`SketchSolver.h`): one solve of
each, and the addition is accepted when the solve after it succeeds (unless
the one before already failed), no constraint is conflicting or redundant
after that was not before, and — when anything new drives — the DOF is
strictly lower. So a sketch that is already over-constrained still takes a
constraint that touches none of its broken ones, and adding only driven
dimensions need not lower the DOF. A refusal names what the addition runs
into: for a contradiction, the conflicting group PlaneGCS names; for a
repeat, which PlaneGCS names on one side only (usually the new constraint),
every driving constraint without which it would constrain, found by solving
once with each left out (only on a refusal, and not past 200 constraints):
`the sketch already fixes that (constraint 5)`, `that contradicts what the
sketch already fixes (constraints 0, 1, 6)`. Indices are into
`constraints`. One addition takes the place of what it repeats instead of
being refused: a Midpoint replaces a PointOnLine of the same point on the
same line (`sketch::SubsumedBy`; a circle whose centre was snapped onto a
line can then go to the line's middle), and a Coincident of a point with a
curve's end replaces a PointOnLine of that point on that curve (a
[Split](#split)'s joint at a T, or a point slid along a line and then
joined to its end); `add_constraint` answers the count as `replaced`. `add_constraint(s)` refuses with it ("not added: …", adding
"pass driven: true (and no value) to add it as a reference dimension" for a
dimension kind) and leaves the sketch as it was; `add_constraints` judges
the whole list in one solve and, on a refusal, steps through it to name the
first refused spec's index (`constraints[1]: …`). The GUI's relation
commands and a dimension typed right after drawing say "Not added: …" and
add nothing; the Dimension tool adds the dimension driven instead
([GUI](#gui)); inference (`ApplyInferred`) drops it silently, as it always
did. A sketch already saved with redundant constraints loads and solves as
before, painted red; nothing converts it.

A dimension VALUE the sketch cannot take is refused too, in the same words
on every path ([Solving](#solving) says how it is found):
`radius (constraint 4) = 49 cannot be met`, `distance (constraint 7) = 51
would mirror the triangle of constraints 5, 6, 7`, `radius (constraint 4) =
5000 would turn arc 3 inside out` (arc 3 is the entity id). The GUI's
inline editor shows it as "Not changed: …" and keeps the old value,
expression and geometry with no undo record; `modify_feature` throws it and
leaves the document unchanged; a regeneration (`set_variable` on a variable
a dimension reads) keeps the previous geometry and carries it as the
sketch's warning, "…, keeping the previous geometry", in the `regen` of the
call that caused it.

### Ellipses and splines

An ellipse is PlaneGCS's own `GCS::Ellipse`: centre, `focus1` (at
`√(a² − b²)` from the centre along `rotation`) and the minor radius b —
exactly its five degrees of freedom, so nothing holds it together. Its
**axis ends** (`which` 3/4 major, 5/6 minor) are solver points tied to it by
`addConstraintInternalAlignmentPoint2Ellipse` (tag 0, definitional): two
unknowns and two equations each, so the DOF stays 5, and radii and
orientation become ordinary point constraints:

- a radius is a `distance` from the centre (0) to an axis end (3 or 5) —
  `radius` on an ellipse is refused, since picking one of its two radii for
  the caller would be a substitute;
- Horizontal/Vertical on an ellipse levels its major axis;
- an axis end can be made coincident, fixed, dimensioned or dragged.

The focus is an unknown like any point, so the smallest step in the
unknowns is NOT the smallest change in the shape: a coincident that moved
the centre left the focus behind and reshaped the ellipse (1.5 × 0.5 came
out 0.85 × 0.68, turned 100°), and levelling one shrank it. So each ellipse
carries **soft holds** on its focal distance, minor radius and turn (and an
elliptical arc on its two end parameters): constraints with a negative tag,
which PlaneGCS solves as a second priority — minimised within what the real
constraints allow, never counted in the DOF or the diagnosis. Their
minimisation stops near 1e-9, so `Solver::Load` first solves with the holds
HARD (tag 0, in a throwaway system): when the constraints can be met by
moving ellipses whole, that answer keeps their shape exactly, and the real
system starts already solved. Dragging the centre therefore translates an
ellipse; dragging an axis end resizes and turns it.

The write-back is `rMajor = √(|F−C|² + b²)`, `rotation = atan2(F − C)`
(kept within half a turn of the stored one). When the focus offset (to
1e-12 of the size) and b come back unmoved, the stored `rMajor`/`rotation`
are kept bit for bit: re-deriving them through the focus rounds by an ulp,
and a sketch re-solved on every regeneration would walk. An ellipse is
`rMajor >= rMinor > 0` (refused on load otherwise; `EllipseFromClicks`
swaps the axes and turns a quarter when the third click is the longer); a
**circle-shaped** one (rMajor = rMinor) has no focus direction, so it stays
rigid — its centre free, every other point riding it.

That last bit has to be the same wherever the sketch solves, because a
project's parts load on worker threads and the chain hash reads it.
FreeCAD's PlaneGCS ordered a subsystem's unknowns, and the two-priority
solve's, by their **addresses**, and which of the solver's parameter blocks
sits lower is the heap's choice — a worker's arena chose differently from
the main one, so a held ellipse solved to a different ulp about one load in
five. The vendored copy keeps the declared order (`SubSystem::initialize`,
`System::solve(subsysA, subsysB)`); `[parallel]` in
`tests/test_sketch_curves.cpp` solves with the heap's small blocks handed
out in shuffled orders, and on eight threads at once, and requires the same
bits.

An **elliptical arc** is a `GCS::ArcOfEllipse` with real start/end points
(1/2) and its end parameters as unknowns. PlaneGCS measures the parameter
from the major axis, as the model stores `startParam`/`endParam`, so they
write back directly, renormalized CCW like an `Arc`'s. DOF 7.

A **spline** is a `GCS::BSpline` over its pole points, with its knots
(`SplineKnots`, as distinct values and multiplicities) and unit weights,
both fixed. A
clamped spline's ends ARE poles 0 and n−1, so they need no points of their
own. A spline whose first and last poles are equal is closed, and a
definitional coincident keeps it closed (skipped when both are held — say
expression-driven — since it would have no unknown). Point-on-spline adds
one unknown, the point's curve parameter, seeded at the nearest point. DOF
2 per pole (2 fewer when closed).

#### Representation

`BSpline::knots` is the full knot vector: poles + degree + 1 values,
non-decreasing, clamped (the first and last degree + 1 equal) and no
interior value more than the degree times, the degree being the EFFECTIVE
one (`BSplineDegree`, poles − 1 for a short spline). EMPTY means
clamped-uniform — p+1 zeros, 1 … n−p−1, p+1 copies of n−p, exactly what OCC
builds for the same poles — which is every spline drawn, and every spline
in a file older than the field. The writer omits `knots` when they are
clamped-uniform, so those files write byte for byte as they did, and the
reader clears a clamped-uniform vector spelled out. Anything else is refused
by name on load (`SplineKnotsRefusal`): a wrong count, a decrease, an
unclamped end, an interior knot past the degree, a non-number, a vector
spanning nothing.

Two accessors are the only readers: `SplineKnots(s)` (the stored or the
implied vector) and `SplineDomain(s)` (its first and last value; `[0, n−p]`
uniform). Evaluation, the hodographs, the nearest parameter, sampling (per
non-empty span; a uniform spline samples to the same bits as before),
Split's and Crossings' parametrisation, Fillet's walk and trim, the
solver's `GCS::BSpline` and `EndCurvatureFactor`, the profile's OCC curve
(`MakeBSplineCurve`) and the section fit all go through them;
`tests/test_conventions.cpp` fails on `ClampedUniformKnots(` or
`- BSplineDegree(` anywhere else. A profile loop or path wire that runs a
spline backwards calls `ReverseSpline`, which mirrors the knots with the
poles — reversing the poles alone of a non-uniform spline is a different
curve. The derived-sketch snapshot key hashes the knots, so a copy is behind
when only they changed. `tests/test_spline_knots.cpp` checks degrees 1–3,
uniform and not, open and closed, against `Geom2d_BSplineCurve` on the same
knots to 1e-9, forwards and reversed, and a polyline's full-multiplicity
corners (and a cubic's knot of multiplicity 3) through extrude and mass
properties. Golden `v232-spline-knots`.

#### A spline cut exactly

Split and Fillet cut a spline where it is crossed or where a fillet touches
it (`sketch::CutSpline`, `core/sketch/SketchSpline.{h,cpp}`). Knot insertion
(Boehm, `sketch::InsertKnot`, which the DXF reader's `SplineToSketch` uses
too) changes no point of the curve: the cut u is raised to multiplicity p
(fewer when it is already a knot; a cut within 1e-9 of a span of one is
snapped onto it) and the poles are divided there (`sketch::SliceSpline`).
That gives TWO splines, each on the parent's knots on its side, not
renormalised ([Representation](#representation); a piece whose knots come
out clamped-uniform stores none), so the two read the curve in one
parameter and together ARE it (`tests/test_spline_smooth.cpp` evaluates
them against `Geom2d_BSplineCurve` on the parent's knots, 1e-9). The longer
piece keeps the id.

The pieces are joined Coincident, and as smooth as the curve was there:
Coincident + [Smooth](#smooth) where the spline with the cut's knot
inserted once is C2 (a cubic mid-span or at a single knot; a quadratic's,
C1); Coincident + Tangent at a cubic's double knot, and mid-span at degree
1, where the pieces are collinear; Coincident alone at a knot of full
multiplicity (a polyline's corner) and at a closed spline's seam (one cut
makes the two pieces of a closed spline; the seam is its other). So a cubic
cut once has exactly the freedom of the uncut spline with one knot
inserted: 2 degrees of freedom more than before the cut (it was 8, with
four pieces joined G2), and dragging a pole moves the two pieces as that
one spline would move.

Only the degree − 1 poles of the cut's own span are replaced (two, for a
cubic). A pole the insertion leaves in place keeps its constraints and its
expressions (`p4x`), re-indexed onto its piece (each `SplinePiece` names the
original pole of each of its poles); a constraint on an end follows the end
to its piece, and a point on the spline goes to the piece it lies on. A
constraint on a replaced pole is dropped, and the edit names each one, in
the prompt pill as the sketch shows it -- a dimension by its kind and value,
the pole counted from one: "distance 2.24 mm on the spline's 3rd pole",
"fixed on the spline's 5th pole", "the expression on the spline's 4th
pole's x" (`sketch::DescribeCutDrop`, in the document's units) -- and in the
RPC's `dropped` by its ids as well: `{spline, constraint, kind, where,
poles, text}`, `constraint` its index before the cut and `poles` 0-based,
`text` the same sentence in mm.

So **a dimension stays on the thing it measured if that thing still
exists**: one on an end, on a pole away from the cut, or on a point placed
on the spline survives the cut with its value, and the joint is a point
like any other end, so a distance, an X/Y or a coincident takes it -- a
distance to the joint drives where the joint lies. Only one on a pole of
the cut's own span goes. What a cut would drop is decided before anything
moves (`PlanSplineCut`, `SketchFeature.cpp`), and `SplitDropsAt` runs that
same decision as a dry run, which is how the Split tool names a drop before
the click ([Split](#split)). A spline's length and its radius at a point
are not dimensions yet; the Dimension tool refuses a spline's body
([GUI](#gui)). Tests: `tests/test_sketch_split_curves.cpp` ("A dimension
survives a spline's cut wherever…").

#### Smooth

Smooth [`smooth`] (`ConstraintKind::SplineJoint`, badge `C2`, `C1` at degree
2) joins the meeting ENDS of two splines of one degree that a Coincident
joins — its refs are those two ends, `[[a, last pole], [b, 0]]` for a cut's
pieces: the first and, from degree 3, second derivatives agree there, each
read in its own spline's parameter. On pieces that keep their parent's
knots that is exactly C2 (C1) continuity of the parent, so Coincident +
Smooth leave them the one curve with the cut's knot inserted. A clamped
spline's derivatives at an end are fixed combinations of its three end
poles and the knot spacing there (`EndDerivativeWeights`), so each
coordinate of each derivative is one LINEAR equation —
`ConstraintSplineJoint`, a `GCS::Constraint` of our own beside
`ConstraintEndCurvature`: four for a cubic, two for a quadratic. Deleting
the badge frees the joint, as deleting any constraint does (the pieces then
part when a pole beside it is dragged); Tangent or Curvature can be put
there instead. It is refused, naming why, for anything but two splines, two
splines of different degrees (use curvature), a degree-1 spline (a polyline
has no derivative to carry; use tangent), a ref that is not an end, and two
ends no Coincident joins. It has no toolbar command: Split makes it, and
`add_constraint` takes it. At degree 4 and above it still holds two
derivatives, so the pieces have more freedom than the uncut curve had.

In the GUI the axis ends are dots and pick points (inference snaps to them
too), so dragging one resizes and turns the ellipse. Dragging an ellipse or
elliptical arc by its BODY drags its centre (the holds carry the rest);
dragging a spline by its body moves every pole by the cursor's delta — it
translates rather than reshaping around one pulled pole. The Dimension tool on an ellipse's body places its major radius
(centre → major end); the minor radius is the centre and a minor end. Tests:
`tests/test_sketch_curves.cpp` `[ellipse]` `[spline]`, golden
`v155-ellipse-axis-ends`.

### Derived ops (linked generative geometry)

`SketchFeature::derived` holds `DerivedOp`s that regenerate their outputs
from their sources. `instances` maps each `(sourceId, k)` to the id of the
generated entity, and `RegenerateDerived` **reuses that entity in place**
rather than recreating it, so ids — and constraints and downstream face names
that reference them — survive every replay; growing a count adds entities,
shrinking deletes the surplus. Kinds:

| kind | JSON | parameters |
|---|---|---|
| `LinearPattern` | `linear_pattern` | `vec` step, `count`; optional second direction `vec2`, `count2` (row-major grid) |
| `CircularPattern` | `circular_pattern` | `vec` centre, `scalar` **per-step** angle (radians), `count`; optional `centerEntity`/`centerWhich` to track an entity point |
| `Mirror` | `mirror` | `axisEntity` (a line or `kAxisX`/`kAxisY`), resolved fresh each replay |
| `LinkedCopy` | `linked_copy` | `vec` paste offset, `sourceSketchId` (0 = same sketch) |

`count` includes the seed. A vanished source prunes its instances (for a
same-sketch op); an unresolvable mirror axis prunes all of them. The replay
runs after every edit commit, and after `Execute` re-solves an
expression-driven sketch.

Baked (unlinked) mirrors and patterns leave no op — just plain entities.
Fillet and offset always bake.

#### Patterns that are expressions

A linked op's numbers may be expressions of the part's variables
([variables](../variables/README.md#numbers-that-are-expressions)): a
pattern's `count` and `count2` (`ExprInt`: a fractional result is the
sketch's error, never rounded, and so is a count below 1), each coordinate
of `vec` and `vec2`, and a circular pattern's step angle, whose text is in
DEGREES while `scalar` stays radians. They are written as `count_expr`,
`count2_expr`, `vec_expr` / `vec2_expr` (`[u, v]` texts) and
`scalar_expr` on the op (format v222), visited by
`SketchFeature::VisitExprs` at `derived_ops/<i>/...`, and a variable change
re-runs `RegenerateDerived` after the solve. The `pattern` RPC takes
`count_expr`, `step_expr`, `center_expr` and `angle_deg_expr` (with
`link: true`, the default); the pattern's tool window edits each field
keeping its text (`EditPatternOp`). The Pattern TOOL that makes one keeps
what is typed the same way: its count, rows, steps, centre and angle are
bound fields, and a linked pattern it applies is bound to their texts
(`ApplyPattern`). An unlinked one is copies, with no op to keep a text on;
a centre picked on a point tracks the point, not a text.

An arc's `start_angle_deg` and `end_angle_deg` are entity expression
fields too ([Entities](#entities)), in degrees over angles stored in
radians, held fixed by the solver like a driven radius.

### Linked copies

`Ctrl+C` in a sketch copies the selection; `Ctrl+V` pastes plain copies with
fresh ids; `Ctrl+Shift+V` pastes **linked** copies — a `LinkedCopy` op whose
outputs re-sync from the source until the link is broken.

- The sync **rewrites geometry at regeneration**; it is not a constraint.
  PlaneGCS solves one sketch at a time, so constraints cannot span sketches.
- Outputs are **solver-fixed**: their parameters are held out of the unknowns
  (`Solver::Load`), so the target sketch's constraints may reference them but
  never move them — the sync owns their position. They draw violet.
- A same-sketch source replays in `RegenerateDerived`. A cross-sketch source
  must be **earlier in the history** (so regeneration stays one forward pass)
  and replays in `Execute` (`ReplayLinkedCopyFrom`), after the source has
  executed. A vanished source sketch or source entity **fails the sketch's
  regeneration** with a break-link hint; it never desyncs silently.
- `BreakLink(opIndex)` removes the op and keeps its outputs as ordinary
  geometry with ids intact, so profile regions and constraints on them survive.
- **From another part** the clipboard names the source's part as well as its
  sketch (feature ids are per-part counters), and a linked paste makes -- or
  reuses, when one already copies that sketch before this one -- a
  [Derived copy of the source sketch](../modeling/derived.md#sketches),
  inserted before the sketch being edited, and projects the pasted entities
  from it. They follow the other part as its copy keeps up, at the
  [gates](../modeling/derived.md#copies-that-keep-up). One undo step.
- Paste-linked falls back to a plain paste, with a message saying why, when
  a same-part source is not earlier in the history or has lost one of the
  copied entities, or the other part cannot be copied (a cycle, a sketch
  that failed there).

The same solver-fixed mechanism holds **expression-driven coordinates**
(`entityExprs`, see [../variables/README.md](../variables/README.md)) and
**external geometry** (below) in place: the parameter table or the source
body owns them, not the solver.

### External (projected) geometry

`AddExternalGeometry(ElementRef, Face|Edge)` references a face or edge of a
body earlier in the history. `Execute` re-projects it onto the plane every
regeneration (`ProjectElement`) as solver-fixed construction entities with
stable ids (`ExternalGeom::genIds`), so geometry constrained to it follows the
source. A reference that no longer resolves fails the sketch. Planar curves
parallel to the sketch keep their type; anything else is sampled into a spline.

A projected **curved face** also gives its outline as the sketch sees it
(`sketch::FaceSilhouette`, `src/core/sketch/SketchSilhouette.cpp`), after
its edges: the side of a round part has no edge down its length, and it is
what a sketch beside the part is drawn against. The outline is taken where
it is a curve of the surface itself, so it is exact:

| face | seen | outline |
|---|---|---|
| cylinder, cone | from any direction but end on | its two straight sides (lines) |
| sphere | from any direction | a circle |
| torus, any surface of revolution | square to its axis | the profile it was turned from, on both sides (a fillet's round is an arc) |
| torus | along its axis | its inner and outer circles |

Each is cut to the face, so a half cylinder gives the one side it has, and
a curve that runs along an edge of the face (a full cylinder's seam, seen
from where the seam is a side) is left out, that edge being drawn already.
Nothing is added for a plane, nor for a torus or a revolved surface seen at
an angle or a free-form surface, whose outline is no curve of the surface:
there, with the sketch plane through the part,
[a section into the sketch](#a-section-into-a-sketch) draws the cut. The
outline's entities come after the edges' in `genIds`, so the edges keep
their ids when the outline's count changes (`tests/test_silhouette.cpp`).

An entity of another part's sketch, copied by a Derived (an Edge named
`<derived id>/<sketch id>/<entity id>`), is projected as it is drawn there
(`sketch::ProjectEntity`): exact on a parallel plane, keeping its
construction flag -- so it can be a profile -- solver-fixed and drawn violet
([derived](../modeling/derived.md#sketches)). A sketch whose `plane_ref` is
such a Derived stands on the copied sketch's plane (`plane_ref_sketch` names
which).

#### Projecting an imported part

An Import names its faces and edges by their place in the file
(`1/b1/face145;U1`), and a changed file read again renumbers them: the name
then lands on whatever the new file put there. So a projection of an
imported file's own element -- seed an `Import`, positional, no Derived
prefix and no step after it that a feature made or moved it -- keeps a
**fingerprint** (`sketch::ElementPrint`, `src/core/sketch/ExternalPrint.h`):
its shape (`line`/`circle`/`arc`/`other` for an edge, the surface kind for a
face), its length or area, and its centre of mass (a circle's is its centre,
wherever the file put the seam). It is taken the first time the sketch
projects the element and saved with the reference (`fingerprint` {element,
shape, length_mm | area_mm2, centroid_mm}). Every regeneration checks the
element under the name against it, to 1e-6 relative on the size and 1e-6 of
the body's diagonal on the centre, as the direct edits do
([direct edit](../modeling/README.md#direct-edit), rule 5):

- it matches: projected as always;
- it does not, or the name is gone: the import's bodies are searched for the
  element of that kind, itself the file's own, that matches. Exactly one is
  the same element renumbered, and the reference follows it (its name is
  rewritten);
- none, or several: the sketch fails, every lost reference named in one
  error -- "projected edge `1/b1/face145;U1` (a circle 7.854 mm long at
  (5.05, -3.7, 18.7)) and … are no longer in the imported file; re-pick
  them". Never the element that now holds the index.

A hole the new file MOVED is a lost reference: nothing in a file says which
of four moved holes was which, so the sketch asks for the pick again rather
than guessing. An element an upstream feature modified (`…;M7`) is not
fingerprinted, since that feature's parameters move it on purpose. The print
carries the name it was taken for, so a reference re-picked with the old
print still attached is printed afresh rather than sent looking for the old
element; such a stale print is not saved, and a file whose fingerprint names
another element than its reference is refused on load as damage.

### A section into a sketch

The B-Rep route to a part shaped to a scanned object: a stand, an
outline-shaped pocket, a rim that follows a profile. A 2.5-D part drawn from
the object's outline stays fully parametric, which a
[Cradle](../modeling/README.md#cradle) does not.

`AddSectionGeometry(bodies, toleranceMm, fit)` (RPC `project_section`; the
Section tool's **To sketch**, with the fit and, for pieces, the detail
beside it) adds an `ExternalGeom` of kind `Section`:
where the sketch's own plane cuts the bodies before it. It is not an
element and keeps no index into anything: every regeneration cuts the
bodies again and refits the cut (`RegenerateSection` in
`src/core/features/SketchFeature.cpp`), so a re-scan, an
[align](../interchange/README.md#placing-an-import) or an upstream edit draws
the new cut. What it draws is solver-fixed construction geometry with
stable ids, as any projection's is.

- **The cut** (`sketch::CutBodies`): a mesh body by `mesh::Slice`, its
  chains exact; a B-Rep body by a non-destructive `BRepAlgoAPI_Section`
  against a face of the plane, its edges chained into wires
  (`ShapeAnalysis_FreeBounds`) and sampled by `cad::SampleCurve` to a
  twentieth of the tolerance. Reference (ghost) bodies are not cut. An open
  scan's cut is drawn as the open chains it is.
- **The bodies**: `bodies` names them by creating-feature id (names or ids
  over the RPC); none means every body before the sketch.
- **The tolerance** is `tolerance_mm`, or 1/1000 of the cut bodies'
  bounding diagonal (`sketch::kSectionToleranceShare`): 0.1 mm on a 100 mm
  scan.
- **The fit** (`sketch::FitSection`), each within the tolerance:
  - `polyline`: Douglas-Peucker, one line per kept span;
  - `arcs` (the default): from each point the longest line or three-point
    arc that keeps every point, and every segment between them, within the
    tolerance, greedily; a round outline is a few arcs where a polyline is
    a hundred lines;
  - `spline`: the sketch's own cubic B-splines (clamped, uniform knots),
    least squares with the ends pinned and as many poles as the tolerance
    needs; a chain past a sketch spline's 255 poles is split into pieces
    that meet, and a closed chain is always two (as a lone closed spline
    is built: [profiles](#profiles)).
  - `pieces`: the lines and arcs the cut is made of, found from the
    chain's own scatter, each with its own fit and uncertainty
    ([the pieces fit](#the-pieces-fit)); the tolerance is only the noise
    floor of an exact cut.
- **The deviation** (`ExternalGeom::deviationMm`, `deviation_mm` in the
  reply): the largest distance from a point of the true cut to what was
  drawn (for a spline, both ways). The fit holds it within the tolerance;
  the reply says what it came to.
- **Refused or failed, named**: a plane that cuts none of the bodies, a
  body that is not before the sketch, a sketch with no body before it.
  Over the RPC the section is then rolled back and the call changes
  nothing; on a regeneration (the bodies moved away) it is the sketch's
  error. An unknown `fit` and a tolerance not above 0 are refused, here
  and on load.
- **The clearance** is the sketch's `offset`: `OffsetChain` reads a
  construction chain as drawn and makes real, non-construction geometry
  of it, so the offset outline is the profile to extrude. An offset of a
  spline outline comes back from OpenCASCADE as offset curves, fitted back
  into sketch splines at 1e-5 of the loop's size; an edge that cannot be
  turned back into sketch geometry fails the offset rather than leave a
  gap. The offset bakes, as every offset does: it does not follow a
  re-scan, the section under it does.

Saved as `{kind: "section", fit, bodies?, tolerance_mm?, gen_ids,
detail?}` in the sketch's `external` (format v214; `detail`, the pieces
fit's, v234); `bodies` and `tolerance_mm` are written only when given,
`detail` only for `pieces` (a detail on another fit, or outside 0 to 1, is
refused).

#### The pieces fit

The greedy `arcs` fit puts a break wherever the tolerance ran out: a corner
round is swallowed by the line before it, and a wall that wanders by more
than a round does is cut into several lines. `pieces`
(`sketch::FitPieces`, `src/core/sketch/SectionPieces.{h,cpp}`) asks of
each run of points whether one line or one arc *explains* it, against the
chain's own noise. Every number below is a member of
`sketch::PieceThresholds`, and nowhere else.

- **Evened first.** A step more than four times the chain's median step
  is filled in at the median: an exact B-Rep cut's straight edge is its two
  ends, and a fit weighs points, so it would count for two against a
  round's dozens. The pieces' spans are reported in the chain's own
  indices.
- **The noise** is measured twice. First each point's miss from a
  quadratic through it and its seven neighbours each side (scaled by its
  leverage), the median read as a sigma, never under a tenth of the
  section's tolerance (an exact cut's floor). Noise a scan's cut shares
  between neighbours (it is interpolated between mesh vertices) hides from
  those quadratics, so once the pieces are found the sigma is taken again,
  as the median of each piece's own robust scatter, with the residuals'
  lag-one correlation pooled over them -- and if either moved, the pieces
  are found again. Every allowance and uncertainty that sums neighbours
  counts the correlation.
- **Corners first**: Douglas-Peucker at three sigmas. It over-splits on
  purpose; nothing it keeps is final.
- **Merged best first**: of every two neighbouring runs, the pair whose
  merged run is explained with the smallest residual (against its
  allowance) is merged, a line tried before an arc, until no pair is
  explained. *Explains* is three tests: the residuals' rms within sigma ×
  (1 + 0.6 s); no six consecutive residuals missing on average by more
  than s × a six-point mean's own sigma × (1.5 + √(2 ln windows)), so a
  long run cannot average a fillet away and the allowance grows only as
  the largest chance mean does; and the heading of the line through the
  eight points at each end within 4 s of that line's own angle sigma of
  the piece's tangent there, which is what stops a line running on into a
  tangent round. An arc needs five points (three lie on a circle whatever
  they are).
- **Walls wander, rounds do not**: a line's rms and stretch allowances
  grow to three times an arc's over its first thirty points (a short line
  wanders nowhere). A 0.05 mm wave on a 60 mm wall is one line.
- **Leftovers and breaks**: a piece of fewer than five points and no
  longer than thirty sigmas goes to the neighbour it merges with best.
  Each break then slides to the point of the chain nearest where its two
  pieces meet -- where they cross, the middle of a tangent meeting's two
  crossings, or where they come closest -- and the pieces are refitted,
  three passes at most; the runs are then merged again from the pieces as
  they are.
- **The kind**: each piece is a line unless an arc is better by an F test
  at 0.01 over it and its neighbours, the arc's residuals' correlation
  discounting it, and the arc bows from its chord by more than a line of
  its length may wander; an arc is turned back into a line otherwise. Each
  kind is judged with the piece's own breaks moved first to where its
  neighbours meet it and, for a short piece, to the least squares within
  its own length: a round's tangent ends are taken by the walls until the
  round is an arc. A changed kind merges the runs once more.
- **`detail`** (0 to 1, default 0.5) sets s = 2^(1 − 2 detail): 2 at 0
  (fewer, longer pieces), 1/2 at 1.

The drawn entities meet: a piece ends where its neighbour starts (the
meeting point put onto each), and a closed chain explained by one arc is a
circle. Each piece keeps (`ExternalGeom::pieces`, not saved) its span of
the chain, its points' residual sigma and worst stretch, and the
uncertainty of its own parameters from the fit's normal equations -- a
line's angle and its offset at its middle, an arc's centre and radius --
widened by its residuals' correlation ((1 + ρ) / (1 − ρ)). The reply lists
them (`pieces`). An arc's own uncertainty is that of its parameters given
its points; it leaves out where its ends are, which for a small round
decides much of it. So an arc beside a line is refitted **held tangent**
to it (`sketch::FitTangentRound`): the circle and each line as one curve, a
point counting for the circle within the round's sweep and for the line
beyond it, over the round's points and the line's nearest thirty (or the
round's count), solved by Levenberg-Marquardt. Each side is held only where
holding it costs fewer than 2.576 sigmas against the round and line fitted
free over the same points (a keyhole's head meets its stem sharp and is not
held). The arc's centre, radius and sigmas are then the held fit's, and the
reply says at how many ends (`held_tangent`).

Measured by `tests/test_section_pieces.cpp` on outlines generated from
known lines and arcs, tilted and sampled about every 0.2 mm (each step
jittered by a third) with 0.03 mm of noise along the normal, independent
or shared by three neighbours:

- a rounded rectangle (r 5), a slot (r 6), a keyhole and a D come back as
  their own count of lines and arcs, each break within a point spacing of
  the generator's tangent point (the meeting of the fitted pieces places it
  far better than the noise does), each radius and centre within three of
  its own sigmas; over 150 draws of each the count is the generator's in
  all but one of 600, and the true radius, centre and line angle lie within
  two sigmas 94-95 %, 95 % and 96-98 % of the time (a Gaussian's 95.4 %;
  the test prints the rates);
- 1 mm rounds on a 60 x 40 rectangle are found sampled every 0.1 mm with
  0.01 mm of noise (the count right in 149 of 150 draws), each radius
  within a tenth of a millimetre, and the true radius within two of its
  (held) sigmas 93-95 % of the time, the centre 93-94 % (from the round's
  own points alone, 81 % and 68 %: a few points decide where such a round
  touches the walls). With 0.03 mm of noise the walls take a 1 mm round's tangent ends and two draws
  in five read it as a chamfer; with 0.02 mm, one in twelve;
- a 0.05 mm wave (wavelength 25 mm) on a 60 mm wall is one line;
- a B-Rep slot's exact cut comes back as its two lines and two arcs
  (`test_section_trace.cpp`).
- **Cost**: about 0.1 s of CPU for a 40,000-point cut (a 600 × 400 rounded
  rectangle every 0.05 mm), against 0.005 s for the greedy `arcs`; the test
  holds it under 1 s. Sampled every 0.02 mm with 0.02 mm of noise -- closer
  than the noise is deep -- a round's tangent stretch can come back as a
  line of its own.

### Tracing a section

The section is solver-fixed construction: right for an outline to follow,
not for a part to be drawn on. `trace_section {sketch_id, section,
detail?}` (and **Trace** in the Section tool) draws the pieces fit of the
section's current cut as **real** lines and arcs over it
(`sketch::TraceSection`, `src/core/sketch/SectionTrace.{h,cpp}`):
non-construction, free in the solve, coincident where consecutive pieces
meet (round a closed chain too), and solved once. The section stays as it
is underneath. A traced entity is ordinary geometry -- Split, Trim, Fillet
and the dimension tools take it, a drag moves it -- and the sketch records
where it came from, `traced {entity, section, chain, from, to}` (v234):
the section's index in `external`, the chain, and the span of the chain's
points as cut when it was traced. Nothing more: the record does not move
the entity. It is dropped with its entity, and with its section (whose
later records follow their index down).

The section still follows a re-scan; the traced geometry is the designer's
drawing and does not. `section_fit {sketch_id}` says how far the current
cut stands from each traced entity: each point of the cut counts for the
traced entity nearest it whose span its foot falls in, on the chain nearest
that entity, and per entity the reply gives `sigma_mm`, `mean_mm` (signed),
`stretch_mm` and `stretch_at` (the worst six-point mean miss, and where),
the chain's `noise_mm`, and `on_cut`: whether the pieces fit's own three
tests still pass. A piece a re-scan moved off the object reads
`on_cut: false` with the stretch where it left.

Refused, changing nothing: a sketch with no section, a `section` that is
not one of its sections (naming those that are), a detail outside 0 to 1,
a section whose cut is empty. `section_fit` on a sketch with sections and
nothing traced lists nothing.

### Relations the scan supports

A traced slot's sides come out 0.2° from parallel, its ends 0.03 mm from
equal, a boss 11.97 mm across: whether "parallel" and "12" are inside the
scan's noise is the scan's to say. `sketch_candidates {sketch_id,
max_sigmas?}` (`sketch::FindCandidates`,
`src/core/sketch/SketchCandidates.{h,cpp}`) lists what the traced geometry
nearly is, each row with the evidence for it.

- **Measured on the cut, not the drawing.** Each traced entity is refitted
  on the current cut, over the points `section_fit` gives it
  (`sketch::TracedSpans`); an arc beside traced lines is held tangent to
  them where that holds ([the pieces fit](#the-pieces-fit)), so a small
  round's radius carries where it touches.
- **Relations**: horizontal and vertical (a line square to the sketch's
  axes), parallel and perpendicular (any two lines), collinear (two lines
  that do not meet), `on_axis` (collinear with the X or Y axis),
  `equal_length`, `equal_radius`, concentric, `at_origin` (a round's
  centre), tangent (where a line and an arc, or two arcs, meet) and
  symmetric (two rounds of a size, their centres mirrored about an axis).
  Parallel and perpendicular are not listed between two lines both offered
  level or upright within three sigmas: those rows say it. Datum planes'
  traces are not offered yet.
- **Sizes**: a line's length (both its ends joined), the distance between
  two parallel lines and between two rounds' centres, an arc's radius, a
  whole circle's diameter, and an angle between two lines that is not
  square or straight, each near a round figure. The steps are one table,
  `sketch::StepsFor`: 0.5 mm below 10 mm and 1 mm above, radii to 0.5 mm,
  angles to 5°; an inch document in 32nds below an inch and 16ths above,
  radii to 32nds.
- **Neighbours only** for equal, tangent, a distance and an angle: pieces
  that meet (a Coincident joins their ends), are one piece apart along the
  trace, or face each other -- the first traced piece a normal from one's
  middle reaches is the other (a slot's sides; a rounded rectangle's
  opposite corners). Between distant pieces those hold by chance: two 3 mm
  rounds at opposite ends of a bar are not offered equal.
- **The evidence**: `off_mm` or `off_deg`, how far the fit is from the
  relation or the round figure, `sigma_mm`/`sigma_deg`, the fit's own
  uncertainty of that (a line's angle and offset sigmas, an arc's radius
  and centre sigmas, a length from where its neighbours place its ends),
  and `sigmas`, their ratio. Tangent is judged differently: its `sigmas` is
  what holding it costs, the square root of the chi-square of the
  tangent-held fit against the free one (FitTangentRound), since the angle
  at a small round's end is what its own fit knows least. A size carries
  `measured_mm`/`_deg` and `nominal_mm`/`_deg`.
- Nothing past `max_sigmas` (default 3: a true relation missed about once
  in 370), fewest sigmas first, each with a `key` (`parallel:12,14`). A
  relation the sketch already holds is not listed.

What a scan supports is not what a designer meant: 0.2° off parallel is
offered on a 12 mm slot sampled every 0.2 mm with 0.05 mm of noise (about
one sigma there), but on a 40 mm side the same noise resolves 0.2° at
eight sigmas, and it is not -- the scan says the sides are not parallel.
Likewise an 11.97 mm boss is offered 12 only where the diameter is known
to a few hundredths (0.1 mm of noise every 0.5 mm); every 0.2 mm at
0.05 mm it is known to 0.007 mm and 11.97 is not 12. The designer can
raise the limit, and accepting then says what holding it costs.

#### Accepting them

`accept_candidates {sketch_id, max_sigmas?, max_move_mm?, only?}`
(`sketch::AcceptCandidates`) adds the rows as ordinary constraints and
driving dimensions at their nominal: **relations first, then sizes**, each
fewest sigmas first, solving after each. A size taken before the relations
that shape its piece fixes it where they no longer fit (a slot's width
before its ends are tangent made their equal radius a contradiction).

- One the solver reads as repeating or contradicting what is there
  (`sketch::JudgeAddition`) is taken back, its `reason` the solver's: on a
  slot, the fourth tangent once equal radius and three tangents hold.
- One that moves a traced piece further than `max_move_mm` from where it
  stood is taken back, naming the piece and the move. The move is measured
  on the curve, at the piece's own points: the largest change in their
  distance to it, from before the first row was added -- noise-free, and
  not at an arc's centre. The default limit is three times that piece's
  own residual sigma.
- `only` names the keys to try; a key no candidate has within
  `max_sigmas` refuses the call, listing those that are.
- The reply lists `accepted` and `left` (each a candidate row with
  `move_mm`, and `reason` for a left one) and `section_fit` after: what
  holding the relations cost, per piece. One undo step.

PlaneGCS has no data term, so the points do not pull on the solve: the
order, the move limit and the fit report afterwards are what keep the
sketch on the scan. A dimension accepted at its nominal is a driving
dimension the designer can change.

Measured by `tests/test_sketch_candidates.cpp` on outlines generated from
known lines and arcs and sampled as a scan's cut is (asserted): the 12 mm
slot 0.2° off parallel offers parallel and equal radius in at least four
draws of five, one 3° off neither; two equal rounds 100 mm apart are not
offered equal, each its 3 mm radius; the 11.97 mm boss offers 12 and an
11.7 mm one nothing; accepting the slot's rows leaves it parallel, of one
radius, tangent at all four joints, every dimension at its nominal and
every piece within 1.5 times the noise of its points; forced parallel past
the evidence, a 40 mm slot 3° off is left naming a move of over 0.3 mm; a
rounded rectangle's equal rounds that repeat the others are left as such.
Through the pipeline (`test_section_trace.cpp`), a traced scan with every
row accepted, extruded, stands within 0.1 mm of the scan on over 97 % of
it.

**In the GUI**, Trace opens the sketch's **Scan relations** session (and
its toolbar button, shown only on a sketch with traced geometry, reopens
it; `sketch.scan_relations`, `ui/ScanRelations.{h,cpp}`): the rows with a
tick each, the round figure, the entities by their place along the trace
("line 3"), the off and the sigmas as a bar filled to the limit; the row
under the cursor lights its entities, and its tooltip gives the sigma.
**Apply** runs the same acceptance on the ticked rows, one undo step; what
it added and what only repeated it leave the list, and a row it took back
for any other reason is listed with why.

#### What a section costs

Measured by `tests/test_sketch_section.cpp`'s hidden "What a section into a
sketch costs" on the figure fixture, cut across its middle and upright, at
the default tolerance (0.13 mm on its 129 mm diagonal):

| triangles | the cut | lines | lines and arcs | splines | entities (lines / arcs / splines) |
|---|---|---|---|---|---|
| 10k | 0.1-0.2 ms | under 0.1 ms | 0.1 ms | 3-25 ms | 117 / 81 / 4 upright |
| 300k | 2-2.5 ms | 0.1 ms | 0.3-0.7 ms | 2-24 ms | 107 / 43 / 4 upright |
| 2M | 12-13 ms | 0.3 ms | 1-2 ms | 5-48 ms | 108 / 44 / 4 upright |

The cut is linear in the triangles; the fit grows with the points the cut
holds (6,254 upright at 2M), not with the mesh. Loading the result into the
solver, every entity held, is under a millisecond. So a section is cheap
enough to redo on every regeneration at any size a mesh body holds.

### Reference images (underlays)

A `sketch::ReferenceImage` is a raster placed on the plane to trace over. It is
**not an entity**: it has no curve and takes no part in the profile, the solve
or the regeneration hash (`Document.cpp` erases `images` before hashing, so
toggling one never rebuilds downstream features). Placement is a rigid 2D
affine: pixel `(px, py)` maps to `origin + R(rotation)·(px, py)·unitsPerPixel`.

- **PNG, JPEG or BMP, up to 16384 px a side**; anything else is refused,
  naming what is accepted (`src/common/ImageLimits.h`). A project carries its
  images, so opening someone else's decodes bytes they chose: stb_image is
  compiled with only those decoders (and HDR, for the environment map).
- **Bytes live on the document, not the feature** (`Document::SetAsset/
  GetAsset`, keyed by `asset`). Undo rebuilds features from JSON, which never
  carries the bytes, so storing them on the feature would lose them; and the
  renderer decodes each asset into one texture however many images use it.
  Only referenced assets are saved: as `assets/<name>` in a directory
  project, as base64 under a root `"assets"` map in a single-file document.
  A load refuses a document whose image names an asset the file does not
  hold, naming it ([what a load refuses](../versioning/README.md#what-a-load-refuses)).
- `widthPx`/`heightPx` are cached so sizing and calibration never need a
  decoder (headless builds have none).
- **Calibration** (`CalibrateImage(id, p1, p2, distance, alignAxis)`) rescales
  so two picked plane points are `distance` apart, holding `p1` fixed; an
  `alignAxis` of 0/1 also rotates the p1→p2 line onto the U/V axis.
- **What draws.** `UnderlayRenderer` draws textured quads **before** the
  sketch lines (depth test on, write off). `ui::SyncUnderlays`
  (`SketchOverlay.cpp`) hands it the list: while a sketch is edited, all of
  that sketch's visible images; and at any time, every image marked
  **`show_always`** (v166) on every sketch that is part of the model on
  screen — not suppressed (configurations included), not past the rollback
  bar. `hidden` still wins. A show-always underlay is how a model is checked
  against the plan it was traced from: it stays on screen once the sketch is
  closed, and it is in **quick stills** and motion videos, which hand the
  renderer the show-always images only (never the edited sketch's own, since
  a capture draws no sketch;
  [still-render.md#quick-mode](../rendering/still-render.md#quick-mode)).
  Path-traced stills show no underlays.
- The renderer owns persistent device-local textures, which is why it is
  separate from `SketchRenderer`; `ReleaseTextures` waits for the device to
  idle before freeing, since a frame in flight may still sample them. The
  cache is keyed by asset name, which is per document, so it is dropped when
  the active document changes.
- **One placement convention for both RPCs.** `add_reference_image` and
  `set_reference_image` take the position as `at`, the image's centre, or
  `origin`, its (0, 0) pixel corner (what is stored), never both. A turn
  (`rotation` in radians or `rotation_deg`, never both) is about the centre
  in both: a `set` that turns or rescales the image with neither keeps the
  centre where it was. Both answer with the placement as `at` and `origin`.
  Add once took only the centre and set only the corner, and a plan placed
  by one and adjusted by the other landed half an image away from where it
  was put.

## Importing DXF and SVG

A DXF or an SVG becomes ordinary, editable sketch entities: **baked**, not a
linked file, so there is no format change and nothing reads the file again.
`ui::ImportSketch` (`src/ui/ImportActions.cpp`) serves the `import_sketch`
RPC and File > Import alike.

**The shared layer** (`src/core/io/SketchImport.{h,cpp}`): a reader hands
back entities in millimetres in the drawing's own frame (Y up), what it left
out by kind and count, and where its unit came from. Every transform goes
through one 2D affine that keeps a conic exact (`ConicEntity`): an affine
image of a circle is an Ellipse, of an arc an EllipseArc, and a mirror
reverses an arc into the CCW-always model. Endpoints within the profile
builder's `kChainTol` (1e-4 mm) are snapped onto one point, lines and spline
ends onto arc ends (an arc's end is where its geometry puts it).

**DXF** (`src/core/io/ImportDxf.{h,cpp}`) is our own reader with no
dependency: ASCII code/value line pairs, R12 to R2018, CRLF or LF, numbers
by `std::from_chars` (never the locale). A binary DXF is refused.

| DXF entity | sketch |
|---|---|
| LINE | Line |
| CIRCLE | Circle |
| ARC | Arc (degrees CCW → radians) |
| LWPOLYLINE, 2D POLYLINE/VERTEX | Lines, and an Arc per non-zero bulge (sweep 4·atan(bulge), negative = clockwise, stored reversed); flag 70 bit 1 closes it |
| ELLIPSE | Ellipse when the parameters span a full turn, else EllipseArc; rMinor = ratio·\|major axis\| |
| SPLINE, non-rational | ONE BSpline on the file's knots (stored plain when they are evenly spaced); an unclamped end clamped by knot insertion; cut only at an interior knot of full multiplicity (a corner) and where a piece would pass 255 poles, each piece exact (`sketchimport::SplineToSketch`) |
| POINT | Point |
| INSERT | its BLOCK expanded with position, rotation and scale (a negative scale mirrors), nested up to 16 deep; a block's layer-0 entities take the INSERT's layer |

**Refused whole, naming the kind and handle** (a plate missing one curve
cuts wrong), importing nothing: a rational spline (weights that differ,
whether or not the writer set the rational flag; equal weights are the
non-rational curve), a spline given only by fit points, a
polyline with width, an INSERT scaled unevenly over a curve (a line or spline
under one is exact and allowed), an MINSERT array, an extrusion other than
±Z (−Z, the mirrored OCS, is mapped: OCS x is −X), mixed Z elevations, 3D
polylines and polygon meshes, and any type in neither list (3DFACE, MESH,
REGION, ...). **Left out, listed by kind and count** (annotation, no
outline): TEXT, MTEXT, DIMENSION, LEADER, MLEADER, HATCH, SOLID, IMAGE,
VIEWPORT, and ATTDEF/ATTRIB (a block's attribute text).

**DXF units.** `$INSUNITS` 1 (in), 4 (mm), 5 (cm), 6 (m) are read; any other
code is refused naming the four. A `units` contradicting a declared unit is
refused. With none declared, `units` applies (mm, cm, m, in), mm by default,
and the reply says it came from the default. **Layers:** `layers` keeps only
those, `construction_layers` brings those in as construction (a flat
pattern's `BEND_UP`/`BEND_DOWN`); a name the file does not have is refused,
listing its layers.

**SVG** (`src/core/io/ImportSvg.{h,cpp}`) parses with OpenCASCADE's
`LDOMParser` (TKCDF), so nothing is vendored. It walks `svg`, `g`, `a`,
`switch`, `use`/`symbol`, `path`, `line`, `polyline`, `polygon`, `rect`
(rounded corners as quarter ellipses), `circle` and `ellipse`, composing
every `transform` (matrix, translate, scale, rotate, skewX, skewY) with a
final Y flip, so a skewed circle is an Ellipse.

| path command | sketch |
|---|---|
| M m, L l, H h, V v, Z z | Lines (Z closes to the subpath start) |
| C c, S s | cubic BSpline, 4 poles (S reflects the previous control) |
| Q q, T t | quadratic BSpline, 3 poles |
| A a | an Arc when the transformed radii are equal and unskewed, else an EllipseArc; endpoint-to-centre and the radius scale-up as SVG 1.1 F.6.5–F.6.6 define them; a zero radius is a Line |

Elements that draw nothing are passed over: `defs`, `title`, `desc`,
`metadata`, `style`, gradients, patterns, markers, filters, the `clipPath`
and `mask` definitions, and any other namespace's element (an editor's
`sodipodi:namedview`). **Left out, listed:** `text`, `image` (the reply
notes `add_reference_image`), hidden elements (`display:none`,
`visibility:hidden`). **Refused, naming the element and its id:** an element
with a `clip-path` or `mask` (the cut would not be the picture), a `use` of
a `symbol` with a viewBox, a length with a unit inside the drawing, and any
other element. A stroke imports as its centreline; stroked shapes are
counted in a note, since a logo of thick strokes needs "stroke to path" in
its own program first.

**SVG units.** A root `width`/`height` in mm, cm, in, pt or pc with a
`viewBox` fixes the scale (`preserveAspectRatio` xMidYMid meet by default),
and `units` is refused. Otherwise user units are CSS px (1/96 in), times the
viewBox's scaling to a unitless or px root size, unless `units` (mm, cm, m,
in, px, pt) says what they are; the reply states the unit and its source.

**The call.** `import_sketch {path, sketch_id? | plane?, units?, layers?,
construction_layers?, keep_origin?}` (NeedsPart, NotInBatch). Without
`sketch_id` it makes a Sketch on `plane` (a primitive's `on`: `"Top"`,
`"Front"`, `"Right"`, `{feature_id, element}` a flat face or
`{feature_id}` a datum plane; Top when absent), named after the file. The
drawing is centred on the sketch origin unless `keep_origin`. The file is
parsed and every parameter checked before anything is created, and the
change is one undo step. The reply: `{sketch_id, entity_ids, imported (by
entity type), not_imported (by the file's kind), units {unit, source},
recentred_by?, open_ends, notes?, regen, digest}`. `open_ends` (sketch UV,
mm) are endpoints that join nothing: why an outline will not extrude.

**In the GUI**, File > Import takes `.dxf` and `.svg`: into the sketch being
edited, else a new one on the preselected face or datum plane, else Top. A
pill (the sketch's message line while editing) says what came in, its unit
and where that came from, what was left out, and the open ends; a refusal
says why and changes nothing.

## Operations on the entity list

All are `SketchFeature` methods; UI and RPC commits wrap them in one
`ModifyFeatureCommand` (one undo step).

- **DeleteEntity(id)** — collects the survivors directly coincident with each
  dying point and re-links them pairwise (A~B~C, delete B ⇒ A~C), drops every
  constraint that reads the dead id, and returns how many *non-trivial*
  constraints (anything but Coincident/Horizontal/Vertical) were dropped, for
  a warning. Dimensions on the dead entity are dropped, not transferred.
- **SplitEntity(id, cuts, whyNot, report)** — cuts a line, an arc, an
  elliptical arc or a spline at one point (a closed spline's seam is its
  other cut), a circle or an ellipse at two, into pieces that stay one curve
  ([Split](#split)). Piece 1 keeps the id — of a spline's pieces the
  longest does — and the ids come back in order along the curve (a closed
  curve's from the first cut counter-clockwise; a circle's or an ellipse's
  pieces are arcs or elliptical arcs). A line's pieces are joined by a
  Coincident and a Parallel, or a copy of the Horizontal/Vertical the line
  carried, so they stay collinear; an arc's by Coincident and Concentric,
  so the radius follows. A circle's two arcs are joined Coincident at both
  cuts and Tangent at the first: a concentric beside two coincidents
  repeats an equation, which PlaneGCS reports as redundant, and two arcs
  through the same two points tangent at one are one circle with no
  configuration where that degenerates (an equal radius does, with the cuts
  a diameter apart). An elliptical arc's pieces are joined Coincident and
  Concentric, and an axis end of piece 2 is made coincident with piece 1's:
  the major end where the cut is nearer the minor axis, else the minor end.
  Concentric and Equal (the obvious pair) pin piece 2's turn only to first
  order away from the axis ends — at one, turning the ellipse slides the
  joint along it — so a cut on an axis end, as often as a line through the
  centre makes one, would have left a DOF loose. An ellipse's two arcs are
  joined Coincident at both cuts and Tangent at the first, with the two axis
  ends of piece 2 farthest from the cuts held on piece 1's ellipse: with a
  concentric, cuts a diameter apart (a line through the centre) leave the
  second coincident repeating the first. A spline is cut exactly
  ([A spline cut exactly](#a-spline-cut-exactly)). The transfer
  reads each constraint's slots: a ref to the far end in a POINT slot moves
  to piece 2 (so a whole-edge distance `{id,0}`-`{id,1}` spans both
  pieces), and so does a tangent or curvature joined at that end (the
  first coincident between an end of each, as the solver reads a joint);
  anything on the whole curve — its direction, its circle, a point on it, a
  symmetry about it, a radius — stays on piece 1, which the joints hold
  piece 2 to; a point on a spline goes to the piece it lies on. A midpoint
  of the line becomes a symmetric of the outer ends
  about the point. A far end's coordinate expressions go with it, and a
  linked pattern or mirror of the curve repeats every piece. Each joint is
  held where it lies: at another curve's end or a point it is made
  coincident with it, taking the place of the point-on-curve that held that
  end on this curve (`sketch::SubsumedBy`, [Refusals](#refusals)); at a
  crossing (`SplitCut::crossing`, a curve or a datum axis) it is held on the
  crossing curve, so the DOF does not change (a spline's extra poles aside);
  anywhere else it slides, one DOF more. Refused with nothing changed,
  naming why (`SplitRefusal` is the part that does not depend on the cuts):
  an unknown id, an entity a linked op or the model generates
  (`GeneratedBy`), a point or a label ("Split takes lines, arcs, circles,
  ellipses, elliptical arcs and splines"), a circle-shaped ellipse, which
  the solver holds rigid so its pieces could not follow each other, the
  wrong number of cuts, a cut at an end or a closed spline's seam (1e-4
  mm), two cuts at one point, a cut more than a hundredth of the curve's
  length off it, a crossing that does not cross, an equal length on the
  line or an `arc_length` on the arc, which two pieces cannot keep ("line 5
  carries an equal length (constraint 3), which two pieces cannot keep:
  delete it, then split"), a spline piece past 255 poles, and a linked
  pattern centred on a pole the cut replaces.
- **TrimLineAt / TrimCurveAt(id, click, whyNot)** — remove the span between
  the crossings (with lines and circles) that bracket the click. With no
  bracketing crossing the whole entity goes. A line is cut by Trim's own
  split and the clicked piece deleted: piece 2 takes the far end's refs and
  copies of the line's H/V/Parallel/Perpendicular, and the survivors are
  not tied to each other. A trimmed circle becomes the complementary arc
  (keeping the id). A trimmed arc's middle is cut out through Split's
  transfer without its joints, so the far survivor (a new id) takes the far
  end's constraints; a span at one end goes with that end, and its
  constraints with it (`DropEndRefs`, coincidences chained through the end
  kept between the others). An entity a linked op or the model generates
  is refused by name, so the click and every other caller agree.
  `TrimSpanAt` gives the span for the hover preview.
- **TrimAlongPath(path, removed)** — every span a UV polyline crosses, as
  the click trims above, in path order: each crossing is resolved against
  the CURRENT entities after every split (a split keeps the id on its first
  piece, so a later crossing may lie on a piece with a new id, or on a span
  already gone, which is skipped). Lines, circles and arcs; never an entity
  a linked op generates or projected geometry. `removed` collects each span
  (`TrimCurveSpanAt` gives a curve's) for the preview.
- **ScaleEntity(e, centre, factor)** (free function, beside
  `TranslateEntity`/`RotateEntity`) — lengths, radii and a label's height
  and spacing scale; angles do not. `sketch::RescaleForFirstDimension` uses
  it ([the first dimension](#the-first-dimension)).
- **MirrorEntities(sources, axis, link)** — bake: reflected copies. Linked: a
  `Mirror` derived op.
- **FilletCorner(id1, id2, r, nearUV, whyNot, largestFit, report)** —
  rounds the corner two curves make at a shared end: lines, arcs,
  elliptical arcs and open splines, in any pair, either way round. The
  geometry is `sketch::FilletOfCurves`
  (`core/sketch/SketchFillet.{h,cpp}`, pure): the centre is where the two
  curves' offsets by `r` toward the inside of the corner meet nearest it.
  For lines and arcs that is closed form (an offset line, or the arc's
  circle at R + r, or at R − r where the arc bends into the corner), each
  tangent point the foot of the centre on its curve. With an elliptical arc
  or a spline in the pair it is Newton on the two curve parameters
  (`FilletByNewton`, analytic first and second derivatives, the spline's
  from its hodograph), seeded by the fillet of the two end tangents; a
  stretch between the corner and a tangent point bending toward the inside
  tighter than `r` is refused as too large. The arc is the one between the
  tangent points that faces the corner. A tangent
  point past the far end of its curve, or a curve bending tighter than `r`,
  is refused as too large, and `sketch::LargestFillet` bisects the same
  construction for the largest radius that fits, rounded DOWN to three
  significant figures so the number named is one that fits: "4 mm does not
  fit this corner; 2.5 mm is the largest that does" (`largestFit` gets the
  number). `nearUV` (sketch mm; the RPC's `near`) picks the corner when
  the two share two ends (a half disc's line and arc); without it that is
  refused, naming both.
  Each curve is trimmed to its tangent point (a line's end, an arc's angle,
  an elliptical arc's parameter) and the arc is joined to each with a
  Coincident and a Tangent (the shared-end angle form,
  [Constraints](#constraints)). A spline is cut at its tangent point
  exactly ([A spline cut exactly](#a-spline-cut-exactly)) and its corner
  side removed; the arc joins the end the cut leaves, and `report` (the
  RPC's `replaced` and `dropped`) names the spline, its pieces and each
  constraint the cut could not keep. The old corner
  becomes a **construction point**: constraints that held either corner end
  are re-pointed onto it, and it is held on each line's line, each arc's
  circle and each elliptical arc's ellipse, so every curve keeps where it
  ran. A spline gets no such lock, since nothing of it runs past its
  tangent point, and between two splines a corner point nothing names is
  not kept. Only a slot that names a POINT
  is re-pointed: a line's corner end and the whole line are both
  `{line, 0}` or `{line, 1}`, so a tangent, a point-on-line's curve or a
  one-line horizontal naming the line keeps it. A re-pointed coincident
  that repeats another is dropped, as the corner's own self-coincident is
  (three ends joined in a chain leave two coincidents naming the point and
  the same end). If the web still over-determines the corner, one
  constraint *added by the fillet* that is redundant (same DOF without it)
  is dropped, so a good fillet does not read as conflicting; user
  constraints are never removed. Everything is computed and checked before
  the first entity changes (a spline's cut included), so a refusal changes
  nothing. Refused by name: a circle, ellipse, closed spline, point or label
  ("entity 4 is a circle, which has no end to round (a fillet takes lines,
  arcs, elliptical arcs and open splines that share an end)"), two curves
  sharing no end, and an entity a linked op generates or a projection owns
  (`GeneratedBy`), as Trim and Split refuse them.
- **AddLinearPattern / AddCircularPattern(..., link)** — bake or a derived op.
  The circular angle is the per-step angle.
- **OffsetChain(chain, distance, joinArc)** — offsets one closed loop through
  OCC `BRepOffsetAPI_MakeOffset` (arc or intersection joins) and converts the
  result back to entities: lines and arcs as they are, any other curve
  fitted as sketch splines. The chain may be construction (a projection, a
  [section](#a-section-into-a-sketch)); the offset never is. Always baked;
  the `offset` RPC refuses an offset that made nothing.

## Solving

`sketch::Solver` (`SketchSolver.h`) loads a sketch into PlaneGCS, solves with
DogLeg, and writes positions back. `SolveResult` carries `dof` and the
conflicting/redundant constraints mapped back to **indices into
`constraints`** (each constraint records the tags it used; the arc rules use
tag 0 so they are never reported as a user constraint).
`UnderDefinedEntities()` maps PlaneGCS's dependent-parameter diagnosis back to
entity ids.

Held out of the unknowns (fixed): datum geometry, `Fixed` points, linked-copy
outputs, external geometry, and expression-driven coordinates.

**A value edit never turns the sketch over.** A sketch has more than one
solution for most values -- a triangle and its mirror image, an arc and its
complement -- and one solve lands in whichever basin is nearest. The side
guards in `Load` hold what a constraint can see (line–circle tangency and
`DistancePL` pin their side at load, a tangent at a shared end keeps 0 or π,
circle–circle tangency keeps inside/outside, `DistanceX/Y` and `Angle` are
signed). What no constraint sees is listed by `FindOrientations`
(`SketchOrientation.h`): every triangle of `Distance` edges between corners
(the points `Coincident` joins; two held corners count as an edge) with a
free corner, its sign the cross product of its corners; and every arc the
solver moves, its sign which side of its chord the centre is on (sweep
against π). Capped at 256 triangles and a work limit, so a large sketch
pays nothing noticeable. An orientation counts only where it is clear: a
triangle's height over 1/1000 of its longest side, an arc's sweep more than
1e-3 rad from π.

`Solver::SolveValueEdit(changes)` runs after `Load` on the sketch carrying
the new values, seeded with the pre-edit geometry; each `ValueChange` is a
constraint's old value (`MeasureDimension` on the seed: what the geometry
measures, so a ref swap or a reflected seed reads as the flip it is) and
its new one. It solves in one jump; if that solves and no clear orientation
turned, that is the answer (one solve plus the check). Otherwise it
**continues**: the changed dimensions go back to their old values and step
toward the new ones in sixty-fourths, starting half-way; a step that solves
and keeps every orientation clear where it started is taken and the next
doubles, one that does not is undone and halves, down to a sixty-fourth,
within 160 solves. Steps compare with the state they start from, so a sweep
that passes 180° continuously is accepted (near π it is not clear); a
triangle cannot be carried across, because side lengths stepped linearly
stay inside the triangle inequalities and never pass a flat one. An angle
steps in its stored signed value from the turn nearest its new one. A
refused edit leaves the solver at the pre-edit geometry with `refusal` and
`flipped` (the constraints of the orientation that turned) set. Each step
re-solves without reloading: PlaneGCS starts every solve from the reference
`initSolution` stored, so a taken step re-stores it and an undone one goes
back to it. The cost is small beside the load's own diagnosis.

A **collapse** is checked as a flip is: a line whose length, or a circle's
or arc's radius, was clear (over a thousandth of the largest) and is gone
after a solve sends the one jump into continuation, and a step that
collapses one is undone. A regular hexagon inscribed in a construction
circle centred on the end of a line 100 long, the line driven to 400: the
one jump put all six corners on one point -- every constraint met, the
sides all equal at zero -- and was accepted. Every solve starts from its
seed, and the nearest answer for points left far behind is to slide them
all to the circle's nearest point, so a solve that collapses something is
solved once more from a seed that **carries the riders**: every point held
on a circle or an arc, or coincident with one that is, goes where the step
started it, moved as far as that curve's centre moved in the collapsed
solve (a centre that rides another centre moves with that one; a point on
two curves whose centres disagree is not carried). The hexagon then
follows the line's end whole, to 400 and to 10000 alike, in the one jump
and a retry. What that retry still leaves collapsed sends the edit into
continuation, whose steps retry a collapse the same way, and an edit continuation cannot carry without a
collapse is refused, "would collapse line N to a point" (`[flip]`).

#### A distance of zero

A `distance` of 0 between two points, or a `distance_pl` of 0 from a point
to a line, is refused (an unsupported constraint, so `add_constraint`
refuses it and a value edit or a regenerated expression is refused naming
the dimension). At 0 the points coincide and the point sits on the line:
the distance has no gradient and no direction there, and the side a
`distance_pl` keeps is read from where the point is. Back up from 0, a pair
held vertical could not move at all ("cannot be met") and a point held off
a line came back on its far side, silently. `coincident` and
`point_on_line` say 0; a small distance keeps its side. `distance_x` and
`distance_y` are signed and take 0.

Every value edit goes through it: the GUI inline editor
(`ApplyDimensionEdit`, `SketchDimensionDraw.cpp`), `modify_feature`'s
re-solve of a sketch whose dimension values changed (`RemoteModeling.cpp`),
and `SketchFeature::Execute`'s re-solve of expression-driven dimensions,
whose old values are what the stored geometry measures. Expression-driven
coordinates are written into the entities before `Execute`, so their edit
is the one jump -- still checked. `add_constraint(s)` is not a value edit
(the geometry was never solved for the new constraint) and keeps its single
solve. PlaneGCS's own numerical reach is the limit: an arc on a 100 mm chord
converges up to a radius of about 1e6 and not at 1e7, in one jump or in
steps, so 1e7 is refused as not met.

**Dragging** builds the solver once per drag: `BeginDrag(points)` (or
`BeginRadiusDrag(circleId)`) pins the dragged points to targets with a
temporary coincident **down-weighted by `rescaleConstraint(…, 0.01)`**, so real
constraints dominate and a heavily constrained sketch does not oscillate; each
frame `SetDragTargets`/`SetRadiusTarget` then `SolveDrag` — no rebuild.
`Begin*` returns false when the sketch is already conflicting and the UI
refuses the drag. Every frame solves from the drag's starting geometry (the
reference PlaneGCS stored at `Begin*`), not from the last frame. `SolveDrag`
checks each frame's result against the last frame's orientations; on a flip
it steps the target from the last frame's toward the cursor, halving as a
value edit does, and keeps the furthest step that holds, so the sketch stops
short of mirroring and follows again when the cursor comes back
(`DragGuard::None` is the unguarded solve, for tests). UI modes (`SketchDragSession::Mode`): `Point`, `LineBody`
(both endpoints, rigid delta), `CircleRim` (radius), and `SketchTranslate`
(dragging a line that carries a driving dimension moves the whole sketch
instead of fighting the dimension). The whole sketch is moved only when it
can be: a sketch held to the origin, a datum or a fixed point is probed at
the press with a pull on every point, and where the line does not follow,
the drag is a `LineBody` one and the line moves as far as its own freedom
goes. A driven dimension fixes nothing and does not count.

The pull on a dragged point or radius is a PlaneGCS *temporary* constraint
(`GCS::DefaultTemporaryConstraint`): it ranks below every real constraint,
so a drag that asks for more than the sketch's freedom gets as close as
that freedom allows. Tagged as a real constraint, an over-determined pull
had the diagnosis drop one of the sketch's own constraints instead: a line
held level with a corner was dragged off that level.

`SketchFeature::Execute` re-solves only when a dimension or coordinate is
expression-driven or external geometry exists (after `VisitExprs` has
refreshed the values), as a value edit (above). A refused one keeps the last
good positions and sets the sketch's warning rather than failing the
history.

## Profiles

`BuildLoops` (`SketchProfile.cpp`) turns non-construction entities into closed
`Loop`s: circles and ellipses are loops on their own; lines, arcs, elliptical
arcs and splines chain by endpoint proximity (1e-4) into ordered `LoopEdge`
lists; open chains are discarded with a warning. An outline text label adds
each glyph contour as a loop of its own, never chained with other geometry;
single-stroke text is skipped silently (an extrude or revolve whose region
picks it, or whose sketch has nothing else, is refused naming the label and
its font). A lone closed spline (one spline whose ends meet) is built as two
edges split at its middle parameter, sharing both vertices, each half its
own curve (halves trimming one shared curve swept into side faces on one
surface, and every Shell of the pad came back unchanged): as one edge
closed on its own vertex, its face weighed 1.5% off (`BRepGProp` integrating
over that face's domain; the curve was right), and its extrusion has two side
faces named from their cap edges. Every wire goes through `ShapeFix_Wire`
(reorder, reconnect, close) before face building. Loops are grouped by **containment depth**
(`ClassifyLoops`): a loop inside an even number of others is an outer
boundary, inside an odd number a hole of its innermost container, so a
letter's counter is a hole and an island inside a hole is an outer again.
Partially overlapping loops are refused, and so is a loop inside two that
are not nested (they cross without a corner of either inside the other, a
plus sign). The refusal is the feature's error, so it reaches the calling
response's `regen`: it names each loop by its index and its entities, and
says where in sketch coordinates -- where the two outlines cross, and a
point of the loop inside the others. The test runs on
outlines whose chords lie within a micrometre of each arc (`LoopPolygon`;
the drawing's 32 a turn cut 1 mm inside a R200 arc, and a hole there read
as crossing it). Side faces are named
`<feature>/g<entityId>` after the generating entity; a text segment's face is
`<feature>/g<textId>.<glyph>.<contour>.<seg>`, the glyph counted over
rendered characters only, so a space renumbers nothing
([naming](../modeling/toponaming.md)).

A **region** is referenced by the sorted entity ids of its outer loop
(`LoopEntityIds`). A click picks the innermost loop under it, a hole's
included: picked on its own, a loop inside another extrudes as the island it
bounds, so a circle inside a plate's outline can be the boss as well as the
hole. `SiblingRegions` expands a picked loop that belongs to a
linked pattern or mirror to every member, since a cut through one hole of a
bolt circle but not its copies is almost never the intent. A label is one
entity, so every glyph's loop has the same id set `{textId}`, and picking any
letter picks the whole label (`FilterLoopsToRegions` keeps every loop that
matches a region). CAM likewise targets the entity (`g<textId>`), which
survives editing the string.
`BuildOpenPathWire` gives open chains for sweep paths.

### Open ends

`sketch::OpenEnds(entities)` says where a profile fails to close: it counts
how many chainable non-construction edges (lines, arcs, elliptical arcs,
open splines) meet at each endpoint, clustered with `BuildLoops`'
tolerance. An end met once is **open**; one met three or more times (a T,
a line drawn twice) also stops a clean profile and is listed apart. Two
open ends that are each other's nearest, within 2% of the geometry's
extent, are the usual "almost closed" pair and come back as a **gap**. It
counts rather than walks, because `BuildLoops`' greedy walk can strand a
closed figure as an open chain where a branch sends it the wrong way.
While a sketch is edited the overlay marks them (red rings, an orange dot
for a branch, a dashed line across a gap), recomputed only when the
geometry changes (`SketchEditState::openEndsKey`). Extrude from a sketch
with no closed profile is refused where it is asked: the sketch toolbar
says "Not extruded: the sketch has no closed profile -- 2 open ends at
(10, 0) and (10, 0.001)" (`OpenEndsWords`), and an Extrude or Revolve
feature's error carries the same words.

## GUI

Sketch editing is a mode of the part tab. `SketchEditState` (`AppState.h`)
holds the session; a new session starts in **Select** (a Hole sketch starts
in Point). While a sketch is edited, the document's view rollback is set at
the sketch's first consumer so solids built from it are out of the way
(`SyncSketchViewRollback`, `ProjectActions.cpp`) — transient, never saved,
never dirties the document.

Entering a sketch turns the camera to face the plane from its front
(`AlignCameraToSketch`, `SketchTools.cpp`). The world's up stays up where it
lies in the plane; a plane facing up or down has no such direction, and there
the sketch's own +V is up, so Top reads +X right and +Y up. Without that the
camera fell back to an arbitrary up and Top opened turned 180°
(`sketch/a_base_plane_opens_the_right_way_up`). Front's normal is +Y, which
faces away from the front view, so its sketch is seen from behind: the world
is upright but +U reads to the left.

**Tools** (`SketchTool`): Select, Point, Line, LineMidpoint
([midpoint line](#midpoint-line)), Circle, Rectangle,
RectangleCenter, Arc (centre→start→end), ArcThreePoint (start→end→through),
Ellipse (centre→major end→minor), EllipseArc (5 clicks), Spline (click poles;
Escape, Enter or a double-click finishes), Trim, Split ([Split](#split)),
Mirror, Fillet ([Fillet](#fillet)), Pattern, Offset,
Dimension, Project (live external geometry), CalibrateImage, Image, Text
(each click places a label; the Tool window edits its text, cap height,
font and alignment, and a label selected when the tool is armed is edited
instead. The default cap height is five cells of the sketch's grid, which is
sized from the sketch and the part — never a literal).

**Default keys** (sketch context; the global binding of the same chord is
shadowed while sketching; rebindable — `src/core/io/Keymap.cpp`):

| draw | modify | constrain | other |
|---|---|---|---|
| L line, Shift+L midpoint line, C circle, Shift+C ellipse, G rectangle, Shift+G centre rectangle, A 3-point arc, Shift+A centre arc, Ctrl+Shift+A elliptic arc, S spline, `.` point, Shift+T text, X project, Shift+I reference image | M trim, K split, O offset, Shift+F fillet, Shift+M mirror, P pattern, D dimension, Q construction, Delete delete | H horizontal, V vertical, N coincident, B parallel, Shift+B perpendicular, T tangent, E equal, Shift+N concentric | Space clear selection, Ctrl+C/V/Shift+V copy/paste/paste linked, Shift+S auto-constrain, Y constraint glyphs, F7 slice, Shift+E extrude, Shift+R revolve, Shift+H holes |

Curvature (G2), point-on-line, symmetric, midpoint, fixed and collinear are
commands with no default key.

**Escape** backs out one level per press: an open dimension field → dimension
placement → a drag-trim path → a circle's first split cut → a spline in
progress (finished with the poles
placed, as a line chain keeps its segments; a single pole is dropped) →
pending clicks or a box → mirror axis phase →
op re-pick → op edit session → dimension targets → the tool (back to Select)
→ the selected constraint → the entity selection → a Hole session → leave the
sketch.

**Selection**: click picks the nearest endpoint first, then an entity body;
Ctrl adds; repeated clicks on one spot cycle candidates. A drag from empty
space box-selects (`sketch::BoxSelect`): left→right is window (entity wholly
inside), right→left is crossing (any sample inside or any edge through the
box); Ctrl adds. Datum hits rank below real geometry, and construction
(a projection's, a section's, or drawn so) ranks as if 4 px further away
than it is (`PickSketchCandidates`): a line traced over a section's line
lying exactly under it takes the first click, the section's the second,
while a construction line clearly nearer the cursor still wins. A
construction line drawn ON a datum axis takes the click before the axis,
and draws over a dark band (`BuildActiveSketchPrimitives`): its dashes were
grey on the axis's red or green, which filled their gaps, and it read as
the axis (`sketch/construction_on_an_axis_reads`).

**Auto-constraints while drawing** (`sketch::InferPoint`, on by default,
Shift+S toggles, Ctrl suppresses for one click): the point snaps and, on
commit, gains the implied constraint — coincident (10 px, including the
origin), point-on-line (8 px), X/Y alignment with another vertex or the origin
(8 px, a two-point Vertical/Horizontal, drawn as a dashed guide), and for a
line segment horizontal/vertical or parallel/perpendicular to a nearby line
(2°). Geometry is placed at the snapped position first so the solve starts
satisfied; an inferred constraint that `JudgeAddition` refuses (it makes the
sketch conflict, repeats what it says, or removes no DOF) is dropped.

**A dragged point snaps the same way** (`UpdateDragSession`): a point
grabbed by itself -- a line's or arc's end, a centre, a spline pole, a
point -- shows the same glyphs and guides while it moves, and the release
adds what it snapped to through the same `ApplyInferred`. It never snaps to
what it is already joined to (`sketch::InferSkip`: the points coincident
with it through any chain, the curves it lies on or that those points
belong to, and its own entity's other points as a coincident target, which
would collapse a line). Only a real drag snaps, so a click that selects a
point adds nothing; Ctrl and the auto-constrain toggle turn it off as they
do for drawing; a point the sketch holds short of the snap shows and adds
nothing; and a body drag (a line, a spline, an ellipse by its curve) moves
free (`drag/an_end_snaps_and_keeps_it`).

**Status and colour** (`UpdateSketchStatus`, `BuildActiveSketchPrimitives`):
blue = under-defined, green = fully defined entity (all neutral when
`dof == 0`), violet = solver-fixed (linked copy, expression-driven), red =
touched by a conflicting/redundant constraint, dashed grey = construction;
red rings mark [open ends](#open-ends).
A prompt pill shows "Fully defined" or the DOF count plus the active tool's
step (`SketchToolPrompt`: "Name (Step k/n): …"). Constraint glyphs (Y) mark
committed constraints; the Model panel's Constraints section lists them,
flags conflicts, deletes one, and switches a dimension between driving and
driven (its **Driven** checkbox; a driven row reads "(distance)", muted).

**Dimensions**: the Dimension tool accumulates targets and infers the kind;
while placing, the cursor zone picks horizontal/vertical/aligned (on an
arc, radius or [arc length](#arc-length)). Typing a digit right after
drawing opens a dimension on the new entity (`DrawDimensionOnCreate`).
Double-click a label to edit it inline (`ApplyDimensionEdit`); anything that
is not a plain number is an expression, with variable completion; angles
are typed in degrees; a negative value flips direction; `name = value`
makes a project variable and drives the dimension by it
([numeric input](../ui/numeric-input.md#a-new-variable)). Labels drag to
reposition (`labelOffset`). A spline's body is refused in the tool, before a
ghost is drawn, and nothing is picked: "Not dimensioned: a spline has no
size of its own: dimension its ends, a pole, or a point placed on it" (it
used to draw a ghost from the last pole and then fail at the solver;
`dimension/spline_body_refused`).

**Constraint badges** (`DrawConstraintGlyphs`) stack per point. One on a
whole curve -- parallel, equal, perpendicular, concentric, a line's
horizontal -- sits at the curve's point 0; one that acts AT a point sits at
that point: a coincident, a [smooth](#smooth) joint, a fix, a horizontal or
vertical between two points, and a tangent or curvature joined at two
curves' coincident ends. So the `co` and `C2` of a cut spline are drawn at
the joint, not at the first pole of piece 1, the far end of the curve
(`split/spline_crossed_by_line_construction`). Point-on-curve (`on`),
midpoint (`mid`) and symmetric (`sym`) stay on the curve they hold the point
on. More than two badges at one point collapse to an "xN" that fans out on
hover.

### The toolbar

The sketch toolbar (`DrawSketchModeToolbar`, `src/ui/Toolbar.cpp`) is one
row at 1280 px (`toolbar/every_tool_is_reachable` asserts it). Tools that are
one idea share a **flyout**: the face shows the variant last used and runs
it, the caret lists them all — Line/Midpoint line, Circle/Ellipse,
Rectangle/Centre rectangle, the three arcs, and Trim/Split. Every flyout row answers to the id its tool
would have as a button (`###tb_sk_trim`, `###tb_sk_ellipse`, …), so a test
or an agent opens the flyout (`cutgrp/###more`) and clicks the row.

The three **modes** — auto-constrain, constraint glyphs, slice — are check
items in one more flyout (`###tb_sk_modes`, rows `###tb_sk_autocon`,
`###tb_sk_glyphs`, `###tb_sk_slice`). They are set once a session rather
than reached for, so they do not get three buttons; instead the face
**carries a dot while any of them is off its default** (a fresh
`SketchEditState`'s, and slice off) -- the state dot a list row wears
(`DrawStateDot`, `src/ui/Widgets.cpp`), in the accent -- and its tooltip
names all three states. A lit face would read as an armed tool, which it is
not (`sketch/modes_flyout_dot`). Their keys
(Shift+S, Y, F7) work as before. Reference image sits beside Project: both
bring something from outside the sketch into it.

### Midpoint line

The Line flyout's second tool (`SketchTool::LineMidpoint`,
`sketch.line_midpoint`, Shift+L, `###tb_sk_line_midpoint`): the first click
is the line's middle, the second one end, and the other end mirrors it about
the first click, previewed while placing. Each line is its own — it does
not chain into the next as Line does — and Escape drops a placed middle.

What the committed line carries is what the first click snapped to, and the
lightest thing that keeps it the middle (`ui::AddMidpointLine`,
`SketchTools.cpp`):

- **an existing point or the origin**: a `Midpoint` constraint naming that
  point and the line — no new entity;
- **a curve** (a line body, circle or arc): a construction point on the
  curve, held at the line's middle by a `Midpoint` and on the curve by a
  `PointOnLine`, since a curve has no point a `Midpoint` can name;
- **free space**: nothing — the line is just a line.

An alignment the middle snapped to (a dashed guide) placed the click and
holds nothing, there being no point to align. The second click is a line
end like any other: coincident or on a curve where it snapped, aligned, and
horizontal / vertical / parallel / perpendicular, measured from the middle
(which lies on the line's direction). Ctrl or auto-constrain off places the
raw line. A second click on the first adds nothing.

### The first dimension

A sketch drawn by eye keeps its shape when its first length is given:
`sketch::RescaleForFirstDimension` scales every movable entity by new ÷
measured about an anchor, then the dimension applies with nothing left to
move. It applies to a length dimension (any dimension kind but an angle)
when the sketch has no other driving dimension and nothing an expression
drives (a constraint's `expr` or an entity field's). **The anchor** is the
one pinned point — on the origin or a datum, a `Fixed` point, a point of
projected or linked-copy geometry — when there is exactly one; with none,
the centre of the non-construction geometry's bounding box (moved onto a
datum axis a point is held on). **What scales**: geometry, a label's height
and spacing, and every dimension's label offset; not reference images (they
are calibrated) and not projected or linked-copy geometry. Two or more
pinned points, or a linked pattern or copy carrying a millimetre parameter
(a linear step, a baked circular centre, a copy's offset), scale nothing:
the edit runs as before and the status line says why. Both GUI paths take
it in the same undo step: the inline editor (`ApplyDimensionEdit`) and the
dimension typed while drawing (`ConstraintExtras::rescaleFirst`, inside
`ApplySketchConstraint`'s before/after). Only the GUI rescales:
`add_constraint` and `modify_feature` keep a script's geometry literal.

### Trim

Trim removes the span under a click, bounded by its crossings, previewed on
hover. Pressed on empty space and dragged, it draws a path: every span the
path crosses is previewed as it is crossed (`TrimAlongPath` on a copy), and
the release trims them all on the sketch, one solve and one undo step.
Escape drops the path; a press released without a drag still leaves the
tool; Enter does too. A click on an entity a linked op or the model
generates says "Not trimmed: entity 7 is generated by a projection; …" and
changes nothing: the refusal is in `TrimLineAt`/`TrimCurveAt`, which the
click calls, where the click alone once checked only a pattern's or a
mirror's instances and a projected line was trimmed and then re-stamped at
the next regeneration.

### Split

The Split tool (`SketchTool::Split`, `sketch.split`, K, `###tb_sk_split`
in Trim's flyout, the part Split's glyph) cuts the curve under a click — a line,
an arc, a circle, an ellipse, an elliptical arc or a spline — into pieces
that stay one curve (`SplitEntity`,
[Operations](#operations-on-the-entity-list)). Hovering snaps the cut to a
crossing with any curve — a line, circle, arc, ellipse, spline or datum
axis, found by sampling the other curve and bisecting each sign change of
its distance to this one (`sketch::Crossings`) — within the coincident
snap's 10 px, then to another curve's end (or a point) on it, else to the
nearest point. Where two curves cross, the one nearer the cursor is the
one cut, so the cursor goes along the curve meant; at a T it is the bar
(the stem's foot would be a cut at an end). Two curves neither of which is
a line, an arc or a circle cross where their polylines do, refined by
Newton on both parameters. It previews a tick across the curve at the cut
(`sketch::TangentAt`) and the two pieces in alternating shades
(`SplitPieces`). Each click is one solve and one undo step; a tap
in empty space or Enter finishes. A circle or an ellipse takes two clicks:
the prompt reads "Split (Step 1/2)" over it and "Step 2/2" once the first
cut is held; Escape drops the held cut and keeps the tool, a click on
another curve says to click the held one again. A closed spline takes one,
its seam being the other. The prompt pill alone says what to do; a
refusal says only why, prefixed "Not split:", in `SplitEntity`'s words, and
a spline's cut that dropped constraints says which, "Split; dropped
distance 2.24 mm on the spline's 3rd pole". Before the click, the hover
says it too: beside the cut, in the warning amber, "A cut here drops" and
each thing the cut at the cursor would drop (`SplitDropsAt`, the cut's own
decision run dry; `SketchEditState::splitPreviewDrops`, drawn by
`DrawSplitDrops`), and each dimension among them is ringed in the same
amber on the canvas, so the eye finds which one; a cut a little further
along can keep it (`split/spline_hover_names_what_it_drops`).

Splitting a line where a circle crosses it, twice, and making the piece
inside construction (Q) is the use it was built for: the sketch stays
solved at the same DOF, the outer pieces stay collinear with the inner one
(each carries the Horizontal the line did), and a cut built from the sketch
builds to the same volume (`split/line_over_circle_inner_construction`).
The same on a traced spline, split where a line crosses it and one piece
made construction, leaves the sketch solving clean with nothing moved
(`split/spline_crossed_by_line_construction`).

Each piece a split adds remembers the entity it was cut from
(`SketchFeature::splitFrom`; an entity's `from` in the file, vNEXT, written
only while that entity is still in the sketch, and a `from` naming no entity
of the sketch is refused). Trim, which cuts through Split's transfer, sets
it too, and deleting an entity hands its pieces to what it was cut from.
Piece 1 keeps the id, so a face named after the entity is half the wall it
was: a feature that picked that face counts the pieces through `from` and
refuses the half ([pick counts](../modeling/toponaming.md#pick-counts)).

### Fillet

The Fillet tool rounds the corner under a click. Where several curves end
at one point, `sketch::CornerAt` lists their ends (a line's, an arc's or
elliptical arc's, an open spline's) by the direction each leaves in, and
takes the two either side of the sector the cursor is in, so a click inside
a corner, not only on its vertex, says which corner: where a spline, a
vertical line and two collinear horizontal lines meet, a click between the
two lines fillets those two. On the vertex itself two curves are enough
(the side under half a turn); where more end there it is refused ("4
curves end at this point; move into the corner to round"), as are one
curve ending there and a side wider than half a turn. Two curves can also
be picked on their bodies, one click each, and are filleted at their shared
end nearest the second click. Hovering previews the arc a click would make
and lights the two curves it joins. Each click is one solve and one undo
step; a tap in empty space or Enter finishes.

The prompt pill alone says what to do — "click inside a corner, or pick two
curves (radius 1 mm)", the radius through `FormatLength` — and a refusal
says only why, prefixed "Not filleted:": the radius too large with the
largest that fits, a curve with no end, an entity a pattern owns. A fillet
that cut a spline and dropped constraints says which ("Filleted; dropped
…"). The Tool window
keeps the radius field and its note. The radius starts at 0, "not chosen":
arming the tool sets it to one cell of the sketch's grid (`SketchGridFor`,
`FilletToolActivated`), as Text takes its cap height from five, and a typed
radius stays for the session (`fillet/armed_radius_tracks_the_grid`,
`fillet/line_arc_hover_refusal_and_fit`).

**Driven dimensions in the GUI.** Dimensioning geometry the sketch already
fixes reads it, as in every CAD tool: the Dimension tool
(`CommitInferredDimension`, `OverConstrained::AddDriven`) adds a dimension
that would over-constrain the sketch as a driven one and opens no inline
editor. The status names the driving dimensions that already fix it — each
one alone, the refusal's `involved` — "That is already fixed by the 3
distance, so it was added as a driven (reference) dimension" ("That dimension
would over-constrain the sketch, …" when no dimension alone does), and
outlines them on the canvas. Usually the new dimension is the one meant to
stay: with exactly one in the way, **Use this one instead** under the status
(`ReplaceWithDrivenDimension`, one undo step) deletes it and makes the new one
driving at what it measures, judged by `JudgeAddition` like any addition, so
it is refused ("Not replaced: …") rather than over-constrain the sketch. The
offer (`SketchEditState::ReplaceOffer`) lapses once the status changes or the
constraints it names do. Its label reads the
measure in parentheses, "(40)", in `DrivenDimensionColor` (`Theme.h`, the
dimension colour muted), and is never painted as conflicting.
Double-clicking it opens nothing and says "A driven dimension measures the
sketch; make it driving to edit it". A dimension typed right after drawing
carries a value, which a driven one cannot, so that one is refused instead
("Not added: the sketch already fixes that (constraint 3)"). Right-clicking
a label (a click that does not orbit the view) opens its menu: **Delete**
(as Delete on a selected label), and **Driven**, which — like the Model
panel's checkbox — toggles it (`SetConstraintDriven`, one undo step): made
driving, it takes its measured value and goes through `JudgeAddition`, so
one that would over-constrain the sketch stays driven with "Still driven:
…"; made driven, it cannot over-constrain anything (a dimension driven by an expression is refused:
clear the expression first).

**Generative tools** open a session in the floating Tool window
(`DrawSketchToolWindow`): Mirror collects geometry then an axis (a line,
construction line, or X/Y datum axis) with a live preview; Pattern and Offset
show a ghost preview with their parameters; the Linked toggle chooses bake or
linked. The Model panel's **Operations** section (`DrawSketchModelSections`)
lists images, patterns, mirrors and linked copies; double-click opens the op's
edit session (pattern parameters, sources/axis re-pick, Break link for a
linked copy).

**Reference images**: File > Reference Image… or Shift+I opens a file dialog
and inserts one. Its session (Tool window) has opacity, hide, Show always,
Calibrate… and Delete; the image drags to move. Opacity, hide and show-always
are persisted fields and are undoable — the opacity baseline is taken when the slider is grabbed and
one command pushed on release, never one per frame. Calibration picks two
points (markers show them and the span), then takes the real distance and an
optional axis alignment.

## RPCs

In `src/remote/RemoteModeling.cpp`, in `describe`'s `sketch` area
(`describe {area: "sketch"}`; `{area: "feature_types"}` lists
`sketch_entity_types`, `{area: "enums"}` `constraint_kinds` and
`constraint_value_units`):

| method | params | notes |
|---|---|---|
| `add_feature` | `feature` | a Sketch with `plane`, `entities`, `constraints`; returns `entity_ids` |
| `modify_feature` | `feature, feature_id \| index` | replaces the whole sketch JSON; changed dimension values are re-solved from the sent geometry, and a value that cannot be met or would flip the sketch is refused ([Refusals](#refusals)); a driven dimension's value is ignored, and one switched to driving is judged like an addition and refused when it would over-constrain the sketch |
| `add_constraint` | `sketch_id, kind, refs, value \| value_deg \| expr \| driven` | `refs` = `[[entity_id, which], …]` (a, b, c); `value` is mm (an `arc_length` too), or **radians** for an angle (`value_deg` instead, never both; more than a full turn is refused as degrees); `expr` is in base units, angles in degrees. A constraint that constrains nothing is refused ([Refusals](#refusals)). `driven: true` on a dimension kind, with none of `value`/`value_deg`/`expr`, adds a [driven dimension](#constraints) and answers `measured` (mm; radians for an angle). Every answer carries the sketch's `dof` after the add. One solve, one undo step. The geometry is taken literally: nothing is [rescaled](#the-first-dimension). A new variable driving a dimension is a `batch` of `set_variable` (`scope: "part"` keeps it one undo step; a project variable is undone on its own) and `add_constraint` with `expr` naming it |
| `add_constraints` | `sketch_id, constraints[]` | many at once, each spec as `add_constraint`'s: one judgement, solve, regen, undo step; a refused spec adds nothing and is named by index; `measured` lists each spec's measure (null for a driving one) when any is driven |
| `delete_entity` | `sketch_id, entity_id` | with the constraint cleanup above |
| `split` | `sketch_id, entity_id, at, crossing?` | a line, an arc, an elliptical arc or a spline at `at` = [u, v] in sketch mm, a circle or an ellipse at two, `[[u, v], [u, v]]`; `crossing` = an entity id (or one per cut, null for none) cuts at that curve's crossing nearest each `at` and holds the joint on it; without it `at` moves to the nearest point of the curve (refused past a hundredth of its length). Returns `entity_ids` in order along the curve, the first keeping the id (of a spline's pieces, the longest), `dropped` (each constraint on a spline pole the cut replaced, `{spline, constraint, kind, where, poles, text}`; [A spline cut exactly](#a-spline-cut-exactly)), and `dof`, `regen`, `digest`; a refusal names why ([Operations](#operations-on-the-entity-list), SplitEntity) and changes nothing |
| `fillet` | `sketch_id, entity1, entity2, radius, near?` | lines, arcs, elliptical arcs and open splines sharing an end; `radius` in mm, `near` = [u, v] in sketch mm picks the corner where they share two ends; returns `arc_id`, `replaced` (`[{spline, pieces}]`, each spline cut at its tangent point and its pieces in order) and `dropped` (as `split`'s); a refusal names why ([Operations](#operations-on-the-entity-list), FilletCorner) and changes nothing |
| `offset` | `sketch_id, chain, distance, join_arc?` | sign of `distance` picks the side |
| `mirror` | `sketch_id, sources, axis, link?` | `axis` may be a datum axis id |
| `pattern` | `sketch_id, sources, count, link?` and `step` or `circular, center, angle \| angle_deg` | circular angle is **per step** |
| `project_geometry` | `sketch_id, feature_id, element, kind` | live external geometry; returns `gen_ids` |
| `project_section` | `sketch_id, bodies?, tolerance_mm?, fit?, detail?` | [a section into a sketch](#a-section-into-a-sketch); returns `gen_ids`, `tolerance_mm`, `deviation_mm`, `chains`, `open_chains`, and for `fit: "pieces"` `detail` and `pieces` ([the pieces fit](#the-pieces-fit)) |
| `trace_section` | `sketch_id, section, detail?` | real lines and arcs over a section ([tracing a section](#tracing-a-section)); returns `ids`, `pieces`, `coincident`, `deviation_mm` |
| `section_fit` | `sketch_id` | per traced entity, how far the current cut stands from it |
| `sketch_candidates` | `sketch_id, max_sigmas?` | [what the traced geometry nearly is](#relations-the-scan-supports), with the evidence |
| `accept_candidates` | `sketch_id, max_sigmas?, max_move_mm?, only?` | [adds them](#accepting-them), relations then sizes, each kept only where it holds and keeps the pieces on their points; returns `accepted`, `left`, `section_fit` |
| `add_reference_image` | `sketch_id, path, at? \| origin?, opacity?, units_per_pixel?, rotation \| rotation_deg, show_always?` | returns `image_id`, `at`, `origin`; turned about its centre |
| `set_reference_image` | `sketch_id, image_id, opacity?, hidden?, show_always?, at? \| origin?, units_per_pixel?, rotation \| rotation_deg` | returns `at`, `origin`; a turn keeps the centre |
| `calibrate_reference_image` | `sketch_id, image_id, p1, p2, distance, align?` | `distance` in sketch mm |
| `delete_reference_image` | `sketch_id, image_id` | |
| `import_sketch` | `path, sketch_id? \| plane?, units?, layers?, construction_layers?, keep_origin?` | a DXF or SVG as baked entities ([Importing DXF and SVG](#importing-dxf-and-svg)); returns `sketch_id`, `entity_ids`, `imported`, `not_imported`, `units`, `open_ends` |

In entity JSON an arc's angles are `start_angle`/`end_angle` (radians) or the
`_deg` pair; `ellipse` takes `rotation` or `rotation_deg`; an `ellipse_arc`'s
`start_param`/`end_param` are ellipse parameters, not angles, so they have no
`_deg` twin. An arc sweeping more than a full turn is refused (almost always
degrees in a radian field). A `text` takes `angle` or `angle_deg`, and
refuses an unknown `font`, `halign` or `valign` naming the accepted words. Any entity may carry `construction` and
`<field>_expr`.

There is no RPC to delete a single constraint, trim, paste or break a link; `modify_feature` with an edited sketch JSON covers them.

## Tests

- `tests/test_sketch_section.cpp` `[sketch]` — a noisy scan's section in
  each fit within its tolerance and on the true circle; its outline offset
  by a clearance and extruded to the ring it asked for, in each fit; a
  B-Rep box's section following the box as it grows, and failing named when
  the plane leaves it; an open scan's open chains; the fits on a dense
  ellipse at three tolerances, each closing into one loop of the ellipse's
  area; the saved form and its refusals; the v214 golden. The section
  tool's "To sketch" is the GUI test `section/to_sketch_draws_the_cut`;
  `project_section` through the RPC, offset and extruded, is in
  `headless_smoke.py`, and its refusals in `refused_calls_smoke.py`.
- `tests/test_section_pieces.cpp` `[pieces]` -- [the pieces
  fit](#the-pieces-fit) against generated outlines, the coverage of its
  sigmas over many draws (`[slow]`), an exact cut, the detail, its cost.
- `tests/test_section_trace.cpp` `[pieces]` -- [tracing](#tracing-a-section)
  a scanned slot (real, joined, saved and refused), a B-Rep slot, a re-scan
  that moves the section and not the traced sketch with `section_fit`
  naming the moved arc, and the traced profile extruded and compared with
  the scan (`compare_scan`'s comparison: within 0.1 mm on over 97 % of
  it). GUI: `section/trace_draws_real_geometry` (Trace in the Section
  tool: real, picked in the viewport, one undo step, unmoved when the
  section is cut again) and `section/pieces_over_a_noisy_scan`; the
  refusals in `refused_calls_smoke.py`.
- `tests/test_sketch_candidates.cpp` `[candidates]` -- [the relations the
  scan supports](#relations-the-scan-supports) and accepting them, on
  generated outlines (above). GUI: `section/scan_relations_apply` (Trace
  opens the session; a row lights its entities; Apply is one undo step).
- `tests/test_sketch_import.cpp` `[import]` — the conic image (similarity,
  mirror, skew) exact; each DXF mapping row's entity and geometry (a bulge
  arc's radius and side; a non-uniform spline as ONE spline on its knots
  equal to it within 1e-9, an unclamped one too, cut only at a corner and
  past 255 poles); the ezdxf plate
  (inches, nested rotated INSERT, layers, construction, CRLF); units from
  `$INSUNITS`, the caller, the default, and the refusals; every refused DXF
  and SVG naming its handle or element; the mirrored OCS; our own
  flat-pattern DXF extruding to the blank's area; the Inkscape- and
  Illustrator-shaped SVGs; snapping and open ends. The fixtures are
  `tests/fixtures/import/` ([interchange](../interchange/README.md#tests)).
- `tests/test_sketch_solver.cpp` `[solver]` `[arc]` `[drag]` `[delete]`
  `[flip]` — constraint kinds, arcs, datum references, drag sessions,
  conflict mapping, delete-time coincidence repair; value edits that one
  jump flips or fails (an arc's radius to 5000 and 1e6, a triangle's sides
  10000 → 51, an unreachable 49), each first shown flipping or failing
  without the guard, a sweep passing 180° accepted, one solve when nothing
  can turn, and a drag that would mirror a hinged triangle. `[driven]`: a
  driven distance on a fully defined triangle leaves DOF 0 and reads the new
  measure after another dimension changes it; `JudgeAddition` refuses a
  repeated horizontal and a contradicting distance, naming what they run
  into, judges a driven-to-driving switch, and accepts an addition to an
  over-constrained sketch that touches none of its broken constraints.
- `tests/sketch_constraint_refusal_smoke.py` — over RPC, on a fully defined
  triangle: a repeated `distance_x` and a contradicting `distance` are
  refused with the sketch unchanged; the same `distance_x` with `driven:
  true` is added and answers `measured`; `driven` with an input or on a
  relation is refused; `add_constraints` with one bad spec in three adds
  nothing and names index 1; `modify_feature` switching a driven dimension
  to driving where it would over-constrain is refused; and a dimension a
  configuration drives through its variable cannot be made driven with the
  expression kept. `tests/test_literals.cpp` `[driven]`: a driven dimension
  is no literal and takes no variable.
- `tests/regen_honesty_smoke.py` — a variable driving a radius out of
  reach warns in `set_variable`'s `regen`, naming the sketch and the
  dimension; `modify_feature` to 5000 keeps the minor arc, to 49 is
  refused with the document unchanged.
- `tests/test_sketch_feature.cpp` `[sketch]` `[ids]` `[io]` `[pattern]`
  `[undo]` — id stability, split/trim, mirror, fillet, pattern replay and id
  stability, linked copies (sync, break link, vanished source), legacy-rect
  migration, serialization (`[driven]`: a driven dimension round-trips
  written as its measure; `driven` on a horizontal, with an `expr`, or not
  a boolean is refused at load). Offset profiles are in
  `tests/test_extrude.cpp`.
- `tests/test_sketch_inference.cpp` `[inference]` `[datum]`,
  `tests/test_sketch_selection.cpp` `[selection]` — the pure passes.
- `tests/test_spline.cpp` `[spline]` `[profile]` — evaluator vs OCC, profiles.
- `tests/test_spline_knots.cpp` `[knots]` — stored knots against
  `Geom2d_BSplineCurve` (evaluation, hodographs, samples, the profile edge
  and path wire forwards and reversed), the file form and its refusals, a
  polyline's corners through extrude and mass properties.
  `tests/test_spline_smooth.cpp` — the two-piece cut against the parent,
  the DOF it adds, a drag against the uncut spline with the knot inserted,
  Smooth's refusals, the closed spline, the owner's split extruding to the
  same volume, the fillet leaving one spline. Goldens `v232-spline-knots`,
  `v233-spline-smooth`.
- `tests/test_reference_image.cpp` — placement, calibration, asset storage in
  both formats, regen-hash exclusion, `show_always` round trip.
- `tests/underlay_show_always_smoke.py` — a show-always underlay in a quick
  still with no sketch in edit, by pixel colour; none without the flag;
  `rotation_deg` on add turns it about its centre; `at` and `origin` name
  one placement in add and set, and a turn on set keeps the centre.
- `tests/test_sketch_text.cpp` `[text]` — cap height, advance and kerning
  against the fonts' own numbers, alignment, save/reload, refusals, every
  ASCII glyph of the outline font as a profile, a cut label's face names,
  stroke text in profiles, a dimensioned box corner.
- GUI: `src/app/guitests/GuiTestsSketch.cpp` (`sketch/*`, `constraints/*`,
  `trim/*`, `mirror/*`, `infer/*`, `drag/*`, `region/*`, `dims/*` (among
  them `dims/edit_refuses_flip`, `dims/over_constraining_becomes_driven`,
  `dims/toggle_driven`; and `constraints/repeat_is_refused`), reference
  image panel and drag), `GuiTestsViewport.cpp` (`pick/*`, `select/*`),
  `GuiTestsShell.cpp` (`keys/*`), `GuiTestsModeling.cpp` (`fillet/*`,
  `pattern/*`).
- Goldens: `tests/golden/v03-legacy-sketch` (index refs and rigid rects
  migrate), `v35-linked-copy`, `v38-entity-exprs`, `v40-spline`,
  `v46-ellipse-arc`, `v49-reference-image`, `v50-linear-pattern-2d`,
  `v51-mirror-and-center-ref`, `v137-text`, `v155-ellipse-axis-ends`,
  `v166-underlay-show-always`, `v177-driven-dimension`,
  `v191-g2-arc-length` (a spline in G2 with an arc held to its length).
- `tests/test_sketch_g2.cpp` `[g2]` `[arc_length]` — G2 between a spline and
  a line, an arc (tangent alone shown to leave the curvature jumping) and
  another spline, each read back through OCC on the built wire
  (`BRepLProp_CLProps`: tangent directions, curvatures to 1e-6 relative and
  one centre of curvature); every refused pair; a file round trip and
  bit-identical solves on many threads (`[parallel]`); an arc-length
  dimension against the edge's `GCPnts_AbscissaPoint` length, a value edit
  past a half turn, driven, and the refusals naming the right kind.
- `tests/test_sketch_edits.cpp` `[rescale]` `[open_ends]` `[trim]` — the
  first-dimension rescale (every corner scaled about the anchor, the area
  ratio kept, about the one pinned point; not for a second dimension, an
  angle, an expression, two pinned points or a linear pattern), open ends
  (a chain, an almost-closed gap, a T, an overlap, a bow tie the walk
  strands, construction), and a path trimming three spans and a circle in
  one call, or one span crossed twice once.
- GUI: `dims/first_dimension_rescales`, `dims/typed_dimension_rescales_and_names`
  (each one undo back), `dims/name_equals_value_makes_a_variable`,
  `dims/refused_name_equals_value_makes_none`, `dims/arc_length_by_placement`,
  `region/open_ends_are_marked` (the markers and the Extrude refusal's count),
  `trim/drag_trims_every_crossed_span` (the preview mid-drag, one undo for
  all three), `constraints/curvature_replaces_tangent`.
- `tests/sketch_constraint_refusal_smoke.py` also refuses every G2 pair and
  wrong arc-length target over the RPC with the sketch unchanged, holds an
  arc to its length, shows `add_constraint` leaving the rest of a rough
  sketch literal, and drives a dimension by a new variable in one batch and
  one undo.
- `tests/test_sketch_split_curves.cpp` `[split]` `[fillet]` `[spline]`
  `[ellipse]` — a spline cut at any parameter (mid-span, on a knot, in the
  first and last span; degrees 1-3) evaluating to the same curve; an
  ellipse, an elliptical arc and a spline split at crossings (a diameter on
  each axis, the cuts on axis ends) and at free points, each piece on the
  original within 1e-9 mm, the sketch solving clean at the DOF it had (one
  more per free cut; a spline's extra poles above), nothing moving, either
  piece made construction leaving the rest, the ids surviving the file; a
  spline's kept poles' constraints and expressions re-indexed and each
  dropped one named; a closed spline's one cut and seam; line–spline,
  spline–spline and line–elliptical-arc fillets tangent within 1e-9 mm,
  solved clean and extruded; a fillet too large naming the largest that
  fits, which fits; the owner's corner (a spline, a vertical line, two
  collinear horizontal lines), each sector the spline bounds filleting it;
  one undo step.
- `tests/test_sketch_curves.cpp` `[ellipse]` `[spline]` `[refusal]` —
  ellipses, elliptical arcs and splines solved: DOF, radii by axis-end
  distance through an extrude and a revolve, tangency checked as directions
  at the joint, points on the curves, drags, bit-identical re-solves (also
  across heap layouts and threads, `[parallel]`), and the refusals.

## Not built

- Tangency to a spline away from its ends, or between an ellipse and a
  circle or another ellipse without a shared end; an ellipse's radii as
  expression-driven entity fields (drive the distance to an axis end).
- Spline weights (rational splines); knots as unknowns (a spline's knots
  are stored and fixed, never solved for), and no tool or RPC edits them;
  continuity at a closed spline's seam beyond C0.
- G2 with an ellipse or elliptical arc; an arc length on an elliptical arc
  or a spline; a spline's radius at a point as a dimension.
- A first-dimension rescale over the RPC (deliberately: scripts' geometry
  stays literal), or with a linked pattern's millimetre parameters scaled
  along.
- Linked copies across parts: a cross-part paste is always a plain copy.
- Offset as a regenerating op (it bakes).
- Transferring a dimension from a deleted entity onto a coincident survivor.
- Extend tool, numeric move/rotate/scale of a selection, slot and polygon
  primitives.
- Trim bounded by crossings with ellipses and splines (Split cuts them; Trim
  reads lines and circles); a fillet between curves that share no end
  (crossing lines, two circles); sketch chamfers.
- Text: multi-line labels, text on a path, shaping (ligatures, complex
  scripts), fonts beyond the two bundled ones.
