# Statistical stack-ups and semantic PMI in STEP

Two gaps in what the app says about tolerances. `stack_up` answers worst
case only (docs/tolerances/README.md#checks), which on a chain of five or
more terms overstates the spread a shop actually sees, so a designer either
tightens bands that do not need it or overrides the answer by hand. And a
STEP export carries none of the tolerances the model holds
(docs/interchange/README.md#exporting-step): the bore is `Ø20 H7` in the
app and on the drawing, and a plain cylinder in the file a supplier's CAM,
CMM or PLM reads.

## Part 1: RSS and Monte Carlo beside worst case

### The problem

`tolstack::Sum` (src/core/ToleranceStack.{h,cpp}) adds each term's measured
nominal and its band's deviations. Nothing estimates how the stack is
distributed, so nothing says how often a gap closes.

### Shape of the fix

`stack_up` answers all three methods every time, from the same resolved
terms; they cost microseconds, and a caller comparing them should not need
three calls.

- **The convention, stated.** A term's band `[lower, upper]` is taken as the
  ±3σ range of a process centred in it: mean `nominal + (lower + upper)/2`,
  σ = `(upper − lower)/6`. That is the textbook RSS convention (Cp = 1); it
  is dimensionless and derived from the band itself, so it carries no
  literal in mm (docs/ui/tool-sessions.md#defaults-and-refusals). It is
  written in the answer's note. A term may say `distribution: "uniform"`
  instead (σ = half band / √3), the honest choice when nothing is known of
  the process — a printed press, a bought part's catalogue band. Anything
  else is refused naming `normal` and `uniform`.
- **Worst case** is unchanged.
- **RSS**: mean = the signed sum of the term means (a subtracted term
  subtracts its mean, so an asymmetric band shifts the stack the right
  way), and `min`/`max` = mean ∓ 3·√Σσᵢ². With every term normal this is
  the familiar √Σhᵢ² on the half bands.
- **Monte Carlo**: `trials` (default 100 000: the standard error of a 1 %
  tail fraction is then 0.03 %) and `seed` (default 1, always answered so a
  run replays). Each term is sampled from its distribution, a normal one
  **truncated at its band** — a part outside its tolerance is rejected at
  inspection, not assembled — so no sample lies outside worst case. It
  answers the sample mean, σ, the 0.135th and 99.865th percentiles (the
  ±3σ equivalents) and the extremes sampled.
- **Deterministic everywhere.** `std::normal_distribution` and
  `uniform_real_distribution` are implementation-defined, so libstdc++ and
  the macOS build's libc++ would draw different samples from the same
  seed. The sampler is splitmix64 (the one src/core/mesh/Fit.cpp already
  carries, moved to `src/core/Rng.h`) with its own uniform-from-bits and
  Box–Muller, rejection for the truncation. Bit-identical on one platform;
  across platforms the libm's last ulp may differ, so tests compare with a
  tolerance.
- **Limits.** `limits_mm: {min?, max?}` states what the stack must stay
  within (a gap ≥ 0). Each method then says whether it does, and Monte
  Carlo answers `outside_fraction` and `outside_ppm`. Without it, nothing
  is judged.
- **A requirement on a stack.** A new measure kind `stack_up` on a part
  (docs/requirements/README.md#measures): `{document, terms, method:
  worst_case | rss | monte_carlo, quantity: min | max | outside_ppm,
  trials?, seed?, limits_mm?}`, measured through the `stack_up` RPC in
  process like every other kind; `outside_ppm` needs `limits_mm`, refused
  without. Its input hash is the part's `PartKey` — which already hashes
  every tolerance (`HashPartExtras`, src/remote/InputKeys.cpp), so a band
  edited makes it stale — plus the terms, method, trials and seed. Bounded
  like any number (docs/requirements/README.md#bounds): `at_least {value: 0}`
  on a gap's `min`.
- Correlation stays out, as the note already says; no format change (the
  distribution is the call's, not the tolerance's).

### Files

src/core/ToleranceStack.{h,cpp} (`Term::distribution`, `Result` gains
`rss` and `monteCarlo`; `tolstack::Sum` keeps its refusals),
`src/core/Rng.h` (new, from src/core/mesh/Fit.cpp),
src/remote/RemotePrintFit.cpp (the `stack_up` row: `trials?`, `seed?`,
`limits_mm?`, a term's `distribution?`),
src/remote/results/PrintFitResults.h (`StackUpAnswer`, and `rpc.py` /
`rpc-surface.json` remade), src/remote/RemoteRequirements.cpp (the measure
kind, its keys and refusals).

### Verification

`tests/test_tolerances.cpp` `[tolerances]`, on the shaft fixture whose
nominals are exact, every number by hand:

- RSS: ±0.1 and ±0.2 give ±0.2236 (√0.05) about 60; a `+0.2/−0.1` band
  shifts the mean +0.05 with half band 0.15, and subtracting that term
  shifts it −0.05; two uniform ±0.1 give ±0.2449 (3·√(2·0.01/3)).
- Monte Carlo against closed forms: two uniform ±h sum to a triangle, so
  the fraction above `+h` is exactly 1/8 — the run is within 4 standard
  errors (0.0042 at 10⁵ trials); a normal term truncated at ±3σ has
  σ = 0.98658·h/3 (1 − 6φ(3)/(2Φ(3) − 1) under the root), and the sampled
  σ of a two-term stack is within 1 % of √Σ of those. Every sample within
  worst case; the same seed gives an identical answer, another seed a
  different one inside the error.
- Refusals: an unknown `distribution`, `trials` < 1, `outside_ppm`
  without limits.
- `tests/tolerances_smoke.py`: the RPC answers all three, `limits_mm` in
  and out, a refused term changing nothing. A requirement smoke beside the
  existing ones: `stack_up` passing, then failing and going stale after a
  `set_tolerance` widens a band.

### Follow-up, not in this part: proved bounds on a nonlinear stack

**What `stack_up` is today.** `tolstack::Sum` is strictly linear: every
term is a length (a distance between two faces, or a round face's
diameter), its coefficient is +1 or −1 (`subtract`), and worst case is the
sum of the band ends chosen by sign. For such a stack worst case is exact,
RSS is exact under its convention, and Monte Carlo adds only the tail
fraction. It refuses fewer than two terms, an unknown id, a term that no
longer resolves, a printed press with no profile band, and a class that
does not apply to the measured size. It does not check what it assumes:
that every term lies along one direction. A distance measured at 30° to the
stack's axis is added at its full length, and nothing says so. There is no
angular tolerance to add either: `Tolerance` holds sizes and distances
only.

**The problem.** A gap that depends on an angle (a pin located along an
arm whose angle is toleranced, so the gap goes as `L·cos θ`) or on a
product of terms is not a sum. Its worst case is not at the band ends
chosen by sign, and can be inside the box (a `cos θ` about θ = 0 is
largest at θ = 0, not at either end). Monte Carlo would estimate its
spread, but an estimate of an extreme is not a bound: samples of a chain
of several terms seldom land near the corner where the extreme is, and
never say they missed it.

**What would be built.**

- **Angle terms**: `Tolerance` gains an angle between two planar faces,
  `lower_deg`/`upper_deg`, its nominal measured as a distance's is
  (`set_tolerance {…, angle: true}`), a `vNEXT` format change
  (docs/versioning/format.md#a-bump-takes-its-number-when-it-lands).
- **A stated gap function**: `stack_up {terms, gap?}`, `gap` an expression
  in the expression language (docs/variables/README.md#the-expression-language,
  trig in degrees) over the terms' names (`t1`, `t2`, …, or the name each
  term is given). Without `gap` the stack is today's signed sum. As the
  chain is stated and not inferred, so is its geometry: the person writes
  `t1*cos(t2) - t3`, and the answer shows the formula it evaluated.
- **Distances not along one direction are refused** without `gap`: each
  distance term's direction is measured (`Measure::DistanceDetailed`'s two
  points), and a chain whose directions are not parallel within the
  kernel's angular tolerance (`Precision::Angular`) is refused naming the
  two terms and the angle between them, with "state the gap as a function
  of the terms".
- **A proved bound**, in two steps, over the box of term bands:
  1. **Monotonicity.** The gradient of the gap is evaluated over the whole
     box in interval arithmetic (forward-mode, on the same parse tree). Each
     term whose partial derivative's interval excludes zero is monotone
     there, and its extreme sits at one band end, chosen by the sign; a
     stack monotone in every term is exact at one corner, as a linear stack
     is. A linear stack with fixed non-unit coefficients is this case.
  2. **Branch and bound** for the rest: the gap's interval enclosure over a
     box is an outer bound; the box is bisected on its widest
     non-monotone term, a box whose enclosure cannot beat the best value
     attained at a point is dropped, and it stops when the outer bound is
     within `tolerance_mm` (default a thousandth of the stack's worst-case
     spread, derived from the bands) of the best attained value, or at a
     fixed count of boxes. The answer is `bound: {min, max}` (proved: the
     true extreme lies inside) and `attained: {min, max, at}` (a point of
     the box where it was reached), and their difference is the bound's
     slack, said as a number; a stack stopped by the count says so and
     answers the wider bound, never the attained one as the bound.
- **Interval arithmetic** is new, `src/core/Interval.h`: outward rounding
  (`std::nextafter` on each result, so a bound never shrinks by a rounding),
  `sin`/`cos`/`tan` on intervals that know their extrema inside the range,
  `sqrt` refused on a negative part, `tan` refused across a pole, and an
  `EvaluateInterval` beside `CompiledExpr::Evaluate`
  (`src/core/Expression.{h,cpp}`). Division by an interval holding zero is
  refused naming the term, not widened to infinity.
- RSS on a nonlinear gap is the first-order one (the gradient at the
  nominal), and says `linearized: true`; Monte Carlo evaluates the gap at
  each sample, exactly.

**Verification** (`tests/test_tolerances.cpp`, `tests/test_interval.cpp`):

- `gap = t1*cos(t2) - t3`, `t1` 50 ± 0.1, `t2` 30° ± 0.5°, `t3` 40 ± 0.05:
  monotone in every term over the box, so `bound` equals `attained`, at the
  corner the signs choose: max 50.1·cos 29.5° − 39.95, min 49.9·cos 30.5° −
  40.05, to 1e-9, with no bisection.
- `gap = t1*cos(t2)`, `t2` 0° ± 1°: not monotone in `t2`. The max is
  inside, `t1`'s upper end times cos 0, and the corners alone give
  `t1`'s upper end times cos 1°, too small; the bound must enclose 50.1 and
  `attained.max` reach it within `tolerance_mm`.
- A Monte Carlo of each case lies inside `bound`, and on the second its
  sampled max is short of the attained one: the reason the bound exists.
- Interval primitives against their definitions: outward rounding encloses
  the exact result on ranges that straddle a representable boundary, `sin`
  over a range containing 90° reaches 1, refusals for `sqrt` of a negative
  part and `tan` across 90°.
- A non-collinear chain without `gap` refused, naming both terms and the
  angle; the same chain with `gap` answering.

## Part 2: semantic PMI in the STEP file

### What the model holds today

- **Size and distance tolerances** on faces (`Tolerance`,
  src/core/Document.h; docs/tolerances/README.md#the-stored-tolerance): a
  round face's ISO 286 class or explicit band, the distance between two
  faces, a printed press.
- **Datum features and feature control frames exist only on drawings**:
  `datum` and `fcf` notes (`FeatureControlFrame`, `GeoSymbol`,
  src/core/drawing/DrawingDocument.h;
  docs/drawings/README.md#feature-control-frames), whose leaders end on a
  *projected* edge of one view, and whose datum letters belong to the
  sheet. An edge borders two faces and two sheets may letter differently,
  so a drawing note does not name the face a STEP datum or tolerance must
  sit on. Semantic PMI needs the GD&T on the model.

The export already goes through XCAF (`CADKernel::SaveSTEPModel`,
src/cad/CADKernel.cpp), writing per-face colours on sub-shape labels by
the body's `TopExp_Explorer` face index, and src/ui/StepExport.cpp already
switches the schema to AP242 for one write when a mesh body needs it
(docs/interchange/README.md#mesh-bodies). Semantic GD&T rides on both.

### Shape of the fix

1. **GD&T on the part.** `GeoSymbol`, `MaterialModifier`,
   `FeatureControlFrame`, `GeoSymbolRules`, `ValidateFcf` and
   `ValidateDatumLetter` move from DrawingDocument.h to
   `src/core/GeometricTolerance.h`, so the document can hold them. The
   `Document` gains, beside its tolerances and like them outside the
   regeneration hash (a GD&T edit rebuilds nothing):
   - `DatumFeature {id, letter, ref}` — one face; a letter once per part.
     Called a datum *feature* throughout, since "datum" already names the
     reference planes and axes (tests/test_datum.cpp).
   - `GeometricTolerance {id, refs, fcf}` — one or more faces (a position
     on a pattern of bores is one frame on all of them). Every datum letter
     the frame names must be one of the part's datum features, refused
     naming the ones it has; clearing a datum feature a frame names is
     refused naming the frame — the drawing's own rules, from the same
     functions. An unresolved face is kept and listed, as a tolerance's is.
   - RPCs in src/remote/RemotePrintFit.cpp: `set_datum_feature {feature_id,
     element, letter, part?}`, `set_geometric_tolerance {faces, symbol,
     tolerance_mm, diameter?, modifier?, datums?, part?}`, both listed by
     `list_tolerances` and cleared by `clear_tolerance {id}`; undoable
     commands beside `SetToleranceCommand` (src/core/Command.h).
   - The Measure tool's tolerance editor (src/ui/TolerancePanel.cpp) gains
     a geometric mode on the same picks: symbol, zone, Ø and modifier where
     `GeoSymbolRules` allows them, datums from the part's letters.
   - A drawing `datum` or `fcf` note may name one (`gdt`: its id) and then
     draws its letter or frame from the part when it is resolved, as a
     diameter callout reads its tolerance (docs/tolerances/README.md#drawings);
     a note without it is drawn as today.
   - Format: `vNEXT` (docs/versioning/format.md#a-bump-takes-its-number-when-it-lands),
     goldens `tests/golden/vNEXT-geometric-tolerances.json` and
     `tests/golden/drawing/vNEXT-gdt-note.json`.

2. **The writer.** `CADKernel::StepPart` gains plain kernel structs (no
   core types): datum features, dimensions and geometric tolerances, each
   naming its faces as `(body, face index)` in explorer order — the
   convention `faceColors` already relies on through the bake and
   `StepReady`. `SaveSTEPModel` turns them into XCAF through
   `XCAFDoc_DimTolTool`:
   - a **size tolerance** → `XCAFDimTolObjects_DimensionObject` of type
     `Size_Diameter` on the round face, the measured nominal as its value,
     a class as `SetClassOfTolerance(hole, letter, grade)` (uppercase is
     the hole) and an explicit band as `SetLowerTolValue`/`SetUpperTolValue`,
     expressions written as their values;
   - a **distance tolerance** → `Location_LinearDistance` between its two
     faces' labels;
   - a **datum feature** → `AddDatum` named by its letter, `SetDatum` on
     the face;
   - a **frame** → `XCAFDimTolObjects_GeomToleranceObject` of the matching
     type (the fourteen map one to one; circularity is
     `CircularityOrRoundness`), the zone as its value, Ø as
     `TypeOfValue_Diameter`, Ⓜ/Ⓛ as the material requirement modifier,
     its datums bound with `SetDatumToGeomTol` in order, primary first.
   - The writer runs with `SetDimTolMode(true)` and AP242
     (`write.step.schema` 5), set and put back under `DataExchangeMutex`
     where the mesh case already does it — one "needs AP242" decision for
     both. A file with no PMI and no mesh is written as today.

3. **What is exported.** src/ui/StepExport.cpp fills the structs from each
   exported part's tolerances, datum features and frames, resolving each
   `ElementRef` through the element map to its body and face. In an
   assembly, PMI is written once per part product. `export_step` takes
   `pmi?` (default true: a part that carries tolerances should say so in
   its file; `false` writes the geometry alone, for a reader that wants
   AP214) and answers `pmi {schema, datums, dimensions, tolerances,
   not_written: [{id, why}]}`. Nothing is dropped without a row: a printed
   press (its band is the print profile's allowance, not a specification
   a supplier can hold), a face that no longer resolves, a part written as
   a mirrored or assembly-cut product (its faces were remade), a frame
   naming a datum feature that was itself not written.

**Reading PMI from a STEP import is out of this plan.** An imported body
gets its own element names, and turning the file's GD&T into tolerances
on them is a mapping of its own; the importer still reads product colours
only.

### Files

src/core/GeometricTolerance.h (new, from src/core/drawing/DrawingDocument.h),
src/core/Document.{h,cpp}, src/core/Command.h,
src/core/io/Serialization.cpp (where tolerances are written),
src/core/io/SerializationInternal.h (`kVersionPending`),
src/core/drawing/{DrawingDocument.h, DrawingCallout.cpp, DrawingValidate.cpp}
and the drawing note's serialization, src/cad/CADKernel.{h,cpp},
src/ui/StepExport.cpp, src/ui/TolerancePanel.cpp,
src/remote/RemotePrintFit.cpp and its results header, the `export_step`
row, docs/versioning/format.md's *Pending changes*.

### Verification

- `tests/test_step_export.cpp` `[step][pmi]`, written and read back the way
  the face-colour case is (`STEPCAFControl_Reader` with `SetGDTMode(true)`,
  then `XCAFDoc_DimTolTool`): a block with a Ø20 H7 bore, a 40 mm
  `+0.05/−0.02` distance, datum features A and B on two faces, flatness
  0.05 on A's face and a Ø0.1 Ⓜ position on the bore to A|B. Assert the
  counts; the dimension's type, value 20, class H / IT7 / hole; the
  distance's bounds; each datum's name; the frames' types, zone values, Ø,
  Ⓜ and datum order; and that every object's reference label is the right
  face, found by its centre and area as the colour test finds its face.
  The file's header names an AP242 schema; one with no PMI does not.
- The same model in an assembly placed twice: one set of objects, on the
  part product. A printed press, a dangling ref and a mirrored placement
  each in `not_written` with its reason.
- `tests/test_tolerances.cpp`: datum features and frames stored, replaced,
  undone, refused (a letter twice, a frame naming a missing letter,
  clearing a named datum feature), rebuilding nothing; the goldens through
  `test_golden.cpp`. `tests/drawing_frames_smoke.py`: a note naming a
  model frame redraws when the frame's zone changes.
- `tests/step_roundtrip_smoke.py`: `export_step`'s `pmi` answer, and
  `pmi: false` giving the file it gives today. A GUI test,
  `tolerance/a_frame_from_the_panel`, sets a datum feature and a frame by
  clicking.
- By hand, once, not in a suite: the exported block opened in NIST's STEP
  File Analyzer and Viewer, which checks semantic PMI against the CAx-IF
  recommended practices, and compared with the NIST MBE PMI test cases
  for the same constructs; what it reports goes into the docs.

## When it lands

docs/tolerances/README.md (#checks, *Not built*: statistical stack-up and
geometric tolerances leave it), docs/requirements/README.md#measures,
docs/interchange/README.md#exporting-step, and
docs/drawings/README.md#feature-control-frames (a note on a model frame).
