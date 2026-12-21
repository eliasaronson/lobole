# Proved bounds on nonlinear stacks, and PMI checked by NIST's analyzer

What is left of the stack-up and PMI round. Statistical stack-ups (RSS and
Monte Carlo beside worst case, and a `stack_up` requirement) and semantic
PMI in STEP (datum features and frames on the part, written through XCAF
with the size and distance tolerances, a drawing note drawing the part's)
are built: docs/tolerances/README.md#statistical-stack-ups,
docs/tolerances/README.md#geometric-tolerances and
docs/interchange/README.md#pmi.

## Proved bounds on a nonlinear stack

**What `stack_up` is today**
(docs/tolerances/README.md#statistical-stack-ups). `tolstack::Sum` is
strictly linear: every term is a length (a distance between two faces, or a round face's
diameter), its coefficient is +1 or −1 (`subtract`), and worst case is the
sum of the band ends chosen by sign. For such a stack worst case is exact,
RSS is exact under its convention, and Monte Carlo (built: splitmix64 in
`src/core/Rng.h`, normal terms truncated at their bands) adds only the tail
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

## The exported PMI against the CAx-IF practices

Not yet done, by hand and once, not in a suite: the block of
`tests/test_step_export.cpp`'s `[pmi]` case (a Ø20 H7 bore, a 60 mm
+0.05/−0.02 length, datums A and B, flatness 0.05 on A, a Ø0.1 Ⓜ position
to A|B) exported and opened in NIST's STEP File Analyzer and Viewer, which
checks semantic PMI against the CAx-IF recommended practices, and compared
with the NIST MBE PMI test cases for the same constructs. The analyzer is a
Windows program and was not available where the round was built; what it
reports goes into docs/interchange/README.md#pmi. The writer is
OpenCASCADE's (`STEPCAFControl_Writer`'s AP242 GD&T), so a finding is most
likely one to report upstream or to work round in `SaveSTEPModel`.
