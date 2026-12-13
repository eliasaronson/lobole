# Kernel case corpus: the thresholds

The record is built: the kernel cases, the fuzzer, the STEP bake-off and
the action matrix keep what `check_geometry {deep: true}` says of every
body they finish ([the record of real parts](../inspect/README.md#the-record-of-real-parts)).
What is left is to turn the tolerance watch and the deep check from things
a caller may ask for into checks with thresholds.

## The problem

`loose` fails nothing, and `deep` fails nothing a regeneration runs, so a
body can pass every check a tool makes and be wrong. The record shows it
happens on rows that pass: every one of the 65 matrix bodies with a loose
entry and every one of its 160 deep failures came from an action the matrix
judged `pass`. A Fillet, Chamfer or Draft now refuses its own result on
a loose entry past 1e-3 mm
([modeling](../modeling/README.md#a-blend-that-leaves-a-gap-is-refused)),
so its blend and draft rows among them are refused or (the hinge box's
rounds) build clean; the
shells, offsets and imports are what is left for the thresholds.

What the record found (`tools/geometry_record.py summary` over the kernel
cases and the matrix run with `--deep`, a 200-seed fuzz run and the NIST
bake-off; about 30300 bodies):

| tolerance band (mm) | bodies | with a loose entry | failing deep |
|---|---|---|---|
| 1e-7 .. 1e-6 | 19083 | 0 | 15 |
| 1e-6 .. 1e-5 | 351 | 0 | 1 |
| 1e-5 .. 1e-4 | 631 | 1 | 1 |
| 1e-4 .. 1e-3 | 6665 | 5 | 20 |
| 1e-3 .. 1e-2 | 2634 | 12 | 73 |
| 1e-2 .. 1e-1 | 875 | 14 | 21 |
| 0.1 .. 1 | 44 | 15 | 16 |
| over 1 | 21 | 20 | 20 |

- Below 0.1 mm a loose entry is rare (32 bodies) and 31 of those bodies
  fail deep as well: an offset, a shell or a blend whose new vertex lands
  within 2e-4 to 1e-3 mm of a face it does not bound. One is noise: NIST's
  `stc_06` has ten entries at exactly the watch's floor, 1e-5 mm.
- At 0.1 mm and over, 35 of 65 bodies have loose entries and 36 fail deep.
  Some of the rest are right: a kernel case's equal tee round carries
  0.93 mm and passes its hand-worked volume, and fuzz seed 147 carries
  1.19 mm with no loose entry and a clean deep check.
- Most deep failures sit below 0.01 mm, and most of those are `Shell` (67
  of the matrix's 160), then fillets and chamfers: shells of plain boxes
  and cups (`reference/19-shell-box`, `21-shell-cup`), at the shell's
  1e-3 mm tolerance. Whether the analyzer is right about them has not been
  checked against a section, so deep cannot fail a body until it has been.
- Growth over a feature's inputs separates nothing on its own: a blend on
  a 1e-7 mm box routinely leaves 1e-4 to 1e-3 mm (a factor of 1e3 to 1e4,
  the matrix's q0.9 to q0.99), and the grown bodies with a loose entry are
  past 0.1 mm absolute anyway.
- The record has no distance a loose entry reaches across, so the ratio
  of tolerance to that distance cannot be read from it yet.

## The shape of the fix

- A loose entry carries `reach_mm`, the distance from the sub-shape to the
  element it reaches (`BRepExtrema_DistShapeShape` already finds it), so
  the threshold can be a ratio.
- A loose entry whose tolerance is at least 0.1 mm, or at least half its
  `reach_mm`, fails `valid`: 0.1 mm is the band where a loose entry stops
  being the exception.
- A regeneration warns (`regen.warnings`, `src/remote/RemoteHelpers.h`)
  when a feature leaves a body whose max tolerance is at least 0.1 mm and
  100 times its inputs'. A growth factor alone would warn on every blend.
- The watch's floor moves off `100 * Precision::Confusion()` exactly, so
  an entry at 1e-5 mm is not reported.
- `deep` stays diagnostic until its `Shell` failures are checked: a section
  through each flagged shell shows the walls crossing, and shells get
  fixed, or shows the analyzer wrong at 1e-3 mm, and deep then fails a body
  only where it is right.
- The deep check holds its 10 s budget: the analyzer is polled only
  between its stages, and on NIST's `ctc_02` (AP203) it returned after
  65 s, on a hinge box fillet after 48 s.

## Files

- `src/core/Measure.{h,cpp}` (`reach_mm`, the threshold, the floor, the
  deadline), `src/remote/RemoteMeasure.cpp` (the field; its row's
  `describe` text kept to its length), `src/remote/RemoteHelpers.h` (the
  warning).
- `tests/test_measure.cpp`, `tests/geometry_record_smoke.py`.
- docs/inspect/README.md#geometry-checks.

## Verified by

- The planted loose plate fails `valid`; a body at 0.05 mm that reaches
  nothing does not.
- The kernel cases and the action matrix run with the thresholds (and
  `--deep`, for the record to set the next ones from), every
  new failure rowed or explained, and the baseline moves only where a row
  is.
