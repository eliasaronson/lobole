# Kernel case corpus: what is left

Two pieces of the corpus round are not built: a pinned STEP manifest for the
bake-off, and the record that would turn `check_geometry`'s tolerance watch
and deep check from things a caller may ask for into checks with thresholds.

## The problem

`tools/step-bakeoff.py` (`docs/interchange/README.md#the-step-bake-off`) has no
pinned public STEP manifest naming which corpora to run, their SHA-256 digests,
and their reference volumes.

`check_geometry` reports, per body, `max_tolerance_mm`, a `loose` list (a
vertex or edge whose tolerance reaches a face or edge it does not bound),
and with `deep: true` a self-interference test
([geometry checks](../inspect/README.md#geometry-checks)). None of the tools
that build many real bodies asks for either: the kernel case runner, the
fuzzer's end checks, the bake-off and the action matrix call
`check_geometry` without `deep` and drop `loose`. So nothing records what
the watch flags on real parts, and without that record there is no
threshold at which a `loose` entry should fail a body, nor a growth factor
past which a regeneration should warn. A regeneration does not run the
watch at all (`Measure::GeometryChecks` makes it opt-in, and only the RPC
asks).

## The shape of the fix

- A pinned manifest for `tools/step-bakeoff.py`: which public STEP
  corpora, their SHA-256 digests, and reference volumes.
- `tools/kernel_cases.py run`, `tools/fuzz.py run` (its end checks),
  `tools/step-bakeoff.py` and `tools/action_matrix.py run` ask
  `check_geometry {deep: true}` of every body they finish and write what
  comes back -- each `loose` entry, `max_tolerance_mm`, and `deep`'s
  verdict -- into their result rows, beside the row's own outcome.
- From that record, a separate change sets the thresholds: the tolerance
  (or its ratio to the distance it reaches across) past which a `loose`
  entry makes a body invalid, and the factor of tolerance growth over a
  feature's inputs past which a `regen` names a warning
  (`src/remote/RemoteHelpers.h`). The action matrix's baseline moves only
  where a row is explained.

## Files

- `tools/step-bakeoff.py` and its manifest.
- `tools/kernel_cases.py`, `tools/fuzz.py`, `tools/fuzz_design.py`,
  `tools/action_matrix.py` (the record).
- `src/core/Measure.{h,cpp}`, `src/remote/RemoteHelpers.h` (the threshold
  and the warning, in the later change).
- docs/inspect/README.md#geometry-checks, docs/modeling/README.md (random
  designs, the action matrix, kernel cases).

## Verified by

- The bake-off runs the manifest and checks each file's digest before
  reading it.
- Each tool's rows carry the watch's findings: a planted body with a vertex
  tolerance past a neighbouring edge shows in each tool's record, and a
  planted self-crossing body fails `deep` there.
- When the thresholds land: the action matrix and the kernel cases run with
  them, every new failure rowed or explained.
