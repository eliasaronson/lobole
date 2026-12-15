# A mate's range from where the parts first collide

## The problem

A revolute, slider or cylindrical mate may carry a range
(docs/assemblies/README.md#mate-limits), and a designer setting one guesses:
turns the hinge in the Edit Mate window until it looks like it hits, and
types the number. The app knows the geometry, the solver and an exact clash
check; it can find the number.

## The shape of the fix

**Core: `motion::FindRange`** (`src/core/MateRange.{h,cpp}`). Given an
assembly, a mate and one of its DOFs (a revolute's rotation, a slider's
offset, a cylindrical's either -- named), drive that DOF from where it
stands, each way, on a copy of the assembly expanded for flexible
placements, re-solving at every step with the real solve (relations and
loops move what they move). At each step:

- The pairs that moved relative to each other since the start pose (the
  run's relative-motion rule), box-pruned, then classified by the
  collision meshes (`collide::Mesh::Classify`); only an *overlapping* mesh
  pair is asked exactly (`Measure::ContactBetween`, non-destructive).
  Touching is not a clash.
- A pair the mesh calls overlapping is first checked exactly at the START
  pose, once: a pair already clashing there is excluded for the rest of the
  sweep and listed as such, so a standing clash does not stop it at zero.
- The first exact clash brackets the first touch between the step before
  and this one (stepping back over a few kept poses if the mesh missed a
  shallow overlap at the step before). Bisection on the exact check then
  narrows it to a resolution derived from the parts. The limit is the last
  clear value; the answer names the pair, the overlap's volume and centroid
  at the first clashing value.
- A solve that fails (a loop that cannot close, an errored mate) or a
  follower held at its own limit ends that direction: bisected on the solve
  alone to the last value that solves, and named (the mates in error, or
  the limit that held).
- Nothing clashing within the bound is `free`.

The driver's own range is cleared on the copy (it is what is being found).
`motion::WhyNot` on a synthetic study gives the refusals for a driver that
cannot be driven; ball, planar, fastened and unknown mates are refused,
naming the accepted kinds.

**Derived defaults** (CLAUDE.md "Defaults"): a probe solve a hair each way
finds which parts move and the fastest point's travel per unit of the DOF
(mm per rad, or mm per mm). The bound is a full turn for a rotation, and
for an offset the diagonal of the box of everything visible at the start
(past it a moving part has left everything else). The step keeps the
fastest point's travel under half the thinnest box extent of the moving
bodies and of the bodies they can reach (no part passes through another
between steps), with a cap on the step count. The bisection stops when the
fastest point moves less than a thousandth of that thinnest extent. Both
are answered, and `step_deg` / `step_mm` override the step.

**Cost:** box pruning first, then meshes built once per shape and placed by
matrix, exact booleans only to confirm and bisect. The answer counts the
solves, the steps, the pairs screened, the mesh checks, the exact checks
and the seconds.

**RPC: `mate_range`** (`src/remote/RemoteMotion.cpp`), `{mate, dof?:
rotation|offset, step_deg? | step_mm?, apply?, margin_deg? | margin_mm?}`.
Typed result `MateRangeAnswer` (`src/remote/results/MotionResults.h`): per
direction (`max`, `min`) its `state` (`collides | free | locked | limit`),
the value (`limit_deg | limit_mm`), the pair (`a`, `b`, names), where
(`centroid_mm`, `volume_mm3`), or why it locked; `excluded` pairs,
`step_*`, `bound_*`, `resolution_*`, and the cost counts. Like
`motion_clearance` it parks on a `mate_range` job (off the frame, on
copies), and runs in place inside a `batch`. `apply: true` writes the
found range, each end pulled in by the margin, as one undo step through
`ui::ApplyMateRange`, which the GUI shares; an end that is free has no
value to write, and is refused naming it. The query alone changes nothing.

**GUI:** in the Edit Mate window's Limits section, for a revolute, slider
or cylindrical mate: "Find range" per freed value starts the job; the
button becomes a `DrawJobProgress` bar with Cancel while it runs; the
result is shown under it (each end: the value and what it hits, free, or
locked) with "Set as limits", one undo step.

## Files

- `src/core/MateRange.{h,cpp}` (new), `CMakeLists.txt`.
- `src/core/MotionStudy.cpp` and a small internal header
  `src/core/MotionSweepPairs.h`: the run's body placing, mesh and exact
  pair checks, shared rather than copied.
- `src/ui/MotionActions.{h,cpp}`: the job (`StartMateRange`), the
  synchronous path, `ApplyMateRange`; `src/ui/AppState.h`: the last result.
- `src/ui/OccurrencePanel.cpp`: the button, bar, result and Set as limits.
- `src/remote/RemoteMotion.{h,cpp}`, `results/MotionResults.h`: the RPC.
- `python/lobole/rpc.py`, `api/rpc-surface.json`: regenerated.
- docs/assemblies/README.md: a "Finding a mate's range" section under Mate
  limits; the "Not built" line removed.

## Verification

- `tests/test_mate_range.cpp` (`[assembly][limits][mate_range]`): the
  hinge against a stop at a known angle (the angle within the resolution;
  at the limit the exact check finds no overlap, past it by a resolution
  it does); a slider in a slot of known travel; a free arm; a four-bar
  rocker driven until its loop locks; a pair clashing at the start
  excluded and the real stop still found; the refusals.
- `tests/mate_range_smoke.py`: the RPC on a hinge, `apply` with a margin
  as one undo step, and refusals (unknown mate, fastened, ball, a
  cylindrical without `dof`, both step units).
- GUI test `assembly/mate_find_range_sets_limits`: the button, the bar,
  the result, Set as limits.
- The FS suspension (`scratch/fs_ev/suspension.lob`, read-only on a
  scratch port): a wishbone and the steering rack, timed, against the
  ranges the car's README states.
