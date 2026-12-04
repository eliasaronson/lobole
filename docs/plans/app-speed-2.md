# App speed, round 2: what the car stage waits on

The car stage of `generators/fs_ev` spends most of its time in a handful of
app calls. Each is fixed in the app, with the answers unchanged (the same
distance, points, volumes and refusals, bit for bit where a number is
reported), and measured in CPU seconds on the same inputs before and after.

## The problems and the shape of each fix

1. **`measure` between two occurrences asks every body pair.**
   `Measure::DistanceBetween` walks body x body through `ExactDistance`,
   serially, with no pruning: a 27-body steering column against a frame tube
   costs 7.6 s. Fix: order the pairs by their conservative boxes' gap and stop
   at the first pair whose gap is past the best distance; the winner stays the
   nested walk's (smallest distance, ties to the earlier pair).
   `src/core/Measure.cpp`.
2. **A cut runs its boolean on every body of the part.** `ApplyBodyMode`'s
   Cut checks a boolean, its refusal and a classification for each body even
   when the tool's box does not reach it: a 5 mm hole in a 30-body part is
   0.8 s. Fix: a body whose conservative box the tool's does not overlap keeps
   what it was without a boolean, as an untouched one already does.
   `src/core/BodyMode.cpp`.
3. **A boolean's checks run on one core.** `BooleanRefusal` integrates the
   result's volume (the second estimate on every suspect face) and classifies
   faces against the tool one at a time; the volume is needed anyway (every
   mutating reply's digest), so the lever is cores, not skipping it: the
   suspect faces' second estimates and the refusal's per-face checks run in
   parallel, summed and judged in explorer order so the answer is the serial
   one. `src/cad/Integrate.cpp`, `src/core/BodyMode.cpp`.
4. **The no-pair clash sweep leaves a flagged sub-assembly pair to the
   caller.** It reports the two units; the caller then makes one named call
   per leaf pair. Fix: the sweep resolves a flagged pair of units, at least
   one a sub-assembly, to the leaf pairs whose boxes overlap, checked in the
   sweep's mode on its workers, and lists them under the unit pair
   (`leaf_pairs`, each with its id chain for an exact named call).
   `src/remote/RemoteInspection.cpp`, its `describe` row.

## Verification

- Replays of the car's calls on its saved project, before and after, with
  the answers diffed: the mounting's 536 `measure` calls, holes cut in the
  accumulator liners, the front wing rebuilt, the car's sweep.
- Unit tests for the pruned distance (a many-body side whose far bodies are
  never asked, the same answer as the nested walk) and the cut that skips a
  body out of reach (its body untouched, names included); the sweep's
  `leaf_pairs` in the interference smoke.
- `tools/test-fast.sh` on the branch rebased onto main.
- Every stage re-timed on the branch against main's binary.
