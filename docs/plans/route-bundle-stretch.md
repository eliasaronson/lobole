# A bundle is exempt where its runs share, not along its length

Two limits of [routes keep clear of each
other](../assemblies/routing.md#routes-keep-clear-of-each-other).

## The problem

1. **Bundling is all or nothing.** `route::Bundled` answers for a pair, and
   a bundled pair (one naming the other in `bundled_with`, or a stop of
   each at one point along one axis) is left out of `TubeLeaves` and
   `PairGaps` whole. Two hoses through one clip that part ways after it
   are never held apart again, and `least_route_gap` and the
   `route_clearance` row do not see them at all.
2. **Several routes meeting at one point.** Not written down yet: find the
   count of routes crossing at one place that the later ones cannot clear,
   and why, with a test that stacks them.

## The shape of the fix

### The shared stretch

A pair is exempt only along the **stretch the two runs share**, read on
the earlier run (its run is fixed while the later one solves):

- **Shared stops.** A stop of the later route and a stop of the earlier
  that stand at one point along one axis (one bore holds both, as
  today), or -- for a pair one of which names the other in
  `bundled_with` -- any stop of each nearer the other than the pair can
  keep clear there (centre to centre under both radii plus the pair's
  clearance: a double clip, two unions side by side).
- **Around each**, along the earlier run: the stop's stub (the later
  route's, the clip's width; a diameter and a half without one) plus a
  **lead**: the shortest run over which two tubes leaving one clip side by
  side can come apart by the pair's clearance, each bending away from the
  other at its own minimum radius
  (`offset(s, R) = R (1 - cos(s/R))`, straight past a quarter turn; solved
  for the two offsets summing to both radii plus the clearance, less how
  far apart the two stops already are). No literal: the clip's width, the
  diameters, the bend radii and the clearance.
- **Between two shared stops** consecutive along the earlier run: the whole
  span. Two runs held in the same bores at both ends of a span lie
  together between them.

The earlier tube carries its shared stretches per segment
(`TubeLine::shared`); a point of the later run is not measured against it
where the earlier run nearest it is in their shared stretch. Everywhere
else the pair is measured, steered, and reported as any pair:
`route_clearance` and `least_route_gap` give the gap outside the stretch.
`route::Bundled` becomes `route::SharedStretch` (the intervals on each
earlier branch); the field key hashes them, so a stop that moves into or
out of a bundle re-solves the later route.

The later route's diameter and bend radius come from its section, so
`TubeLeaves` takes it (every call site has it). A loom's are its whole
bundle's.

### `bundled_with` with no stop shared

Measured as any pair, along its whole length: a bundle exempts only where
it shares a stop. The `route_clearance` row names it ("`bundled_with`
names 'X', but no stop of the two stands together: measured along its
whole length"), so the name is not taken to have exempted anything. Not
refused: where two stops stand is the parts', and moves as they do, so a
refusal at `add_route` would hold for one placement only.

### Stacking

Reproduce N hoses crossing at one point in a C++ case, find where the
later ones stop clearing and why (the steering point moved off one leaf
at a time, the steer reach, the per-span count). Fix it in the solve
order or the field if the cause is there; otherwise write the limit and
its mechanism into routing.md's known limits.

## Files

- src/core/RouteField.h/.cpp: `SharedStretch`, `TubeLine::shared`,
  `TubeLeaves`/`PairGaps` per stretch, the row's note.
- src/ui/RouteActions.cpp, RouteTool.cpp, src/core/RouteMotion.cpp: pass
  the section.
- tests/test_route_pair.cpp: the stretch (through one clip, parting after
  it: exempt at the clip, measured after it; named with no shared stop:
  measured); the stack.
- tests/route_pair_smoke.py: a shared clip through the RPCs, the row and
  `least_route_gap` outside the stretch.
- docs/assemblies/routing.md: the bundle bullet, the known limits.

## Verification

The C++ cases and the smoke; the car's routes solved from scratch (its
saved runs deleted) before and after, timed by the route pass's log line.
