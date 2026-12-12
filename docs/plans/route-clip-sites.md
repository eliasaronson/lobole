# Clip sites on the car

## Problem

The app finds where clips can hold a run and places them
([routing](../assemblies/routing.md#clip-sites): `route_clip_sites`,
`clip_route`, Find clip sites in the Route panel), and a span can state
its own length ([flexible routes](../assemblies/routing.md#flexible-routes)).
The car's generator does neither yet:

- **Where a clip can go is searched outside the app.**
  `generators/fs_ev/fs_loom._candidates` walks a run in 10 mm steps and, at
  each, tries every frame tube: near enough for a tab or a fin, the clip's
  bore along the run, off a corner, clear of the TS wiring, not through
  the firewall. `fs_systems.clips`, `wall_clip` and `plate_clip` check
  that a hose stands exactly a clip's reach off a wall and place the ear's
  hole; `fs_brakes.line_plan`, `straight_point` and `line_clip` put a hard
  line's clips on its straights, between its bends' tangent lengths. All
  of it runs on the generator's copy of the frame and the walls, before
  the route exists.
- **The coolant hoses to the hub motors are two routes each**, split at
  their last clip so the moving tail alone carries a cut length.

## Shape of the fix

The generator asks the app. Each loom branch, hose and brake line is made
as a route between its ports, then `route_clip_sites` on the built frame
and walls (`on` the frame tubes and the panels a clip may be fixed to,
`keep_clear` the TS wiring and the firewall, the clip part the generator
already makes, with its `seat` and `bolt` Frames) gives its sites, and
`clip_route` places them -- bolted where the generator bolts them today,
with a spacer part where a site stands off. Each coolant hose to a hub
motor becomes one route whose tail span states its length (`spans`).

What a site needs that the app does not judge stays the generator's, as
an `on`/`keep_clear` choice: which tubes take a tab, which panels may be
drilled.

## Files

- generators/fs_ev/fs_loom.py: `_candidates` and its callers replaced by
  `route_clip_sites` / `clip_route`.
- generators/fs_ev/fs_systems.py: `clips`, `route_clip`, `wall_clip`,
  `plate_clip`.
- generators/fs_ev/fs_brakes.py: `line_plan`'s clips, `straight_point`,
  `line_clip`.
- generators/fs_ev/stage_systems.py: the hoses split at their last clip
  become one route with a stated tail.
- docs/assemblies/routing.md: the known limit "The car still splits its
  hoses" goes.

## Verification

- The loom's and hoses' clips come from `route_clip_sites` on the built
  frame; every route's `clip_spacing` passes, each clip is held in
  `check_attachment`.
- Each coolant hose to a hub motor is one route with a stated tail, and
  `route_report` over the corner studies answers as the two routes did.
