# Clip sites

## Problem

A route knows how far apart its supports may be (`max_unsupported_mm`, the
`clip_spacing` check) and how much longer than taut it is, and that is all
it can do about where its supports go ([routing](../assemblies/routing.md),
[roadmap](../roadmap.md): "a search for clip sites").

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

## Shape of the fix

A span's own length (`spans`), the direction advice (`route_report
{directions}`) and a stop free to turn (`swivel_deg`) are built
([routing](../assemblies/routing.md#flexible-routes)). What is left: where
clips can go, putting them there, the GUI for all of it, and the car.

### Clip sites

`route_clip_sites` answers where clips can hold a run; `clip_route` puts
them there.

```
route_clip_sites {route, on: [occurrence paths], spacing_mm?, from?, to?,
                  reach_mm?, clip?: {part, frame}, keep_clear?: [paths],
                  study?}
```

- **Where along the run.** The supports wanted are the fewest that leave
  no stretch between stops longer than `spacing_mm` (unset: the route's
  `max_unsupported_mm`; neither stated is refused). Each has a window
  along the centreline in which it may sit without breaking the spacing on
  either side.
- **Where a clip may sit at all.** Not within the stub of a stop; on a
  rigid line only on a straight, its bends' tangent lengths and the clip's
  own width away from each end (`clip_off_straight`'s rule made a
  constraint); on a hose or cable only where the run's direction turns
  less than the clip's bore allows over its width.
- **What it is fixed to.** Within each window the centreline is walked
  and the bodies under `on` are asked through the route's field
  (`route::Field`, the meshes the clearance check already has): the
  nearest point of each body, the surface normal there, and the offset
  from the run. A candidate is a point of the run with a surface within
  reach whose normal is square to the run within the clip's tolerance.
  `reach_mm` is how far the clip's seat stands from its bore's axis: with
  `clip`, read off that part (the distance from its route point to its
  mounting face, a frame of the part); without, required.
- **Each candidate answers** `{at_mm, s_mm, direction, on: <path>, face?,
  foot_mm, normal, offset_mm, stand_off_mm, clearance_mm, spans_mm:
  [before, after]}`: `stand_off_mm` is what a spacer or a tab must make up
  when the surface is further than the clip reaches (0 when it seats), and
  `clearance_mm` the clip's own gap to every body under `keep_clear` (the
  route's `clearance_to` paths, meaning the same). Candidates that break a
  rule are left out; `rejected: true` lists them with the rule.
- **The answer** is per support: its window and its candidates, best first
  (seated before stood off, then nearest the window's middle), and
  `chosen`, one per support such that the spacing holds. A window with no
  candidate is listed under `unsupported` with the nearest surface and why
  it was not taken, and the longest stretch that leaves.
- **With `study`**, a candidate on a part that moves relative to the run's
  stops is scored over the samples; one whose span would fold or go under
  its radius at a sample is rejected naming the sample.
- The search reads the model and changes nothing.

`clip_route {route, sites | spacing_mm + on, clip: {part, frame}}` is the
mutation: for each site it places one occurrence of the clip part with its
bore on the run and its seat toward the surface, inserts the route point
as a stop where it falls (`insert_route_node`), and joins the clip to the
surface where it seats (a `clip` joint mate where they touch,
[auto-attachment.md](auto-attachment.md)) or bolts it through
(`fit_fastener {through}`) when `fasten: {size}` is given. A site with a
stand-off is refused unless `spacer: {part}` names what fills it. One undo
step; refused whole when any site fails, with `dry_run` for the plan. A
hose's run then passes through the new clips: the answer is the route as
`list_routes` gives it, with its checks.

In the GUI the Route panel's `clip_spacing` row, when it fails, offers
**Find clip sites**: the candidates are drawn on the run as ghost clips,
the chosen ones solid; a click toggles one, and Place runs `clip_route`.

## Files

1. Sites: src/core/RouteSites.{h,cpp} (windows, the rules, candidates:
   pure, reading a `route::Field`), src/core/RouteField.{h,cpp} (nearest
   point with its normal and face), src/ui/RouteActions.{h,cpp}
   (`ClipRoute`), src/remote/RemoteRouting.cpp (`route_clip_sites`,
   `clip_route`).
2. GUI: src/ui/RoutePanel.cpp, src/ui/RouteTool.cpp, src/ui/RouteLive.cpp.
3. Docs: docs/assemblies/routing.md (flexible routes, checks, known
   limits, not built), docs/roadmap.md (the routes line),
   docs/requirements/README.md (the route kind's rows);
   api/rpc-surface.json and python/lobole regenerated (`Route.sites()`,
   `Route.clip()`).
4. The generator: fs_loom.py (`_candidates` and its callers),
   fs_systems.py (`clips`, `route_clip`, `wall_clip`, `plate_clip`),
   fs_brakes.py (`line_plan`'s clips, `straight_point`, `line_clip`),
   stage_systems.py (the hoses split at their last clip become one route
   with a stated tail).

## Stages

| stage | what | agent-days |
|---|---|---|
| 4 | `route_clip_sites`: windows, rules, candidates on surfaces | 5 |
| 5 | `clip_route`, stand-offs, the joint or bolt | 3 |
| 6 | sites over a motion study | 2 |
| 7 | the GUI: span rows, Find clip sites | 3 |
| 8 | fs_ev adopts it | 3 |

## Verification

- `tests/test_route_sites.cpp`: a hose running 20 mm beside a 1 m plate
  with `spacing_mm` 250 gets three supports, each seated, spans within the
  spacing; a gap in the plate moves a site to its window's edge; a window
  with no surface is `unsupported` with the stretch it leaves; a rigid
  line's sites avoid its bends by the tangent length; a surface along the
  run but square-on to the clip's seat is rejected with that rule; no
  spacing on either refused. The search leaves the document's version
  where it was.
- `clip_route`: the clips placed pass `fit` and `clip_spacing`, each is
  held in `check_attachment`, one undo removes clips, stops and joints
  together; a site needing a spacer refused with nothing placed
  (`refused_calls_smoke`).
- GUI: `route/clip_sites_are_found_and_placed`,
  `route/a_span_takes_its_own_slack`.
- fs_ev: the loom's and hoses' clips come from `route_clip_sites` on the
  built frame, each coolant hose to a hub motor is one route with a stated
  tail, and `route_report` over the corner studies answers as it did.
