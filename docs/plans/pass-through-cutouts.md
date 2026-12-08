# Openings where something passes through a panel

## Problem

A hose through a firewall, a loom through a cover, a wishbone through a
body panel and a bracket through a shield each need a hole in the panel,
sized to what passes with a gap round it. The app cannot make one: a part
cannot read assembly geometry
([in-context editing](../assemblies/README.md#in-context-editing)), so the
hole is a sketch at coordinates somebody computed, and it stays where it
was when the route or the part moves.

`generators/fs_ev/` computes them all itself, from its own copies of the
geometry rather than from the built model:

- `fs_systems.firewall_crossings` and `stage_controls.firewall_crossings`
  intersect each route's polyline with the firewall's plane and size a
  grommeted hole, widened for a run that crosses at an angle;
  `stage_controls.firewall_notches` does the same for brackets at the
  panel's edge.
- `fs_systems._sheet_cutouts` samples every body of every part, keeps what
  lies in a sheet's slab and cuts a rectangle round it; `_merge_openings`
  and `_split_openings` join overlapping cut-outs and tell a hole from a
  notch.
- `fs_bodywork.openings` / `panel_openings` do it over every pose of the
  suspension: discs round each obstacle in the panel's plane, their hull,
  neighbours merged.

The loom moving where it climbs through a cover reruns the bodywork stage,
because the hole is the bodywork's input and not the route's consequence.
Fastener holes through sheets (`_sheet_bolt_holes`) are
[auto-attachment.md](auto-attachment.md)'s.

## Shape of the fix

An **opening** is an object of the assembly, like a route: it names a
panel and what passes through it, is solved after the mates and the
routes, and writes its result into the panel's part as one feature. The
part stays a pure function of its own file; keeping the feature current is
the assembly's job, as a route's part is.

### The object

`Opening` (`src/core/Occurrence.h`, in `AssemblyDocument` beside `Route`,
the same id space, snapshotted by assembly undo):

- `panel`: `{occurrence, inner_path?, body?}`, the part that is cut and,
  in a multi-body part, which body.
- `through`: a list of `{route}` (a route id; `branch?` on a tree) and
  `{occurrence, inner_path?}` (a part, or a sub-assembly for everything in
  it).
- `clearance_mm`: the gap left all round. Unset, a route's own
  `clearance_mm`; with neither stated the call is refused, since no gap
  is right for every panel.
- `shape`: `round` (the smallest circle round the passing section),
  `outline` (the section offset by the clearance) or `rect` (its box in
  the panel's own directions). A route defaults to `round`, a part to
  `outline`.
- `allowance`: `{for: "grommet" | "edge_trim", part?}`. With `part`, a
  placed part with a route point whose block states the hole it is fitted
  in (`panel_hole_mm`, new beside `bore_mm`): the opening is that hole,
  and `clearance_mm` is not read. Without, `mm` states what the trim adds.
- `min_web_mm`: two openings of one panel left with less material between
  them are made one. Unset, twice the panel's thickness there.
- `study`, optional: a motion study; the opening is then the union over
  its samples.
- transient: `error`, the last result, its key.

### The solve

`opening::Build` (`src/core/Opening.{h,cpp}`), pure, after the routes in
`ui::SolveActiveAssemblyReport` (`ui::SyncOpenings` beside `SyncRoutes`):

1. **The slab.** The panel body's two faces where each thing crosses it:
   the body's entry and exit along the passing direction. A sheet-metal
   body's thickness is its rule's; any other body's is measured there. A
   crossing at a bend is refused naming the bend.
2. **The section.** A route: its solved centreline's crossings of the
   body (each a point and a direction), the tube's disc carried along the
   direction through the slab, so a run crossing at an angle leaves an
   ellipse. A part: its bodies' meshes within the slab projected onto the
   panel's face. Both are 2D regions in the face's plane (Clipper2, as the
   section measures use it).
3. **The outline.** The region grown by the clearance and the allowance,
   then shaped (`round`, `outline`, `rect`); regions of every opening of
   the same panel nearer than `min_web_mm` are united. A region that
   reaches the panel's edge is a notch, with nothing special to say: the
   cut removes what the outline covers.
4. **Over a motion.** With `study`, steps 1-3 at every sample
   (`route::PosedAt`, the run as `route::OverMotion` builds it there), the
   regions united.

Something in `through` that does not cross the panel is an error on the
opening, naming it and its distance from the panel; the feature keeps its
last outline, as a route's part keeps its last run.

### The feature

The result is written to the panel's part as an `Opening` feature
(`src/core/features/OpeningFeature.{h,cpp}`): `owner: {assembly, opening}`
and the outlines as a snapshot in the part's frame (a plane and closed
loops of lines, arcs and whole circles). `Execute` reads only the
snapshot: it cuts the loops through the body from one face to the other;
on a sheet-metal body it cuts as `NormalCut` does, so the flat pattern and
its DXF carry the opening.

- One feature per panel body holds every opening of it from one assembly,
  so merged openings are one loop. It sits last in the part, before a
  `FlatPattern` where there is one.
- It is written only when its outlines differ from what the part holds,
  compared at 0.01 mm, so a solve that moves nothing regenerates nothing.
- Its content is the assembly's: an RPC or a panel edit that changes it is
  refused naming the opening, through the check route parts use.
- A panel part placed more than once is cut once; `list_openings` says
  which other placements show the cut. A panel in two assemblies takes a
  feature from each.
- The part opens, exports and flattens without the assembly.

### What follows it

- **A route does not avoid its own opening.** `route::Field` leaves a
  panel out of a run's clearance within the opening's outline of each
  crossing, as it leaves a stop's part out within its stub. The run
  therefore never depends on the cut, and one pass settles: mates, routes,
  openings, the panel's regeneration.
- **A grommet rides.** With `allowance.part`, that occurrence is seated at
  the crossing (the opening's centre on the panel's face, its axis the
  panel's normal), attached to the panel as a fastener rides its hole. The
  route's `fit` row reads the grommet's `bore_mm` at the crossing.
- **The checks.** `list_openings` and each mutating call answer, per
  opening: the outlines, their area, what passes through each, `gap_mm`
  (the least gap actually left, measured on the built bodies), `web_mm`
  to the nearest other opening and to the panel's edge, the panel's open
  fraction, and `error`. A named face the cut splits is reported with the
  mates and seats on it, since a split face holds none of them.

### RPCs and GUI

`add_opening`, `set_opening`, `remove_opening`, `list_openings`
(`src/remote/RemoteRouting.cpp`); the SDK's `Asm.opening(panel, *through,
clearance_mm=...)`. In the GUI, **Opening** on the assembly toolbar: pick
the panel, then what passes; the outline previews on the panel's face and
follows a route being dragged, written on release as the route's part is.
The Model panel lists openings under the panel's occurrence.

### Format

vNEXT: an assembly writes `openings/`, one file each (inline `openings` in
the single-file form); a part may hold an `Opening` feature; a Frame's
`route` block may state `panel_hole_mm`. A row in format.md's Pending
changes; goldens `assembly/vNEXT-opening.json` and
`vNEXT-opening-feature.json` with their `.expect.json`.

## Files

1. Core: src/core/Opening.{h,cpp}, src/core/Occurrence.{h,cpp},
   src/core/features/OpeningFeature.{h,cpp},
   src/core/features/FrameFeature.h (`panel_hole_mm`),
   src/core/RouteField.{h,cpp} (the exclusion), src/core/RouteMotion (the
   posed runs reused).
2. Format: src/core/io/SerializeAssembly.cpp, SerializeFeatures.cpp
   (`kFeatureTypes`), SerializationInternal.h (`kVersionPending`),
   docs/versioning/format.md.
3. Actions and RPC: src/ui/OpeningActions.{h,cpp} (`SyncOpenings`, the
   feature's write, the edit refusal shared with route parts),
   src/ui/AssemblyActions.cpp (the solve's order),
   src/remote/RemoteRouting.{h,cpp}, api/rpc-surface.json and
   python/lobole regenerated.
4. GUI: src/ui/OpeningTool.{h,cpp}, src/ui/OccurrencePanel.cpp,
   src/ui/RouteLive.cpp (the preview during a drag).
5. Docs: docs/assemblies/routing.md (a section, and its known limits),
   docs/assemblies/README.md (in-context editing's last line),
   docs/sheetmetal/README.md, docs/modeling/README.md (the feature table).
6. The generator: fs_systems.py (`firewall_crossings`, `_sheet_cutouts`,
   `_merge_openings`, `_split_openings`), stage_controls.py (the firewall's
   crossings and notches), fs_bodywork.py (`openings`, `panel_openings`,
   the obstacle lists).

## Stages

| stage | what | agent-days |
|---|---|---|
| 1 | the object, a route through a flat panel, `round`, the feature, format, RPCs | 5 |
| 2 | parts through a panel, `outline` and `rect`, merging, notches, the checks | 4 |
| 3 | sheet-metal bodies (flat pattern, DXF), the route's exclusion | 3 |
| 4 | over a motion study | 3 |
| 5 | grommet and edge-trim allowance, the riding part | 2 |
| 6 | the GUI tool and live preview | 3 |
| 7 | fs_ev adopts it | 3 |

## Verification

- `tests/test_opening.cpp`: a hose square through a plate leaves a circle
  of its diameter plus twice the clearance; at 45 degrees with `outline`
  an ellipse of the right axes, with `round` the circle round it. Moving
  the hose's end moves the hole in the same solve, one regeneration of the
  panel; a solve that moves nothing writes nothing (counted, as
  `test_route.cpp` counts route writes). Two hoses nearer than the web
  make one opening; a bracket at the panel's edge makes a notch. A route
  that no longer crosses errors the opening and leaves the cut. No
  clearance on either refused. A crossing on a bend refused.
- The route with `clearance_mm` through its own opening keeps the run it
  had without the panel, and still fails against the panel outside the
  outline (`test_route_field.cpp`).
- Sheet metal: the opening is in the flat pattern and the DXF at the same
  place as on the folded part.
- Over a motion: a link swinging through a panel leaves the union of its
  sections; `gap_mm` holds at every sample.
- A panel edit that touches the feature is refused naming the opening
  (`refused_calls_smoke`); the vNEXT goldens round-trip; a panel part
  opens with no assembly present.
- GUI: `assembly/an_opening_follows_a_dragged_route`.
- fs_ev: the firewall, shield and body panels' openings come from the
  app, the bodywork stage no longer reads `bodywork_systems.json` for
  them, and moving the loom's pass through the TS cover does not rerun
  the stage.
