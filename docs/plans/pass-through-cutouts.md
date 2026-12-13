# Openings where something passes through a panel: what is left

## Problem

An assembly's openings cut a panel where a route or a part passes through
it ([routing.md](../assemblies/routing.md#openings)): the object, a route
or a part through a flat or sheet-metal panel, `round`/`outline`/`rect`,
merging and notches, the checks, the Opening feature and its format, and a
route's clearance through its own opening are built. Four things are not:

- A link that swings through a panel (a wishbone through the body) needs
  the hole the whole swing passes, not the one at the pose the assembly
  stands in.
- A hose through a firewall goes through a grommet, and the hole is the
  grommet's, not the hose's plus a gap; the grommet should sit in it and
  follow it.
- There is no GUI tool: openings are made through the RPCs and the SDK.
- `generators/fs_ev/` still computes its own openings from copies of the
  geometry (`fs_systems.firewall_crossings`, `_sheet_cutouts`,
  `_merge_openings`, `_split_openings`; `stage_controls.firewall_crossings`
  and `firewall_notches`; `fs_bodywork.openings` / `panel_openings`), and
  the bodywork stage reruns when the loom moves.

## Shape of the fix

### Over a motion (stage 4)

`Opening.study`, optional: a motion study. `opening::Build` runs at every
sample -- the parts posed as the study poses them, a route's run as
`route::OverMotion` builds it there (`route::PosedAt`) -- and the regions
are united per face before shaping. The key adds the study's definition and
its samples' poses. `gap_mm` is reported as the least over the samples.

### Allowance and the riding part (stage 5)

`Opening.allowance`: `{for: "grommet" | "edge_trim", part?, mm?}`. With
`part`, a placed part with a route point whose block states the hole it is
fitted in (`panel_hole_mm`, new in a Frame's `route` block beside
`bore_mm`): the opening is that hole and `clearance_mm` is not read. That
occurrence is seated at the crossing (the opening's centre on the panel's
face, its axis the face's normal), attached to the panel as a fastener
rides its hole, and the route's `fit` row reads its `bore_mm` there.
Without `part`, `mm` states what the trim adds to the clearance.
Format: `allowance` on an opening and `panel_hole_mm` on a Frame (vNEXT,
goldens with them).

### The GUI tool (stage 6)

**Opening** on the assembly toolbar (`src/ui/OpeningTool.{h,cpp}`): pick
the panel, then what passes; the outline previews on the panel's face and
follows a route being dragged (`src/ui/RouteLive.cpp`), written on release
as the route's part is. The Model panel lists openings under the panel's
occurrence (`src/ui/OccurrencePanel.cpp`).

### fs_ev adopts it (stage 7)

The firewall, shield and body panels' openings come from `add_opening`;
the generator's own crossing, cut-out, merge and split code goes, and the
bodywork stage no longer reads `bodywork_systems.json` for them.

## Files

1. Core: src/core/Opening.{h,cpp} (the samples), src/core/RouteMotion (the
   posed runs reused), src/core/Occurrence.h (`study`, `allowance`),
   src/core/features/FrameFeature.h (`panel_hole_mm`).
2. Format: src/core/io/SerializeAssembly.cpp, SerializeFeatures.cpp,
   SerializationInternal.h, docs/versioning/format.md.
3. Actions and RPC: src/ui/OpeningActions.cpp (the riding part),
   src/remote/RemoteRouting.cpp (`study`, `allowance` on add/set_opening).
4. GUI: src/ui/OpeningTool.{h,cpp}, src/ui/OccurrencePanel.cpp,
   src/ui/RouteLive.cpp.
5. Docs: docs/assemblies/routing.md#openings and its known limits.
6. The generator: fs_systems.py, stage_controls.py, fs_bodywork.py.

## Stages

| stage | what | agent-days |
|---|---|---|
| 4 | over a motion study | 3 |
| 5 | grommet and edge-trim allowance, the riding part | 2 |
| 6 | the GUI tool and live preview | 3 |
| 7 | fs_ev adopts it | 3 |

## Verification

- `tests/test_opening.cpp`: a link swinging through a panel leaves the
  union of its sections; `gap_mm` holds at every sample. A grommet with
  `panel_hole_mm` makes the hole its size, rides to the crossing when the
  hose moves, and the route's `fit` row reads its bore.
- GUI: `assembly/an_opening_follows_a_dragged_route`.
- fs_ev: the firewall, shield and body panels' openings come from the
  app, and moving the loom's pass through the TS cover does not rerun the
  bodywork stage.
