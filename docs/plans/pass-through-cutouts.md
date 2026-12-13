# fs_ev cuts its panels with the app's openings

## Problem

An assembly's openings cut a panel where a route or a part passes through
it ([routing.md](../assemblies/routing.md#openings)): over a motion study,
with a grommet seated in the hole or an edge trim's allowance, and from
the Opening tool in the GUI. `generators/fs_ev/` does not use them: it
still computes its own openings from copies of the geometry
(`fs_systems.firewall_crossings`, `_sheet_cutouts`, `_merge_openings`,
`_split_openings`; `stage_controls.firewall_crossings` and
`firewall_notches`; `fs_bodywork.openings` / `panel_openings`), and the
bodywork stage reruns when the loom moves.

## Shape of the fix

The firewall, shield and body panels' openings come from `add_opening`
(the SDK's `Asm.opening`): a hose through the firewall with its grommet
(`grommet=`, the grommet part's Frame stating `route_panel_hole_mm`), a
wishbone through the body over the suspension's study (`study=`), the
loom's passes with an edge trim (`trim_mm=`). The generator's own
crossing, cut-out, merge and split code goes, and the bodywork stage no
longer reads `bodywork_systems.json` for them: the cut follows what passes
in the assembly, so moving the loom reruns no stage.

## Files

`generators/fs_ev/`: fs_systems.py, stage_controls.py, fs_bodywork.py,
and the stage graph that reads `bodywork_systems.json`.

## Verification

The firewall, shield and body panels' openings come from the app
(`list_openings` names each, none in error), the car's checks hold as
before, and moving the loom's pass through the TS cover does not rerun the
bodywork stage.
