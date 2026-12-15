# fs_ev cuts its panels with the app's openings

## Problem

An assembly's openings cut a panel where a route or a part passes through
it ([routing.md](../assemblies/routing.md#openings)): over a motion study,
with a grommet seated in the hole or an edge trim's allowance, and from
the Opening tool in the GUI. `generators/fs_ev/` does not use them: it
computes its own openings from copies of the geometry
(`fs_systems.firewall_crossings`, `_sheet_cutouts`, `_merge_openings`,
`_split_openings`; `stage_controls.firewall_crossings` and
`firewall_notches`; `fs_bodywork.openings` / `panel_openings`), and the
bodywork stage reruns when the loom moves.

The firewall's routes no longer pass it: the LV loom is two routes
joined by a bulkhead connector in the firewall, and the rear brake trunk
ends on a bulkhead tee there (a run's hollow inside, in a grommet, was a
line of sight through the firewall, T 4.8.2). `stage_systems.
firewall_openings` stays for a route that does
(`FIREWALL_OPENING_ROUTES`, empty now). What is left is below.

## Shape of the fix

1. **The HV DC and phase cables** become routes (they are generator
   parts swept along polylines), so their pass-throughs are openings too,
   or cable glands, which T 4.8.5 names, as bought parts in the holes.
2. **The panels**: the coolant shield's cut-outs (`_sheet_cutouts`) and
   the body panels' (`fs_bodywork.panel_openings`, over the suspension's
   study with `study=`), each from `add_opening`, so the bodywork stage no
   longer reads `bodywork_systems.json` for them.

## Files

`generators/fs_ev/`: stage_systems.py (the openings), fs_systems.py
(the crossing code that goes), fs_hv.py (the HV cables), fs_bodywork.py,
and the stage graph that reads `bodywork_systems.json`.

## Verification

`list_openings` on `Car` names every shield and body-panel opening and
the HV cables', none in error; each grommet's `fit` row passes; moving
the loom's pass through the TS cover reruns no bodywork stage.
