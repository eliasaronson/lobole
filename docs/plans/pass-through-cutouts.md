# fs_ev cuts its panels with the app's openings

## Problem

An assembly's openings cut a panel where a route or a part passes through
it ([routing.md](../assemblies/routing.md#openings)): over a motion study,
with a grommet seated in the hole or an edge trim's allowance, and from
the Opening tool in the GUI. `generators/fs_ev/` uses them only where
its routes pass the firewall; elsewhere it still computes its own openings from copies of the geometry
(`fs_systems.firewall_crossings`, `_sheet_cutouts`, `_merge_openings`,
`_split_openings`; `stage_controls.firewall_crossings` and
`firewall_notches`; `fs_bodywork.openings` / `panel_openings`), and the
bodywork stage reruns when the loom moves.

The firewall's routes are done: the LV loom and the rear brake trunk
pass it through a bought grommet each, seated by `add_opening` in the
car_joints stage (`stage_systems.firewall_openings`; fs_ev README, "Lines
of sight and envelopes"). What is left is below.

## Shape of the fix

1. **T 4.8.2 counts the run inside a grommet's bore** (T 4.8.5); the
   grommets already count as firewall. A route's part is one body along its
   whole run, so counting it would count it everywhere: the check needs
   the run's piece inside the firewall's slab, which `line_of_sight`'s
   `by` cannot clip today. Either the app clips a `by` region to planes
   (as `to` is clipped to the driver's plane), or the grommet is modelled
   closed round the run.
2. **The HV DC and phase cables** become routes (they are generator
   parts swept along polylines), so their pass-throughs are openings too,
   or cable glands, which T 4.8.5 names, as bought parts in the holes.
3. **The panels**: the coolant shield's cut-outs (`_sheet_cutouts`) and
   the body panels' (`fs_bodywork.panel_openings`, over the suspension's
   study with `study=`), each from `add_opening`, so the bodywork stage no
   longer reads `bodywork_systems.json` for them.

## Files

`generators/fs_ev/`: stage_systems.py (the openings), fs_systems.py
(the crossing code that goes), fs_hv.py (the HV cables), fs_bodywork.py,
fs_sight.py, and the stage graph that reads `bodywork_systems.json`; the
app's `line_of_sight` if a `by` region takes a clip.

## Verification

`list_openings` on `Car` names every shield and body-panel opening and
the HV cables', none in error; each grommet's `fit` row passes; T 4.8.2's
rows lose the lines through the runs' sections (the systems receipt's
`sight`);
moving the loom's pass through the TS cover reruns no bodywork stage.
