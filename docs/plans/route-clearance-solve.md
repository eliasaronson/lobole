# A flexible route keeps clear of what is around it

Steps 1-5 landed: a route that states `clearance_mm` is built clear of its
neighbours where its parts stand, over a motion and live in the GUI, and a
steered loom costs a fraction of what it did. All of it is described in
[../assemblies/routing.md#clearance](../assemblies/routing.md#clearance),
[#over-a-motion](../assemblies/routing.md#over-a-motion) and
[#in-the-gui](../assemblies/routing.md#in-the-gui).

Step 6, the car, landed for its hoses and cables but the loom: every
coolant hose, brake hose and phase cable of generators/fs_ev states a
clearance (`stage_systems.ROUTE_CLEAR_DEFAULT_MM`, 5 mm, smaller where a
run must pass close by design, each named with why in `ROUTE_CLEAR_MM`
and `fs_systems.TAIL_CLEAR_MM`; the car's README, "Route clearance",
says which do not hold it). What remains is below.

## The problem left

- **The LV loom does not hold its clearance.** It states the default 5 mm
  now (`stage_systems.ROUTE_CLEAR_MM` has no entry for it); its branch off
  the VCU's right plug reads 0.05 mm off the firewall's FR4 at (1170, -70,
  285): the plug faces the firewall 64 mm short of it, and the leg turns
  up on its bend to the junction over the plugs. The grommet, which this
  plan blamed, passes. Moving the junction aft made it worse.
- **No bench workload** for the car's routes: the solve of a full build
  and one suspension mate edit's re-solve are not timed by `tools/bench.py`.

## The shape of the fix

The VCU 15 mm further forward on the LV plate (the plate's front spacer
moved with it, `fs_systems.lv_plate`), or a 90 deg backshell on its plugs
(the leg leaves upward), so the leg turns up short of the firewall. A
`bench.py` fixture of the car's systems project and a workload that
re-solves its routes after a rear wishbone mate edit.

## Files

- generators/fs_ev/fs_systems.py (lv_plate), fs_loom.py.
- tools/bench.py.

## Verification

- The loom's `clearance` row passes in `systems.json` `route_report`.
- `bench.py`: the route solve of a full build within +5 s of its current
  time; one suspension mate edit re-solves only routes whose `reads` the
  moved parts touch.
