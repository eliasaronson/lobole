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
and `fs_systems.TAIL_CLEAR_MM`), and every one passes its row (the car's
README, "Route clearance"). What remains is below.

## The problem left

- **The LV loom states no clearance.** At 5 mm its solve finds it 1.7 mm
  into the firewall's FR4 at (1170, -70, 285), where it passes the
  firewall; `fs_loom.py` was another round's when this one ran.
- **No bench workload** for the car's routes: the solve of a full build
  and one suspension mate edit's re-solve are not timed by `tools/bench.py`.

## The shape of the fix

The loom's pass through the firewall made a stop (a grommet's frame on the
firewall, as the coolant unions are), so the clearance is measured from
it; then `ROUTE_CLEAR_MM["LV harness"]` removed. A `bench.py` fixture of
the car's systems project and a workload that re-solves its routes after a
rear wishbone mate edit.

## Files

- generators/fs_ev/fs_loom.py, stage_systems.py.
- tools/bench.py.

## Verification

- The loom's `clearance` row passes in `systems.json` `route_report`.
- `bench.py`: the route solve of a full build within +5 s of its current
  time; one suspension mate edit re-solves only routes whose `reads` the
  moved parts touch.
