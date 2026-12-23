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

- **The LV loom holds 2.0 mm of its 5 at the front**: the trunk passes
  between the seat's side and the front TS duct at (287, -214, 312) (the
  firewall's FR4, where this plan had it, passes since the VCU moved 21 mm
  forward). Lowered 7 mm it met the seat (0.4).
- **`tools/bench.py` times a small synthetic solve only** (`route/pegs`,
  from [a problem as a file](../assemblies/routing.md#a-problem-as-a-file)):
  not the car's full build, nor one suspension mate edit's re-solve. Which
  routes an edit re-solves is the project's to say, not a problem file's.

## The shape of the fix

The trunk's run at the seat's front corner re-laid with the front TS
duct (its segment by the seat a few mm higher or further out, fs_hv), so
the 5 mm fits between them. A `bench.py` fixture of the car's systems
project and a workload that re-solves its routes after a rear wishbone
mate edit.

## Files

- generators/fs_ev/fs_loom.py, fs_hv.py (the TS duct).
- tools/bench.py.

## Verification

- The loom's `clearance` row passes in `systems.json` `route_report`.
- `bench.py`: the route solve of a full build within +5 s of its current
  time; one suspension mate edit re-solves only routes whose `reads` the
  moved parts touch.
