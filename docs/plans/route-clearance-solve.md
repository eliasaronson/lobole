# A flexible route keeps clear of what is around it

Steps 1-5 landed: a route that states `clearance_mm` is built clear of its
neighbours where its parts stand, over a motion and live in the GUI, and a
steered loom costs a fraction of what it did. All of it is described in
[../assemblies/routing.md#clearance](../assemblies/routing.md#clearance),
[#over-a-motion](../assemblies/routing.md#over-a-motion) and
[#in-the-gui](../assemblies/routing.md#in-the-gui). Step 6, the car,
remains.

## The problem left

The car (generators/fs_ev) holds its hoses off their neighbours with taut
runs through hand-placed vias and clips (`slack_pct=0.0`), and states no
clearance on them in the saved project. At 10 mm everywhere the solve
steered 7 of the 33 flexible routes (6 to a pass, the loom part way) and
left 25 failing rows, most against the fitting, plate or panel a hose ends
at or is clipped beside: a smaller clearance near an end, a via, or a
clearance only as wide as the run must keep is the generator's call.

The app-side cost is paid: the 33 steered solves take 3.1 s with the
bodies' meshes cached (blind 0.26 s) and 7.2 s in a fresh process, about
4 s of it meshing the bodies near the runs once.

## The shape of the fix

Coolant hoses and the loom state `clearance_mm`; vias and clips that exist
only to hold a run off a neighbour are removed where the run clears
without them.

## Files

- generators/fs_ev/fs_systems.py, stage_systems.py, fs_loom.py.
- generators/fs_ev/README.md: before and after renders and `route_report`
  numbers.
- tools/bench.py: the car's routes workload.

## Verification

- Each coolant hose and loom branch before and after, as a render from the
  same camera and its `route_report` row (clearance, nearest, min radius,
  length); none worse on radius than its limit allows; the count of
  generator vias and clips removed.
- `bench.py`, measured not assumed: the route solve of a full build within
  +5 s of its current time; one suspension mate edit re-solves only routes
  whose `reads` the moved parts touch.

## Limits it leaves

Routes do not avoid each other. A dodge larger than the steer reach wants
a via. No sag still. A span still cannot be told to take the length
(friction 2's second half): the car's split tails stay. A live steered
solve on the car is 180-310 ms at the 95th percentile, not 100.
