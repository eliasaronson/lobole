# The FS EV's dynamics round: what is left

The round landed in `generators/fs_ev/` ([its README](../../generators/fs_ev/README.md):
"Dynamics", "The roll centres", "The corner in motion", "The bought parts
from their vendors' CAD"): `fs_dynamics.py` with its targets and committed
`SETUP`, the search with the real damper's envelope and the motor's rear
end, the rear plane widened to 290 with an N-truss, the solid bars, the
springs from the catalogue. This is what did not close.

## The problem

- **The front roll centre's migration is -16.2 mm per degree against 15**
  (its heave slope -1.09 against -1 +- 0.08: the same number). No front
  geometry the search finds holds the migration and keeps the upper
  wishbone's front leg off the motor's end cap at full bump; the plan's
  levers did not reach it (README "The roll centres").
- **The motor's rear end still meets two links in the app's packaging
  row** (2 mm): the front end cap's rim and the tie rod at full rebound
  and lock (1.5 mm), and the rear damper's spring and the motor (-0.5 mm
  over the travel and the roll). The search's own model reads the
  cap-to-leg pair 0.6 mm under the app and the spring-to-motor pair 3.5
  mm over it, so holding 3 mm in its model did not hold 2 in the app's.
- **The front wing's clearance under 1.5 g braking at top speed** is ~3.6
  mm against 10 on the springs the ride targets choose; no Hyperco FS
  spring is stiff enough to hold it (it wants ~86 N/mm), and the longer
  Öhlins and Cane Creek springs do not fit the body's thread.
- **The roll's damping ratio is ~0.97 against 0.6-0.9** with the ride's
  low-speed damping on its targets: the sprung roll inertia about the
  roll axis is light (the corners' share of the car's 42 kg m^2 taken
  out) for the roll stiffness the gradient asks.
- **The bars' three holes reach 49.7-51.5 % front, not 46-54**: bars as
  small as the gradient and the distribution want (9 / 6 mm) cannot move
  the distribution far; the hole spacing, or a stiffer bar run softer,
  is the choice.
- **Öhlins' STEP is not in the car**: its open surface shells have no
  volume, and the app refuses an open body's mass; the damper is drawn
  at Öhlins' dimensions (`fs_hardpoints.DAMPER_ENV`).
- **What holds the motor's end cap** is open (README "The corner in
  motion").
- **The followers of the moved parts** (README "The dynamics round in the
  car"): the car's clash sweep reads 78 pairs to resolve; the front and
  rear motors' coolant tails (laid through their old points to the
  ports' new places), the front motor lead against the pushrod (and its
  fold, T 6.1.8's front brake hose, T 7.2's hoses), the front rocker
  against the upper front pivot's tab, the footwell cover round its moved
  post, the rear bay's harness clips and tabs at their old fixed points
  on a panel 50 mm wider, the push bar's board (T 13.1.6, EV 4.8.3), the
  rear jacking bar against the N's centre diagonal. The LV loom's trunk
  by the seat and the front TS duct (2.0 of 5 mm) was not reached.

## The shape of the fix

0. **The followers**, each in its module (`fs_systems` TAIL_VIAS and the
   harness's clip points from the frame's members by place, as
   `fs_systems.member` does with "@x"; `fs_hv` the cover; `fs_brakes`
   the front hose's length; `fs_safety` the jacking bar's mounts off the
   N's members; `fs_equipment` the push bar's board), and the search's
   moving parts held off the pivots' tabs as built (their ears and
   bolts), not a sphere round the pivot.

1. **The end cap and the sleeve's end** (`corner_mounting`,
   `corner_upright`): a smaller cap rim at the sleeve's end (the sleeve's
   outer edge chamfered, the cap seated on the millimetre left) frees the
   upper wishbone's front leg; then stage A re-run (`fs_hardpoints.py
   --search --axle front`), which held the migration at -13.1 before the
   motor was its term. The cap's fastening goes with it.
2. **The search's motor model checked against the app's rows**: the
   corner stage's per-pair readings (`corner.json` `corner.motion`)
   against `motor_clearance` and `rocker_corner_clearance` for the same
   poses, and the rear's roll study (the search holds the heave only)
   added to stage C's poses.
3. **The wing**: the front wing's lowest point ~6.5 mm higher (the aero
   stage's `GROUND_MIN`, the CFD re-run for the balance), or a stiffer
   spring than the FS line (a 36 mm ID spring whose free length the
   thread can take), the ride target moved and stated.
4. **The roll damping**: targets the low-speed ride ratios and the roll
   ratio can both hold on this inertia, the clicks re-solved.
5. **Öhlins' damper as a reference**: an app way to keep an open import
   beside the weighed solid (a reference body, as a Derived ghost is), so
   the vendor's shape is in the car and the BOM weighs the catalogue mass.

## Files

`fs_hardpoints.py` (+ `.json`), `corner_mounting.py`, `corner_upright.py`,
`fs_dynamics.py`, `fs_aero.py` (the wing's height); the app for item 5.

## Verification

`python3 generators/fs_ev/build.py --port <port> --studies`: the
suspension's 325 requirements pass (the two front roll-centre rows among
them); `corner.json`'s `corner in motion (packaging)` passes at 2 mm;
every `dynamics.json` row passes; the car's clash sweep has nothing to
resolve.
