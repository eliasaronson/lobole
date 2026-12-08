# The FS EV's dynamics round: what is left

The round landed in `generators/fs_ev/` ([its README](../../generators/fs_ev/README.md):
"Dynamics", "The roll centres", "The corner in motion", "The bought parts
from their vendors' CAD"), and the followers round after it cleared what
the moved parts left ("The followers round in the car"). This is what
did not close.

## The problem

- **The front roll centre's migration is -16.2 mm per degree against 15**
  (its heave slope -1.09 against -1 +- 0.08: the same number). No front
  geometry the wishbone search found holds the migration and keeps the
  upper wishbone's front leg off the motor's end cap at full bump; the
  cap's rim is now on the sleeve's last millimetre and the sleeve's edge
  chamfered (README "The corner in motion"), which frees the leg ~1 mm,
  but stage A has not been searched again with it.
- **The roll's damping ratio is ~0.99 against 0.6-0.9** with the ride's
  low-speed damping on its targets: the sprung roll inertia about the
  roll axis (~31 kg m^2) is light for the roll stiffness the gradient
  asks. A target change, not a setup one.
- **The bars' three holes reach 49.7-51.5 % front, not 46-54**: bars as
  small as the gradient and the distribution want cannot move the
  distribution far; the hole spacing, or a stiffer bar run softer, is the
  choice.
- **The committed setup is not the solve's any more**
  (`dyn setup_is_the_solve`): on the car as built after the followers
  round (the front wing 7 mm higher, the rear rocker re-searched) the
  solve takes a Hyperco 18FS300 at the rear (collar 40), bars of 8.5 /
  9.0 mm and the rear high-speed compression 4.0 turns; `SETUP` keeps
  18FS350 front and rear and 9.0 / 6.0 bars. Taking the solve's changes
  the springs, which is a decision for the car's owner.
- **The coolant tails, the front motor lead and the front brake hose
  over the motion** (`T 7.2`, `phase cables over the motion`, `T 6.1.8`):
  the front tails' cut lengths fold at static where they are long enough
  for the lock, the lead's vias are close for its 43 mm bend, and the
  front brake hose bends on 50.2 mm against 50.8 at its cut length.
- **Öhlins' STEP is not in the car**: its open surface shells have no
  volume, and the app refuses an open body's mass; the damper is drawn
  at Öhlins' dimensions (`fs_hardpoints.DAMPER_ENV`).
- **What holds the motor's end cap** is open (README "The corner in
  motion").

## The shape of the fix

1. **Stage A again** with the cap and sleeve as built
   (`fs_hardpoints.py --search --axle front`), its motor term the new
   rim's; then stage C (the front rocker) and the frame's posts.
2. **The damping and bar targets** restated for this inertia and these
   bars, or a hole spacing the gradient's bars can reach.
3. **The setup**: take the solve's springs and bars (the suspension stage
   builds them; the corner's spring-to-motor row read again with the
   300's coil) or hold the 350s and state why.
4. **The front tails, the lead and the front brake hose**: lengths and
   vias from the app's `route_report` segments (each segment's tightest
   bend and where it is), one at a time against `routes_over_motion`.
5. **Öhlins' damper as a reference**: an app way to keep an open import
   beside the weighed solid (a reference body, as a Derived ghost is).

## Files

`fs_hardpoints.py` (+ `.json`), `fs_dynamics.py`, `fs_systems.py`
(`TAIL_VIAS`, `TAIL_LEN`, `PHASE_FRONT_*`), `fs_brakes.py` (`HOSE_LEN`);
the app for item 5.

## Verification

`python3 generators/fs_ev/build.py --port <port> --studies`: the
suspension's 325 requirements pass (the two front roll-centre rows among
them); every `dynamics.json` row passes; `T 7.2`, `T 6.1.8` and the
phase cables' row pass; the car's clash sweep has nothing to resolve.
