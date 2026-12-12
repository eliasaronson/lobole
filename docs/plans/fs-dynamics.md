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
- **The front coolant tails and the front motor lead over the motion**
  (`T 7.2`, `phase cables over the motion`). The front tails' last clips
  are on the fan shroud, 400 mm behind the end cap: the steering swings
  the fittings ~60 mm along that chord, so the shortest run keeping 33 mm
  ranges 356-490 mm (the supply) and 451-574 (the return), and a cut
  long enough for the far lock has 130 mm of slack at the near one. The
  app places slack only by bowing, and two ends pointing along their
  chord cannot bow (19.8 / 15.7 mm against 33). Turning the supply's
  elbow forward (a U) passes the motion (34.1 mm, 593 mm cut) but the
  elbow then runs through the motor's lead gland 19 mm ahead of its
  port; every turn of the return's elbow that keeps 33 mm (down, aft and
  down) reaches the tire at the far lock (-6 to -13 mm). The lead: its
  gland points straight inboard along its chord to the duct's end and
  its reach ranges 201-259 mm over the lock; no direction of the duct's
  end at its place passes (13-31 mm against 43), and the one place that
  does (x 70, out forward and outboard: 44 mm) puts it 6 mm into the
  footwell's third diagonal and the pushrod. Each needs its clip or end
  moved, not a length: the tails' clips inboard of the fittings (or on
  the upper wishbone, near the ball joint, where the steering swings
  nothing), an angled (90 deg) gland for the lead.
- **Öhlins' STEP is not in the car**: its open surface shells have no
  volume, and the app refuses an open body's mass; the damper is drawn
  at Öhlins' dimensions (`fs_hardpoints.DAMPER_ENV`).
- **What holds the motor's end cap** is open (README "The corner in
  motion").

## The shape of the fix

1. **Stage A again** with the cap and sleeve as built
   (`fs_hardpoints.py --search --axle front`), its motor term the new
   rim's; then stage C (the front rocker) and the frame's posts. Stage A
   must hold the upper rear housing off the front hoop
   (`housing_clearance`) and that pivot's tab off the damper's frame tab:
   without them it holds the migration at -13.4 and leaves no slide that
   packages the pivot.
2. **The damping and bar targets** restated for this inertia and these
   bars, or a hole spacing the gradient's bars can reach.
3. **The front tails and the lead**: their clips and ends moved where
   the steering swings little (above), each checked with the app's
   `route_report` over the motion studies as `routes_over_motion` sets
   them up, one at a time.
4. **Öhlins' damper as a reference**: an app way to keep an open import
   beside the weighed solid (a reference body, as a Derived ghost is).

## Files

`fs_hardpoints.py` (+ `.json`), `fs_dynamics.py`, `fs_systems.py`
(`ELBOW_TO`, `TAIL_VIAS`, `TAIL_LEN`, the shroud's clips, `PHASE_FRONT_*`,
the gland), `fs_hv.py` (the duct's end); the app for item 4.

## Verification

`python3 generators/fs_ev/build.py --port <port> --studies`: the
suspension's 325 requirements pass (the two front roll-centre rows among
them); every `dynamics.json` row passes; `T 7.2` and the phase cables' row
pass; the car's clash sweep has nothing to resolve.
