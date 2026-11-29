# A Formula Student EV: what is left to build

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md): how to run it, what each
module does, the measured car and the rules report). This plan is the part
not built yet.

## The problem

The car has no bodywork below or around it: no undertray or diffuser, no
sidepods, no nose. That leaves three things unanswered. T 2.3.4 (the nose's
forward radius) cannot be checked without a nose. The ride-height target
(35 mm, the lowest non-tire point) is meant to be the undertray's, and the
undertray's mass and its mounts are in the car only as an allowance. And
the bought parts are datasheet envelopes where a vendor's STEP exists.

## The shape of the fix

- **Undertray and diffuser** (`fs_aero.py`, `stage_aero.py`): a flat floor
  from behind the front wheels to the rear axle with a diffuser behind it,
  inside T 8.2's box and the tire keep-outs, its lowest point the car's at
  static ride height (>= 30 mm, T 2.2.1; 35 mm target), mounted to the lower
  rails with the T 8.3 point loads checked like the wings'. Drawn and
  rule-checked, not evaluated (no CFD).
- **Nose and sidepods** (`fs_aero.py`): the nose over the impact attenuator,
  its forward edges at T 2.3.4's radius; sidepods round the side impact
  structure, inside the aero box.
- **Bought parts** (`fs_parts.py`): a vendor STEP where one can be fetched
  (motor, caliper, damper, rod ends), imported in place of the envelope and
  checked against the envelope it replaces.
- **The car** (`fs_car.py`) places the new parts; its receipt's clash table
  must have no row left to resolve.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the aero stage's receipt
carries the undertray's T 8.2 / T 2.2.1 clearances and its T 8.3 cases;
the rules report has T 2.3.4 passing; the car's receipt has the lowest
non-tire point from the undertray at >= 35 mm and `clash.to_resolve` still
at 0.
