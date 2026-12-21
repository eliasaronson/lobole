# A Formula Student EV: what is left

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
reviews asked for that is not built yet.

## The problem

- **Some bought parts are still envelopes**: the dampers, the rim shells
  and the inverter kits are the vendors' own CAD, and the motor is AMK's
  envelope from its STEP (README "The bought parts from their vendors'
  CAD"); of the envelopes the datasheets corrected, four are still drawn
  at the old size (listed there).
- **The interlock along a suspension member (EV 4.4.3) is not
  modelled**, and the one along the TS wiring is a pair in each motor
  lead's bundle whose opening first is its connector's, not checked.
  Where they leave the frame the motor leads are the car's cable routes,
  checked over the motion (README "The harness"); the front one does not
  pass at the round-24 lock (item 9).
- **The TSAL is not seen from everywhere (EV 4.10.8)**: the one lamp (EV
  4.10.1), just behind the main hoop's top bar, is hidden in 74 of 360
  directions, by the hoop, the plane V and the braces and by nothing else
  on the car. No place EV 4.10.7 allows passes on this frame; the one
  that passes (an open portal top, the braces' heads down its legs, no
  plane V) overloads the main hoop 4.2 times in its SES case, 2.9 with
  an X under the lamp
  (README "The TSAL and EV 4.10.8's reading" has the search).
- **The car is 265.9 kg (266.6 with the allowance) against the spec's 205**, which this layout cannot
  reach without losing points (README "Mass round", "Mass round 2"): a kg
  is worth 0.7 points, and the frame, the pack and the bought drive are
  147 kg of it. Of the levers the first round left, the rear wing's
  brackets and the braced pedal box are taken; the frame tabs wait for a
  study of a tab's clamped stack.
- **The cooling's numbers are a model's**: the radiator core's conductance,
  the sidepod's ram ratio, the cold plate's and the jackets' pressure
  drops and the motors' iron loss are assumptions.

## The shape of the fix

Each stage is integrated into the car as it lands (`build.py` through
`stage_car.py` and `stage_systems.py`), not at the end, so a fault found is
fixed by its owner.

7. **Bought parts, what is left**: the envelopes the datasheets
   corrected still drawn at the old size: the discharge relay and
   resistor (a layout of the junction box's floor beside the HVD's
   receptacle), the BSPD sensor (its 22.5 mm aperture and 9 mm more a
   side beside DC- out), the radiator's end tanks (the core 13 mm shorter
   or the radiator 13 mm taller); the caliper's length and width, which
   nothing public gives; what holds the motor's end cap (its ring's
   fastening: README "The corner in motion").
9. **The systems in motion**: the runs over the suspension's travel and
   the steering's lock are the app's (`stage_systems.routes_over_motion`,
   docs/assemblies/routing.md#over-a-motion), the phase cables with the
   hoses, each held 10 mm off the wheel at every sample (the route's
   clearance to the rest of the corner is the app's to measure too, not
   asked yet), the front and rear motor leads likewise (each a route of
   its three cores and EV 4.4.3's interlock pair). Left: the front lead
   at the round-24 lock (README "The harness"): its shortest run 315-326
   mm at the lock that swings the elbow outboard, 12 mm past its 314, and
   at 334 its slack folds it straight ahead. Turned 40 deg down in its
   port the elbow passes the row (cut to 305) but its dome stands in the
   pushrod; a path past the pushrod (the lead as built runs 6.4 mm into
   it at some pose, which the row does not ask) and a route solve that takes
   a few mm of slack without folding (the app's) would settle it. The
   interlock opening before the lead fails is its connector's, not
   modelled; the interlock along a suspension member is not modelled.
10. **The TSAL**: two answers from outside the model decide it. Where the
    SES puts the main hoop's load: spread to the top's corners, an open
    portal top may hold, and a lamp centred in it hides nothing. And
    whether the officials excuse a member in the hoop's plane (the plane
    V) as they do the hoop. Either way the lamp moves only after the
    frame's beam cases pass and the row (`fs_sight.tsal_groups`) reads 0.
11. **A cooling test** of one circuit (radiator, pump, cold plate) before
    the sidepods are laid up, against `fs_systems_calc`'s assumptions.
12. **Mass, what is left**: the frame tabs checked and lightened (an
    assembly study of a tab with its bolt, spacers and the bearing's inner
    ring bonded, each tab under its joint's worst force,
    `susp_hardware.joint_loads`, before the ears go from 4 to 3 mm and the
    box brackets and the ARB's plate housings are hollowed). Tried in
    round 23 on the front lower wishbone's front tab (its 4.8 kN braking
    force on the GE 12 E's inner ring, the tab held on its coped faces):
    the app refuses the study, the inner ring "shares no face with the
    group" at the fuse's 1e-3 mm, though `measure` puts it, the bolt and
    the washer at 0.0 mm from the tab's bosses; a contact study
    (CalculiX) is the other way to carry the clamped stack. The rear
    wing's pylons thinner once the shell study takes a 4 mm pylon (a skin
    face merged with its top read a 17.4 mm wall).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement (the driver held by the harness) and
the `sourced` requirements of each system and of the whole car pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every direction but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
