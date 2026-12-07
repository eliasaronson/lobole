# A Formula Student EV: what is left

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
reviews asked for that is not built yet.

## The problem

- **Some bought parts are still envelopes**: the dampers and the rim
  shells are the vendors' own CAD now (README "The bought parts from their
  vendors' CAD"), and the estimated envelopes' dimensions were checked
  against the vendors' datasheets; several turned out wrong and are still
  drawn at the old size (listed there). AMK publishes STEPs of the motor
  and the inverter (FSE R25 documentation) that the car does not use yet.
- **The interlocks along the TS wiring and a suspension member (EV
  4.4.3) are not checked.** (The front phase cables' run inside the
  cockpit is a firewalled duct now: README "The tractive system outside
  the TSAC".) Where they leave the frame the motor leads are the car's
  cable routes, checked over the motion (README "The harness").
- **The TSAL is not seen from everywhere (EV 4.10.8)**: one lamp (EV
  4.10.1), read per direction (the whole lens from at least one eye 1.6
  m up within 3 m, the main hoop alone excused within 10 deg of its
  plane: README "The TSAL and EV 4.10.8's reading"). Ahead of the main
  hoop on an arm off its right leg it is seen from 299 of 360 directions;
  the rear diagonals are hidden by the hoop's bend and the plane V and
  braces, wherever EV 4.10.7 lets it hang. A wide top with the braces at
  its corners overloads the top in the SES main hoop case (575 MPa
  against 180): fs-coverage B5.
- **The car is 249.2 kg (249.9 with the allowance) against the spec's 205**, which this layout cannot
  reach without losing points (README "Mass round", "Mass round 2"): a kg
  is worth 0.7 points, and the frame, the pack and the bought drive are
  147 kg of it. Of the levers the first round left, the rear wing's
  brackets and the braced pedal box are taken; the frame tabs wait for a
  study of a tab's clamped stack.
- **The roll centres run across the car** (-33.8 / -50.3 mm per degree
  of roll against 15): the front's solution is found (-10.6, every other
  front target held) but moves the rocker group, the body panels' openings
  and the routing; the rear needs the rear plane widened (README "The
  roll centres").
- **The cooling's numbers are a model's**: the radiator core's conductance,
  the sidepod's ram ratio, the cold plate's and the jackets' pressure
  drops and the motors' iron loss are assumptions.

## The shape of the fix

Each stage is integrated into the car as it lands (`build.py` through
`stage_car.py` and `stage_systems.py`), not at the end, so a fault found is
fixed by its owner.

7. **Bought parts, what is left**: the real damper does not fit the
   rocker layout (its spring seat is 26 mm from the shaft's eye, where the
   layout planned 49, so the pushrod passes through the spring; its
   reservoir and head reach the upper wishbone and the rear frame tab:
   README "The bought parts from their vendors' CAD"), a fix for the
   suspension's packaging (with item 13); the motor's and the inverter's
   STEPs (AMK, public) in place of their envelopes, the motor's by the
   round that owns its packaging; the envelopes the datasheets corrected
   redrawn (the DC-DC converter, the fuse block, the discharge relay and
   resistor, the BSPD sensor, the battery isolator, the brake light, the
   radiator's end tanks); the caliper's length and width, which nothing
   public gives.
9. **The systems in motion**: the runs over the suspension's travel and
   the steering's lock are the app's (`stage_systems.routes_over_motion`,
   docs/assemblies/routing.md#over-a-motion), the phase cables with the
   hoses, each held 10 mm off the wheel at every sample (the route's
   clearance to the rest of the corner is the app's to measure too, not
   asked yet). Left: the rear motor leads made the car's routes like the
   front ones (they are still checked as temporary routes on the
   generator's bodies' ends); and the interlock wires along them.
10. **The TSAL**: the frame's part of it (the lamp's place is searched,
    `fs_systems.TSAL_*`): first where the SES puts the main hoop's load
    (the top's centre or where the braces land); then the plane V's apex
    off the top's centre, or the wide top of fs-coverage B5 if it holds
    that load, re-checked by the rays (`stage_systems.tsal_visibility`).
11. **A cooling test** of one circuit (radiator, pump, cold plate) before
    the sidepods are laid up, against `fs_systems_calc`'s assumptions.
12. **Mass, what is left**: the frame tabs checked and lightened (an
    assembly study of a tab with its bolt, spacers and the bearing's inner
    ring bonded, each tab under its joint's worst force,
    `susp_hardware.joint_loads`, before the ears go from 4 to 3 mm and the
    box brackets and the ARB's plate housings are hollowed); the rear
    wing's pylons thinner once the shell study takes a
    4 mm pylon (a skin face merged with its top read a 17.4 mm wall).
13. **The roll centres**: the front's search (`fs_hardpoints_front_rc.json`,
    README "The roll centres") built with its packaging: the damper's
    frame eye and the upper rear pivot's tab apart on the front hoop, the
    pushrod clear of the damper's shaft, the side panels' openings round
    the new tabs (and their rounds), the phase cables and the brake
    lines' clips off the moved footwell posts. The rear's: the rear plane
    widened to y >= ~290 (`fs_frame.REAR_HALF`, +0.8 kg of tube) with the
    rear impact structure's M re-laid (T 3.15.5), the rear upper pivots
    out to y ~340; with pack D (README "Pack D against C") one rear-bay
    redesign.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement (the driver held by the harness) and
the `sourced` requirements of each system and of the whole car pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every direction but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
