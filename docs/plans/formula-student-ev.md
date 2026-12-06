# A Formula Student EV: what is left

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
reviews asked for that is not built yet.

## The problem

- **The bought parts are envelopes**: the motor, the caliper, the damper,
  the inverters and the cooling, LV and shutdown parts are modelled from
  their datasheets' outlines (no vendor STEP fetched), several of them with
  estimated dimensions (marked in `systems.json` `design.sources`).
- **The wheel is bought under two vendors' names**: one modelled part for
  the Hoosier and the Keizer shells.
- **The interlocks along the TS wiring and a suspension member (EV
  4.4.3) are not checked.** (The front phase cables' run inside the
  cockpit is a firewalled duct now: README "The tractive system outside
  the TSAC".) Where they leave the frame the motor leads are the car's
  cable routes, checked over the motion (README "The harness").
- **The front motor's coolant hoses do not reach at full lock (T 7.2)**:
  from their clip on the fan shroud the shortest run keeping their 33 mm
  radius is 589-617 mm over the motion against tails of 560 and 525. Cut
  to 660 / 620 they pass over the motion, but at static that hose has
  nowhere to lie between the radiator and the sidepod's wall; clipped
  along the upper wishbone the short free tail cannot take the port's
  +-45 mm at lock (README "Cooling").
- **The TSAL is not seen from everywhere (EV 4.10.8)**: one lamp now (EV
  4.10.1: the "two lamps" this plan offered are not allowed), under the
  main hoop's top bar in its plane, is seen whole from 55 % of the eye
  points the rule describes; moving the braces' and V's node off the
  centre does not free it and overloads the top bar in the SES case
  (fs-coverage, "Closed by the cov2 round").
- **The car is 242.4 kg (243.0 with the allowance) against the spec's 205**, which this layout cannot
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
- **The aero balance is 34 % front against the weight's 47.4 %** (the
  CFD, README "Aero (CFD)"): the rear wing carries 65 % of the car's
  downforce, so the car understeers more the faster it goes. The wings
  were sized before any CFD.
- **The cooling's numbers are a model's**: the radiator core's conductance,
  the sidepod's ram ratio, the cold plate's and the jackets' pressure
  drops and the motors' iron loss are assumptions.

## The shape of the fix

Each stage is integrated into the car as it lands (`build.py` through
`stage_car.py` and `stage_systems.py`), not at the end, so a fault found is
fixed by its owner.

7. **Bought parts**: vendor STEPs where fetchable (motor, caliper, damper,
   the AMK inverter on request), checked against the envelopes they
   replace; the estimated envelopes' dimensions confirmed.
8. **The wheel's two purchases**: the tire and the shells as their own
   parts (the BOM's last row that is two vendors').
9. **The systems in motion**: the runs over the suspension's travel and
   the steering's lock are the app's (`stage_systems.routes_over_motion`,
   docs/assemblies/routing.md#over-a-motion), the phase cables with the
   hoses, each held 10 mm off the wheel at every sample (the route's
   clearance to the rest of the corner is the app's to measure too, not
   asked yet). Left: the rear motor leads made the car's routes like the
   front ones (they are still checked as temporary routes on the
   generator's bodies' ends); the interlock wires along them; and the
   front motor's coolant tails cut to 660 / 620 mm (they pass the motion
   at that length) with room for the loop at static: the sidepod's wall
   out ~20 mm past the radiator, or a second clip at the radiator's front
   edge and the loop in the sidepod's nose (with the bodywork).
10. **The TSAL**: a main hoop whose top is wide enough that its corners
    fall below the lamp's sight lines, the braces landing at the corners
    and no V on the top bar (its SES case re-run on the beam study), the
    lamp under the top's centre; re-checked by the rays
    (`stage_systems.tsal_visibility`).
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

14. **The wings' balance**: ~50 N of the 423 at 20 m/s moved from the
    rear axle to the front (45 % front): the rear wing's flaps trimmed and
    the front flap's angle raised inside T 8.2's box, the front wing not
    moved (D1), checked by the CFD's FINE case (`cfd/`, its export taken
    from `Car with driver`) and the T 8.3 studies re-run on the changed
    elements.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement (the driver held by the harness) and
the `sourced` requirements of each system and of the whole car pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every azimuth but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
