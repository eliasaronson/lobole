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
- **The front phase cables cannot keep a cable's bend**: checked over the
  suspension's travel and the steering's lock with the brake and coolant
  hoses (`stage_systems.routes_over_motion`, the app's route_report over a
  motion study), the rear ones reach with 31 % to spare and bend no
  tighter than 73 mm; the front ones, from the conduit's end to the
  gland, are drawn with 26 mm bends where a 13 mm shielded lead wants
  5 x its diameter (ESTIMATED: no AMK sheet), and at 65 mm the shortest
  run between those ends is 266 mm against their 251. The generator's
  phase cables are bodies, not the app's routes, so the check is a
  temporary route on their ends. Nothing checks the EV 4.4.3 interlocks
  along the TS wiring and a suspension member.
- **The front motor's coolant hoses do not reach at full lock (T 7.2)**:
  the end cap's ports face inboard 118 mm from the kingpin and swing
  +-50 mm to either lock; from their last clip on the fan shroud the app's
  shortest run keeping their 33 mm radius is 596-617 mm over the motion
  (the least-bending one 707) against tails of 560 and 525, and a tail
  long enough has nowhere to lie at static between the radiator, the tie
  rod, the phase cables and the sidepod.
- **The TSAL is not seen from everywhere (EV 4.10.8)**: inside the RPE and
  within 75 mm of the main hoop's top, every position tried leaves 30-50 %
  of the azimuths hidden by the hoop, its V and its braces
  (`systems.json` `tsal_visibility`).
- **The car is 242.4 kg (243.0 with the allowance) against the spec's 205**, which this layout cannot
  reach without losing points (README "Mass round", "Mass round 2"): a kg
  is worth 0.7 points, and the frame, the pack and the bought drive are
  147 kg of it. Of the levers the first round left, the rear wing's
  brackets are taken; the pedal box turned out to fail T 6.1.10 as built
  (FoS 0.67), and its braced fix (FoS 2.0, 0.34 kg lighter) waits for the
  front right brake line to leave the tray's front edge; the frame tabs
  wait for a study of a tab's clamped stack.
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
   asked yet). Left: the phase cables made the car's routes (cable routes with
   a datasheet's bend, so the check runs on the cable as built, not on a
   temporary route on the generator's body's ends) and the front ones
   re-laid to keep that bend; the interlock wires along them; and the
   front motor's coolant hoses taken to a fitting the steering moves
   less: ports on the upright near the upper ball joint (the kingpin), or
   the hoses clipped along the upper wishbone to its outer end (a clip
   there tried from the rear leg's inner end still bent to 32 mm at
   lock), re-checked by the same study.
10. **The TSAL**: two lamps (one each side of the hoop's top) or a mount
    the rule's reading allows, re-checked by the rays.
11. **A cooling test** of one circuit (radiator, pump, cold plate) before
    the sidepods are laid up, against `fs_systems_calc`'s assumptions.
12. **Mass, what is left**: the frame tabs checked and lightened (an
    assembly study of a tab with its bolt, spacers and the bearing's inner
    ring bonded, each tab under its joint's worst force,
    `susp_hardware.joint_loads`, before the ears go from 4 to 3 mm and the
    box brackets and the ARB's plate housings are hollowed); the braced
    pedal box built (`fs_controls.PEDAL_BOX_BRACED`) once the front right
    brake line runs clear of the tray's front edge (with the routing's
    owner); the rear wing's pylons thinner once the shell study takes a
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
its TSAL rays see the lamp from every azimuth but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
