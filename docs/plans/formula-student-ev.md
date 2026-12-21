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
- **The interlocks along the TS wiring and a suspension member (EV
  4.4.3) are not checked.** (The front phase cables' run inside the
  cockpit is a firewalled duct now: README "The tractive system outside
  the TSAC".) Where they leave the frame the front motor leads are the
  car's cable routes, checked over the motion (README "The harness").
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
   asked yet), the front motor leads likewise. Left: the rear motor
   leads made the car's routes like the front ones (they are still
   checked as temporary routes on the generator's bodies' ends): where
   they leave the frame no tube is within a P-clip's reach, and the run
   lowered to the rear lower rail passes through the rear lower wishbone
   (README "The harness"): a bracket off the rear bay's third post, or
   the run out of the bay further aft. And the interlock wires along
   them: a pair laid as a free route of its own beside its lead crosses
   it and leaves its path (README "The harness"), so it wants the lead's
   own bundle (a route of two cables) or vias that hold it to the lead.
   And the front leads' reach (EV 4.4.3): on the gland's elbow the lead
   is 314 mm, and from the gland 26 of 18 000 rays meet the driver's legs (README "Where a broken motor lead can reach"). A
   clip where it leaves the footwell finds no tube along the lead (a
   clip's ear lies along its tube); the lead wants to be shorter, from a
   duct end further outboard.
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

13. **The hairpin** (D 6.1.3, README "Dynamics": the design row `dyn
    turning_circle_mm`): at the rack's stop the outer front tire sweeps
    9.16 m and the front wing's endplate 9.75 m against 9. The wing
    needs a mean lock of 26.1 deg (23.3 now); at 23.3 it could be no
    wider than 205 mm a side. The lock (25 deg inner) is what the corner
    clears inside the rim: the tie rod 3.15 mm off the motor's rear
    cover against the 3 the hardpoints keep, and 26 deg already takes it
    to 2.4 with the ball joints free too (README "Dynamics"). It needs a
    corner with more room at the motor's rear cover, or the steering arm
    ahead of the axle.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement (the driver held by the harness) and
the `sourced` requirements of each system and of the whole car pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every direction but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
