# A Formula Student EV: what is left

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
reviews asked for that is not built yet.

## The problem

- **Some bought parts are still envelopes**: the dampers, the rim shells
  are the vendors' own CAD, and the motor is AMK's envelope from its STEP
  (README "The bought parts from their vendors' CAD"); several estimated
  envelopes were checked against the vendors' datasheets and turned out
  wrong, and are still drawn at the old size (listed there). AMK's
  inverter STEP is not used yet.
- **The interlocks along the TS wiring and a suspension member (EV
  4.4.3) are not checked.** (The front phase cables' run inside the
  cockpit is a firewalled duct now: README "The tractive system outside
  the TSAC".) Where they leave the frame the motor leads are the car's
  cable routes, checked over the motion (README "The harness").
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

7. **Bought parts, what is left**: the inverter's STEP (AMK, public)
   in place of its envelope; the envelopes the datasheets corrected
   redrawn (the DC-DC converter, the fuse block, the discharge relay and
   resistor, the BSPD sensor, the battery isolator, the brake light, the
   radiator's end tanks); the caliper's length and width, which nothing
   public gives; what holds the motor's end cap (its ring's fastening:
   README "The corner in motion").
9. **The systems in motion**: the runs over the suspension's travel and
   the steering's lock are the app's (`stage_systems.routes_over_motion`,
   docs/assemblies/routing.md#over-a-motion), the phase cables with the
   hoses, each held 10 mm off the wheel at every sample (the route's
   clearance to the rest of the corner is the app's to measure too, not
   asked yet). Left: the rear motor leads made the car's routes like the
   front ones (they are still checked as temporary routes on the
   generator's bodies' ends); and the interlock wires along them.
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
    box brackets and the ARB's plate housings are hollowed); the rear
    wing's pylons thinner once the shell study takes a
    4 mm pylon (a skin face merged with its top read a 17.4 mm wall).

13. **The rear top V's rear joint and the rear anti-roll bar** (README
    "The bolted joints"; the clash sweep's six pairs to resolve): the 10
    mm bar runs under the first 80 mm of that V, its top 19 mm under the
    V's axis, and the V's fork (two M8 one over the other, its plates 25 mm under
    the tube), tongue and washers stand in it (587, 696 and 48 mm3 a
    side). The in-line joint that took the harness strut's rear fork off
    the rocker's pivot tab has no station on this V: it is 187 mm long,
    so its tube's cut must stop at 93 mm (the app's beam study knows a
    member by its middle), its first bolt's nut clears the rear top only
    from 53 mm, and from 53 mm its fork stands in the accumulator's way
    out (EV 5.3.1). A relief cut round the bar cannot be made either: the
    bar crosses under the tongue and the bolts on the diagonal. Nor one
    M10 on the centreline: T 3.16.4 keeps it to hoop bracing and its
    supports, and whether this V is a brace support is a reading. What is
    left is a decision: the V's rear node off the rear top node (on the
    rear upper rail ahead of the bar; the frame's studies again), the
    bar's pickup (ARBC) moved, which the kinematics own, or the V read as
    the main hoop brace's support and its end given one M10.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement (the driver held by the harness) and
the `sourced` requirements of each system and of the whole car pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every direction but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
