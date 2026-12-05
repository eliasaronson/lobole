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
- **The cables are checked at static only**: the phase cables to the hub
  motors are not run over the suspension's travel and the steering's lock,
  and nothing checks their bend radii or the EV 4.4.3 interlocks along the
  TS wiring and a suspension member. (The brake and coolant hoses are:
  `stage_systems.hose_motion`, the app's hose solve at each pose.)
- **The front motor's coolant hoses do not reach at full lock (T 7.2)**:
  the end cap's ports face inboard 118 mm from the kingpin and swing
  +-50 mm to either lock; from their last clip on the fan shroud the app's
  taut run at the worst lock is 708 and 671 mm against tails of 560 and
  525, and a tail long enough has nowhere to lie at static between the
  radiator, the tie rod, the phase cables and the sidepod.
- **The TSAL is not seen from everywhere (EV 4.10.8)**: inside the RPE and
  within 75 mm of the main hoop's top, every position tried leaves 30-50 %
  of the azimuths hidden by the hoop, its V and its braces
  (`systems.json` `tsal_visibility`).
- **The car is 241.7 kg against the spec's 205**, which this layout cannot
  reach without losing points (README "Mass round"): a kg is worth 0.7
  points, and the frame, the pack and the bought drive are 147 kg of it.
  The levers left: the suspension's frame tabs (3.8 kg), the pedal tray
  and the rear wing's pylons.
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
9. **The systems in motion**: the phase cables as flexible runs checked
   over the suspension's travel and the steering's lock (as the hoses
   are: `stage_systems.hose_motion`), the interlock wires along them; the
   hoses' runs swept through those poses against the corner's parts (at
   the poses only their bends, reach and the tire's clearance are
   checked; the clash sweep sees them at static); and the front motor's
   coolant hoses taken to a fitting the steering moves less: ports on the
   upright near the upper ball joint (the kingpin), or the hoses clipped
   along the upper wishbone to its outer end (a clip there tried from the
   rear leg's inner end still bent to 32 mm at lock), re-checked with
   `hose_motion`.
10. **The TSAL**: two lamps (one each side of the hoop's top) or a mount
    the rule's reading allows, re-checked by the rays.
11. **A cooling test** of one circuit (radiator, pump, cold plate) before
    the sidepods are laid up, against `fs_systems_calc`'s assumptions.
12. **Mass, what is left**: the suspension's 30 frame tabs redesigned
    (the box brackets and their spacer bosses: `fs_suspension`, re-running
    the suspension and corner stages); the pedal tray pocketed against a
    study of its 2 kN load path; the rear wing's 8 mm pylons and its flap
    brackets thinned against the laminate shell study (the pylons' FoS is
    13 in the lateral case). Pack D was weighed against C on the
    accumulator's row model and does not fit this layout (README "Pack D
    against C"): it waits for a wheelbase change.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement (the driver held by the harness) and
the `sourced` requirements of each system and of the whole car pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every azimuth but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm, and
`laptime.json` `mass_price` gives a kg's points.
