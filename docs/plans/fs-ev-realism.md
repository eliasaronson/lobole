# FS EV: parts that look like the real thing

The car (generators/fs_ev) passes every gate and does not look like a car.
Rendered close up, ~70 parts are envelopes -- a box or a cylinder where a
datasheet shows a housing with flanges, ports and connectors -- and a few
are plainly wrong: the tyre's section has no tread at all (two sidewall
discs joined at the bead: the "cotton reel"), the steering wheel is a flat
disc, the dash a white box, the coolant hoses solid rods that end in the
air beside the motors, the rear wing stands on two plates with nothing to
hold it sideways. This round makes the parts what they are, and keeps
every gate.

The rule a primitive is judged by: a Box or Cylinder stays only where a
sketch of the real part would give the identical solid (a tube, a plate,
a spacer, a honeycomb block). Everything else is drawn from its
datasheet: housings with their flanges and mounting ears, connectors,
ports and fittings; fluid carriers hollow and ending on fittings at ports;
nothing floats; every part in its system's folder; masses as built.

## What is built

1. **Shapes** (`fs_shapes.py`, new): body builders returning the data
   bodies `stage_systems.build_body` makes -- a revolved profile about any
   axis (`rev`), a rounded-corner prism (`plate` with corner radii) -- and
   the bought parts made of them: hose barbs, AN fittings, worm-drive
   clamps, M22 pilot devices, Deutsch-style connectors, rounded housings
   with ears. `build_body` gains the two kinds.
2. **Tyre** (`corner_wheel.py`): the Hoosier 43075's section from its
   datasheet (OD 411.5, section width 211 on our 7.5 in rim, tread 185.4,
   bead on the Keizer seats): a flat tread, square shoulders, the
   sidewall bulging to the section width and coming down over the rim's
   flange curl to the bead; a carcass 9 mm under the tread and 5 mm at the
   sidewall, so its inertia is where the rubber is (the mass stays the
   catalogue's by override). Checked clear of the shells (`measure`).
3. **Steering wheel** (`fs_wheel.py` layout, `stage_controls.build_steering`
   builds it, `fs_systems.dash` its bought parts): a CFRP plate inside the
   old wheel's swept circle (so T 2.8.6 / T 2.8.8 and the frame that was
   designed round them hold at every steering angle) -- flat top and
   bottom, two moulded grips, finger cut-outs, the quick release's hub;
   buttons (ready-to-drive, regen, launch, radio, pit limiter, a drive-mode
   rotary: each a bought part on the plate), two regen paddles on
   micro-switches behind it, the wheel's connector and its coiled lead to
   the LV harness. Ready-to-drive moves from the switch panel to the wheel.
4. **Dash**: the AiM MXS 1.3 Strada drawn from AiM's drawing (case,
   bezel, screen recess, its 37-pin connector and the lead), a CFRP cowl
   round it on the front hoop, the AMS, IMD and TS-off lamps moved into
   the driver's sight beside the display (EV 5.8.12 / EV 6.3.8 want them
   visible to the driver), on the cowl.
5. **Cooling**: every hose hollow (silicone, its real wall), ending on a
   barb with a worm-drive clamp at each port: radiator tanks, pump,
   cold-plate unions, tee, header tank, catch can, and the motors' jackets
   -- the end cap gains two ported bosses (`corner_mounting.build_cap`:
   the 1.5 mm annulus round the motor is the jacket AMK leaves to the
   user). The flexible run to each corner starts at a bulkhead union on a
   frame tab and is checked over travel and lock as the brake hoses are
   (`fs_brakes.hose_check`'s method). Header tank and catch can: welded
   hollow tanks with walls, a pressure cap, ports and tabs. Pump: the
   EBP40's motor can, volute and ports. Radiator: core, tanks, fittings.
6. **Envelopes elsewhere** (fs_systems, fs_accumulator, fs_safety,
   fs_car_mount, fs_brakes): each box or cylinder replaced by its part's
   real shape, or kept with the reason (a list in the README).
7. **Folders**: `Systems (car)` (408 leaves) splits into sub-assemblies by
   system (the mass budget's rows: inverters, cooling, LV and shutdown,
   dash and controls, harness, brake lines, safety, fasteners);
   `Bodywork (car)` the same (panels, floor and undertray, nose, sidepods,
   their tabs and screws). The suspension assemblies keep their shape
   (their mates and studies are the corner stage's; said why).
8. **Rear wing sideways**: the two pylons are plates in the car's
   centre-plane direction, ~14 N/mm sideways together. Two crossed stays
   between them (an X in rear view, 4130 tube on M6 rod ends: pylon top
   to the other side's tab on the rear top cross) make the pylons, the
   main element and the cross a braced frame. A lateral case in the aero
   stage (the wing's mass at 2.4 g -- 1.6 g cornering with a 1.5 kerb
   factor -- plus its endplates' side force at 25 m/s and 15 deg yaw), with
   requirements: deflection <= 5 mm, the stays' and pylons' factor >= 2,
   the first lateral mode >= 25 Hz (over wheel hop). The front wing gets
   the same case, and a fix if it fails.
9. **Gates** kept: clash 0 to resolve, rules, attachment (all held),
   sources, CoG, mass; the mass budget updated with hollow parts weighed
   as built and the delta against 241.7 kg reported.

## Files

`generators/fs_ev/`: fs_shapes.py (new), fs_wheel.py (new), closeups.py
(new, the close-up renders), corner_wheel.py, corner_mounting.py,
stage_controls.py, fs_systems.py, fs_brakes.py, fs_safety.py,
fs_accumulator.py, fs_car_mount.py, stage_systems.py, stage_car.py,
fs_car.py, stage_aero.py, fs_car_mass.py, README.md.

## Verified by

The full build (`build.py --force` once the wheel and the aero stage's
case are in: every stage re-keys on corner_wheel.py), its receipts: clash
`to_resolve` 0, `rules_report` all pass, `systems.json` attachment and
sources all held / sourced, the aero stage's new lateral cases passing
their requirements, the hose checks passing, car.json mass and CoG. And
`closeups.py` before (`realism_before_*`) and after (`realism_*`) of
each item, looked at against photographs of FS cars, what still looks
wrong listed.
