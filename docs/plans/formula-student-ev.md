# A Formula Student EV: what is left

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
reviews asked for that is not built yet.

## The problem

- **The bought parts are envelopes**: the motor, the caliper, the damper,
  the inverters and the cooling, LV and shutdown parts are modelled from
  their datasheets' outlines (no vendor STEP fetched), several of them with
  estimated dimensions (marked in `systems.json` `design.sources`).
- **Some BOM rows are several purchases**: a modelled part that holds
  several vendors' envelopes cannot be bought under one part number.
- **The systems are checked at static only**: the hoses and phase cables
  to the hub motors are not run over the suspension's travel and the
  steering's lock, and nothing checks the cables' bend radii or the
  EV 4.4.3 interlocks along the TS wiring and a suspension member.
- **The TSAL is not seen from everywhere (EV 4.10.8)**: inside the RPE and
  within 75 mm of the main hoop's top, every position tried leaves 30-50 %
  of the azimuths hidden by the hoop, its V and its braces
  (`systems.json` `tsal_visibility`).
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
8. **Split the multi-vendor envelopes** so every BOM row is one purchase:
   the accumulator's `TSAC electrical envelopes` (fans, AIRs, fuse,
   precharge, AMS master, IMD, connectors) and `TSAC maintenance plugs`
   are one part each and stay unsourced; the wheel is bought under two
   vendors' names. The corner stage's own project should carry the
   corners' fastening features (`corner_mounting.py`, applied at the car
   stage now so the uprights' topology is not re-run).
9. **The systems in motion**: the hub motors' hoses and phase cables as
   flexible runs checked over the suspension's travel and the steering's
   lock, the interlock wires along them.
10. **The TSAL**: two lamps (one each side of the hoop's top) or a mount
    the rule's reading allows, re-checked by the rays.
11. **A cooling test** of one circuit (radiator, pump, cold plate) before
    the sidepods are laid up, against `fs_systems_calc`'s assumptions.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement and
each system's `sourced` requirement pass; `systems.json`'s zones pass and
its TSAL rays see the lamp from every azimuth but the rule's allowance; the
car's mass and CoG are reported against 205 kg and 270 mm.
