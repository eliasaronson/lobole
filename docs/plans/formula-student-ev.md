# A Formula Student EV: the second design round

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
review of the first round asked for and what the app now makes possible.

## The problem

- **The bought parts are envelopes**: the motor, the caliper and the
  damper are modelled from their datasheets' outlines, not their vendors'
  geometry.
- **Some BOM rows are several purchases**: a modelled part that holds
  several vendors' envelopes cannot be bought under one part number.

## The shape of the fix

Each stage is integrated into the car as it lands (`build.py` through
`stage_car.py`), not at the end, so a fault found is fixed by its owner.

7. **Bought parts**: vendor STEPs where fetchable (motor, caliper, damper),
   checked against the envelopes they replace.
8. **Split the multi-vendor envelopes** so every BOM row is one purchase:
   the accumulator's `TSAC electrical envelopes` (fans, AIRs, fuse,
   precharge, AMS master, IMD, connectors) and `TSAC maintenance plugs`
   are one part each and stay unsourced; the wheel is bought under two
   vendors' names. The corner stage's own project should carry the
   corners' fastening features (`corner_mounting.py`, applied at the car
   stage now so the uprights' topology is not re-run).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the car's `attached` requirement and
each system's `sourced` requirement pass; the car's mass and CoG are
reported against 205 kg and 270 mm.
