# The FS EV's critical fasteners and its cost BOM

The car in `generators/fs_ev/` checks its nuts by standard from the
exported BOM (`stage_car_checks.bom`: T 10.2.1) and states T 10.2.4 by
construction. This plan checks the critical fasteners themselves (grade,
type, rod ends, what touches the ground first) from the app's fastener
list, and makes the BOM one purchase a row, as the cost report asks.

## The problem

- **T 10.1.2's grade and type are not checked.** Critical fasteners must
  be steel, at least M4 8.8, and of the listed types (hex, ISO 4017 /
  4014; socket head, ISO 4762, DIN 7984, ISO 7379). The car uses ISO 7380
  button heads on the bodywork, which are not critical (T 10.1.1);
  nothing shows that no button head, countersunk screw or grade below
  8.8 sits in the primary structure, steering, brakes, harness or
  suspension.
- **T 10.2.5 is not checked**: rod ends in double shear or captured by a
  washer larger than the ball's bore. `stage_suspension` computes the
  joints' bolts in double shear for strength; no row reads the rule.
- **T 10.1.5 is not checked**: no critical fastener on the chassis may
  touch the ground before the chassis structure next to it at full
  jounce or with a failed suspension.
- **T 10.2.4 passes by construction**, not by measure: the screws are
  sized for two threads past the lock nut, and no row reads the
  projection of the screws as built.
- **One BOM row can be more than one purchase.** The TSMP part holds the
  two measuring points and the GND socket (three Stäubli sockets) in one
  row of quantity 1; the two brake pressure sensors are one part "the
  pair". S 3.4.1's cost BOM is "a sorted list of all parts"; a row's
  quantity must be what is bought.

## The shape of the fix

1. **A walk of the app's fastener list** (`check_fasteners` on `Car`,
   with each fastener's standard, size and grade and the parts it joins):
   the fasteners joining primary structure, steering, brakes, harness,
   suspension or the TSAC's mounts are critical (T 10.1.1, by the joined
   parts' groups); each is checked for steel, M4 or more, 8.8 or more,
   and a listed type. A row for T 10.1.2 naming any that fail; for T
   10.1.3, the types found.
2. **T 10.2.5**: every rod end (the parts `susp_hardware` places as rod
   ends) with its bolt's shear planes as built, or the captured washer's
   outside diameter against the ball's bore; a row per corner.
3. **T 10.1.5**: at full jounce (the packer) and with the corner's
   damper removed, the lowest point of every critical fastener on the
   chassis against the lowest point of the chassis structure within
   100 mm of it; a row that none is lower.
4. **T 10.2.4 measured**: for every screw with a lock nut, the thread
   standing past the nut's top face from the placed parts, at least two
   pitches.
5. **One part, one purchase**: the TSMP's sockets become one part placed
   three times (the GND socket's colour as its own part if it is a
   different order code), the brake pressure sensors one part placed
   twice; a BOM check that no bought part's source describes more than
   one item ("the pair", "x 2", a count in its name) and that the BOM's
   rows are sorted as S 3.4.1 asks.

## Files

`generators/fs_ev/`: `stage_car_checks.py` (the fastener walk, T 10.1.5,
T 10.2.4 measured, the BOM check), `susp_hardware.py` and
`stage_suspension.py` (T 10.2.5), `fs_systems.py` (the TSMP sockets,
the pressure sensors), `fs_hv.py` (the TSMP leads' ends on each socket),
`fs_rules.py` (T 10.1.2, T 10.1.3, T 10.1.5, T 10.2.5, S 3.4.1).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 10.1.2, T 10.1.3, T
10.1.5, T 10.2.4 and T 10.2.5 are carried and pass; one primary
structure screw changed to ISO 7380 fails T 10.1.2 (a negative control);
`fs_ev_bom.csv` lists the measuring point socket with quantity 3 and the
brake pressure sensor with quantity 2, and the BOM check finds no bought
part that is more than one purchase.
