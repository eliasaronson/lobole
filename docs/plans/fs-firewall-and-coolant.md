# The FS EV's firewall and coolant covers: what the lines of sight leave

The car in `generators/fs_ev/` checks T 4.8.2 (the firewall) and T 7.2.3
(the plain water's cover) with the app's `line_of_sight` on the built car
([its README](../../generators/fs_ev/README.md#lines-of-sight-and-envelopes),
which states the readings: the firewall's sealed edge, the bulkhead
fittings in its thickness, the riding fasteners, the rated covers). This
plan is what is left to close.

## The problem

- **T 4.8.2's last lines** do not cross the firewall: the LV battery's
  case and cells see the driver's left arm from inside the TS bay, out
  past the top of the bay's skirt.
- **T 7.2.3 fails** for every plain-water source. Traced on the
  radiator, the pump and the pump-to-inverter hose: low, through the
  coolant shield's cut-outs round the radiator's spacers and bolts and
  the pump's bracket and tabs (the cut-out is the part's section and a 3
  mm margin; the part is no cover); through the seat; between the
  frame's tubes, which are not counted. The right inverter hose shroud's
  front still stands 8 mm off the TS bay front plate (the left's turns
  back to the plate: `fs_systems.SHROUD_RETURN_Y`).

## The shape of the fix

1. **The LV battery's lines**: the skirt raised over the battery's top
   on the driver's side, or a rated lid over the battery, checked
   against the arm's lines.
2. **The shield's cut-outs closed**: a silicone edge trim (rated,
   recorded with `service_max_c`) round each tab, spacer and bolt that
   crosses the shield, modelled as a body that fills the margin, or the
   tabs moved inside the shield so nothing crosses it. Closing the
   cut-outs to 0.5 mm without a trim was tried: the shield met a harness
   tab and the catch cans' guards met the pump's tabs and the tubes'
   grommets in the clash sweep, so the margin stays 3 mm and the trim
   takes it up. `line_of_sight` refuses a body that two targets name, so
   a trim is a body of its own, not a clipped region of the part it
   seals round.
3. **The right shroud's front** returned to the plate as the left's is.
4. **The front of the sidepod**: a rated cover inboard of the
   suspension's openings in the side panels (between the front hoop and
   the radiator's front face), checked against the radiators' lines to
   the feet.

## Files

`generators/fs_ev/`: `fs_systems.py` (`coolant_shield`,
`_sheet_cutouts`, `lv_battery`), `fs_bodywork.py` (the side panels'
openings), `fs_sight.py` (the covers).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 4.8.2's and T
7.2.3's rows pass in the systems receipt's `sight`.
