# The FS EV's firewall and coolant covers: what the lines of sight leave

The car in `generators/fs_ev/` checks T 4.8.2 (the firewall) and T 7.2.3
(the plain water's cover) with the app's `line_of_sight` on the built car
([its README](../../generators/fs_ev/README.md#lines-of-sight-and-envelopes),
which states the readings: the firewall's sealed edge, the runs in its
thickness, the riding fasteners, the rated covers). The catch cans
(T 7.2.6, T 7.2.8, T 7.2.9) and the vents at the tilt are checked there
too. This plan is what is left to close.

## The problem

- **T 4.8.2's last lines** cross the firewall's plane inside the runs
  that pass it: down the LV loom's sleeve and down the rear brake trunk's
  bore. The run counts as firewall between the firewall's faces, but a
  ray reads a tube's inside as empty, so the TSAC, the HV DC cables, the
  junction box, the logger and the TSMP resistor see the driver's left
  arm through them. (The LV battery's lines stay inside the TS bay, out
  past the skirt's top.)
- **T 7.2.3 fails** for every plain-water source. Traced on the
  radiator, the pump and the pump-to-inverter hose: low, through the
  coolant shield's cut-outs round the radiator's spacers and bolts and
  the pump's bracket and tabs (the cut-out is the part's section and a 3
  mm margin; the part is no cover); through the seat; between the
  frame's tubes, which are not counted.

## The shape of the fix

1. **The brake trunk through a -3AN bulkhead union** in the firewall
   (the trunk split into two routes, the union a bought part on the
   firewall's TS face where the tee is now): a solid fitting fills the
   hole, as brake lines through a firewall are done. The LV loom the same
   way, through a bulkhead connector (two looms, the connector a bought
   part on the firewall), or the reading that a run's inside in the
   firewall's thickness is sealed, if the officials take it.
2. **The shield's cut-outs closed**: a silicone edge trim (rated,
   recorded with `service_max_c`) round each tab, spacer and bolt that
   crosses the shield, modelled as a body that fills the margin, or the
   tabs moved inside the shield so nothing crosses it. Closing the
   cut-outs to 0.5 mm without a trim was tried: the shield met a harness
   tab and the catch cans' guards met the pump's tabs and the tubes'
   grommets in the clash sweep, so the margin stays 3 mm and the trim
   takes it up.
3. **The front of the sidepod**: a rated cover inboard of the
   suspension's openings in the side panels (between the front hoop and
   the radiator's front face), checked against the radiators' lines to
   the feet.

## Files

`generators/fs_ev/`: `stage_systems.py` (the firewall's openings, the
routes), `fs_systems.py` (`coolant_shield`, `_sheet_cutouts`, the
brake trunk's tee), `fs_bodywork.py` (the side panels'
openings), `fs_sight.py` (the covers).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 4.8.2's and T
7.2.3's rows pass in the systems receipt's `sight`.
