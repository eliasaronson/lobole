# The FS EV's firewall and coolant covers against the app's lines of sight

The car in `generators/fs_ev/` checks T 4.8.2 (the firewall) and T 7.2.3
(the plain water's cover) with the app's `line_of_sight` on the built car
([its README](../../generators/fs_ev/README.md#lines-of-sight-and-envelopes)).
Both fail there, where the generator's own rays against outlines had
passed. This plan closes what is the car's to close, and checks the catch
cans and the fluids' vents that the same parts carry.

## The problem

- **T 4.8.2 fails.** "Any straight line between the parts mentioned in
  T 4.8.1 and any part of the tallest driver" must cross the firewall.
  The lines left fall in three groups:
  - through the LV loom's section in its firewall grommet, and through the
    HV DC cables where they pass the firewall low on the left. Both are
    [pass-through-cutouts](pass-through-cutouts.md) items 1 and 2 (the
    run inside a grommet's bore; the HV cables as routes with glands) and
    stay there;
  - **inside the TS bay, never crossing the main firewall**: from the LV
    battery, out past the top of the bay's skirt to the driver's left
    upper arm, and from the inverters past the bolts of the inverter
    enclosure's centre rib and the LV plate's stand-offs. These are the
    car's: the bay's plates leave gaps that the generator's rectangles
    closed.
- **T 7.2.3 fails** for almost every plain-water source. The lines run
  low through the coolant shield's cut-outs round the radiator's weld-on
  tabs (each tab fills its cut-out but for the margin, and a tab is no
  cover), and high over the shield's top through the sidepod's skin and
  the cockpit surround, which carry no recorded 100 C rating
  (`service_max_c`), to the upper arms and trunk.
- **The footwell covers of the TS duct are not held**: their rear end
  plate does not build round the duct's grommet, and their strap to the
  footwell's post is refused (README "What is checked, and where"). A
  firewall part that is not attached is not a firewall (T 4.8.3,
  "rigid").
- **T 7.2.8 and T 7.2.9 have no row.** The catch cans must be rearward
  of the firewall and below the driver's shoulder level; their vent
  hose must have at least 3 mm inside diameter down to the bottom of the
  chassis and exit outside the bodywork. The cans are placed so; there is
  no row and no vent hose.
- **The tilt does not check the vents.** T 2.9.3's row (`fs_tilt`) tilts
  the car with every fluid full (IN 7.1.2) but does not ask whether the
  header tanks', catch cans' and brake reservoirs' vents stay above their
  fluid at 60 deg, which is what leaks at the tilt table.

## The shape of the fix

1. **The TS bay closed from inside.** Each line group above is closed by
   a part that is firewall by the README's readings (a firewall's own
   fasteners and the tubes where they pass are firewall): the skirt
   raised or a lip over the LV battery; the rib's and stand-offs' bolts
   seated in the plate they pass, or a cover plate over them. Each change
   is tried by the `line_of_sight` row of its source before the next.
2. **The coolant shield's cut-outs** close round what passes them: a
   grommet or a bonded edge trim (rated, recorded with `service_max_c`)
   in each cut-out round a tab, foot or tube, or the tab moved inside the
   shield so nothing crosses it; **over the top**, either the shield's
   lid extended to where the driver's lines cross, or the sidepod's skin
   and the cockpit surround specified and recorded for 100 C, as the
   footwell panels' layup is (`fs_car.PANEL_SERVICE`).
3. **The footwell covers held**: the end plate's outline drawn round the
   grommet so it builds, and the cover fastened to the footwell's post
   where the app finds the faces together.
4. **T 7.2.8 as a `contained_in` row** against a box from the firewall's
   rear face to the driver's shoulder height (`stage_systems.zones`), and
   **T 7.2.9 as a route**: each catch can's vent hose (3 mm ID or more)
   from its top down past the frame's lowest member and out through the
   undertray, its own row for the inside diameter and the end below the
   chassis.
5. **The vents at the tilt**: `fs_tilt` reports, for each vented fluid
   volume (header tanks, catch cans, brake fluid reservoirs), the height
   of its vent above its fluid's surface at 60 deg to either side, full;
   a row passes when every vent stays above.

## Files

`generators/fs_ev/`: `fs_hv.py` (the TS bay's plates, the footwell
cover), `fs_systems.py` (`coolant_shield`, `_sheet_cutouts`, the catch
cans and their vent hoses), `fs_car.py` (`PANEL_SERVICE`), `fs_sight.py`
(`FIREWALLS`, `WATER_COVERS`), `stage_systems.py` (the zone, the vent
route's row), `fs_tilt.py` (the vents), `fs_rules.py` (T 7.2.8, T 7.2.9,
the vents under T 2.9.3).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 7.2.3 passes; T
4.8.2's failing lines are only those through the runs' own sections
(pass-through-cutouts' items), none from inside the TS bay; the
`attachment` receipt holds both footwell covers; T 7.2.8 and T 7.2.9 pass
on rows of their own; the tilt row lists every vent's height over its
fluid at 60 deg, and a header tank turned so its cap faces outboard fails
it (a negative control).
