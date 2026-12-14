# The FS EV's bodywork, lamps and markings: what is seen from outside

The car in `generators/fs_ev/` checks its lamps by their zones and its
bodywork by its keep-outs at the static pose
([the README](../../generators/fs_ev/README.md#bodywork)). This plan
checks what the rules ask to be seen, drawn or shaped on the outside of
the car: the lamps from where the rule stands, the markings on the
panels, the bodywork's side sections, and the aero box at every setup.

## The problem

- **The lamps are placed in zones, not seen.** T 6.3.2: the brake light
  "clearly visible from the rear"; EV 5.8.12 and EV 6.3.8: the AMS and
  IMD lamps "easily visible from inside and outside the cockpit"; T
  4.10.1: a field of vision of 100 deg to either side from the driver's
  eye. Each is a `contained_in` box (`stage_systems.zones`) or nothing;
  T 11.10.1's lit area passes from the lamp's datasheet.
- **No marking is drawn.** T 12.1.2: the car number front and both
  sides, at least 150 mm high, 20 mm stroke, 25 mm clear of its
  background's edge; T 12.3.2: the university name both sides ahead of
  the main hoop, 50 mm characters; T 11.3.2 / EV 6.2.3: the LVMS on a red
  and the TSMS on an orange field of 50 mm diameter; EV 5.3.5: the TSAC
  lid's 20 mm lettering; EV 5.5.22: the ISO 7010-W012 triangle of 100
  mm, "Always Energized"; EV 4.2.1's markings. None is a region on a
  panel, so nothing shows a flat area large enough exists where the rule
  puts it. EV 6.2.2's lockout of the TSMS has no hasp on the switch.
- **T 2.3.2 is not checked**: in any side section ahead of the cockpit
  opening and outside the aero box, the bodywork has no external
  concave radii. Only T 2.3.1's openings are read.
- **The aero box and the keep-outs hold at one pose.** T 8.2.4: the
  aero restrictions hold "with any suspension setup, with or without
  driver"; the wings clear the box by a few millimetres at the static
  ride height only. T 2.1.3's keep-outs ("no part of the vehicle") are
  checked against the wings and the bodywork, not the whole `Car`.

## The shape of the fix

1. **The lamps by line of sight** (`fs_sight`, the TSAL's routine
   pointed elsewhere): the brake light's lit face from eyes behind the
   car at the heights IN sets (or a stated reading where it sets none),
   the AMS and IMD lamps from the driver's eye and from outside the
   cockpit beside it, each a `line_of_sight` row with its reading in the
   requirement's source; T 4.10.1 as the angle the driver's eye sees past
   the main hoop's and head restraint's edges to either side, head
   turned as the rule allows.
2. **The markings as sketch regions** on the nose, the side panels, the
   switch panel and the TSAC's lid (`fs_bodywork`, `fs_accumulator`),
   each a region of the stated size on a face flat enough to carry it; a
   row per marking that its region lies on its panel, in the place the
   rule names (ahead of the main hoop, within 50 mm of the bodywork's
   top), and that its height and stroke meet the rule. The TSMS gets the
   lockout hasp its maker sells, as a bought part.
3. **T 2.3.2**: side sections of the nose, the top panel and the cowl
   (`section` at a set of y planes ahead of the cockpit opening), each
   section's outer curve checked for a concave span outside the aero
   box; a row per panel.
4. **T 8.2.4 at every setup**: the aero box's rows re-run at full droop
   and full bump and with and without the driver (the poses from
   `fs_hardpoints.solve_pose`); **T 2.1.3** against the whole
   `Car`, the suspension excepted as the rule excepts it.

## Files

`generators/fs_ev/`: `fs_sight.py` (the lamps' and the field of vision's
rows), `fs_cov2.py` and `fs_cockpit.py` (the brake light, the dash
lamps), `fs_bodywork.py` (the markings' regions, the side sections),
`fs_accumulator.py` (the lid's lettering), `fs_systems.py` (the TSMS's
hasp), `stage_aero.py` and `fs_aero.py` (T 8.2.4's poses, T 2.1.3 on
`Car`), `fs_templates.py` (the keep-outs), `fs_rules.py`.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 6.3.2, T 4.10.1, EV
5.8.12, EV 6.3.8, T 12.1.2, T 12.3.2, T 11.3.2, EV 6.2.2, EV 6.2.3, EV
5.3.5, EV 5.5.22, T 2.3.2, T 8.2.4 and T 2.1.3 on `Car` are carried rows
that pass; the brake light moved under the rear wing's endplate fails
T 6.3.2 (a negative control); a number region of 140 mm fails T 12.1.2;
the renders show the markings.
