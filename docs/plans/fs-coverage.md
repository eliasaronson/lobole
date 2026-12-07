# The Formula Student EV against the whole rulebook

The car in `generators/fs_ev/` ([its README](../../generators/fs_ev/README.md))
reports 60 of 62 carried rules passing. This plan is what a walk of every T,
EV and IN rule of FS Rules 2027 v1.1 (`scratch/fs_ev/rules/rules.txt`) against
`fs_rules.py`, the stage receipts and the BOM found missing. What
[the other plan](formula-student-ev.md) already holds (its items 7-13) is
cited, not repeated.

## The problem

- **The rules report counts what it carries.** `fs_rules.py` holds 62 rows;
  the stages check 40 more that it does not carry
  (`rules_report.md`, second table), and about 60 design rules are in
  neither. "60 pass" says nothing about them.
- **Several passing rows do not test the rule's words**: a demand where the
  rule asks a capacity, one source where it says "any", a method the rule
  allows only for a part we do not use.
- **The tractive system outside the TSAC is two cables and a plug.** The
  parts a scrutineer asks for first (HVD, data logger, discharge, measuring
  points with their cover and resistors, grounding, interlocks) are absent
  or one envelope.
- **Nothing is predicted for the rain test, the brake test or the
  ready-to-drive sound**, though the receipts hold the numbers that would.

Sizes are agent rounds (R): one agent, one worktree, built and checked.
Each group is ordered by the risk of failing scrutineering.

**Closed by the HV round** (R column "closed"; the README's [tractive
system outside the TSAC](../../generators/fs_ev/README.md#the-tractive-system-outside-the-tsac)
says what was built): A1, A2, A3, A4, A8, B1, B2, B3, C2's TS half (every
TS part and the LV battery cast; T 7.2.3's coolant sources are still
open), D4. Their rows are carried in `fs_rules.py` (EV 3.1.1-3.1.4, 3.2.2,
3.2.3, 4.1.1, 4.4.1, 4.6.4, 4.7.1, 4.7.5, 4.7.6, 4.8.1, 4.9.1, 4.10.4,
5.8.3, 5.8.5, 6.1.5, 6.3.6, T 4.8.2, T 4.8.7, T 11.1.7, T 11.6.9). C1 is
in part: the RPE is a hull (`fs_hv.rpe_planes`) and every layout TS part
is checked against it; the rack, T 6.1.9 and T 11.12.3 are not.

**Closed by the cov2 round** (the README's [rules the cov2 round
added](../../generators/fs_ev/README.md#the-rules-the-cov2-round-added)):
A5, A6, A7, A9, C1, C3, C4, C7, C9, C13, D2, D3, D5, D6, D7, the lock nuts
of B8 and C5, T 3.8.5 of C8, the TSAL's single lamp of B5. Their rows are
in `fs_rules.py`. What it found open, each a failing row with its reason:

- **EV 4.10.8 (B5)**: one lamp under the main hoop's top bar in the hoop's
  plane, left of the node its V and braces leave from, is seen whole from
  54 % of the eye points (1.6 m high, 0.5-3 m round it, outside the car's
  plan, the rear wing in the ray set). The other plan's item 10, tried
  (2026-12-07): a 600 mm top (the legs vertical from the feet), the braces'
  heads at its straight's ends (y +-183), the plane V's apex down on the
  harness bar's centre, the lamp under the top's centre. The rays: 68 %
  seen whole with the lamp hung as built, 79 % hung 10 mm lower (to EV
  4.10.7's 75 mm), 84 % with a 12 mm lens there, 8 % of the eye points
  failing once a lens point the hoop hides within 10 deg of its plane
  counts as the allowance whatever else lies on that line; what still
  hides it is the top bar over the lamp from 10-25 deg off
  the hoop's plane within 1.75 m (EV 4.10.7 lets the lamp hang no lower,
  and any lamp under the bar sits in that cone), and the braces' heads
  beside the hoop from 5-10 deg behind it. The SES main hoop case, its
  9 kN at the top's centre with no node there: 575 MPa on the top
  against the welded 180 (80 as built), so it was not built. What would
  pass both: the SES's own load point read as the top where the braces
  land (the SES document, not the rules text, says where; to confirm),
  or a top carried at its centre by members that stay 165 mm from the
  lamp at its height (none found that the lamp does not then hit).
- **T 7.2.3 (C2)**: the header tanks on the SIS uppers, the pumps and the
  hoses in the sidepods have straight lines to the driver past the
  firewalls (the side panels are not in the ray set and are not a 100 C
  cover): 465 015 of 659 184 rays. A 100 C cover tried in the rays only
  (an aluminium sheet at |y| 280 from x 440 to 1160, z 30 to 440) leaves
  49 835: the driver's arms reach |y| 298 over the SIS uppers (x 640-790,
  z 360-430), outboard of any cover on the frame's side, and the hoses
  into the cockpit to the inverters under the seat (|y| 204) are inside
  it. A cover over the sidepod's inner wall up to the cockpit's rim, and
  covers over the inverter hoses' runs inside the cockpit (or the tanks
  and pumps behind the firewall).
- **C4's packaging**: the front motor end caps touch the upper wishbone at
  full bump and lock and the tie rod at full rebound and the stop
  (`corner in motion (packaging)`, an extra check).
- **The frame's spigot joints** (D2: sleeves and inserts, ~4 kg) and the
  pedal box's opened bracket are in the hand calculations and the
  controls stage; the sleeves are not modelled as bodies.

## A. Systems missing (10)

| # | rule | today | build | R |
|---|---|---|---|---|
| A1 | EV 4.8.1 "disconnect at least one pole of the TS accumulator by quickly removing an unobstructed and directly accessible element ... without removing any bodywork. The HVD must be above 350 mm from the ground"; 4.8.2 within 10 s; 4.8.5 no tools, interlock | No HVD. The only TS connector is the HVA280 plug on the TSAC's left wall (`fs_accumulator.py` `electrical_items`), and the TSAC's top is at z 273 (`rules_report.md` EV 5.5.1) | A manual service disconnect in the DC+ run, above 350 mm, inside the RPE, reached with the bodywork on, marked "HVD", its interlock in the SDC; its dummy on the push bar (EV 4.8.3). Rows: height, reach (rays from outside), RPE | closed |
| A2 | EV 4.6.2 "data logger must be in an easily accessible location ... within 15 min"; 4.6.3 "must not be placed within the TSAC"; 4.6.4 "in the negative TS supply between the most negative AIR and the inverters" | Absent. HV DC- is one 258 mm cable from the TSAC to the inverter enclosure (`systems.json` `design.routes`) | A TS enclosure for the officials' logger in the DC- run, with its fused voltage sense to the vehicle side of the most positive AIR (EV 4.6.5); envelope from the Event Handbook | closed |
| A3 | EV 6.1.5 "voltage in the TS must drop to below 60 V DC ... in less than 5 s"; EV 4.9.2 "still discharges the intermediate circuit capacitors if the HVD has been removed" | No discharge resistor or relay anywhere (BOM: precharge only) | Discharge resistor and NC relay on the inverter side of the HVD; a row computing the time from the DC link's capacitance and the resistor's continuous rating at 588 V (EV 4.9.1) | closed |
| A4 | EV 3.1.1 TS enclosures "a grounded solid layer"; 3.1.3 "resistance to LVS ground is below 100 mΩ ... grounding wire is able to continuously carry at least 10 % of the TS accumulator main fuse current rating"; 3.1.4 conductive parts "within 100 mm of any TS component ... below 100 Ω"; EV 6.3.6 IMD line "to the main hoop" | No ground strap, stud or bond in any module or the loom. The motors sit on uprights behind rod ends; the seat, TS cover, rear side panels and undertray are CFRP within 100 mm of TS parts | Straps (20 A for the 200 A fuse) from each upright, the inverter enclosure, the TSAC and the firewall's aluminium to frame studs; bond points on each CFRP part near TS; the IMD's two lines; the LVS ground stud (T 11.1.7). A row listing every conductive part within 100 mm of a TS part and its path to the frame | closed |
| A5 | T 6.2.1 "A BOTS must be installed ... brake pedal over-travel results in the SDC being opened"; T 11.8.4 "Two springs must be used to return the foot pedal" | `controls.json` `extra_rules`: "not checked ... the BOTS switch is not" modelled; springs are envelopes; neither is in the loom (`fs_loom.py`) | The switch on the pedal box behind the pedal's over-travel, a row that the pedal reaches it past full travel at every balance setting and not before; two real springs; both wired | closed (cov2: the pedal box opened for the over-travel) |
| A6 | T 5.9.1 "All moving suspension and steering system components ... inside the cockpit between the front hoop and a vertical plane 100 mm rearward of the pedals, must be shielded with solid material"; T 5.8.1 "covered with a minimum thickness of 12 mm of padding" | No cover over the intermediate shaft, its joints and the rack in the footwell; no roll bar padding part | A removable cover (T 5.9.2) and SFI 45.1 padding on the hoop, the braces and the head restraint plate's edges within the helmet's reach; a row from the helmet's swept volume | closed (cov2) |
| A7 | T 7.3.5 "Finger guards are required to cover any parts that spin while the vehicle is stationary ... prevent the passage of a 12 mm diameter object" | Two radiator fans and four TSAC fans, no guard part (a loss factor in `fs_acc_thermal.py` only) | Guards as bought parts on both fan sets; the TSAC's also stop the 6 mm probe (EV 4.5.1) | closed (cov2) |
| A8 | T 11.6.6 "a DC circuit current sensor only must be used"; T 11.6.9 BSPD sensors "must not be installed inside the TSAC"; EV 5.8.3 AMS measures "the TS current ... temperature of at least 30 % of the cells"; EV 5.8.5 sensor "less than 15 mm away from the cell temperature reference point"; EV 4.10.4 detection "inside the respective TS enclosure"; EV 5.8.9 officials' logger on the warmest negative terminal | AMS master and a slave envelope per segment; no current sensor (neither the AMS's nor the BSPD's), no temperature sensors, no TSAL detection boards, no room kept for the officials' device | The two current sensors (one in the TSAC, one outside), the sensor count and positions per segment (126 of 420 cells), the TSAL's red board in the inverter enclosure and green board in the TSAC, a kept volume for the logger | closed |
| A9 | T 13.1.1 push bar, 13.1.6 "Two pairs of high-voltage insulating gloves and a multimeter ... attached to the push bar"; T 13.2.1 jacks "all driven wheels are at least 75 mm off the ground"; IN 9.2.3 rain test on the jacks, driven wheels removed; EV 8.1 hand cart; EV 7.1.5 charger | The car carries the pick-up points only (`Rear jacking bar`, `Push bar eyes`); the equipment is not modelled | Push bar, two jacks, hand cart (footprint EV 8.1.12, firewall 8.1.7) and charger panel as their own generator output; rows: lift 75 mm, CoG inside the supports with all four wheels off, inside the car's plan view (T 13.2.3) | closed (cov2: `equipment.lob`) |
| A10 | T 14, T 15 (ASB, RES, ASMS, three ASSIs, steering actuator); Table 1: DV skidpad and DV acceleration are 150 of the class's 1000 points | Nothing | The autonomous system, or the class score capped at 850; it changes the SDC, the brake system, the steering column and the master switch panel | 3+ |

## B. Systems incomplete (9)

| # | rule | today | build | R |
|---|---|---|---|---|
| B1 | T 4.8.1 "A firewall must separate the cockpit from ... any TS component"; T 4.8.7 "One solid layer, facing the TS side, must be made of aluminium with a thickness of at least 0.5 mm ... second layer ... sufficient to prevent penetrating this layer with a 4 mm wide screwdriver and 250 N"; T 4.8.3 "rigid" | The front phase cables run inside the cockpit, along the SIS uppers and down the front hoop's legs, in Flexicon FPAS16 (PVC over steel), which the README offers as the two layers | A channel each side: 0.5 mm aluminium toward the cables, a rigid insulator toward the driver, sealed to the TS bay's front plate and to the side panel where the cables leave; or the cables outside the cockpit's skin (T 4.8.9 covers only what is outside the RPE). Checked by C2's rays | closed |
| B2 | EV 3.2.2 "continuous current rating of the overcurrent protection must not be greater than the continuous current rating of any electric component ... that it protects" | Main fuse Littelfuse L70QS200 (200 A) over a TE HVA280 connector pair and 16 mm2 cable. HVA280 is a 2.8 mm-contact auxiliary connector (about 40 A, 6 mm2 at most: to confirm on TE's sheet); the peak is 167 A, the endurance mean 73 A (README "Inverters") | A TS connector and cable rated at or over the fuse (or a fuse at the cable's rating that still carries the peak), and a row that walks fuse, AIR, plugs, connector, cable and logger and fails the first under the fuse; EV 4.1.1 (588 V of 600) and EV 2.2 (80 kW, 500 A) as expression rows | closed but EV 2.2 |
| B3 | EV 4.7.1 "Two TSMPs"; 4.7.5 "non-conductive cover that can be opened without tools"; 4.7.6 resistor 15 kΩ for 400-600 V, "Fusing the TSMPs is prohibited"; 4.7.2 "directly connected ... to the intermediate circuit capacitors"; EV 4.4.1 TS parts "within the rollover protection envelope" | One part of three sockets on the master switch panel (y -250 to -420, `systems.json` `zones`), one BOM row of quantity 1; no cover, resistors or TS leads to the DC link; nothing shows the panel is inside the RPE | Three sockets as three purchases, the cover, the two resistors in an enclosure, the leads as TS wiring (orange, EV 4.5.8) through the firewall; the RPE row (C1) | closed, but the three sockets are still one part (one BOM row) |
| B4 | T 3.17.5 "Attachment(s) using adhesive must be able to carry a load of 60 kN in any direction"; T 3.2.8 "a 50 % reduction must be applied to all nominal and tested adhesive values"; T 3.19.1/3.19.2 test | The standard IA (Type 12) bolted to the AIP with eight M8 8.8 (T 3.17.5); a bond is not used: DP460 halved (15.5 MPa) is under T 3.17.7's 24 (README "The impact attenuator and the AIP") | - | closed |
| B5 | EV 4.10.1 "a single TSAL"; 4.10.8 "entire illuminated surface ... clearly visible: except for angles less than 10° on each side which are blocked by the main hoop" | Half the azimuths hidden (`systems.json` `tsal_visibility`). The other plan's item 10 offers "two lamps", which 4.10.1 does not allow | One lamp in the hoop's plane under its top bar, where only the hoop's own sides hide it: the main hoop's V and the braces' node moved off that place, re-checked by the rays with the rear wing in the ray set | open: one lamp (EV 4.10.1 passes), EV 4.10.8 fails (below) |
| B6 | EV 4.4.3 "an interlock is routed along the TS wiring ... along a suspension member"; "TS wiring is not able to reach the cockpit opening or the driver regardless of where it breaks" | Other plan item 9 holds the interlocks and the front cables' bend. The reach clause is not checked | With item 9: each phase cable's free length from its last clamp against the distance to the cockpit opening and the driver | 0.25 on item 9 |
| B7 | T 6.1.10 pedal box; T 7.2 front motor hoses | Both FAIL in `rules_report.md`; other plan items 12 and 9 | As planned there | - |
| B8 | T 10.2.1 "All critical fasteners must be secured ... by the use of positive locking mechanisms"; T 10.2.4 "two full threads must project from any lock nut"; S 3.4.1 the CCBOM "a sorted list of all parts" | The BOM's nuts are plain ISO 4032 ("a nyloc in practice", README); several parts are more than one purchase in a row of 1 (TSMP sockets, brake pressure sensors, TSAC fans) | Lock nuts as the standard parts they are (ISO 7040 / 7042 where over 80 °C); one part a purchase; the audit of C5 | lock nuts closed (cov2: ISO 7040/7042, T 10.2.1/10.2.4 rows); one part a purchase open |
| B9 | T 12.1.2 numbers "At least 150 mm high" front and both sides; T 12.3.2 name "at least 50 mm tall, in front of the main hoop"; T 11.3.2 / EV 6.2.3 "completely red / orange circular area of ≥50 mm"; EV 6.2.2 lockout/tagout; EV 5.3.5, 5.5.22, 4.2.1 labels; T 3.8.6 "one 4.5 mm inspection hole" a hoop | None drawn; the Hella isolator has no lockout hasp | Decals as sketch regions on the nose, side panels, switch panel and TSAC lid (their flat areas checked for size), a lockable TSMS, the two holes | 0.5 |

## C. Rules the model could check and does not (14)

| # | rule | today | build | R |
|---|---|---|---|---|
| C1 | EV 4.4.1 "all parts belonging to the TS including cables and wiring must be located within the rollover protection envelope"; also T 2.8.9, T 11.7.2, T 9.2.2, EV 4.10.7 | Zones are boxes stated per part (`stage_systems.zones`); there is no RPE solid, and no row for the HV cables, TSMPs or (once built) the HVD and logger | The RPE (T 1.1.16) and the surface envelope (T 1.1.18) as solids from the frame graph; `contained_in` for every part tagged TS, the rack's stationary parts, the LV battery, and T 6.1.9 / T 11.12.3 against the surface envelope | closed (T 11.7.2, T 2.8.9, T 6.1.9, T 11.12.3 rows) |
| C2 | T 4.8.2 "any straight line between the parts mentioned in T 4.8.1 and any part of the tallest driver"; T 7.2.3 a cover over "any part of the tallest driver" from plain-water cooling | `fs_controls.firewall_rays` casts from the TSAC only; the header tanks sit on the SIS uppers beside the driver with no row | The same rays from every TS part, the LV battery, and (T 7.2.3) the radiators, header tanks and the hoses that are not the wheel motors' | TS half closed; T 7.2.3 a row, failing (below) |
| C3 | EV 4.12.2 "minimum of 80 dB(A) and a maximum of 90 dB(A) ... in a radius of 2 m" | Listed, not checked. The Mallory is 95 dB at 30 cm (`fs_systems.py`): 78.5 dB at 2 m in free field, less behind the cowl | The row; a sounder that passes it | closed (cov2: Moflash AE20M) |
| C4 | T 2.8.3 stops "must prevent the tires and rims from contacting any other parts"; T 2.6.4 "at any steering angle and any ride height" | The rim clearance is static (`friction-suspension.md`); the clash sweep runs at one pose | The corner's clash and 5 mm rim clearance at lock x travel, wings and bodywork in the set (`routes_over_motion`'s study set) | closed (cov2), the end caps' packaging open (below) |
| C5 | T 10.1.2 "steel, at least 4 mm metric grade 8.8"; T 10.1.3 bolt types; T 10.2.5 rod ends "in double shear or captured"; T 10.1.5 not first to the ground | 602 fasteners credited by `check_attachment`; no grade, type, lock or projection row | A walk of the app's fastener list over the primary structure, steering, brakes, harness and suspension | lock nuts only (T 10.2.1/10.2.4); grades, types and rod ends open |
| C6 | T 4.2.3 "driver's feet and legs must be completely contained within the primary structure ... In side and front views" | Mentioned once, no row | Percy's legs and feet (the driver body) against the frame's side and front outlines | 0.25 |
| C7 | T 2.8.7 "continuous perimeter that is near circular or near oval ... no concave sections"; T 2.8.5 quick release | The wheel is a D plate with grips standing 20 mm proud of it between b -48 and +48 (`fs_wheel.py`): steps in the outline | The outline's convexity as a row; the grips faired into the plate if it fails | closed (cov2: the grips faired) |
| C8 | T 3.8.5 plates welded to a hoop "at least 2 mm thick steel"; T 3.8.7 items outside the RPE on the main hoop or its braces; T 3.2.6 bent primary members; T 4.4.1 side tubes at neck height | No rows; tabs on the hoops (TSAL, side buttons, dash, switch panel, head restraint) have no thickness check | Four graph rows in `fs_frame.py` / `fs_car_mount.py` | T 3.8.5 closed; T 3.8.7, T 3.2.6, T 4.4.1 open |
| C9 | T 4.6.2 "minimum air gap of 25 mm" or 8 mm insulation to anything over 60 °C | The inverter enclosure's lid is the surface under the seat's back; no row | The seat-to-lid gap and the lid's temperature from `fs_systems_calc` | closed (cov2) |
| C10 | T 6.3.2 "clearly visible from the rear"; T 11.10.1 "Minimum illuminated surface of 15 cm2"; EV 5.8.12 / 6.3.8 "easily visible from inside and outside the cockpit"; T 4.10.1 "minimum field of vision of 100° to either side" | Zone rows only; "not checked by geometry" (README) | The TSAL's ray routine pointed at the brake light, the three dash lamps and the driver's eye | T 11.10.1 by the lamp's assumed lit area; the rays open |
| C11 | T 7.2.8 catch cans "rearwards of the firewall below the driver's shoulder level"; T 7.2.9 vent hose "minimum internal diameter of 3 mm down to the bottom level of the chassis" | Placed so (README), no row; no vent hose | A zone row and the hose | 0.25 |
| C12 | T 2.3.2 "no external concave radii of curvatures" in side sections ahead of the cockpit opening | Only the rule's "gaps" clause is read | Side sections of the nose, top panel and cowl | 0.25 |
| C13 | T 2.5.1 "usable wheel travel of at least 50 mm and a minimum jounce of 25 mm" | A front jounce requirement only | The rear's, and the travel | closed (cov2) |
| C14 | T 8.2.4 "with any suspension setup with or without a driver"; T 2.1.3 "No part of the vehicle" | The aero box is held by 1.8-5 mm at the static pose; the keep-out rows cover the frame, wings and bodywork | The box at full droop and bump and the keep-outs against the whole `Car` | 0.25 |

## D. Rules checked against the wrong thing (8)

| # | rule | today | build | R |
|---|---|---|---|---|
| D1 | T 3.19.4 "Combining the 'standard' IA peak load of 95 kN ..."; "When non-crushable object(s) are located in front view of the AIP, physical testing is required" | The front bulkhead raised (its bottom member at z 125, `fs_spec.BULKHEAD_LOW_Z`): the front wing's continuous main element passes under the AIP in front view, 18.7 mm under its bottom edge, the flaps outboard of it (`aero.json` T 3.19.4 checks every element against the AIP's rectangle); 95 kN + the mounts' 19.3 kN fuse | - | closed |
| D2 | T 3.16.1 "each attachment point ... must be able to carry a load of 30 kN in any direction"; T 3.16.3 "a minimum of two 8 mm metric grade 8.8 critical fasteners ... steel backing plates"; T 3.16.4 one M10 only for hoop bracing and its supports | `stage_frame.py` passes it because the largest axial force a bolted member sees in the rule cases is 10.9 kN. That is a demand, not the joint's capacity; the harness struts are not hoop bracing | Each bolted joint's capacity at 30 kN along and across the tube: bolt shear (an M10 8.8 in single shear is 27.8 kN), lug bearing and tear-out (T 10.1.4), weld; an app study of one lug | closed (cov2: `fs_joints`) |
| D3 | T 4.5.3 "attachments for shoulder and lap belts can support a load of 13 kN"; T 4.5.2 brackets "must use two 8 mm metric grade 8.8 or stronger fasteners"; T 5.7.3 890 N "at any point on its surface" | The beam model loads the frame's nodes. The 5 mm shoulder tabs with one M12, the eye-bolt bosses, and the head restraint's plate and brackets are in no study | The tab, the boss and the head restraint plate (load at a corner) as app studies, on the weld's 180 MPa | closed (cov2); T 4.5.2 closed by the frame round: two M8 8.8 at each bracket |
| D4 | T 4.8.2 | See B1, C2: one source of several | - | closed |
| D5 | T 2.2.1 "any portion of the vehicle" | The carried row reports the frame (42.3 mm); the car's 35.4 mm (front wing) is in `car.json` only | The car's value in the row | closed (cov2) |
| D6 | T 2.9.3 / IN 7.1.1 "tallest driver"; IN 7.1.2 "all vehicle fluids at their maximum fill level" | Rigid car, 75 kg driver: tips at 66.7° | The 95th-percentile driver's mass and height, tire and spring roll from the suspension's rates | closed (cov2: `fs_tilt`) |
| D7 | T 2.8.3 | Cited as T 2.8.2 in `fs_suspension.py` | The id | closed (cov2) |
| D8 | EV 4.10.1 | The other plan's "two lamps" | See B5 | see B5 |

## E. Rules in no table (documents and declarations, 6)

| # | rule | today | build | R |
|---|---|---|---|---|
| E1 | T 3.2.2 "All other steel grades are considered alternative materials"; T 3.4.3 "tests and documentation in the SES"; IN 5.2.1 "Teams using alloyed steel: test specimen(s)" | The frame is 4130 (BOM); `fs_frame_beam.py` notes the consequence, `fs_rules.py` does not | A `doc` row that names the weld tests and specimens as deliverables, or an unalloyed frame (the rule's allowables are the same 305 / 180 MPa) | 0.1, or 1 for the steel |
| E2 | T 3.7.3 "The SE3D must contain a three dimensional CAD model of the chassis including all members of the primary structure and their mechanical attachment details ... The TSACs and their attachment" | Not exported | A build step: frame, AIP, TSAC and mounts to STEP | 0.25 |
| E3 | T 3.7.1 SES; EV 5.5.4 ASES "materials used, drawings, images, fastener locations, section weight, cell, and section position"; T 3.18.1 IAD | Two `doc` rows | The receipts' values written as the sheets' inputs (tube table, joint cases, section masses, cell stress) | 0.5 |
| E4 | EV 9.1.1 ESF "structured documentation of their entire electrical system" | `lv_loom.json` is a wire list; no SDC schematic, no TS diagram | The SDC's series order (EV 6.1.2, 6.1.4: TSMS last) and the TS single-line as data the loom and A1-A5 build from | 0.5 |
| E5 | S 4.2.3 "three technical drawings ... overall vehicle dimensions" | Renders only | Front, top and side drawings of `Car` | 0.25 |
| E6 | The 40 rules the stages check but `fs_rules.py` does not carry; every rule above | Listed apart; no row for an unchecked rule | Every design rule a row in `fs_rules.py`: `doc`, `test` (a physical test with what predicts it) or its check; the report's count is then the rulebook's | 0.5 |

## F. Physical tests: what the model predicts

| test | predicted today | to add |
|---|---|---|
| Templates, Percy (T 4.1.1, 4.2.1, 4.3) | Yes, by the app; the internal template clears the seat cross by 1.0 mm | - |
| Aero pushes (T 8.3), pedal 2 kN (T 6.1.10), head restraint, harness | Yes (the pedal box fails); D2, D3 for the joints | - |
| Tilt (IN 7) | Static, rigid: 66.7° | D6; the header tanks', catch cans' and reservoirs' vents above their fluid at 60° |
| Weighing (IN 8) | 242.4 kg | - |
| Brake test (IN 11.1.1 "All four wheels must lock") | Not stated: `corner.json` `brake` sizes 1.5 g at 360 N | A row: pedal force to lock each axle at the bias range's ends, without regeneration (IN 11.1.3), under 2 kN |
| Rain (IN 9.2.6 "Water is sprayed at the vehicle from any possible direction", fans on) | Nothing. The TSAC is air-cooled through its lid | Rays from outside to every TS enclosure's openings and connectors with the bodywork on; each bought TS part's IP rating in its source |
| Probe (EV 4.5.1, 6 mm x 100 mm) | Nothing | The same openings against the probe |
| R2D sound, TSAL, lamps | C3, B5, C10 | - |
| Egress in 5 s (T 4.11.1), steering free play (T 2.8.4), firewall screwdriver (T 4.8.7) | Not predictable | Rows of kind `test` |

## Order

1. (closed) A1 + A2 + A3 + B2 + B3; E4's single-line is still open.
2. (closed) B1 with C2's TS sources; C2's coolant sources (T 7.2.3) open.
3. (A4 closed) A5 with the braced pedal box.
4. (D1, B4 closed: the standard IA) D2, D3.
5. C1 (the envelopes), then B5, B6 on it.
6. E6, E1, then the small rows (C3-C14, A6-A8, B8, B9, D5-D7).
7. A9, E2, E3, E5; A10 if the autonomous system is built.

## Files

`fs_rules.py` (every row), `build.py` (the report's count), `fs_systems.py`
and `stage_systems.py` (A1-A8, B1-B3, the rays), `fs_accumulator.py` (B2,
A8), `fs_safety.py` (B4, D1), `stage_frame.py` and `fs_frame_beam.py` (D2,
D3, C8), `fs_frame.py` (B5's node), `fs_controls.py` and `fs_wheel.py` (A5,
A6, C7), `fs_loom.py` (E4 and the new circuits), a new equipment module (A9).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: `rules_report.md` has one
table whose rows are every T, EV and IN design rule, none failing and none
"not checked" without a kind; D1 and D2 each fail on the car as it is before
their fix (a negative control each); the BOM has an HVD, a logger enclosure,
a discharge resistor, two current sensors, ground straps, a BOTS and fan
guards, each sourced and held; the rating walk of B2 fails on the HVA280.
