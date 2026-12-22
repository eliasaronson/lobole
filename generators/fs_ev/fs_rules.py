# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The rulebook (FS Rules 2027 v1.1) as data: every T, EV and IN design rule.

Each rule is an ID, a one-line summary, its values with their units, its
KIND and WHICH module checks it. A module reports against these ids
(`report(id, passed, value, note)`), so the rules report in build.py is one
table: every rule here, pass, fail, or not checked and why. `build.py`
refuses a rule scratch/fs_ev/rules/digest.md lists that this table does
not carry (`digest_ids`, `carries`), a row whose clause rules.txt does not
have (`clause_ids`), and a stage's requirement whose rule is not a row.

Kinds:
  geo   a geometric measurement on the model (distance, angle, height)
  koz   a keep-out body or template and a clearance / contact requirement
  fem   a load case (an app study, or the generator's beam model, said which)
  mass  a mass property
  calc  a computation from the parts' datasheet values (a rating, a time)
  doc   a document the team submits (`note` names it): listed, not a check
  test  a physical test at the event: `predicts` names the row whose check
        predicts it, or is None and `note` says why nothing in the model can
  n/a   a rule that applies to no part of this car: `note` says why

A check row no stage checks yet says in `note` which plan will (or that
none holds it). `covers` lists the digest's ids a row answers besides its
own (a clause's sub-clauses, the section it is the core of).

DESIGN holds the checks no rule asks (the frame's design cases, the
dynamics' targets, the routes over the motion): rows of the same table,
counted apart.

Values come from scratch/fs_ev/rules/digest.md, checked against rules.txt;
figure-only numbers (Fig. 11, 13) were read from the rendered pages.
"""
from collections import namedtuple

Rule = namedtuple("Rule", "id summary values kind module note covers "
                  "predicts", defaults=("", (), None))
KINDS = ("geo", "koz", "fem", "mass", "calc", "doc", "test", "n/a")

RULES = [
    # --- T 2: vehicle configuration ----------------------------------------
    Rule("T 2.1.3b", "tire keep-out: nothing within 75 mm fore/aft of a tire, "
         "outboard of its inboard plane; rear zone to 700 mm",
         {"fore_aft_mm": 75.0, "rear_height_mm": 700.0}, "koz",
         "fs_templates"),
    Rule("T 2.1.3c", "rear keep-out above the rear tire to 700 mm, 150 mm "
         "inboard of its inboard plane (suspension excepted)",
         {"height_mm": 700.0, "inboard_mm": 150.0}, "koz", "fs_templates"),
    Rule("T 2.2.1", "static ground clearance with driver, all but tires",
         {"min_mm": 30.0}, "geo", "fs_frame"),
    Rule("T 2.3.1", "no openings through the bodywork into the cockpit but "
         "the cockpit opening; minimal ones round the front suspension and "
         "steering", {"max_leak_fraction": 0.001}, "geo",
         "stage_systems"),
    Rule("T 2.8.6", "steering wheel no more than 250 mm behind the front "
         "hoop's rear surface", {"max_mm": 250.0}, "geo", "fs_frame"),
    Rule("T 2.8.8", "steering wheel top no higher than the front hoop's top",
         {}, "geo", "fs_frame"),
    Rule("T 2.9.1", "wheelbase", {"min_mm": 1525.0}, "geo", "fs_spec"),
    Rule("T 2.9.2", "smaller track over larger", {"min_ratio": 0.75}, "geo",
         "fs_spec"),
    # --- T 2.5, T 2.6, T 2.8.3, T 2.9.3: wheels in motion and tilt (cov2) ---
    Rule("T 2.5.1", "front and rear: usable wheel travel >= 50 mm and jounce "
         ">= 25 mm with the driver seated (what the damper's stroke allows)",
         {"travel_min_mm": 50.0, "jounce_min_mm": 25.0}, "geo",
         "stage_suspension"),
    Rule("T 2.6.4", "radial clearance from any non-rotating part to the rim "
         ">= 5 mm, at any steering angle and any ride height",
         {"min_mm": 5.0}, "koz", "corner_motion"),
    Rule("T 2.8.3", "positive steering stops on the rack; at the stops the "
         "tires and rims contact no other part (any ride height)", {},
         "koz", "corner_motion"),
    Rule("T 2.9.3", "tilt test (IN 7.1): the tallest driver strapped in, "
         "every fluid at its maximum fill, 60 deg, every wheel stays on the "
         "table", {"angle_deg": 60.0}, "calc", "fs_tilt"),
    Rule("T 2.9.3 vents", "the tilt test's fluids (IN 7.1.2): every vented "
         "volume at its maximum fill keeps its vent over its fluid at 60 "
         "deg to either side (what leaks on the table)", {"angle_deg": 60.0},
         "calc", "fs_tilt"),
    # --- T 3: chassis --------------------------------------------------------
    Rule("T 3.2.1 hoop", "main and front hoop, shoulder harness bar: steel "
         "tube wall, area, second moment",
         {"wall_mm": 2.0, "area_mm2": 173.0, "i_mm4": 11320.0}, "geo",
         "fs_frame"),
    Rule("T 3.2.1 impact", "impact structures, bulkhead, hoop bracing, harness "
         "attachment", {"wall_mm": 1.2, "area_mm2": 119.0, "i_mm4": 8509.0},
         "geo", "fs_frame"),
    Rule("T 3.2.1 support", "front bulkhead support, main hoop bracing "
         "supports", {"wall_mm": 1.2, "area_mm2": 91.0, "i_mm4": 6695.0},
         "geo", "fs_frame"),
    Rule("T 3.2.5", "a tube under 1.2 mm wall or 6 695 mm^4 is non-structural",
         {"wall_mm": 1.2, "i_mm4": 6695.0}, "geo", "fs_frame"),
    Rule("T 3.8.2", "hoop bend radius at the centreline >= 3 x OD",
         {"factor": 3.0}, "geo", "fs_frame"),
    Rule("T 3.8.3", "no primary structure more than 30 mm below a hoop's "
         "lower endpoints in their transverse plane", {"max_mm": 30.0}, "geo",
         "fs_frame"),
    Rule("T 3.9.1", "main hoop one uncut continuous steel tube", {}, "geo",
         "fs_frame"),
    Rule("T 3.9.2", "main hoop above the upper SIS attachment < 10 deg from "
         "vertical (side view)", {"max_deg": 10.0}, "geo", "fs_frame"),
    Rule("T 3.9.4", "main hoop below it forward or <= 10 deg rearward",
         {"max_deg": 10.0}, "geo", "fs_frame"),
    Rule("T 3.10.3", "no part of the front hoop > 20 deg from vertical",
         {"max_deg": 20.0}, "geo", "fs_frame"),
    Rule("T 3.11.2", "main hoop and its braces not on the same side of the "
         "vertical through the hoop top", {}, "geo", "fs_frame"),
    Rule("T 3.11.3", "main hoop braces attach <= 160 mm below the hoop's top "
         "surface, included angle >= 30 deg",
         {"max_below_mm": 160.0, "min_angle_deg": 30.0}, "geo", "fs_frame"),
    Rule("T 3.11.4", "main hoop braces straight", {}, "geo", "fs_frame"),
    Rule("T 3.11.5", "brace lower ends triangulated back to the main hoop's "
         "upper and lower SIS attachments", {}, "geo", "fs_frame"),
    Rule("T 3.12.1", "front hoop bracing: >= 2 straight tubes, >= 100 mm "
         "apart at the front hoop, to structure ahead of the feet",
         {"min_apart_mm": 100.0}, "geo", "fs_frame"),
    Rule("T 3.12.2", "front hoop bracing attached <= 50 mm below the hoop's "
         "top surface", {"max_below_mm": 50.0}, "geo", "fs_frame"),
    Rule("T 3.12.4", "front hoop inclined > 10 deg rearward needs rearward "
         "braces", {"max_deg": 10.0}, "geo", "fs_frame"),
    Rule("T 3.14.1", "bulkhead supported back to the front hoop by >= 3 tubes "
         "a side; upper <= 50 mm below the bulkhead top and <= 50 mm below "
         "the upper SIS member at the hoop; lower base to base; diagonal",
         {"max_mm": 50.0, "triangulate_above_mm": 100.0}, "geo", "fs_frame"),
    Rule("T 3.15.1", "side impact: >= 3 tubes a side; upper member "
         "completely 240-320 mm above the lowest inside chassis point",
         {"band_mm": (240.0, 320.0)}, "geo", "fs_frame"),
    Rule("T 3.15.2", "accumulator impact structure: 3 tubes each side and "
         "rearward, triangulated, upper <= 320 mm", {"max_mm": 320.0}, "geo",
         "fs_frame"),
    Rule("T 3.15.3", "TSAC >= 25 mm from the rear impact structure, >= 12.5 "
         "mm from other impact structures",
         {"rear_mm": 25.0, "other_mm": 12.5}, "geo", "fs_frame"),
    Rule("T 3.15.5", "rear impact structure overlaps a 100 x 200 IA section at "
         "every height 30-350 mm with one member's full section",
         {"section_mm": (200.0, 100.0), "z_mm": (30.0, 350.0)}, "geo",
         "fs_frame"),
    Rule("T 3.17.2", "IA 100 x 200 x 200 ahead of the bulkhead, none of it "
         "above 350 mm", {"max_z_mm": 350.0}, "geo", "fs_frame"),
    Rule("T 3.17.7", "standard IA: a bulkhead over 400 wide or 350 high "
         "needs a diagonal", {"width_mm": 400.0, "height_mm": 350.0}, "geo",
         "fs_frame"),
    Rule("T 3.20.1", "non-crushables >= 25 mm behind the AIP",
         {"min_mm": 25.0}, "geo", "fs_frame"),
    # --- T 4/T 5: cockpit and driver -----------------------------------------
    Rule("T 4.1.1", "the cockpit opening template passes down to below the "
         "upper SIS member", {}, "koz", "fs_templates"),
    Rule("T 4.2.1", "the internal cross-section template passes from the "
         "opening to 100 mm behind the pedal face", {"behind_pedal_mm": 100.0},
         "koz", "fs_templates"),
    Rule("T 4.3.1a", "helmet >= 50 mm from the main hoop top - front hoop top "
         "line", {"min_mm": 50.0}, "geo", "fs_templates"),
    Rule("T 4.3.1b", "helmet >= 50 mm from the main hoop top - brace lower "
         "end line (rearward bracing)", {"min_mm": 50.0}, "geo",
         "fs_templates"),
    Rule("T 4.3.4", "Percy's hip centre >= 915 mm from the pedal face",
         {"min_mm": 915.0}, "geo", "fs_templates"),
    Rule("T 4.5.3", "shoulder and lap anchorages 13 kN, anti-sub 6.5 kN",
         {"shoulder_n": 13000.0, "lap_n": 13000.0, "antisub_n": 6500.0},
         "fem", "fs_frame_beam"),
    Rule("T 3.16.1", "each bolted primary-structure attachment CARRIES 30 "
         "kN in any direction (its capacity along and across the tube, not "
         "the beam study's demand)", {"n": 30000.0}, "calc", "fs_joints"),
    Rule("T 3.16.3", "each bolted primary-structure attachment: two M8 8.8 "
         "and 2 mm steel backing (ISO 7093-1 washers)", {}, "geo",
         "fs_joints"),
    Rule("T 3.16.4", "one M10 8.8 on the tube's centreline only for hoop "
         "bracing and its supports", {}, "geo", "fs_joints"),
    Rule("T 4.5.2", "a harness fastened to the primary structure with "
         "brackets: two M8 8.8 or stronger fasteners", {"fasteners": 2},
         "geo", "fs_joints"),
    Rule("T 4.5.4", "lap and anti-sub closer than 100 mm: 19.5 kN together",
         {"apart_mm": 100.0, "n": 19500.0}, "fem", "fs_frame_beam"),
    Rule("T 4.6.1", "seat lowest point not below the lowest SIS member's "
         "upper face", {}, "geo", "fs_templates"),
    Rule("T 5.1.3", "seat back (Percy's hip-shoulder line) from vertical: "
         "<= 30 upright, > 30 reclined", {"upright_max_deg": 30.0}, "geo",
         "fs_templates"),
    Rule("T 5.4.5", "lap belt angle, reclined seat: 60-80 deg",
         {"deg": (60.0, 80.0)}, "geo", "fs_frame"),
    Rule("T 5.5.4", "shoulder harness mounts 180-230 mm apart",
         {"mm": (180.0, 230.0)}, "geo", "fs_frame"),
    Rule("T 5.5.5", "shoulder belt from the shoulder to the bar +10 to -20 "
         "deg from horizontal", {"deg": (-20.0, 10.0)}, "geo", "fs_frame"),
    Rule("T 5.6.1", "anti-sub vertical to 20 deg rearward from the groin",
         {"max_deg": 20.0}, "geo", "fs_frame"),
    Rule("T 5.7.3", "head restraint and mount: 890 N rearward",
         {"n": 890.0}, "fem", "fs_frame_beam"),
    Rule("T 5.5.2", "shoulder harness bar: 7 kN per attachment, < 180 MPa "
         "(bent bars; ours is straight, checked anyway)",
         {"n": 7000.0, "max_mpa": 180.0}, "fem", "fs_frame_beam"),
    # --- T 8: aero box -----------------------------------------------------
    Rule("T 8.2.1", "aero heights: < 350 ahead of the front tires, < 1100 "
         "behind the head restraint, below the tire tops between",
         {"front_mm": 350.0, "rear_mm": 1100.0}, "koz", "fs_templates"),
    Rule("T 8.2.2", "aero widths: inside the outer tire planes; 150 mm "
         "inboard of the rear tires from their tops to 700 mm",
         {"inboard_mm": 150.0}, "koz", "fs_templates"),
    Rule("T 8.2.3", "aero <= 250 mm behind the rear tires, <= 700 mm ahead "
         "of the front tires", {"rear_mm": 250.0, "front_mm": 700.0}, "koz",
         "fs_templates"),
    # --- EV 5: accumulator container -----------------------------------------
    Rule("EV 5.3.4", "per section: <= 120 V, <= 6 MJ, <= 12 kg",
         {"v": 120.0, "mj": 6.0, "kg": 12.0}, "mass", "fs_accumulator"),
    Rule("EV 5.3.1", "each TSAC removable from the vehicle", {}, "koz",
         "stage_frame"),
    Rule("EV 5.5.1", "TSAC inside the primary structure, not above the "
         "impact structure's upper member", {}, "geo", "fs_frame"),
    Rule("EV 5.5.2", "TSAC protected per T 3.15 (3 tubes each side and "
         "rearward), not part of the primary structure", {}, "geo",
         "fs_frame"),
    Rule("EV 5.5.5", "TSAC walls: bottom >= 1.25 steel / 3.2 Al, walls and "
         "lid >= 0.9 steel / 2.3 Al", {"bottom_al_mm": 3.2, "wall_al_mm": 2.3},
         "geo", "fs_accumulator"),
    Rule("EV 5.5.8", "TSAC, its mounts and cell mounts: 40 g long, 40 g lat, "
         "20 g vert", {"g": (40.0, 40.0, 20.0)}, "fem", "fs_accumulator"),
    Rule("EV 5.5.9", ">= 2 attachments, brackets >= 1.6 steel / 4 Al",
         {"min": 2}, "geo", "fs_accumulator"),
    Rule("EV 4.4.2", "TS parts under 350 mm impact-protected per T 3.15",
         {"z_mm": 350.0}, "geo", "fs_frame"),
    # --- EV 3, EV 4, EV 6: the tractive system outside the TSAC (fs_hv) ---
    Rule("EV 3.1.1", "TS enclosures (TSAC, inverter enclosure, junction "
         "box) a grounded solid conductive layer >= 0.5 mm",
         {"min_mm": 0.5}, "geo", "fs_hv"),
    Rule("EV 3.1.2", "the seat, harness, firewall mounting points, the "
         "firewall's aluminium and the LVS ground measuring point grounded "
         "(< 100 mOhm, a conductor carrying 10 % of the main fuse)",
         {"fraction_of_fuse": 0.10}, "geo", "fs_hv"),
    Rule("EV 3.1.4", "every part that is or may become conductive within "
         "100 mm of a TS part < 100 Ohm to LVS ground",
         {"within_mm": 100.0, "max_ohm": 100.0}, "geo", "fs_hv"),
    Rule("EV 3.2.2", "the main fuse's continuous rating not over any "
         "part it protects", {}, "calc", "fs_hv"),
    Rule("EV 3.2.3", "every fuse's interrupt rating over the short "
         "circuit current it protects", {}, "calc", "fs_hv"),
    Rule("EV 4.1.1", "maximum TS voltage", {"max_v": 600.0}, "calc",
         "fs_hv"),
    Rule("EV 4.4.1", "every TS part (cables included; the whole HVD) inside "
         "the rollover protection envelope, but what EV 4.4.3 allows "
         "(outboard wheel motors' wiring)", {}, "geo", "fs_hv"),
    Rule("EV 4.6.4", "the officials' data logger outside the TSAC (4.6.3), "
         "in the negative supply between the most negative AIR and the "
         "inverters, in a TS enclosure, accessible (4.6.2)", {}, "geo",
         "fs_hv"),
    Rule("EV 4.7.1", "two TSMPs and the GND socket next to the master "
         "switches, inside the RPE", {"next_to_mm": 150.0}, "geo", "fs_hv"),
    Rule("EV 4.7.5", "a non-conductive cover over the TSMPs, opened without "
         "tools, linked to the car", {}, "geo", "fs_hv"),
    Rule("EV 4.7.6", "TSMP resistors 15 kOhm (400-600 V), rated for both "
         "TSMPs shorted; no fuse", {"ohm": 15000.0}, "calc", "fs_hv"),
    Rule("EV 4.8.1", "HVD: above 350 mm, unobstructed and reached with the "
         "bodywork on, the whole device inside the RPE (EV 4.4.1), no "
         "tools, interlocked", {"min_z_mm": 350.0}, "geo", "fs_hv"),
    Rule("EV 4.9.1", "discharge resistor rated for the maximum TS voltage "
         "permanently", {"v": 588.0}, "calc", "fs_hv"),
    Rule("EV 6.1.5", "TS under 60 V in under 5 s after the SDC opens",
         {"v": 60.0, "s": 5.0}, "calc", "fs_hv"),
    Rule("EV 4.10.4", "the TSAL's voltage detection inside the TS "
         "enclosure it measures (red: the DC link's; green: the TSAC)", {},
         "geo", "fs_hv"),
    Rule("EV 5.8.3", "the AMS measures the TS current and >= 30 % of the "
         "cells' temperatures, spread over the TSAC", {"fraction": 0.30},
         "calc", "fs_hv"),
    Rule("EV 5.8.5", "each cell temperature sensor < 15 mm from its "
         "reference point along the high current path", {"max_mm": 15.0},
         "calc", "fs_hv"),
    Rule("EV 6.3.6", "the IMD's two chassis lines: one to the grounded "
         "TSAC, one to the main hoop, separate conductors rated for the "
         "TS voltage", {}, "geo", "fs_hv"),
    Rule("T 11.1.6", "no orange wire in the low-voltage loom", {}, "geo",
         "fs_cov2"),
    Rule("T 11.1.7", "the LVS grounded to the chassis", {}, "geo", "fs_hv"),
    Rule("T 11.6.9", "the BSPD's sensors not inside the TSAC (and a DC "
         "current sensor, T 11.6.6)", {}, "geo", "fs_hv"),
    Rule("T 4.8.2", "a firewall covers every straight line from any TS "
         "part and the LV battery to the driver below 100 mm over the "
         "helmet's bottom", {"above_helmet_mm": 100.0}, "geo", "fs_hv"),
    Rule("T 4.8.7", "every TS firewall two layers: >= 0.5 mm aluminium "
         "(grounded) on the TS side, an insulator that is not CFRP on the "
         "driver's", {"al_min_mm": 0.5}, "geo", "fs_hv"),
    # --- T 13, EV 4.8.3, EV 7.1, EV 8.1: team equipment (fs_equipment) ---
    Rule("T 13.1.1", "a removable push bar attached to the car's rear: two "
         "people push and pull it standing erect behind the car", {},
         "geo", "fs_equipment"),
    Rule("T 13.1.2", "the push bar red", {}, "geo", "fs_equipment"),
    Rule("T 13.1.3", "the university's name on the push bar, high "
         "contrast", {}, "geo", "fs_equipment"),
    Rule("T 13.1.4", "the push bar slows, stops and pulls the car", {},
         "calc", "fs_equipment"),
    Rule("T 13.1.6", "two pairs of HV gloves in a case opened without "
         "tools and a multimeter with 4 mm leads, 600 V CAT III or better, "
         "attached to the push bar", {"cat_v": 600.0}, "geo",
         "fs_equipment"),
    Rule("EV 4.8.3", "the HVD's dummy attached to the push bar when not "
         "in use", {}, "geo", "fs_equipment"),
    Rule("T 13.2.1", "one or two jacks hold the car with all driven wheels "
         ">= 75 mm off the ground (all four here)", {"min_mm": 75.0},
         "calc", "fs_equipment"),
    Rule("T 13.2.3", "lifted: supported and stable (the CoG inside the "
         "supports), the jacks inside the car's plan view", {}, "geo",
         "fs_equipment"),
    Rule("T 13.2.5", "the university's name on the jacks, high contrast",
         {}, "geo", "fs_equipment"),
    Rule("EV 7.1.2", "the charger's mains side accredited (CE); the rest "
         "to the TS's electrical rules", {}, "doc", "fs_equipment",
         note="the charger's CE declaration, and the ESF", covers=("EV 7",)),
    Rule("EV 7.1.4", "TS charging leads orange", {}, "geo", "fs_equipment"),
    Rule("EV 7.1.5", "the charger: a push-type emergency stop >= 40 mm, "
         "IMD and AMS indicator lights, TSMPs on its TS output, a green "
         "'TS OFF' indicator", {"estop_min_mm": 40.0}, "geo",
         "fs_equipment"),
    Rule("EV 7.1.8", "every indicator, switch, button and connector of "
         "the charger labelled", {}, "geo", "fs_equipment"),
    Rule("EV 8.1.2", "the TSAC hand cart has >= 4 wheels", {"min": 4},
         "geo", "fs_equipment"),
    Rule("EV 8.1.3", "a brake always on, released only while the handle "
         "is pushed (dead-man)", {}, "geo", "fs_equipment"),
    Rule("EV 8.1.4", "the brake stops the loaded cart", {}, "calc",
         "fs_equipment"),
    Rule("EV 8.1.7", "the cart's firewall: the cart's width, >= 300 mm "
         "over the handle and the TSAC, rigid fire-retardant, transparent "
         "from 1.3 m", {"over_mm": 300.0, "transparent_mm": 1300.0}, "geo",
         "fs_equipment"),
    Rule("EV 8.1.8", "the TSAC mechanically fixed to the cart", {}, "geo",
         "fs_equipment"),
    Rule("EV 8.1.9", "the TSAC does not protrude the cart", {}, "geo",
         "fs_equipment"),
    Rule("EV 8.1.10", "the TSAC protected from shocks (air tyres)", {},
         "geo", "fs_equipment"),
    Rule("EV 8.1.11", "the cart's EV 5.3.5 label on its firewall, <= 1.3 m "
         "above the ground", {"max_mm": 1300.0}, "geo", "fs_equipment"),
    Rule("EV 8.1.12", "the loaded cart's footprint <= 1200 x 800 or (TSAC "
         "length + 300) x 800, the larger", {"mm": (1200.0, 800.0)}, "geo",
         "fs_equipment"),
    # --- the cov2 round: the TSAL, pedals, guards, envelopes (fs_cov2) ----
    Rule("EV 4.10.1", "a single TSAL", {"lamps": 1}, "geo", "fs_cov2"),
    Rule("EV 4.10.8", "the TSAL's whole lit surface seen from 1.6 m within "
         "3 m but 10 deg either side blocked by the main hoop", {},
         "geo", "stage_systems"),
    Rule("EV 4.10.9", "the TSAL and its circuitry hard-wired", {}, "geo",
         "fs_cov2"),
    Rule("T 6.2.1", "a BOTS in the SDC: opened by the pedal's over-travel "
         "when a circuit fails, at every pedal and balance setting, "
         "nothing damaged", {}, "calc", "fs_controls"),
    Rule("T 6.2.3", "the BOTS a push-pull, push-rotate or flip mechanical "
         "switch", {}, "geo", "fs_cov2"),
    Rule("T 6.1.2", "two independent circuits: one failed, the other "
         "still brakes", {}, "calc", "fs_controls"),
    Rule("T 11.8.4", "the accelerator returned by two springs, each alone; "
         "a positive stop", {"springs": 2}, "calc", "fs_controls"),
    Rule("T 7.3.5", "finger guards on what spins with the car standing: no "
         "12 mm object through", {"max_mm": 12.0}, "geo", "fs_cov2"),
    Rule("EV 4.5.1", "live TS parts out of reach of a 6 mm x 100 mm probe "
         "with the enclosures in place", {"probe_mm": 6.0}, "geo", "fs_cov2"),
    Rule("EV 4.12.2", "ready-to-drive sound 80-90 dB(A) at 2 m",
         {"db": (80.0, 90.0)}, "calc", "fs_systems"),
    Rule("T 2.8.7", "steering wheel's perimeter near round or oval, no "
         "concave section", {}, "geo", "fs_wheel"),
    Rule("T 5.9.1", "moving steering and suspension parts in the cockpit "
         "from the front hoop to 100 mm behind the pedals shielded "
         "(removable, T 5.9.2)", {}, "geo", "fs_systems"),
    Rule("T 5.8.1", "roll bar and bracing within the helmet's reach padded "
         ">= 12 mm (SFI 45.1)", {"min_mm": 12.0}, "geo", "fs_systems"),
    Rule("T 11.7.2", "LV batteries inside the RPE", {}, "geo", "fs_cov2"),
    Rule("T 2.8.9", "the steering's stationary parts inside the RPE, the "
         "rack attached to the primary structure", {}, "geo", "fs_cov2"),
    Rule("T 6.1.9", "every part of the brake system inside the surface "
         "envelope (T 1.1.18)", {}, "geo", "fs_cov2"),
    Rule("T 11.12.3", "sensors and their housings inside the surface "
         "envelope", {}, "geo", "fs_cov2"),
    Rule("T 3.8.5", "plates welded to the roll hoops >= 2 mm steel",
         {"min_mm": 2.0}, "geo", "fs_cov2"),
    Rule("T 4.6.2", "no part the driver can touch over 60 C: 25 mm of air "
         "or insulation", {"air_mm": 25.0}, "geo", "fs_cov2"),
    Rule("T 11.10.1", "status lights (the brake light, the ASSIs) >= 15 "
         "cm2 lit",
         {"cm2": 15.0}, "calc", "fs_cov2"),
    Rule("T 7.2.3", "plain-water cooling covered from the tallest driver "
         "below 100 mm over the helmet's bottom (not the wheel motors' "
         "hoses)", {}, "geo", "fs_cov2"),
    Rule("EV 4.8.5", "the HVD interlocked (its HVIL in the SDC)", {}, "geo",
         "fs_cov2"),
    Rule("EV 4.9.2", "the discharge circuit discharges with the SDC open "
         "(its relay held by the SDC), the HVD in or out", {}, "geo",
         "fs_cov2"),
    Rule("T 10.2.1", "critical fasteners positively locked (lock nuts: ISO "
         "7040 to 80 C, ISO 7042 over; safety wire where tapped)", {},
         "geo", "fs_critical"),
    Rule("T 10.2.4", "two full threads past every lock nut",
         {"threads": 2}, "geo", "fs_critical"),
    Rule("S 3.4.1", "the cost BOM a sorted list of every part, one "
         "purchase a row", {}, "calc", "stage_car_checks",
         note="the CCBOM: fs_ev_cost_bom.csv, checked as written"),
    # --- documentation only ----------------------------------------------
    Rule("T 3.10.5", "front hoop equivalency to 180 kN (6 x 30 kN); a welded "
         "steel hoop meets it by the SES baseline", {"n": 180000.0}, "doc",
         "fs_frame", note="the SES"),
    # --- moved from the stages' own table (the stages report these ids) --
    Rule("T 2.1.4", "variable keep-out: two 75 x 250 mm cuboids ahead of "
         "the front tires, inside their outer planes, left free",
         {"cuboid_mm": (75.0, 250.0)}, "koz", "stage_aero"),
    Rule("T 2.3.3", "two >= 25 mm vents at the lowest point of a closed "
         "structure between the chassis and the ground", {"d_mm": 25.0},
         "geo", "stage_aero"),
    Rule("T 2.3.4", "bodywork ahead of the front wheels more than 45 deg "
         "to the forward direction: edges R >= 38 mm", {"r_mm": 38.0},
         "geo", "stage_aero"),
    Rule("T 2.4.1", "edges a pedestrian could touch: R >= 3 mm facing "
         "forward, >= 1 mm others", {"fwd_mm": 3.0, "other_mm": 1.0},
         "geo", "stage_aero"),
    Rule("T 3.17.1", "an IA assembly: the IA and its AIP", {}, "geo",
         "stage_systems"),
    Rule("T 3.17.3", "AIP 1.5 mm steel (4 mm Al); welded: to the tubes' "
         "centrelines, never past the bulkhead's outside", {"steel_mm": 1.5},
         "geo", "stage_systems"),
    Rule("T 3.17.5", "IA to AIP: >= 4 x M8 8.8, or a bond carrying 60 kN "
         "in any direction", {"bolts": 4, "n": 60000.0}, "calc",
         "stage_systems"),
    Rule("T 3.19.1", "the IA absorbs >= 7350 J at <= 20 g average, <= 40 g "
         "peak (the standard IA's test data)", {"j": 7350.0}, "calc",
         "stage_systems"),
    Rule("T 3.19.4", "aero ahead of the bulkhead: the standard IA's 95 kN "
         "and the mounts' failure load <= 120 kN", {"n": 120000.0}, "calc",
         "stage_aero"),
    Rule("T 3.20.2", "aero and sensors ahead of the AIP: their chassis "
         "attachments behind it", {}, "geo", "stage_aero"),
    Rule("T 4.3", "Percy (T 4.3.2, T 4.3.3: 200/200/300 mm circles, 490 and "
         "280 mm links) seated on the seat", {}, "koz", "stage_controls",
         covers=("T 4.3.2", "T 4.3.3")),
    Rule("T 4.7", "a floor closeout from the bulkhead to the firewall, "
         "solid, gaps <= 3 mm", {"gap_mm": 3.0}, "geo", "stage_aero"),
    Rule("T 5.7.2", "head restraint: >= 40 mm padding, >= 150 x 150 mm, "
         "<= 25 mm from the helmet", {"max_mm": 25.0}, "koz",
         "stage_controls"),
    Rule("T 6.1.8", "the brake system protected from the drivetrain, from "
         "touching any moving part and from minor collisions", {}, "geo",
         "stage_systems"),
    Rule("T 6.1.10", "the brake pedal, its face and its mounting, and the "
         "pedal box: 2 kN without failure", {"n": 2000.0}, "fem",
         "stage_controls"),
    Rule("T 6.3.3", "the brake light: vertical, between the wheel centre "
         "and the shoulders, near the centreline", {}, "koz",
         "stage_systems"),
    Rule("T 7.3.2", "a rotating final drive's scatter shield >= 3 mm Al "
         "6061-T6 (2 mm steel)", {"al_mm": 3.0}, "geo", "corner_assembly"),
    Rule("T 7.3.4", "a tractive motor's housing (or shield) >= 2 mm Al "
         "6061-T6", {"al_mm": 2.0}, "geo", "corner_assembly"),
    Rule("T 8.3.1", "every aero device: 200 N over >= 225 cm2, deflection "
         "<= 10 mm", {"n": 200.0, "max_mm": 10.0}, "fem", "stage_aero"),
    Rule("T 8.3.2", "every aero device: 50 N at any point in any direction, "
         "deflection <= 25 mm", {"n": 50.0, "max_mm": 25.0}, "fem",
         "stage_aero"),
    Rule("EV 4.10.7", "the TSAL under the main hoop's top, no lower than "
         "75 mm below it, inside the RPE", {"below_mm": 75.0}, "koz",
         "stage_systems"),
    Rule("EV 5.3.3", "out of the car, every segment out of the TSAC "
         "without moving it, < 15 min each", {"min": 15.0}, "geo",
         "stage_accumulator"),
    Rule("EV 5.4.7", "maintenance plugs separating both poles of every "
         "segment, without tools (EV 5.4.8)", {}, "geo",
         "stage_accumulator"),
    Rule("EV 5.5.11", "sections separated by internal walls up to the lid",
         {}, "geo", "stage_accumulator"),
    Rule("EV 5.5.14", "cell stress <= 0.05 MPa shear, <= 1.0 MPa "
         "compression; no load through the high current path (EV 5.5.13), "
         "no friction mounting (EV 5.5.15)",
         {"shear_mpa": 0.05, "compression_mpa": 1.0}, "calc",
         "stage_accumulator"),
    Rule("EV 5.5.17", "the AIRs and main fuse behind a solid insulating "
         "fire-retardant barrier from the cells", {}, "geo",
         "stage_accumulator"),
    Rule("EV 5.5.18", "holes < 25 % of each wall; external openings not "
         "pointing at the driver (EV 5.5.19)", {"max_fraction": 0.25},
         "geo", "stage_accumulator"),
    Rule("EV 5.8.4", "the hottest cell <= 60 C", {"max_c": 60.0}, "calc",
         "fs_acc_thermal"),
    Rule("T 10.1.4", "bolted primary joints and the TSAC's brackets: edge "
         "distance e/D >= 1.5", {"e_over_d": 1.5}, "geo",
         "stage_accumulator"),
    Rule("T 11.2.2", "the master switches: right side, near the main hoop, "
         "at the shoulder's height, next to each other", {}, "koz",
         "stage_systems"),
    Rule("T 11.4.3", "a shutdown button each side behind the cockpit at "
         "head height, >= 40 mm", {"d_mm": 40.0}, "koz", "stage_systems"),
    Rule("T 11.4.4", "the cockpit shutdown button >= 24 mm, alongside the "
         "wheel, unobstructed, in easy reach", {"d_mm": 24.0}, "koz",
         "stage_systems"),
    # --- the brake test and EV 2.2 (this round's calc rows) ---------------
    Rule("IN 11.1.1", "every wheel locks, regeneration off (IN 11.1.3), "
         "under T 6.1.10's 2 kN at some setting the balance bar allows: "
         "the pedal force that locks each axle at both ends of the bar",
         {"max_n": 2000.0}, "calc", "fs_brakes", covers=("IN 11.1.3",)),
    Rule("EV 2.2.1", "the TS power at the TSAC's outlet <= 80 kW: the power "
         "map's highest", {"max_kw": 80.0}, "calc", "fs_spec"),
    Rule("EV 2.2.2", "the TS current at the TSAC's outlet <= 500 A: the "
         "pack's peak", {"max_a": 500.0}, "calc", "fs_spec"),
    # --- the physical tests at the event -----------------------------------
    Rule("IN 11.1", "the brake test: all four wheels locked, straight, the "
         "TS off", {}, "test", "fs_brakes", predicts="IN 11.1.1",
         note="IN 11.1.1's lock forces"),
    Rule("IN 7", "the tilt test at 60 deg, the tallest driver, the fluids "
         "full, no leak, no wheel off the table", {"angle_deg": 60.0},
         "test", "fs_tilt", predicts="T 2.9.3", covers=(
             "IN 7.1", "IN 7.1.1", "IN 7.1.2", "IN 7.1.3"),
         note="T 2.9.3's tilt; no leak is not modelled"),
    Rule("IN 9", "the rain test: TS active, driven wheels off, sprayed "
         "120 s from every direction, then 120 s, the IMD not tripped", {},
         "test", "fs_hv", note="nothing predicts it yet: the rain "
         "prediction is fs-ts-wiring's"),
    Rule("EV 4.5.4", "TS components and enclosures protected from rain and "
         "puddles (IN 9)", {}, "test", "fs_hv", note="nothing predicts it "
         "yet: the rain prediction is fs-ts-wiring's"),
    Rule("T 2.8.4", "steering free play <= 7 deg at the wheel; no "
         "excessive deformation", {"max_deg": 7.0}, "test", "fs_controls",
         note="not predictable by the model: a property of the built "
         "joints' and rack's lash, which the model does not hold"),
    Rule("T 4.11.1", "every driver out to the side in < 5 s", {"s": 5.0},
         "test", "fs_controls", note="not predictable by the model: a "
         "person's time (the opening template, T 4.1.1, is what the model "
         "holds)"),
    Rule("T 4.8.7 screwdriver", "the TS firewall's insulating layer stops "
         "a 4 mm screwdriver at 250 N", {"n": 250.0}, "test",
         "stage_controls", note="not predictable by the model: a "
         "material's puncture, which no datasheet the model reads states"),
    Rule("T 3.2.7", "weld seams not mechanically altered", {}, "test",
         "fs_frame", note="not predictable by the model: inspected on the "
         "built frame"),
    Rule("IN 5.1.1", "the pedal box inspected with only the push bar's "
         "tools", {}, "test", "fs_controls", note="not predictable by the "
         "model: no row holds the tools' reach"),
    Rule("IN 11.1.7", "the brake test's tire pressure <= cold + 1 bar", {},
         "test", "fs_brakes", note="not predictable by the model: an "
         "operating condition"),
    Rule("IN 3", "accumulator inspection (the officials' temperature "
         "logger, the TSAC opened)", {}, "test", "fs_accumulator",
         note="not predictable by the model: an inspection"),
    Rule("IN 4", "electrical inspection (the insulation test at 500 V "
         "and up)", {}, "test", "fs_hv", note="not predictable by the "
         "model: the insulation's resistance"),
    # --- T 2: the rest of the vehicle's configuration -----------------------
    Rule("T 2.1.2", "open wheels, one seat, open cockpit, four wheels not "
         "in a line", {}, "geo", "fs_spec",
         note="not checked: met by the layout (fs_spec), no row reads it"),
    Rule("T 2.1.3a", "each wheel unobstructed in side view", {}, "koz",
         "fs_seen"),
    Rule("T 2.2.2", "no sliding skirts, no aero touching the track", {},
         "geo", "fs_bodywork", note="not checked: the undertray has no "
         "skirt; T 2.2.1's 30 mm is what would catch one touching"),
    Rule("T 2.3.2", "no external concave radii in side sections ahead of "
         "the opening, outside T 8.2's box; gaps minimal", {}, "geo",
         "fs_seen"),
    Rule("T 2.5.2", "every suspension mounting point visible at "
         "inspection", {}, "geo", "fs_suspension", note="not checked: no "
         "plan holds it"),
    Rule("T 2.6.1", "a single wheel nut needs a device against loosening",
         {}, "n/a", "corner_wheel", note="the wheel is on six M8 to the "
         "hub's flange, not a single nut"),
    Rule("T 2.6.2", "lug bolts, pegs and studs steel or titanium, solid, "
         "shown strong enough by calculation", {}, "calc", "corner_wheel",
         note="not checked: no plan holds it (the six M8's)"),
    Rule("T 2.6.3", "aluminium wheel nuts hard anodised", {}, "geo",
         "corner_wheel", note="not checked: no plan holds it (the six "
         "M8's nuts)"),
    Rule("T 2.7.1", "dry and wet tires; wet tread >= 2.4 mm", {}, "geo",
         "corner_wheel", note="not checked: the wet tires are not "
         "modelled"),
    Rule("T 2.7.2", "one manufacturer, size and compound an axle", {},
         "geo", "corner_wheel", note="not checked: met by the design (the "
         "one Hoosier 43075 all round), no row reads it"),
    Rule("T 2.8.1", "no cable or belt steering", {}, "geo", "fs_controls",
         note="not checked: met by the design (rack and pinion), no row "
         "reads it"),
    Rule("T 2.8.2", "the wheel mechanically actuates the front wheels", {},
         "geo", "fs_controls", note="not checked: met by the design (the "
         "column, U-joints, rack), no row reads it"),
    Rule("T 2.8.5", "a quick disconnect operable with gloves", {}, "geo",
         "fs_controls", note="not checked: met by the bought XAP ME0001, no "
         "row reads it"),
    Rule("T 2.8.10", "the column's joints mechanical and visible", {},
         "geo", "fs_controls", note="not checked: no plan holds it"),
    Rule("T 2.8.11", "rear steering with stops <= 6 deg", {}, "n/a",
         "fs_suspension", note="no rear steering: the rear toe links are "
         "fixed"),
    Rule("T 8.2.4", "the aero box with the wheels straight, any setup, with "
         "or without a driver", {}, "koz", "fs_aero"),
    # --- T 3: the rest of the chassis ---------------------------------------
    Rule("T 3.1.1", "two braced roll hoops, a bulkhead with its support "
         "and IA, side impact structures", {}, "geo", "fs_frame",
         note="not checked as one row: T 3.9-T 3.17's rows check each part"),
    Rule("T 3.2.2", "steel tube: C <= 0.3 %, Mn <= 1.7 %, any other <= "
         "0.6 %, else an alternative material", {}, "doc", "fs_frame",
         note="the frame is 4130 (25CrMo4): its Cr 0.8-1.1 % is over 0.6 "
         "%, so it is alloyed steel under T 3.2.2 and the SES carries T "
         "3.4.3's equivalency: the tubes' receipts and mill certificates "
         "(chemistry and tensile), the welding procedure and filler "
         "(ER70S-2), the heat treatment (none after welding: normalized as "
         "supplied), and tensile tests of welded 4130 coupons (strength "
         "and elongation at break); copies at mechanical inspection (IN "
         "5.2.1's equivalency forms). Kept over an unalloyed tube because "
         "the frame's own design cases are sized on 4130's 435 MPa"),
    Rule("T 3.2.3", "holes in primary members (but inspection holes) "
         "considered in the SES", {}, "doc", "fs_frame", note="the SES"),
    Rule("T 3.2.4", "the SES's steel: 200 GPa, 305/365 MPa, welded "
         "180/300 MPa", {}, "doc", "fs_frame_beam", note="the SES"),
    Rule("T 3.2.6", "a bent or multi-piece primary member supported at its "
         "largest deviation by a tube of its size, <= 30 deg off its plane",
         {"max_deg": 30.0}, "geo", "fs_frame",
         note="fs_frame.multi_piece: the bent primary members (not the "
         "hoops) and collinear pairs meeting at a bare node"),
    Rule("T 3.2.8", "bonded joints at half their values, in the SES", {},
         "n/a", "fs_frame", note="no bonded joint a rule governs: the IA is "
         "bolted to the AIP (T 3.17.5's row)"),
    Rule("T 3.4.1", "alternative materials: the main hoop and its bracing "
         "steel, the front hoop metal, welded structure steel", {}, "n/a",
         "fs_frame", note="the main hoop, its bracing and every welded "
         "structure are steel (4130 tubes, alloyed: T 3.2.2's row names "
         "what that asks); no other material in the primary structure or "
         "the TSAC (aluminium is EV 5.5.5's own)"),
    Rule("T 3.4.4", "no anisotropic additive parts in the steering, brakes "
         "or suspension", {}, "geo", "fs_car_mount",
         note="not checked: no row reads those parts' process (each part's "
         "source carries it)"),
    Rule("T 3.5", "composite structures", {}, "n/a", "fs_frame",
         note="no composite primary structure or TSAC (the wings' and the "
         "undertray's laminates are not primary structure)"),
    Rule("T 3.6", "laminate testing", {}, "n/a", "fs_frame",
         note="no composite primary structure or TSAC"),
    Rule("T 3.7.1", "the SES, the SE3D and the ASES submitted", {}, "doc",
         "fs_frame_beam", note="the SES, SE3D and ASES (fs-documents); the "
         "hoop, SIS and bulkhead load cases live in the SES, not the rules"),
    Rule("T 3.7.3", "the SE3D: the chassis' primary members and their "
         "attachments, the TSACs and theirs", {}, "doc", "fs_frame",
         note="the SE3D (fs-documents)"),
    Rule("T 3.8.1", "both hoops integrated by node-to-node triangulation",
         {}, "geo", "fs_frame", note="not checked: the frame's graph "
         "triangulates them (fs_frame); no row states it"),
    Rule("T 3.8.6", "a 4.5 mm inspection hole in each hoop, its tube free "
         "180 deg round there", {"d_mm": 4.5}, "geo", "fs_frame",
         note="fs_frame.inspection_holes: a Hole on each hoop's left leg"),
    Rule("T 3.8.7", "items outside the RPE on the main hoop or its braces "
         "braced against rollover bending", {}, "geo", "fs_sight",
         note="fs_sight.hoop_items: the car's joints on those tubes, each "
         "item against the RPE"),
    Rule("T 3.9.3", "side-view bends of the main hoop above its upper "
         "attachment braced to the bracing support", {}, "n/a", "fs_frame",
         note="the main hoop is plane and vertical (T 3.9.2's row, 0 deg): "
         "it has no bend in side view"),
    Rule("T 3.10.1", "the front hoop one continuous closed section", {},
         "geo", "fs_frame", note="not checked: fs_frame bends it from one "
         "tube; T 3.9.1's check reads the main hoop only"),
    Rule("T 3.10.2", "a multi-piece front hoop triangulated", {}, "n/a",
         "fs_frame", note="the front hoop is one piece"),
    Rule("T 3.12.6", "openings in a composite front hoop bracing or "
         "bulkhead support <= 625 cm2", {}, "n/a", "fs_frame",
         note="steel tubes, no composite panel"),
    Rule("T 3.13.1", "an alternative-material bulkhead equals 1.5 mm steel "
         "in perimeter shear", {}, "n/a", "fs_frame",
         note="the bulkhead is steel tube"),
    Rule("T 3.16.5", "the AIP to the bulkhead, and bolted primary panels: "
         "one M8 8.8 per 200 mm of perimeter", {}, "n/a", "fs_frame",
         note="the AIP is welded to the bulkhead (T 3.17.3's row); no "
         "bolted primary panel"),
    Rule("T 3.16.6", "blind inserts or other backing only by a 15 kN "
         "physical test", {}, "n/a", "fs_joints",
         note="no blind insert in a primary joint: through bolts with "
         "backing plates (T 3.16.3's row)"),
    Rule("T 3.19.2", "the IA test's fixture and the AIP's permanent "
         "deflection <= 25 mm", {}, "doc", "stage_systems",
         note="the IAD (the standard IA's data, T 3.17.7)"),
    Rule("T 3.19.3", "a structural nose bypassing the AIP: the AIP tested "
         "at 120 kN", {}, "n/a", "stage_systems",
         note="the IA bears on the AIP, not on the bulkhead"),
    Rule("T 3.19.6", "the IA test's deceleration from raw data", {},
         "doc", "stage_systems", note="the IAD"),
    # --- T 4, T 5: the rest of the cockpit and the restraint ----------------
    Rule("T 4.2.3", "the driver's feet and legs inside the primary "
         "structure in side and front views", {}, "geo", "fs_frame",
         note="fs_frame.legs_in_views: the Driver's legs against the "
         "primary members' side and front outlines; a foot 20 mm over the "
         "footwell's top is its negative control"),
    Rule("T 4.4.1", "a member alongside the driver's neck: a tube or sheet "
         "so the shoulders cannot pass under it", {}, "geo", "fs_frame",
         note="fs_frame.frame_rule_rows: the members beside the neck's "
         "band"),
    Rule("T 4.5.1", "harness to a monocoque: one M10 or two M8 with 2 mm "
         "backing", {}, "n/a", "fs_joints", note="a tube frame: T 4.5.2's "
         "brackets apply"),
    Rule("T 4.5.5", "harness tabs not steel >= 1.6 mm: physically tested",
         {}, "n/a", "fs_safety", note="the anchors' tabs are steel, 5 mm "
         "and up (fs_safety)"),
    Rule("T 4.8.6", "a firewall of several panels: >= 5 mm overlap, "
         "sealed", {"overlap_mm": 5.0}, "geo", "fs_controls",
         note="not checked: no plan holds it (the firewall and the TS "
         "duct's footwell covers)"),
    Rule("T 4.8.8", "no conductive part through the TS firewall uninsulated "
         "on the driver's side", {}, "geo", "fs_hv", note="not checked: no "
         "plan holds it"),
    Rule("T 4.9.1", "every control operated inside the side impact "
         "structure's outer planes", {}, "geo", "fs_controls",
         note="not checked: no plan holds it"),
    Rule("T 4.10.1", "field of vision >= 100 deg to either side", {
        "deg": 100.0}, "geo", "fs_seen"),
    Rule("T 6.3.2", "the brake light red and clearly visible from the rear",
         {}, "geo", "fs_seen"),
    Rule("T 5.1.1", "6-point harness: lap >= 50 mm, shoulder >= 75 mm (50 "
         "with an FHR), anti-sub >= 50 mm", {}, "geo", "fs_safety",
         note="not checked: met by the bought Schroth Profi II-6 FHR "
         "(fs_safety), no row reads it"),
    Rule("T 5.3.2", "every harness attachment on the driver's side of any "
         "firewall", {}, "geo", "fs_safety", note="not checked: no plan "
         "holds it"),
    Rule("T 5.4.3", "the lap belt pivots freely (shouldered or eye bolt)",
         {}, "geo", "fs_safety", note="not checked: no plan holds it"),
    Rule("T 5.4.4", "upright seat: lap belt 45-65 deg", {}, "n/a",
         "fs_frame", note="the seat is reclined (T 5.1.3's row): T 5.4.5 "
         "applies"),
    Rule("T 5.4.6", "upright seat: the lap belt 0-76 mm ahead of the seat's "
         "junction (a should)", {}, "n/a", "fs_frame",
         note="the seat is reclined, where the belt may sit rearward too"),
    Rule("T 5.5.1", "the shoulder harness to primary-spec structure behind "
         "the driver, not to the main hoop bracing unbraced", {}, "geo",
         "fs_frame", note="not checked as its own row: the harness bar is "
         "T 3.2.1 hoop's member"),
    # --- T 6: the rest of the brakes -----------------------------------------
    Rule("T 6.1.1", "hydraulic brakes on all four wheels, one control", {},
         "geo", "fs_brakes", note="not checked: met by the design (fs_brakes"
         "' two circuits to four calipers), no row reads it"),
    Rule("T 6.1.6", "no brake-by-wire in manual mode", {}, "geo",
         "fs_controls", note="not checked: met by the design (the pedal "
         "pushes the master cylinders), no row reads it"),
    Rule("T 6.1.7", "no unarmoured plastic brake lines", {}, "geo",
         "fs_brakes", note="not checked: met by the design (Cunifer lines, "
         "PTFE hoses in braid), no row reads it"),
    Rule("T 6.1.11", "the brake pedal and face steel or aluminium "
         "(fabricated or machined) or titanium", {}, "geo", "fs_controls",
         note="not checked: met by the design (7075-T6, machined), no row "
         "reads it"),
    Rule("T 6.1.12", "adjustable pedals with a positive stop", {}, "n/a",
         "fs_controls", note="the pedals are not adjustable"),
    Rule("T 6.1.13", "the first 90 % of the pedal's travel may be regen "
         "only; the last 10 % acts on the hydraulics", {}, "doc",
         "fs_controls", note="the VCU's pedal map, in the ESF (the BOTS "
         "and the return springs are T 6.2.1's and T 11.8.4's rows)"),
    # --- T 7, T 9, T 10, T 11, T 12: the rest -------------------------------
    Rule("T 7.2.6", "a plain-water vent's catch can >= max(10 %, 100 mL)",
         {"min_ml": 100.0}, "calc", "fs_systems"),
    Rule("T 7.2.7", "every part of the motors' cooling and its mounts "
         "rated >= 100 C", {"min_c": 100.0}, "calc", "fs_systems",
         note="not checked: the covers' rating is T 7.2.3's (fs_sight); the "
         "hoses' and mounts' no row reads"),
    Rule("T 7.2.8", "catch cans behind the firewall, below the shoulders",
         {}, "geo", "fs_systems"),
    Rule("T 7.2.9", "catch cans vent through >= 3 mm hose to the chassis' "
         "bottom, outside the bodywork", {"id_mm": 3.0}, "geo",
         "fs_systems"),
    Rule("T 7.3.3", "chains and belts covered", {}, "n/a", "fs_corner",
         note="no chain or belt: hub motors through a planetary"),
    Rule("T 9.2.2", "a CGS or HPHS inside the RPE, protected", {}, "n/a",
         "fs_systems", note="no compressed gas or high-pressure hydraulic "
         "system (no pneumatic shift, no DV EBS)"),
    Rule("T 9.2.3", "CGS/HPHS shielding >= 1 mm steel or aluminium", {},
         "n/a", "fs_systems", note="no CGS or HPHS"),
    Rule("T 9.3.2", "a CGS <= 10 bar", {}, "n/a", "fs_systems",
         note="no CGS or HPHS"),
    Rule("T 9.3.6", "gas cylinders mounted to T 3.3.1, not aimed at the "
         "driver", {}, "n/a", "fs_systems", note="no gas cylinder"),
    Rule("T 10.1.2", "critical fasteners steel, >= M4 8.8, the class "
         "identifiable", {"min_size": "M4", "min_class": "8.8"}, "geo",
         "fs_critical", covers=("T 10.1.1", "EV 2.1.2", "EV 5.5.16",
                                "T 3.17.5")),
    Rule("T 10.1.3", "critical fasteners hex bolts (ISO 4017/4014) or "
         "socket head cap screws (ISO 4762, DIN 7984, ISO 7379)", {}, "geo",
         "fs_critical"),
    Rule("T 10.1.5", "critical fasteners on the chassis do not touch the "
         "ground before the chassis, at full jounce or a failed "
         "suspension", {"reach_mm": 100.0}, "geo", "fs_critical"),
    Rule("T 10.2.5", "rod ends and spherical bearings in double shear or "
         "captured by a washer over the housing's bore", {}, "geo",
         "fs_critical"),
    Rule("T 10.2.6", "adjustable tie-rod ends jam-nutted", {}, "geo",
         "susp_hardware", note="not checked: no plan holds it"),
    Rule("T 11.3.2", "the LVMS on a red >= 50 mm disc", {"d_mm": 50.0},
         "geo", "fs_markings", covers=("T 11.3",)),
    Rule("T 11.3.3", "the LVMS marked 'LV' and a red spark in a white-edged "
         "blue triangle", {}, "geo", "fs_markings"),
    Rule("T 11.2.3", "the master switches' ON (horizontal) and OFF marked",
         {}, "geo", "fs_markings"),
    Rule("EV 6.2.2", "the TSMS takes a lockout/tagout", {}, "geo",
         "fs_markings"),
    Rule("EV 6.2.3", "the TSMS on an orange >= 50 mm disc", {"d_mm": 50.0},
         "geo", "fs_markings"),
    Rule("EV 6.2.4", "the TSMS marked 'TS' and ISO 7010-W012", {}, "geo",
         "fs_markings"),
    Rule("T 11.5", "the inertia switch (8-11 g) in the SDC", {}, "doc",
         "fs_systems", note="the ESF (the Sensata switch is placed, "
         "fs_systems)"),
    Rule("T 11.9", "system critical signals and their safe states", {},
         "doc", "fs_systems", note="the ESF"),
    Rule("T 11.8.5", "at least two APPS sensors", {}, "geo", "fs_systems",
         note="not checked: met by the dual-track Variohm sensor, no row "
         "reads it"),
    Rule("T 11.11.1", "every air mover's rated power together <= 500 W",
         {"max_w": 500.0}, "calc", "fs_systems", note="not checked: no row "
         "sums the fans"),
    Rule("T 11.12.2", "no sensor or component touches the helmet", {},
         "geo", "fs_systems", note="not checked: no plan holds it"),
    Rule("T 11.12.4", "passive antennas < 100 mm may leave the surface "
         "envelope, not their mounts", {}, "n/a", "fs_systems",
         note="an exemption: the car's one antenna (the RES's) is inside "
         "the envelope (T 11.12.3's rows)"),
    Rule("T 12.1.2", "car numbers front and both sides, >= 150 mm", {
        "h_mm": 150.0}, "geo", "fs_markings"),
    # --- T 14, T 15: the autonomous system and its brake (fs_dv) -----------
    # The car races driverless (Formula Agent season one), so T 14.1.1's
    # full AS is on it; each clause read plainly.
    Rule("T 14.3.1", "a standard RES (the Event Handbook's), its vehicle "
         "module on the car", {}, "geo", "fs_dv"),
    Rule("T 14.3.6", "the RES antenna unobstructed, nothing interfering "
         "near it", {}, "geo", "fs_dv", note="not checked: no row reads "
         "what stands round the antenna"),
    Rule("T 14.5.1", "an ASMS (T 11.2) beside the other master switches",
         {}, "geo", "fs_dv", note="not checked: no ASMS is built yet (the "
         "master switch panel holds the TSMS and the LVMS)"),
    Rule("T 14.6.2", "manual steering without manual release steps while "
         "the ASMS is off", {}, "geo", "fs_dv", note="not checked: no "
         "steering actuator is built yet"),
    Rule("T 14.9.1", "three ASSIs showing the AS's status", {"n": 3}, "geo",
         "fs_dv"),
    Rule("T 14.9.2", "an ASSI each side behind the driver's compartment "
         "and one at the rear on the centreline: from 600 mm (the rear's "
         "from 100 mm over the brake light) up to 160 mm under the main "
         "hoop's top", {"side_z_min_mm": 600.0, "below_top_mm": 160.0,
                        "over_brake_light_mm": 100.0}, "koz",
         "stage_systems"),
    Rule("T 14.9.3", "one ASSI's whole lit surface seen from 1.6 m within "
         "3 m of the main hoop's top, any direction", {}, "geo", "fs_dv",
         note="not checked: no row casts the ASSIs' rays yet (the TSAL's "
         "kind, fs_sight, would)"),
    Rule("T 15.1.2", "every ASB part and its mounting inside the RPE (the "
         "brake system and the release points excepted)", {}, "geo",
         "fs_dv", note="not checked: no EBS is built yet"),
    Rule("T 15.2.1", "the EBS stores its energy passively; losing power "
         "brakes", {}, "geo", "fs_dv", note="not checked: no EBS is built "
         "yet"),
    Rule("T 12.3.2", "the university's name both sides ahead of the main "
         "hoop, >= 50 mm", {"h_mm": 50.0}, "geo", "fs_markings"),
    # --- EV 2-EV 9: the rest of the tractive system --------------------------
    Rule("EV 2.1.1", "only electric motors", {}, "geo", "fs_corner",
         note="not checked: met by the design (four hub motors), no row "
         "reads it"),
    Rule("EV 2.1.4", "the motors fed through a motor controller", {}, "doc",
         "fs_systems", note="the ESF (the AMK inverters)"),
    Rule("EV 2.2.3", "regeneration unrestricted in power", {}, "n/a",
         "fs_spec", note="a permission: it asks nothing"),
    Rule("EV 2.2.4", "wheels never spun in reverse", {}, "doc",
         "fs_systems", note="the VCU's software, in the ESF"),
    Rule("EV 3.1.5", "the wheels' rotating parts need no ground", {}, "n/a",
         "fs_hv", note="an exemption EV 3.1.4's row applies"),
    Rule("EV 4.3.3", "TS and LV not in one conduit or connector (but "
         "interlocks)", {}, "geo", "fs_loom", note="not checked: no plan "
         "holds it"),
    Rule("EV 4.3.4", "inside a TS enclosure, TS and LV 20 mm apart or "
         "behind a barrier", {"mm": 20.0}, "geo", "fs_hv",
         note="not checked: no plan holds it"),
    Rule("EV 4.3.5", "movable parts restrained to keep the spacing", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.3.6", "TS and LV on one PCB: Table 3's spacing", {}, "doc",
         "fs_hv", note="the ESF (PCB layouts)"),
    Rule("EV 4.4.3", "outboard motors: the TS wiring outside the RPE "
         "cannot reach the cockpit opening or the driver wherever it "
         "breaks", {}, "geo", "stage_systems"),
    Rule("EV 4.4.3b", "outboard motors: interlocks along the TS wiring and "
         "a suspension member; the wiring outside the RPE minimum length",
         {}, "geo", "fs_hv",
         note="not checked: formula-student-ev item 9 (the interlocks "
         "along the TS wiring); the length outside the RPE is stated "
         "(systems.json ev_4_4_3), no bound read"),
    Rule("EV 4.5.3", "TS wiring and its parts rated >= 85 C", {
        "min_c": 85.0}, "calc", "fs_hv", note="not checked: no plan holds "
         "it (EV 3.2.2's rating walk reads current only)"),
    Rule("EV 4.5.8", "TS wiring outside enclosures orange, held at each "
         "end against 200 N", {"n": 200.0}, "geo", "fs_hv",
         note="not checked: fs-ts-wiring"),
    Rule("EV 4.5.10", "every TS connector outside an enclosure carries an "
         "interlock pilot in the SDC", {}, "geo", "fs_hv",
         note="not checked: formula-student-ev (the interlocks)"),
    Rule("EV 4.5.11", "TS connections never conduct through steel bolts",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.5.13", "high-current fasteners positively locked", {}, "doc",
         "fs_hv", note="the ESF"),
    Rule("EV 4.10.10", "a green 'TS off' light in the cockpit", {}, "geo",
         "fs_seen"),
    Rule("EV 5.8.12", "a red 'AMS' light seen inside and outside the "
         "cockpit", {}, "geo", "fs_seen"),
    Rule("EV 6.3.8", "a red 'IMD' light seen inside and outside the "
         "cockpit", {}, "geo", "fs_seen"),
    Rule("EV 4.11.2", "the driver switches the TS on and off from the "
         "cockpit", {}, "doc", "fs_systems", note="the ESF"),
    Rule("EV 4.11", "activating the TS (R2D)", {}, "doc", "fs_systems",
         note="the ESF"),
    Rule("EV 1.2.1", "galvanic isolation's definition", {}, "doc", "fs_hv",
         note="the ESF"),
    Rule("EV 4.1.2", "every TS component rated for the TS's maximum "
         "voltage", {}, "doc", "fs_hv", note="the ESF (the datasheets)"),
    Rule("EV 4.1.3", "every component rated for its temperature", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.2.1", "TS enclosures labelled ISO 7010-W012", {}, "geo",
         "fs_markings"),
    Rule("EV 4.3.1", "TS and LVS galvanically isolated", {}, "doc", "fs_hv",
         note="the ESF"),
    Rule("EV 4.3.2", "TS links to external devices isolated", {}, "doc",
         "fs_hv", note="the ESF"),
    Rule("EV 4.3.7", "spacing demonstrated on team-built equipment", {},
         "doc", "fs_hv", note="the ESF (spare boards at the event)"),
    Rule("EV 4.5.2", "insulation rated for the TS voltage; no tape alone",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.5.5", "every TS wire's gauge, rating and insulation provable",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.5.6", "TS wiring to professional standards, strain relieved",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.5.7", "TS wiring out of the way of snagging", {}, "doc",
         "fs_hv", note="the ESF"),
    Rule("EV 4.5.9", "a shielded TS cable's shield grounded", {}, "doc",
         "fs_hv", note="the ESF"),
    Rule("EV 4.5.12", "TS connections' stack-ups keep their pressure", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.5.14", "positive locking demonstrated", {}, "doc", "fs_hv",
         note="the ESF (photographs)"),
    Rule("EV 4.5.15", "soldered TS high-current connections only on PCBs",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.6.5", "the logger's voltage sense on the most positive AIR",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.7.2", "the TSMPs on the DC link with the HVD out", {}, "doc",
         "fs_hv", note="the ESF"),
    Rule("EV 4.7.4", "the TSMPs marked TS+ and TS- on orange", {}, "geo",
         "fs_hv", note="not checked: no plan holds it"),
    Rule("EV 4.7.7", "the TSMPs' connections positively locked", {}, "doc",
         "fs_hv", note="the ESF"),
    Rule("EV 4.8.4", "the HVD marked 'HVD'", {}, "geo", "fs_hv",
         note="not checked: no plan holds it"),
    Rule("EV 4.10.2", "the TSAL's red light: 2-5 Hz while any DC link is "
         "over 60 V", {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.3", "the TSAL's green light: the AIRs open, no voltage",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.5", "the relays' states are their mechanical states", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.6", "the red and green detection circuits independent",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.11", "the TSAL's signals are SCS", {}, "doc", "fs_hv",
         note="the ESF"),
    Rule("EV 4.10.12", "the red light's detection need not detect an open "
         "circuit", {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.13", "the green light's relay detection and its latch",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.14", "the green light's voltage detection and its latch",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.10.15", "the latch never trips in normal operation", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 4.12.1", "the R2D sound 1-3 s", {}, "doc", "fs_systems",
         note="the ESF"),
    Rule("EV 4.12.3", "the R2D sound recognisable, not offensive", {},
         "doc", "fs_systems", note="the ESF"),
    Rule("EV 4.12.4", "no other sound like the R2D sound", {}, "doc",
         "fs_systems", note="the ESF"),
    Rule("EV 5.2.1", "every cell inside a TSAC", {}, "geo",
         "fs_accumulator", note="not checked: met by the design (420 cells "
         "in the one TSAC), no row reads it"),
    Rule("EV 5.2.4", "no molten salt or thermal batteries", {}, "n/a",
         "fs_accumulator", note="lithium-ion cells (Molicel P50B)"),
    Rule("EV 5.2.5", "no fuel cells", {}, "n/a", "fs_accumulator",
         note="lithium-ion cells (Molicel P50B)"),
    Rule("EV 5.3.2", "the TSAC opened for inspection", {}, "geo",
         "fs_accumulator", note="not checked: its lid is bolted "
         "(fs_accumulator), no row reads it"),
    Rule("EV 5.3.5", "the car's number, university and ESO phone on the "
         "lid, >= 20 mm", {"h_mm": 20.0}, "geo", "fs_markings"),
    Rule("EV 5.4.1", "every TSAC: a fuse and two AIRs", {}, "geo",
         "fs_accumulator", note="not checked: met by the AIR box "
         "(fs_accumulator), no row reads it"),
    Rule("EV 5.4.2", "a voltage indicator on every TSAC, seen in sunlight",
         {}, "geo", "fs_accumulator", note="not checked: no plan holds it"),
    Rule("EV 5.4.3", "the indicator seen while disconnecting, marked "
         "'Voltage Indicator'", {}, "geo", "fs_accumulator",
         note="not checked: no plan holds it"),
    Rule("EV 5.4.4", "the indicator hard-wired, fed from the vehicle side "
         "of the AIRs", {}, "doc", "fs_accumulator", note="the ESF"),
    Rule("EV 5.4.5", "no LVS in the TSAC but what it needs", {}, "doc",
         "fs_accumulator", note="the ESF"),
    Rule("EV 5.4.6", "every wire in the TSAC to EV 4.5.2/4.5.3/4.5.5", {},
         "doc", "fs_accumulator", note="the ESF"),
    Rule("EV 5.4.9", "a rigid fire-retardant insulating cover on each "
         "segment", {}, "geo", "fs_accumulator", note="not checked: no row "
         "reads the segments' covers' material"),
    Rule("EV 5.5.3", "the TSAC's materials fire retardant; the calculations "
         "at 60 C", {}, "doc", "fs_accumulator", note="the ASES"),
    Rule("EV 5.5.6", "a composite TSAC's tests and backing plates", {},
         "n/a", "fs_accumulator", note="an aluminium TSAC"),
    Rule("EV 5.5.7", "a conductive TSAC's insulation protected from "
         "penetration", {}, "geo", "fs_accumulator", note="not checked: the "
         "Nomex separators are placed (fs_accumulator), no row reads them"),
    Rule("EV 5.5.10", "additive structural parts in the TSAC physically "
         "tested to EV 5.5.8", {}, "doc", "fs_accumulator",
         note="the ASES (the cell holders' process)"),
    Rule("EV 5.5.12", "pouch cells fixed by their large faces", {}, "n/a",
         "fs_accumulator", note="cylindrical cells"),
    Rule("EV 5.5.20", "accumulators that may vent an explosive gas "
         "ventilated", {}, "doc", "fs_accumulator",
         note="the ASES (the fans and the slots, EV 5.5.18's row)"),
    Rule("EV 5.5.21", "a completely sealed TSAC needs a relief valve", {},
         "n/a", "fs_accumulator", note="the TSAC is not sealed: fans and "
         "slots (EV 5.5.18's row)"),
    Rule("EV 5.5.22", "an ISO 7010-W012 'Always Energized' sticker >= 100 "
         "mm on every TSAC", {"mm": 100.0}, "geo", "fs_markings"),
    Rule("EV 5.6", "the AIRs", {}, "doc", "fs_accumulator", note="the ESF"),
    Rule("EV 5.7", "the pre-charge circuit (>= 95 %)", {}, "doc",
         "fs_accumulator", note="the ESF"),
    Rule("EV 5.8.1", "the AMS monitors the pack whenever the LVS is on or "
         "it charges", {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 5.8.2", "every TSAC holds its full AMS and its SDC stage", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 5.8.8", "one temperature sensor for several cells only if it "
         "meets EV 5.8.5-5.8.7 for each", {}, "doc", "fs_hv",
         note="the ESF (EV 5.8.5's row places one per cell)"),
    Rule("EV 5.8.10", "the AMS opens the SDC on a critical voltage, "
         "temperature or current for 500 ms", {}, "doc", "fs_hv",
         note="the ESF (the power map's current limit, fs_spec, is set "
         "under it)"),
    Rule("EV 5.8.11", "AMS sense inputs may be rated below the TS voltage",
         {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 5.8.13", "AMS signals are SCS", {}, "doc", "fs_hv",
         note="the ESF"),
    Rule("EV 5.8.14", "the AMS's sense paths can be interrupted to show "
         "each violation", {}, "doc", "fs_hv", note="the ESF"),
    Rule("EV 5.8.15", "the AMS reads out every value in one overview", {},
         "doc", "fs_hv", note="the ESF"),
    Rule("EV 5.8.9", "the officials' temperature logger on the warmest "
         "negative terminal: reachable", {"mm": 30.0}, "geo",
         "fs_accumulator", note="not checked: no plan holds it"),
    Rule("EV 9", "the Electrical System Form", {}, "doc", "fs_hv",
         note="the ESF (fs-documents)"),
]

DESIGN = [
    # the frame's own design cases: no rule asks them, a row each so a
    # frame that stops holding its suspension's loads shows in the report
    # (stage_car_loads: the car as weighed, through its suspension's mate
    # reactions, judged at 4130's yield over DESIGN_FOS, stress and Euler
    # buckling)
    Rule("Frame design braking 1.5 g", "the frame under the car's braking "
         "at 1.5 g (every corner's tire forces through its links, the sprung "
         "car's inertia): FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "stage_car_loads"),
    Rule("Frame design cornering 1.6 g", "the frame under the car's "
         "cornering at 1.6 g: FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "stage_car_loads"),
    Rule("Frame design bump 3 g", "the frame under a 3 g bump on all four "
         "wheels: FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "stage_car_loads"),
    Rule("Frame design traction 1 g", "the frame under a 4WD launch at 1 g: "
         "FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "stage_car_loads"),
    Rule("Frame sizes (design)", "fs_frame_sizes.json was found on the frame "
         "and the loads as built, or this build's beam studies hold every "
         "member at them", {}, "calc", "stage_frame"),
    Rule("SES MH", "the SES main hoop case (6 kN lateral, 5 kN fore-aft, 9 kN "
         "down at the top) on the whole frame: no yield at the welds, top "
         "deflection <= 25 mm (a design requirement here; the load is the "
         "SES's, not the rules text's)", {"n": (5000.0, 6000.0, -9000.0),
                                         "allowable_mpa": 180.0,
                                         "max_mm": 25.0}, "fem",
         "fs_frame_beam"),
    Rule("EV 5.5.8 design mass", "the frame's EV 5.5.8 case carries at "
         "least the pack as built (fs_frame_beam.TSAC_KG)", {}, "mass",
         "stage_accumulator"),
    Rule("lateral (design)", "each wing under its lateral case (the stays' "
         "and the mounts' load)", {}, "fem", "stage_aero"),
    Rule("corner in motion (packaging)", "each corner's moving parts clear "
         "of what is still, over the lock and the travel", {}, "koz",
         "stage_corner"),
    Rule("dash (design)", "the dash under the eye's line over the front "
         "hoop, the screen seen over the wheel, every dash part over T 4.2's "
         "template", {}, "geo", "stage_systems"),
    Rule("T 6.1 lines (design)", "the brake lines as the app's routes: "
         "bends, clips, ends on their ports", {}, "geo", "stage_systems"),
    Rule("T 7.2 (hoses, design)", "the coolant hoses as routes, and each "
         "motor's over the travel and the lock", {}, "geo", "stage_systems"),
    Rule("coolant hoses off the suspension (design)", "each motor's coolant "
         "hoses 5 mm off every part of the suspension over the travel and "
         "the lock", {}, "geo", "stage_systems"),
    Rule("HV DC cables' bends (design)", "the HV DC runs bent no tighter "
         "than the cable maker's minimum", {}, "geo", "stage_systems"),
    Rule("phase cables over the motion (design)", "each motor's phase "
         "cables at their cut length over the travel and the lock", {},
         "geo", "stage_systems"),
    # the dynamics' targets (fs_dynamics.TARGETS; stage_car_dynamics.UNITS
    # is their list): a number each, the app judging it against its bound
    Rule("dyn ride_hz_front",
         "fs_dynamics target ride_hz_front", {}, "calc",
         "fs_dynamics"),
    Rule("dyn ride_hz_rear",
         "fs_dynamics target ride_hz_rear", {}, "calc",
         "fs_dynamics"),
    Rule("dyn jounce_braking_mm",
         "fs_dynamics target jounce_braking_mm", {}, "calc",
         "fs_dynamics"),
    Rule("dyn wing_clearance_braking_mm",
         "fs_dynamics target wing_clearance_braking_mm", {}, "calc",
         "fs_dynamics"),
    Rule("dyn roll_gradient_deg_per_g",
         "fs_dynamics target roll_gradient_deg_per_g", {}, "calc",
         "fs_dynamics"),
    Rule("dyn lltd_front_pct",
         "fs_dynamics target lltd_front_pct", {}, "calc",
         "fs_dynamics"),
    Rule("dyn arb_span_front_pct",
         "fs_dynamics target arb_span_front_pct", {}, "calc",
         "fs_dynamics"),
    Rule("dyn zeta_ls_rebound",
         "fs_dynamics target zeta_ls_rebound", {}, "calc",
         "fs_dynamics"),
    Rule("dyn zeta_ls_compression",
         "fs_dynamics target zeta_ls_compression", {}, "calc",
         "fs_dynamics"),
    Rule("dyn zeta_hs",
         "fs_dynamics target zeta_hs", {}, "calc",
         "fs_dynamics"),
    Rule("dyn zeta_hop",
         "fs_dynamics target zeta_hop", {}, "calc",
         "fs_dynamics"),
    Rule("dyn zeta_roll",
         "fs_dynamics target zeta_roll", {}, "calc",
         "fs_dynamics"),
    Rule("dyn understeer_deg_per_g",
         "fs_dynamics target understeer_deg_per_g", {}, "calc",
         "fs_dynamics"),
    Rule("dyn limit_front_first_pct",
         "fs_dynamics target limit_front_first_pct", {}, "calc",
         "fs_dynamics"),
    Rule("dyn spring_clear_of_solid_mm",
         "fs_dynamics target spring_clear_of_solid_mm", {}, "calc",
         "fs_dynamics"),
    Rule("dyn collar_on_thread_mm",
         "fs_dynamics target collar_on_thread_mm", {}, "calc",
         "fs_dynamics"),
    Rule("dyn bar_shear_mpa",
         "fs_dynamics target bar_shear_mpa", {}, "calc",
         "fs_dynamics"),
    Rule("dyn setup_is_the_solve",
         "fs_dynamics target setup_is_the_solve", {}, "calc",
         "fs_dynamics"),
    Rule("dyn brake_front_leads_pct",
         "the balance bar as set: the fronts lock first at every speed "
         "(fs_brakes.set_balance)", {}, "calc", "fs_brakes"),
    Rule("dyn turning_circle_mm",
         "the car through D 6.1.3's 9 m hairpin: the circle its outermost "
         "point sweeps at full lock (stage_car_dynamics.turning_circle)",
         {}, "calc", "stage_car_dynamics"),
]

# the digest's ids a carried row answers besides its own (Rule.covers),
# for the rows above whose literal predates the field
_COVERS = {
    "T 3.11.3": ("T 3.11.1",), "T 5.1.3": ("T 5.1.4",),
    "T 4.8.2": ("T 4.8.1", "T 4.8.9"), "T 10.2.1": ("T 10.2",),
    "T 6.2.1": ("T 6.2",), "T 7.3.4": ("EV 2.1.3",),
    "T 11.2.2": ("T 11.2", "EV 6.2"), "EV 5.4.7": ("EV 5.4.8",),
    "EV 5.5.14": ("EV 5.5.13", "EV 5.5.15"), "EV 5.5.18": ("EV 5.5.19",),
    "EV 5.8.5": ("EV 5.8.6", "EV 5.8.7"),
    "EV 4.6.4": ("EV 4.6.1", "EV 4.6.2", "EV 4.6.3", "EV 4.6.6"),
    "EV 8.1.2": ("EV 8.1",), "EV 3.1.2": ("EV 3.1.3",),
    "EV 3.2.2": ("EV 3.2",), "EV 4.7.1": ("EV 4.7.3",),
    "EV 4.9.1": ("EV 4.9",), "EV 6.1.5": ("EV 6.1",),
    "EV 6.3.6": ("EV 6.3",), "T 11.1.7": ("T 11.1",),
    "T 11.4.3": ("T 11.4",), "T 11.6.9": ("T 11.6",),
    "T 11.7.2": ("T 11.7",), "T 11.8.4": ("T 11.8",),
    "T 11.10.1": ("T 11.10",), "T 13.1.1": ("T 13.1",),
}
RULES = [r._replace(covers=tuple(r.covers) + _COVERS.get(r.id, ()))
         for r in RULES]
del _COVERS

BY_ID = {r.id: r for r in RULES + DESIGN}
assert len(BY_ID) == len(RULES) + len(DESIGN), "a rule id appears twice"
RULE_IDS = frozenset(r.id for r in RULES)


def _check_table():
    """Every row names a kind; doc, test and n/a rows say why in `note`;
    a test's `predicts` is a carried check row."""
    for r in RULES + DESIGN:
        if r.kind not in KINDS:
            raise ValueError(f"rule {r.id!r}: kind {r.kind!r}; one of "
                             f"{KINDS}")
        if r.kind in ("doc", "test", "n/a") and not r.note:
            raise ValueError(f"rule {r.id!r} ({r.kind}) says nothing in "
                             "`note`: the document, what predicts it, or "
                             "why it does not apply")
        if r.predicts is not None and (r.kind != "test" or BY_ID.get(
                r.predicts, Rule("", "", {}, "test", "")).kind in (
                    "doc", "test", "n/a")):
            raise ValueError(f"rule {r.id!r}: predicts {r.predicts!r}, "
                             "which is no check row (or the row is no test)")


_check_table()


def rule(rid):
    """The rule by id; refuses an id the table does not carry."""
    if rid not in BY_ID:
        raise KeyError(f"no rule {rid!r} in fs_rules; carried: "
                       + ", ".join(sorted(BY_ID)))
    return BY_ID[rid]


# A requirement that checks a whole clause counts for each rule the table
# carries under it: "T 8.2 front wing inside the aero box" is the heights,
# the widths and the lengths at once (build.rules_report).
COVERS = {
    "T 2.1.3": ("T 2.1.3b", "T 2.1.3c"),
    "T 4.1": ("T 4.1.1",),
    "T 8.2": ("T 8.2.1", "T 8.2.2", "T 8.2.3"),
}

# ---------------------------------------------------------------------------
# the table against the rulebook: the digest's ids, the clauses of rules.txt
import re as _re                                     # noqa: E402

_ID = r"(?:T|EV|IN) \d+(?:\.\d+)*"
# a clause the rulebook states: the design rules' ids, and the static
# events' (S 3.4.1, the cost BOM, is a row; the digest lists none of them)
_CLAUSE_ID = r"(?:T|EV|IN|S) \d+(?:\.\d+)*"
_CLAUSE = _re.compile(r"^(" + _CLAUSE_ID + r")")


def _expand(cell, prev=None):
    """The ids one digest cell names: "T 5.1.3/4" is T 5.1.3 and T 5.1.4,
    "EV 5.8.5-5.8.7" three ids, "T 2.1.3 a" is T 2.1.3a. Returns (ids, the
    last prefix, for a bare number in the next cell)."""
    out = []
    cell = cell.replace("**", "").strip()
    for part in _re.split(r"\s*/\s*|\s*,\s*", cell):
        m = _re.match(r"^((?:T|EV|IN) )?(\d+(?:\.\d+)*)(?: ?([a-c]))?"
                      r"(?:\s*[\u2013-]\s*(?:(?:T|EV|IN) )?(\d+(?:\.\d+)*))?",
                      part.strip())
        if not m:
            continue
        if m.group(1):
            prev = m.group(1).strip()
        elif prev is None:
            continue
        a, letter, b = m.group(2), m.group(3), m.group(4)
        if not m.group(1) and out and "." not in a:
            # "T 5.1.3/4": a bare number replaces the last component
            a = ".".join(out[-1].split(" ", 1)[1].split(".")[:-1] + [a])
        if b:
            pa, pb = a.split("."), b.split(".")
            if len(pb) < len(pa):
                pb = pa[:len(pa) - len(pb)] + pb
            for k in range(int(pa[-1]), int(pb[-1]) + 1):
                out.append(f"{prev} " + ".".join(pa[:-1] + [str(k)]))
        else:
            out.append(f"{prev} {a}" + (letter or ""))
    return out, prev


def digest_ids(path):
    """Every T, EV and IN id the digest's rule tables name (sections 1-4;
    the definitions, the load cases' summary, the scoring and the changelog
    restate them), and the ids its list of purely electrical rules names,
    in order, each once."""
    with open(path, encoding="utf-8") as fh:
        txt = fh.read()
    ids, sec = [], ""
    skip = ("## 0", "## 5", "## 6", "## 7", "## Ambig")
    for line in txt.splitlines():
        if line.startswith("## "):
            sec = line
        if sec.startswith(skip):
            continue
        if line.startswith("| ") and not line.startswith(("| ID", "|---")):
            ids += _expand(line.split("|")[1])[0]
        elif line.startswith("**T "):
            ids += _expand(line.split("**")[1])[0]
    m = _re.search(r"### 4\.5.*?\n\n(.*?)\nEnergy", txt, _re.S)
    if not m:
        raise ValueError(f"{path}: no '### 4.5' list of electrical rules")
    prev = None
    for tok in _re.split(r",\s*(?![^()]*\))", m.group(1).replace("\n", " ")):
        got, prev = _expand(_re.sub(r"\(.*?\)", "", tok).strip()
                            .rstrip("."), prev)
        ids += got
    seen = []
    for i in ids:
        if i not in seen:
            seen.append(i)
    return seen


def clause_ids(path):
    """Every clause id rules.txt states (a line that starts with one)."""
    out = set()
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            m = _CLAUSE.match(line)
            if m:
                out.add(m.group(1))
    return out


def clause_of(rid):
    """The rulebook clause a row's id names ("T 3.2.1 hoop" -> T 3.2.1,
    "T 2.1.3b" -> T 2.1.3); None for a design row's."""
    m = _re.match(r"^(" + _CLAUSE_ID + r")(?:[a-c])?(?:\s|$)", rid)
    return m.group(1) if m else None


def carries(did):
    """The row that carries digest id `did`, or None: the row of that id,
    one that lists it in `covers`, its lettered parent (T 8.2.1 for
    T 8.2.1a), or its qualified or lettered children (T 3.2.1 hoop, T
    4.3.1a for T 4.3.1)."""
    if did in BY_ID and did in RULE_IDS:
        return did
    for r in RULES:
        if did in r.covers:
            return r.id
    parent = _re.sub(r"(?<=\d)[a-c]$", "", did)
    if parent != did and parent in RULE_IDS:
        return parent
    kids = [r.id for r in RULES if r.id.startswith(did + " ")
            or _re.fullmatch(_re.escape(did) + r"[a-c]", r.id)]
    return kids[0] if kids else None


def check_against(digest_path, rules_path=None):
    """Refuse a digest id no row carries, and (rules.txt given) a row whose
    clause the rulebook does not state, naming them."""
    missing = [i for i in digest_ids(digest_path) if carries(i) is None]
    if missing:
        raise SystemExit(
            f"fs_rules carries no row for {len(missing)} rule(s) the digest "
            f"lists ({digest_path}): {', '.join(missing)}; add each to "
            "fs_rules.RULES with its kind (a check, doc, test or n/a)")
    if rules_path:
        have = clause_ids(rules_path)
        bad = [r.id for r in RULES if clause_of(r.id) not in have]
        if bad:
            raise SystemExit(f"fs_rules rows whose clause {rules_path} does "
                             f"not state: {', '.join(bad)}")


def row_of(rule_):
    """The rows a project requirement's `rule` counts under: the row of
    that id, COVERS' rows for a whole clause, its lettered parent. An
    empty list is a rule the table does not carry."""
    if rule_ in BY_ID:
        return [rule_]
    if rule_ in COVERS:
        return [k for k in COVERS[rule_] if k in BY_ID]
    parent = _re.sub(r"(?<=\d)[a-c]$", "", rule_)
    return [parent] if parent != rule_ and parent in BY_ID else []


UNCHECKED = "unchecked (studies not run)"
RESULTS = ("pass", "FAIL", "not checked", UNCHECKED)


def report(rid, passed, value=None, note="", by=None):
    """One line of the rules report: the rule, pass/fail, the value that
    decided it. `passed` None means not checked, and `note` says why.
    A stage hands its lines to `publish`, which makes each a requirement
    of its project."""
    r = rule(rid)
    return {"id": rid, "summary": r.summary, "kind": r.kind,
            "module": by or r.module,
            "result": ("not checked" if passed is None
                       else "pass" if passed else "FAIL"),
            "value": value, "limit": r.values, "note": note}


# ---------------------------------------------------------------------------
# the rows as requirements of the stage's project
#
# Each line a stage computes (`report`'s, its `extra_rules`, its
# `extra_checks`) becomes a `reported` requirement of the project the stage
# saves (docs/requirements/README.md#reported): the app keeps the verdict
# against the hash of the documents and variables the line was computed
# from, so an edit in the app afterwards turns it stale rather than leaving
# it `pass` in a file, and the requirements panel shows it beside what the
# app measures, grouped under its clause (`rule`).

def lines(data, stage, restated=()):
    """A stage's lines in `report`'s shape: data["rules"], then its
    `extra_rules` and `extra_checks` (each under a row the table
    carries: build.rules_report refuses one it does not).
    `restated`: rule ids whose data["rules"] line only summarises the
    app's own requirements, which carry the rule themselves (left out:
    the app's rows are the evidence). Refuses a result it does not know,
    naming the ones it does."""
    out = []
    for r in data.get("rules") or []:
        if r["id"] in restated:
            continue
        out.append(dict(r))
    for r in data.get("extra_rules") or []:
        res = r.get("result")
        if res == "fail":
            res = "FAIL"
        out.append({"id": r["id"], "summary": r.get("summary") or "",
                    "kind": None, "module": r.get("module") or stage,
                    "result": res, "value": r.get("value"),
                    "limit": None,
                    "note": r.get("how") or r.get("note") or ""})
    for k, v in (data.get("extra_checks") or {}).items():
        out.append({"id": k, "summary": v.get("how") or "", "kind": None,
                    "module": stage,
                    "result": "pass" if v.get("pass") else "FAIL",
                    "value": {kk: vv for kk, vv in v.items()
                              if kk not in ("rows", "pass", "how")},
                    "limit": None, "note": v.get("how") or ""})
    for r in out:
        if r["result"] not in RESULTS:
            raise ValueError(f"{stage}: rule {r['id']!r} has result "
                             f"{r['result']!r}; a line is one of {RESULTS}")
    return out


def _scalar(v, n=240):
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, (int, float)):
        return v if v == v and abs(v) != float("inf") else str(v)
    if v is None:
        return "-"
    s = v if isinstance(v, str) else __import__("json").dumps(v, default=str)
    return s if len(s) <= n else s[:n - 1] + "\u2026"


def values_of(line):
    """What the script read, as the evidence's `values` (numbers or
    strings): the line's value, flattened one level, and the rule's
    limits."""
    out = {}
    v = line.get("value")
    if isinstance(v, dict):
        for k, x in v.items():
            out[str(k)[:80]] = _scalar(x)
    elif v is not None:
        out["value"] = _scalar(v)
    for k, x in (line.get("limit") or {}).items():
        out["limit " + str(k)] = _scalar(x)
    return out


def as_app(d):
    """The SDK's App over a stage's client (a raw Client is wrapped)."""
    from lobole.sdk import App
    return d if isinstance(d, App) else App(d)


def doc_ids(app, names):
    """Document names -> ids in the open project; refuses a name that is
    not one, naming those that are."""
    have = {p["name"]: p["id"] for p in app.call("list_parts")["parts"]}
    missing = [n for n in names if n not in have]
    if missing:
        raise KeyError(f"no document {missing} in the project; it has "
                       + ", ".join(sorted(have)))
    return [have[n] for n in names]


def resolve_inputs(app, inputs):
    """`inputs` in the app's vocabulary, documents given by name."""
    out = dict(inputs)
    if out.get("documents"):
        out["documents"] = [d if isinstance(d, int) else doc_ids(app, [d])[0]
                            for d in out["documents"]]
    if out.get("studies"):
        out["studies"] = [dict(s, document=s["document"]
                               if isinstance(s["document"], int)
                               else doc_ids(app, [s["document"]])[0])
                          for s in out["studies"]]
    return {k: v for k, v in out.items() if v}


def publish(app, lines_, inputs, stage):
    """State every line as a `reported` requirement of the open project and
    report its verdict, in one `report_evidence` (App.reporting).

    `inputs` is what the lines were computed from, in the app's vocabulary
    ({documents: [names or ids], studies, motion_studies, variables}): a
    dict for every line, or a function of the line. A line `not checked`
    is reported as the error it is (the requirement reads `unresolved`,
    its note saying why); one whose study was not run is stated and left
    `unchecked`. Documentation-only rules (`doc`) are no requirement: the
    rules report lists them from this table. Returns {name: id}."""
    named = {}
    seen = {}
    todo = []
    for ln in lines_:
        if ln.get("kind") == "doc":
            continue
        by = "fs_ev/" + str(ln.get("module") or stage)
        base = f"{ln['id']} by {by[len('fs_ev/'):]}"
        seen[base] = seen.get(base, 0) + 1
        name = base if seen[base] == 1 else f"{base} #{seen[base]}"
        inp = inputs(ln) if callable(inputs) else inputs
        todo.append((name, by, ln, resolve_inputs(app, inp)))
    with app.reporting(by=f"fs_ev/{stage}"):
        for name, by, ln, inp in todo:
            src = (ln.get("summary") or "")[:200]
            det = {"note": ln.get("note") or ""}
            if ln["result"] == "FAIL":
                det["findings"] = [
                    f"{ln['id']}: {ln.get('note') or ln.get('summary') or ''}"
                    f" ({_scalar(ln.get('value'), 160)})"]
            kw = dict(by=by, inputs=inp, rule=ln["id"], source=src,
                      values=values_of(ln) or None, detail=det)
            if ln["result"] == UNCHECKED:
                meas = {"kind": "reported", "by": by, "inputs": inp}
                named[name] = app.require(name, meas, rule=ln["id"],
                                          source=src)
                continue
            if ln["result"] == "not checked":
                kw.pop("values")
                kw.pop("detail")
                row = app.report(name, error="not checked: "
                                 + (ln.get("note") or "no reason given"),
                                 **kw)
            else:
                row = app.report(name, passed=ln["result"] == "pass", **kw)
            named[name] = row["id"]
    return named


def publish_numbers(app, rows, stage):
    """Numbers a stage computed, each a `reported` requirement the APP
    judges against its bound (a script does not report its own pass on
    a number). A row: {name, rule, value, unit, at_least | at_most |
    within, inputs, by?, source?, values?}; a value that is not a number
    is reported as the error it is. Returns {name: id}."""
    named = {}
    bounds = ("at_least", "at_most", "within")
    with app.reporting(by=f"fs_ev/{stage}"):
        for r in rows:
            kw = {k: r[k] for k in bounds if k in r}
            if len(kw) != 1:
                raise ValueError(f"{r['name']}: one of {bounds}, got "
                                 f"{sorted(kw)}")
            kw.update(by=r.get("by") or f"fs_ev/{stage}",
                      inputs=resolve_inputs(app, r["inputs"]),
                      rule=r.get("rule", ""), source=r.get("source", ""),
                      unit=r["unit"])
            v = r.get("value")
            if isinstance(v, (int, float)) and not isinstance(v, bool) \
                    and v == v:
                if r.get("values"):
                    kw["values"] = {k: _scalar(x) for k, x in
                                    r["values"].items()}
                row = app.report(r["name"], value=float(v), **kw)
            else:
                row = app.report(r["name"], error=f"no value ({v!r})", **kw)
            named[r["name"]] = row["id"]
    return named


def requirement_ids(app):
    """The ids of the open project's requirements (what a stage that opens
    another stage's project inherits)."""
    return {r["id"] for r in app.call("list_requirements")["requirements"]}


def record(app, inherited=()):
    """The open project's requirements that carry a rule, as the app
    answers them, for the rules report (build.rules_report): every row
    but the ones the project inherited from the one it was opened from
    (`inherited`, requirement_ids' before the stage stated its own), and
    the app's own `rules` roll-up over the whole project."""
    out = app.call("list_requirements")
    rows = []
    for r in out["requirements"]:
        if not r.get("rule") or r["id"] in inherited:
            continue
        m = r.get("measure") or {}
        det = r.get("detail") if isinstance(r.get("detail"), dict) else {}
        rows.append({k: v for k, v in {
            "id": r["id"], "name": r["name"], "rule": r["rule"],
            "state": r.get("state"), "kind": m.get("kind"),
            "by": m.get("by"), "value": r.get("value"),
            "unit": m.get("unit"), "bound": r.get("bound"),
            "note": r.get("note"),
            "values": det.get("values") if m.get("kind") == "reported"
            else None}.items() if v is not None})
    return {"rows": rows, "rules": out.get("rules") or []}


def section_props(od, wall):
    """Area (mm^2) and second moment (mm^4) of a round tube."""
    import math
    di = od - 2.0 * wall
    return (math.pi / 4.0 * (od ** 2 - di ** 2),
            math.pi / 64.0 * (od ** 4 - di ** 4))


TABLE2_ROW = {"hoop": "T 3.2.1 hoop", "main_hoop": "T 3.2.1 hoop",
              "harness_bar": "T 3.2.1 hoop", "harness": "T 3.2.1 impact",
              "impact": "T 3.2.1 impact", "support": "T 3.2.1 support"}


def table2_row(role):
    return TABLE2_ROW.get(role)


def table2_check(role, od, wall):
    """T 3.2.1 Table 2 for one member role: (passes, area, I)."""
    row = TABLE2_ROW.get(role)
    a, i = section_props(od, wall)
    if row is None:
        return None, a, i      # not primary structure: no row applies
    v = rule(row).values
    return (wall >= v["wall_mm"] and a >= v["area_mm2"]
            and i >= v["i_mm4"]), a, i


if __name__ == "__main__":
    for r in RULES:
        print(f"{r.id:16s} {r.kind:5s} {r.module:15s} {r.summary[:70]}")
