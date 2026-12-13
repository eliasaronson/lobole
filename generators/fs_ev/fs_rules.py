# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The rulebook (FS Rules 2027 v1.1) as data: every rule a model can check.

Each rule is an ID, a one-line summary, its values with their units, HOW it
is checked and WHICH module checks it. A module reports against these ids
(`report(id, passed, value, note)`), so the rules report in build.py is one
table: every rule here, pass, fail, or not checked and why.

Check kinds:
  geo   a geometric measurement on the model (distance, angle, height)
  koz   a keep-out body or template and a clearance / contact requirement
  fem   a load case (an app study, or the generator's beam model, said which)
  mass  a mass property
  calc  a computation from the parts' datasheet values (a rating, a time)
  doc   documentation only (SES, IAD): listed, not checkable in CAD

Values come from scratch/fs_ev/rules/digest.md, checked against rules.txt;
figure-only numbers (Fig. 11, 13) were read from the rendered pages.
"""
from collections import namedtuple

Rule = namedtuple("Rule", "id summary values kind module")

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
    # the frame's own design cases: no rule asks them, a row each so a
    # frame that stops holding its suspension's loads shows in the report
    # (stage_frame; fs_frame_beam.car_cases, judged at 4130's yield over
    # DESIGN_FOS, stress and Euler buckling)
    Rule("Frame design braking 1.5 g", "the frame under the car's braking "
         "at 1.5 g (every corner's tire forces through its links, the sprung "
         "car's inertia): FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "fs_frame_beam"),
    Rule("Frame design cornering 1.6 g", "the frame under the car's "
         "cornering at 1.6 g: FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "fs_frame_beam"),
    Rule("Frame design bump 3 g", "the frame under a 3 g bump on all four "
         "wheels: FoS >= 1.5 on 4130's 435 MPa, buckling >= 1.5",
         {"fos": 1.5, "yield_mpa": 435.0}, "fem", "fs_frame_beam"),
    Rule("SES MH", "the SES main hoop case (6 kN lateral, 5 kN fore-aft, 9 kN "
         "down at the top) on the whole frame: no yield at the welds, top "
         "deflection <= 25 mm (a design requirement here; the load is the "
         "SES's, not the rules text's)", {"n": (5000.0, 6000.0, -9000.0),
                                         "allowable_mpa": 180.0,
                                         "max_mm": 25.0}, "fem",
         "fs_frame_beam"),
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
         "to the TS's electrical rules", {}, "doc", "fs_equipment"),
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
         "(the TSAC's fan openings)", {"probe_mm": 6.0}, "geo", "fs_cov2"),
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
    Rule("T 11.10.1", "status lights (the brake light) >= 15 cm2 lit",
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
         "7040 to 80 C, ISO 7042 over)", {}, "geo", "stage_car"),
    Rule("T 10.2.4", "two full threads past every lock nut",
         {"threads": 2}, "geo", "stage_car"),
    # --- documentation only ----------------------------------------------
    Rule("T 3.10.5", "front hoop equivalency to 180 kN (6 x 30 kN); a welded "
         "steel hoop meets it by the SES baseline", {"n": 180000.0}, "doc",
         "fs_frame"),
    Rule("SES", "hoop, SIS and bulkhead load cases live in the SES "
         "spreadsheet, not the rules text", {}, "doc", "fs_frame_beam"),
]

BY_ID = {r.id: r for r in RULES}
assert len(BY_ID) == len(RULES), "a rule id appears twice"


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
    `extra_rules` and `extra_checks` (rules the table does not carry).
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
