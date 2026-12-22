# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The top-level choices of the Formula Student EV and the numbers every
module derives from (docs/plans/formula-student-ev.md).

Nothing here talks to the app. Each module adds its own derived numbers in
its own file and reads the choices from here; a number written here carries
its source on its line: a rule ID (FS Rules 2027 v1.1), a datasheet, or the
computation it came from.

Coordinates, the CAR frame every part is modelled in and the assembly's:
X runs REARWARD from the front axle (x = 0 at the front wheel centres, the
same sense as generators/chassis), Y across the car (+Y the driver's left,
the car is mirrored about y = 0), Z up from the ground plane (z = 0 is the
road). Millimetres, degrees, kilograms, newtons.
"""
import json
import math
import os
from contextlib import contextmanager

G = 9.80665  # m/s^2

# --- the rulebook's own numbers this file depends on -------------------------
RULES = "FS Rules 2027 v1.1"
WHEELBASE_MIN_MM = 1525.0        # T 2.9.1
TRACK_RATIO_MIN = 0.75           # T 2.9.2
GROUND_CLEARANCE_MIN_MM = 30.0   # T 2.2.1, static, with driver
TILT_DEG = 60.0                  # T 2.9.3 / IN 7.1.3
POWER_MAX_KW = 80.0              # EV 2.2
VOLTAGE_MAX_V = 600.0            # EV 4.1
SECTION_V_MAX = 120.0            # EV 5.3.4, per walled section (new 2027)
SECTION_MJ_MAX = 6.0             # EV 5.3.4
SECTION_KG_MAX = 12.0            # EV 5.3.4

# --- layout -------------------------------------------------------------
# The wheelbase sits a little over the rule's minimum: a short car turns in
# the tight autocross and skidpad, and the margin covers build tolerance.
WHEELBASE_MM = WHEELBASE_MIN_MM + 15.0
# Tracks: wide for roll stiffness and load transfer, inside a 1.40 m-ish
# overall width with the tires. The rear is narrower so the rear tires track
# inside the fronts through the slalom cones.
TRACK_F_MM = 1230.0
TRACK_R_MM = 1190.0

# --- wheel and tire -------------------------------------------------------
# A 10-inch FS slick (16.0 x 7.5-10 class): the bought Hoosier 43075 on
# Keizer shells (TIRE_BOUGHT / RIM_BOUGHT below set the envelope's numbers
# there). The wheel centre's height is the DESIGN's: the suspension's
# hardpoints were searched round 197.2 (the nominal 16 in less 6 mm under a
# quarter of the car). The Hoosier's loaded radius is ~199.75 by an
# estimate from its spring rate at 10 psi; the 2.5 mm is the pushrods'
# ride-height adjustment (their LH/RH rod ends) and the tire's pressure,
# not a new set of hardpoints.
TIRE_LOADED_R_MM = 16.0 * 25.4 / 2 - 6.0  # 197.2, the design wheel centre

# --- driver ----------------------------------------------------------------
DRIVER_KG = 75.0     # the mass the tilt and ground clearance are judged with
#                      (a typical FS driver; the template is the 95th
#                      percentile male of T 4.x, which sets SPACE, not mass)

# --- targets (what "competitive" means here, all measurable by the app) --
TARGET = {
    "car_mass_kg": 205.0,        # without driver: a competitive steel-frame
    #                              4WD EV is 200-230 kg
    "cog_height_mm": 270.0,      # with driver, at static ride height
    "front_weight_pct": (45.0, 49.0),
    "ride_height_mm": 35.0,      # lowest non-tire point, static with driver
    "torsional_stiffness_nm_per_deg": 2500.0,  # frame alone, front axle
    #                              twisted against the rear
    "frame_mass_kg": 30.0,
}

# --- powertrain (sized here, detailed in fs_corner.py) -------------------
TOP_SPEED_KMH = 120.0   # an FS car's endurance tops out near 110-120 km/h
MOTOR_MAX_RPM = 20000.0  # a typical FS hub motor (fs_parts.py confirms it
#                          against the chosen motor's datasheet)


def reduction_ratio():
    """The planetary's ratio that puts the motor's top speed at the car's."""
    wheel_rpm = (TOP_SPEED_KMH / 3.6) / (TIRE_LOADED_R_MM / 1000.0) \
        / (2 * math.pi) * 60.0
    return MOTOR_MAX_RPM / wheel_rpm


# --- accumulator (detailed in fs_accumulator.py) ---------------------------
CELL = {
    "name": "21700 high-power cell (Molicel P45B class)",
    "diameter_mm": 21.55, "length_mm": 70.15, "mass_g": 70.0,
    "capacity_ah": 4.5, "v_max": 4.2, "v_nom": 3.6,
    # datasheet values; fs_parts.py confirms or replaces them
}
SERIES_PER_SECTION = int(SECTION_V_MAX // CELL["v_max"])   # 28 -> 117.6 V
SECTIONS = 5                                               # 140s, 588 V
PARALLEL = 3   # 140s3p: 420 cells, ~6.8 kWh, ~29 kg of cells; set by the
#                endurance energy (~22 km at 80 kW peak, ~5-6 kWh used)


def series():
    return SERIES_PER_SECTION * SECTIONS


def pack_voltage_max():
    return series() * CELL["v_max"]


def section_energy_mj():
    cells = SERIES_PER_SECTION * PARALLEL
    return cells * CELL["capacity_ah"] * CELL["v_nom"] * 3600 / 1e6


def section_cell_kg():
    return SERIES_PER_SECTION * PARALLEL * CELL["mass_g"] / 1000.0


assert WHEELBASE_MM >= WHEELBASE_MIN_MM
assert min(TRACK_F_MM, TRACK_R_MM) / max(TRACK_F_MM, TRACK_R_MM) >= TRACK_RATIO_MIN
assert pack_voltage_max() <= VOLTAGE_MAX_V
assert SERIES_PER_SECTION * CELL["v_max"] <= SECTION_V_MAX
assert section_energy_mj() <= SECTION_MJ_MAX


# --- frame ---------------------------------------------------------------
# The frame's own top-level choices (fs_frame.py designs the node graph from
# these, fs_templates.py places the driver templates). Owned by the frame
# phase; other modules read them, nobody else edits them.

# The lower rails' centreline. Their underside is then FRAME_FLOOR_Z - 12.7 =
# 42.3 mm above the road, 12 mm over the 30 mm of T 2.2.1 for the floor panel
# under them and for heave; the spec's ride-height target (35 mm) is the
# undertray's to meet, below the frame.
FRAME_FLOOR_Z = 55.0
# Percy (T 4.3) sits on a seat shell this thick over the floor tubes' tops: a
# 2 mm composite shell plus 8 mm of foam (a design choice; fs_controls.py
# replaces it with the moulded seat). T 4.6.1 puts the seat no lower than
# the upper face of the lowest SIS member, which this does by construction.
SEAT_SHELL_MM = 10.0
# The seat back, as the angle of Percy's hip-shoulder line from vertical
# (T 5.1.3/4: over 30 deg is "reclined", lap belt 60-80 deg, T 5.4.5).
# 50 deg, the CoG round's choice (README "Centre of mass"): against 35 it
# lowers the driver's own centre of mass 38 mm (Winter's segments on
# Percy, the steering wheel raised with it, below), the helmet 86 mm and
# with it the main hoop (T 4.3.1). It is the one lever that lowers both:
# the main hoop already sits at the helmet line's design clearance, so it
# cannot come down on its own (5 mm to the rule's 50 is 0.1 mm of CoG).
SEAT_BACK_DEG = 50.0
# The rearmost actuation face of the pedals in their FRONTMOST adjustment
# (T 4.3.4), in the side plane: x ahead of the front axle (feet forward,
# which moves the driver's mass forward toward the 45-49 % front target),
# z the ball of the foot on the pedal pad. A design choice the cockpit and
# the hoops are derived from; fs_controls.py builds the pedal box to it.
# Moved forward with the recline by what it moves the shoulders back,
# 490 (sin 45 - sin 35) = 65.4 mm: the shoulders, the helmet and so the main
# hoop and everything behind it stay where they were (the rear bay, the
# accumulator, the rear pickups), and the driver's mass goes forward, not
# back (front share 45-49 %).
# Percy's hip centre is this much further than T 4.3.4's 915 mm from that
# face, so a pedal box built 10 mm long still passes.
HIP_TO_PEDAL_MARGIN_MM = 10.0
# The front bulkhead's bottom member's centreline, so the AIP's bottom edge
# (it is welded out to the tubes' centrelines, T 3.17.3): over the front
# wing's continuous main element in front view, its top 106.3 mm at 5 deg
# (fs_aero), with 18.7 mm to spare, so nothing non-crushable is in front
# view of the AIP (T 3.19.4) and no physical test is asked. The lower
# front rails rise to it from the front hoop's feet (fs_frame), the usual
# FS layout; the standard IA, centred on the AIP, rises with it: its
# required volume's top at 333.5 (T 3.17.2: <= 350). (125 until round 26:
# the wing went up 0.7 mm for its clearance under braking, fs_aero.
# GROUND_MIN, and the AIP with it.)
BULKHEAD_LOW_Z = 126.0
# The pedal box rides on the footwell's floor, which rises with the lower
# front rails: the tray, wide on the rails from 75 mm behind the bulkhead's
# centreline (fs_controls.TRAY_HALF), sits that much higher, and the pedals
# with it; the ball of the foot rises with them (the driver's heel is on
# the same raised floor). fs_controls checks the tray clears the rails.
PEDAL_FLOOR_RISE_MM = 61.0
PEDAL_FACE_Z = 220.0 + PEDAL_FLOOR_RISE_MM
# ...and rearward by what the raised foot takes out of T 4.3.4's reach in
# plan (5 mm), so Percy's hip (fs_templates.percy: on the seat, 100 over its
# shell, the shell on the floor tubes' tops) and everything behind it stay
# where they were.
_HIP_Z = FRAME_FLOOR_Z + 12.7 + SEAT_SHELL_MM + 100.0
_REACH = 915.0 + HIP_TO_PEDAL_MARGIN_MM
PEDAL_FACE_X = -300.0 - 490.0 * (math.sin(math.radians(SEAT_BACK_DEG)) -
                                 math.sin(math.radians(35.0))) + (
    math.sqrt(_REACH ** 2 - (_HIP_Z - 220.0) ** 2)
    - math.sqrt(_REACH ** 2 - (_HIP_Z - PEDAL_FACE_Z) ** 2))
# Pedal face to the front bulkhead's rear face: the pedal pivots, the master
# cylinders and T 3.20.1's 25 mm behind the AIP (a design choice; FS pedal
# boxes are 150-200 mm long ahead of the pad).
PEDAL_TO_BULKHEAD_MM = 175.0
# The head restraint stack between the helmet and the main hoop's front
# surface: T 4.3.4 puts the helmet 25 mm from the restraint, T 5.7.2 asks
# 40 mm of padding, then a 3 mm backing plate and a 15 mm bracket stand-off.
HEAD_RESTRAINT_STACK_MM = 25.0 + 40.0 + 3.0 + 15.0
# The steering wheel (fs_controls.py designs it; these place it so the front
# hoop can be derived): a 260 mm wheel (FS quick-release wheels are
# 250-270 mm) with a 30 mm grip, its plane tilted 20 deg from vertical, its
# centre 520 mm ahead of and 30 mm below Percy's shoulder centre (a bent-arm
# reach; 80 below at the 35 deg seat back, raised with the recline: at 80
# below the rim's lower half came down into the driver stand-in's thighs,
# 28 mm, at 30 it clears them by 13, as it did by 11 at 35 deg), and its
# forward-most surface 150 mm behind the front hoop's rear surface (T 2.8.6
# allows 250; the rest is the column's adjustment).
WHEEL_DIAMETER_MM = 260.0
WHEEL_GRIP_MM = 30.0
WHEEL_TILT_DEG = 20.0
WHEEL_REACH_MM = (520.0, -30.0)
WHEEL_BEHIND_FRONT_HOOP_MM = 150.0
# The front hoop's top surface stands this far over the wheel's top
# (T 2.8.8 asks it be no lower).
FRONT_HOOP_OVER_WHEEL_MM = 20.0
# T 4.3.1 asks 50 mm between the helmet and the main hoop-front hoop line;
# the main hoop is set for 55. A hoop 10 mm lower fails, which is the
# receipt's negative control.
HELMET_LINE_DESIGN_MM = 55.0

# Tube per member ROLE: the T 3.2.1 Table 2 row it is judged on, and the
# lightest round in the app's stock table (src/core/tube/Rules.cpp
# StructuralRounds) that meets that row. Every member STARTS here; the beam
# study's sizing (the app's size_members, stage_car_loads.py --size) steps a member
# up only where a load needs it, and its answer is fs_frame_sizes.json.
#   hoops + shoulder harness bar (wall 2.0, A 173, I 11 320): 25.4 x 2.4
#     (A 173.4, I 11 592) or 30 x 2 (A 175.9, I 17 329), the same mass a
#     metre within 1.4 %; the hoops take 30 x 2 so the 25.4 members land on
#     a LARGER tube (no equal-diameter tangent copes) and for its stiffness.
#     Bend >= 3 x 30 = 90 mm (T 3.8.2): the 101.6 die.
#   impact structures, bulkhead, hoop bracing, harness attachment (1.2,
#     119, 8 509): 25.4 x 1.65 (A 123.1, I 8 722).
#   bulkhead support, MH bracing support (1.2, 91, 6 695): 25.4 x 1.2
#     (A 91.2, I 6 695.05: the row's own reference tube).
#   "structural": in no Table 2 row but carrying a rule's load case (the
#     SES top load's V, the accumulator mounts' floor), so T 3.2.5 must
#     count it: >= 1.2 mm and 6695 mm^4, 25.4 x 1.2.
#   "free": not primary structure and in no rule case (pickup posts,
#     floor crosses and diagonals, the firewall V): the lightest tube its
#     own loads (the car's design cases) allow, from 16 x 1.
TUBE = {
    "hoop": (30.0, 2.0),
    "main_hoop": (30.0, 2.0),
    "mh_post": (25.4, 7.95),     # 1 in 4130 bar drilled 9.5: the post under
    #                              the main hoop's top, inside the TSAL
    #                              (fs_frame._design)
    "mount_cross": (25.4, 3.05),  # 1 x 0.120 in, a 4130 stock size the
    #                              app's tube table does not carry: the floor
    #                              cross under the accumulator's rear bolts
    #                              (EV 5.5.8's 40 g lateral bends it; at 2.6
    #                              it stands at the welded 180 MPa)
    "harness_bar": (25.4, 2.4),
    "impact": (25.4, 1.65),
    "harness": (25.4, 1.65),
    "support": (25.4, 1.2),
    "structural": (25.4, 1.2),
    "free": (16.0, 1.0),
    "floor": (16.0, 1.0),
}
# The rules' steel (T 3.2.4) for the frame's analysis: the SES values, not
# 4130's datasheet (which is stronger), because those are what is judged.
STEEL = {"young_gpa": 200.0, "poisson": 0.29, "density_kg_m3": 7850.0,
         "yield_mpa": 305.0, "yield_welded_mpa": 180.0}

# The accumulator envelope (EV 5), for ACCUMULATOR_PLAN: P50B 140s3p in six
# sections (2 x 24s + 4 x 23s) with forced air at >= 0.10 W/K a cell
# (README "Power and the cells"; the container's inside is the accumulator
# stage's to design, this is the box the frame reserves). The cells stand
# upright in two layers, as before. The air runs FORE AND AFT in lanes
# between the cells' columns: across the car the pitch is 25.0 mm (a 3.45 mm
# lane between 21.55 mm cans, where 22.5 left ~1 mm that carries no air),
# along the lane 22.5 (the holder's 0.95 mm webs: a lane needs no gap that
# way). Sections: two abreast, three along the car, each 8 columns by 5 rows
# by 2 layers (80 places for 72 or 69 cells; the spare places carry the
# busbars' turns), walled (EV 5.5.11) at 5 mm.
#   Across: 16 x 25.0 + 3 walls x 5 = 415 + 2 x 8 clearance = 431.
#   Along: 15 rows x 22.5 + 4 walls x 5 = 357.5 of cells, + 95 at the front
#   for the AIRs, fuse, AMS and connectors (EV 5.4.1), its lid carrying the
#   fans (4 x 92 mm, pushing down through that bay into the lanes), + 25 at
#   the rear for the outlet plenum (louvred to the lid) + 2.5 = 480.
#   Up: unchanged, 2 x (70.15 cell + 8 holders) + 2 x 3 busbars + 3
#   separator + 3.2 bottom (EV 5.5.5, Al) + 2.3 lid + 9.7 = 200.
# Air: ~840 W leaves the cells at 35 kW in endurance (0.10 W/K x 20 K a
# cell, fs_laptime); held to 10 K of rise across the pack that is ~70 L/s,
# within four 92 mm fans' free flow (~160 L/s) against the lanes' drop.
# The lap model takes the air at 30 C everywhere (fs_laptime.T_AIR): the
# last rows run warmer than it says by up to the air's rise, which the
# accumulator stage's thermal design has to bound.
# Against the 22.5 mm box: 60 mm longer, 31 mm wider, the same height.
ACCUMULATOR_SIZE_MM = (480.0, 431.0, 200.0)   # x, y, z
# Its position: behind the main hoop (firewall between, T 4.8), on the rear
# bay's floor, centred across. fs_frame.design() derives it and ASSERTS it
# equals this, so the accumulator phase can read a number while the frame
# stays the one that decides it.
ACCUMULATOR_BOX = {"x": (1198.1, 1678.1), "y": (-215.5, 215.5),
                   "z": (72.7, 272.7)}
# Where the suspension's INBOARD pickups may go, one box per corner (left
# side, y > 0; the right mirrors): the frame routes a node or a tab to any
# point inside (fs_frame.route_pickups). The suspension phase picks the
# points (generators/fs_ev/fs_hardpoints.py).
PICKUP_ENVELOPE = {
    # front: the footwell's side panels run y 185 (bulkhead) -> 240 (front
    # hoop leg); a tab reaches 40 mm past a tube (fs_frame.TAB_REACH)
    "front": {"x": (-200.0, 200.0), "y": (185.0, 250.0), "z": (70.0, 420.0)},
    # rear: the side panels run y 300 -> 240 around the accumulator (its
    # +-200 plus T 3.15.3's 12.5 mm plus a tube's radius)
    "rear": {"x": (1250.0, 1700.0), "y": (235.0, 300.0), "z": (70.0, 400.0)},
}


# --- accumulator ---------------------------------------------------------------
# Owned by the accumulator phase (fs_accumulator.py). The cell's datasheet
# values replace the placeholders of CELL above (which are kept, as other
# modules read them; they agree with the envelope values here):
# Molicel "Cell Specifications of INR-21700-P45B", doc INR21700P45B-01
# ver 0.2 (a public copy: scratch/fs_ev/vendor/molicel_p45b/), sections 2.4
# and 4.
CELL_P45B = {
    "name": "Molicel INR-21700-P45B",
    "diameter_mm": 21.40, "diameter_max_mm": 21.55,   # 2.4.2: 21.40 +- 0.15
    "length_mm": 70.00, "length_max_mm": 70.15,       # 2.4.2: 70.00 +- 0.15
    "mass_max_g": 70.0,                               # 2.4.2: 70.0 (max)
    "capacity_ah": 4.5, "capacity_min_ah": 4.35,      # 4.3: typ / min
    "capacity_20a_min_ah": 4.10,                      # 5.2: >= 4.10 at 20 A
    "v_max": 4.20, "v_nom": 3.6, "v_min": 2.5,        # 4.7, 4.4, 4.8
    "i_cont_a": 45.0,                                 # 4.10: max continuous
    #                                                   discharge; NO pulse
    #                                                   rating (7.2.3: "a
    #                                                   peak higher ... may
    #                                                   reduce the capacity")
    "ir_ac_mohm": 8.0,                                # 4.6: <= 8 mOhm, 1 kHz
    "t_discharge_max_c": 60.0,                        # 4.11.1 environment;
    #                                                   EV 5.8.4's 60 deg C
}
assert abs(CELL["diameter_mm"] - CELL_P45B["diameter_max_mm"]) < 1e-9
assert abs(CELL["length_mm"] - CELL_P45B["length_max_mm"]) < 1e-9


def section_energy_mj_ev512(parallel=None, series=None):
    """EV 5.1.2's cell energy: the MAXIMUM cell voltage times the nominal
    capacity (section_energy_mj above uses the nominal voltage, which is not
    the rule's number)."""
    c = CELL_P45B
    n = (series or SERIES_PER_SECTION) * (parallel or PARALLEL)
    return n * c["v_max"] * c["capacity_ah"] * 3600.0 / 1e6


# Endurance energy, the generator's estimate (no lap simulation in the app):
# 22 km (D 8.x endurance distance) at FS-typical speeds. Per km: aero drag
# 0.5 rho CdA v^2 at the 15 m/s mean (CdA 1.4 m^2 with wings, rho 1.2) =
# 189 N, rolling 0.02 x (205 + 75) kg x g = 55 N, and 12 accelerations a km
# from 11 to 22 m/s (0.5 x 280 x (22^2 - 11^2) = 50.8 kJ each); drive train
# 0.85 each way; half the braking energy regenerated.
ENDURANCE_KM = 22.0


def endurance_kwh():
    m = TARGET["car_mass_kg"] + DRIVER_KG
    f = 0.5 * 1.2 * 1.4 * 15.0 ** 2 + 0.02 * m * G
    kin = 12 * 0.5 * m * (22.0 ** 2 - 11.0 ** 2)
    eta = 0.85
    per_km = (f * 1000.0 + kin) / eta - 0.5 * kin * eta * eta
    return ENDURANCE_KM * per_km / 3.6e6


# Usable fraction of the nominal energy: the 20 A capacity over the typical
# (4.10 / 4.5, the datasheet's 5.2) times a 5 % reserve kept at the end.
USABLE_FRACTION = CELL_P45B["capacity_20a_min_ah"] / CELL_P45B["capacity_ah"] \
    * 0.95


def parallel_derivation():
    """The parallel count from both sides: the endurance energy (the lowest
    P that holds it) and EV 5.3.4's 6 MJ a section (the highest P a 28s
    section may hold); the 80 kW / 500 A of EV 2.2 checked against the
    datasheet's continuous current."""
    c = CELL_P45B
    n_s = SERIES_PER_SECTION * SECTIONS
    need = endurance_kwh()
    rows = []
    for p in range(1, 6):
        e_kwh = n_s * p * c["capacity_ah"] * c["v_nom"] / 1000.0
        rows.append({"p": p, "nominal_kwh": round(e_kwh, 2),
                     "usable_kwh": round(e_kwh * USABLE_FRACTION, 2),
                     "section_mj_ev512": round(section_energy_mj_ev512(p), 3),
                     "section_cell_kg": round(SERIES_PER_SECTION * p
                                              * c["mass_max_g"] / 1000.0, 2),
                     "continuous_a": p * c["i_cont_a"]})
    p_energy = min(r["p"] for r in rows if r["usable_kwh"] >= need)
    p_rule = max(r["p"] for r in rows if r["section_mj_ev512"] <= SECTION_MJ_MAX
                 and r["section_cell_kg"] <= SECTION_KG_MAX)
    v_load = n_s * 3.3     # loaded cell voltage near the end of endurance
    return {
        "endurance_need_kwh": round(need, 2), "usable_fraction":
        round(USABLE_FRACTION, 3), "rows": rows,
        "p_min_for_energy": p_energy, "p_max_for_ev534": p_rule,
        "chosen": p_rule if p_energy <= p_rule else None,
        "current_at_80kw_a": {"v_nominal": round(80000.0 / (n_s * c["v_nom"]),
                                                1),
                              "v_3v3_loaded": round(80000.0 / v_load, 1)},
        "ev_2_2_2_500a": "never reached: 80 kW at the 350 V minimum is 229 A",
        "power_note": "3 x 45 A = 135 A continuous: 68 kW at the 504 V "
        "nominal, 62 kW at 3.3 V a cell. 80 kW needs 53-58 A a cell, 18-29 % "
        "over the datasheet's continuous rating, which states no pulse "
        "rating; the acceleration event (~4 s) is a pulse the datasheet "
        "says may cost capacity. 4p is refused by 6 MJ a 28s section "
        "(7.62 MJ); 80 kW continuous would need 7 sections of 20s4p "
        "(560 cells, +9.3 kg of cells and two more walls). Decided in "
        "README.md#power-and-the-cells: the P50B (CELL_P50B, "
        "ACCUMULATOR_PLAN) and POWER_MAP.",
    }


PARALLEL_DERIVED = parallel_derivation()["chosen"]
assert PARALLEL_DERIVED == PARALLEL, (PARALLEL_DERIVED, PARALLEL)
assert section_energy_mj_ev512() <= SECTION_MJ_MAX


# --- power and the cells (README.md#power-and-the-cells) --------------------
# Owned by the vehicle-performance study (fs_laptime.py, the generator's
# point-mass lap model; receipt scratch/fs_ev/laptime.json).
#
# EV 5.8.10 makes the AMS open the shutdown circuit when a cell's current
# passes the datasheet's for 500 ms. The P45B's sheet gives 45 A discharge
# and 9 A charge with no pulse rating, so the as-built 140s3p may draw
# 135 A (64 kW at full charge, 52 kW at 20 %) and take 27 A of regen
# (14 kW): 80 kW (56 A a cell) is not available to it at all. The P50B is
# the same can (21.55 x 70.15, 71 g max) with 60 A discharge and 25 A
# charge: the same 420 cells make 80 kW legal and 40 kW of regen. In the
# lap model it gains 31 points over the five dynamic events for 1.4 kg;
# 4p packs (P45B or P50B) gain the same or 1 more for 13 kg and a third
# more cells, and stay the fallback if the container's cooling misses its
# 0.10 W/K a cell. The accumulator stage builds this plan (fs_accumulator,
# fs_acc_thermal); CELL / SECTIONS / PARALLEL above are the first round's
# P45B pack, kept for the derivation that led here.
# Molicel "Product data sheet, model INR-21700-P50B", version 1.1
# (scratch/fs_ev/vendor/molicel_p50b/, a copy hosted at fsaeonline.com).
CELL_P50B = {
    "name": "Molicel INR-21700-P50B",
    "diameter_max_mm": 21.55, "length_max_mm": 70.15, "mass_max_g": 71.0,
    "capacity_ah": 5.0, "capacity_min_ah": 4.85,
    "v_max": 4.2, "v_nom": 3.6, "v_min": 2.5,
    "i_cont_a": 60.0,            # continuous discharge (80 C cut-off)
    "i_charge_max_a": 25.0,      # maximum charge (70 C cut-off)
    "ir_ac_mohm": 6.5,           # typical, 30 % SOC
    "ir_dc_mohm": 12.8,          # typical, 50 % SOC
    "t_discharge_max_c": 60.0,   # ambient; EV 5.8.4's 60 C is the AMS limit
}
# 21 Wh a cell by EV 5.1.2 caps a 3p section at 26s (6 MJ, EV 5.3.4), so
# 140s is six sections, not five of 28s. Each section is 23 or 24 groups of
# three, 5.2-5.4 MJ and 4.9-5.1 kg of cells; 7.56 kWh nominal in all.
ACCUMULATOR_PLAN = {"cell": "P50B", "series": 140, "parallel": 3,
                    "sections": (24, 24, 23, 23, 23, 23),
                    # forced air through the container: the lap model's
                    # endurance needs >= 0.10 W/K from each cell to the air
                    # (fs_laptime.HA_FORCED); the 22.5 mm pitch leaves ~1 mm
                    # between cans, so the pitch goes to ~25 mm (or the heat
                    # leaves through the cell ends)
                    "cooling_w_per_k_cell": 0.10}


def plan_section_mj(n_series):
    c = CELL_P50B
    return n_series * ACCUMULATOR_PLAN["parallel"] * c["v_max"] \
        * c["capacity_ah"] * 3600.0 / 1e6


assert sum(ACCUMULATOR_PLAN["sections"]) == ACCUMULATOR_PLAN["series"]
assert ACCUMULATOR_PLAN["series"] * CELL_P50B["v_max"] <= VOLTAGE_MAX_V
for _n in ACCUMULATOR_PLAN["sections"]:
    assert _n * CELL_P50B["v_max"] <= SECTION_V_MAX
    assert plan_section_mj(_n) <= SECTION_MJ_MAX
    assert _n * ACCUMULATOR_PLAN["parallel"] * CELL_P50B["mass_max_g"] \
        / 1000.0 <= SECTION_KG_MAX
del _n

# The power map the inverters hold at the TSAC outlet (EV 2.2.1 is the
# ceiling; the AMS's current limit, less 5 % for the sensor, is the other).
#
# The map's peak stands POWER_MARGIN under EV 2.2.1's 80 kW, because the
# rule is judged on the officials' logger (EV 4.6: an Isabellenhuette
# IVT-500 in the DC- lead, FSG data logger datasheet v0.6) after a 500 ms
# moving average (D 10.4.1), and a violation loses the run (D 10.4.2).
# The car limits power on its own sensor, the TSAC's IVT-S-300 (EV 5.8.3,
# fs_accumulator): the two can disagree by both sensors' errors at once,
# and the limiter's 500 ms average can stand over its setpoint while it
# settles. Each, worst case and added (a disqualified run costs more than
# 0.6 kW):
#   - the IVT-S's power, either sensor: current 0.4 % of reading total
#     (Isabellenhuette's IVT-S datasheet), voltage 0.5 % (its series'
#     figure as Rhopoint lists it; not on the datasheet the current is):
#     0.9 % each, 1.8 % apart;
#   - the limiter's 500 ms average over its setpoint: 1 % (a DESIGN
#     LIMIT on the inverters' power loop, to measure on the first test
#     day from the car's own logged 500 ms average);
# 2.8 % of 80 kW is 2.24 kW: the map's peak 77.5 kW. The rest is the
# car's own and goes the right way: the TSAC's sensor reads the pack's
# side of the fuse, the AIRs and the connectors, whose drop the logger at
# the outlet does not see, so the car over-reads its power slightly.
POWER_MARGIN = {"sensor_each_pct": 0.4 + 0.5, "controller_pct": 1.0}
POWER_MAP_PEAK_KW = 77.5
assert POWER_MAP_PEAK_KW <= POWER_MAX_KW * (
    1.0 - (2 * POWER_MARGIN["sensor_each_pct"]
           + POWER_MARGIN["controller_pct"]) / 100.0)
# Endurance at 35 kW with regen-first braking (the motors take the braking
# up to the charge current, the driver brakes earlier, ~0.7 g): the lap
# model's mean cell reaches 50 C from a 30 C start with the forced-air
# cooling (52 C is its design limit, 8 K under the AMS's 60 C for the
# hottest cell); 40 kW scores 4 points more and lands on the limit. The
# derate makes a hot pack slow the car rather than open the SDC.
POWER_MAP = {
    "acceleration_kw": POWER_MAP_PEAK_KW, "skidpad_kw": POWER_MAP_PEAK_KW,
    "autocross_kw": POWER_MAP_PEAK_KW,
    "endurance_kw": 35.0,
    "ams_discharge_a": 3 * CELL_P50B["i_cont_a"] * 0.95,       # 171 A
    "ams_charge_a": 3 * CELL_P50B["i_charge_max_a"] * 0.95,    # 71 A
    "derate_start_c": 50.0, "derate_zero_c": 58.0,
}
assert max(POWER_MAP[k] for k in POWER_MAP if k.endswith("_kw")) \
    <= POWER_MAX_KW


def ev_2_2():
    """EV 2.2.1 and EV 2.2.2 at the TSAC's outlet from the power map the
    inverters hold (POWER_MAP) and the pack (ACCUMULATOR_PLAN, CELL_P50B):
    the map's highest power against 80 kW; the pack's peak current, the
    larger of what the map's power draws at the pack's lowest voltage
    (every cell at the datasheet's 2.5 V) and the AMS's discharge limit
    (the current the AMS opens the SDC above), against 500 A."""
    c, n_s = CELL_P50B, ACCUMULATOR_PLAN["series"]
    peak_kw = max(v for k, v in POWER_MAP.items() if k.endswith("_kw"))
    v_min = n_s * c["v_min"]
    i_at_peak = peak_kw * 1000.0 / v_min
    i_ams = POWER_MAP["ams_discharge_a"]
    return {
        "power": {"peak_kw": peak_kw, "limit_kw": POWER_MAX_KW,
                  "by_event_kw": {k: v for k, v in POWER_MAP.items()
                                  if k.endswith("_kw")},
                  "margin_kw": round(POWER_MAX_KW - peak_kw, 2),
                  "margin_pct": POWER_MARGIN,
                  "pass": peak_kw <= POWER_MAX_KW,
                  "how": "the power map's highest event (the inverters' "
                  "DC power limit at the TSAC's outlet) under 80 kW by "
                  "both power sensors' errors at once (the car's IVT-S "
                  "and the officials' logger, 0.9 % each) and the "
                  "limiter's 500 ms average over its setpoint (1 %, a "
                  "design limit to measure): the logger judges its 500 ms "
                  "average (D 10.4)"},
        "current": {"peak_a": round(max(i_at_peak, i_ams), 1),
                    "at_peak_power_v_min_a": round(i_at_peak, 1),
                    "v_min": round(v_min, 1), "ams_limit_a": i_ams,
                    "limit_a": 500.0,
                    "pass": max(i_at_peak, i_ams) <= 500.0,
                    "how": f"the larger of {peak_kw:.0f} kW at {n_s} x "
                    f"{c['v_min']} V (a bound: the map's current limit "
                    "holds the draw under it) and the map's current limit "
                    "(the AMS's 3 x 60 A less 5 %)"}}


# --- wheels and tires: bought (scratch/fs_ev/wheels.md) ---------------------
# The car's wheel (the corner stage models it: corner_wheel.py); the
# envelope numbers every stage reads are set from these below.
#
# Tire: Hoosier 43075, 16.0 x 7.5-10, FSAE slick, R20 (LC0 for cold
# events). Hoosier 2026 Spec Tire Catalog, FSAE table (scratch/fs_ev/
# vendor/hoosier/): OD 16.2 in / 411 mm, tread 7.3 in / 185 mm, section
# width 8.4 in / 213 mm ON ITS 8 in MEASURING RIM, recommended rim 6-8 in,
# 8 lb. The common tire of the FS hub-motor cars (FSG 2026 team pages,
# vendor/teams/).
TIRE_BOUGHT = {
    "name": "Hoosier 43075 16.0x7.5-10 R20",
    "od_mm": 411.5,                 # 16.2 in
    "section_width_mm": 213.4,      # 8.4 in on an 8 in rim
    # on the 7.5 in rim below: ~0.1 in narrower per 0.5 in of rim (the
    # usual bias-ply rule; ESTIMATE)
    "section_width_on_rim_mm": 211.0,
    "tread_width_mm": 185.4,        # 7.3 in
    "rim_width_range_in": (6.0, 8.0),
    "mass_kg": 3.63,                # 8 lb
    # Loaded radius: ESTIMATE. Hoosier's published spring rate for this
    # tire on an 8 in rim is 652-748 lb/in at 10 psi over 200-400 lb
    # (archived contingency page, vendor/hoosier/): ~114 N/mm, so ~6 mm
    # under the ~700 N static corner load.
    "loaded_radius_mm": 411.5 / 2 - 6.0,     # 199.75
    "pressure_psi": 10.0,
}
# Rim: Keizer 10 in 12-bolt spun-aluminium shells (3003, 3.2 mm wall) with
# a centre the team machines to its hub. Keizer drawings KA-08-08-9 and
# KA-08-07-8 (vendor/keizer/, STEP in the CAD zips): outer half 10x1.25
# (1.25 in from its mating face to the bead flange's inner face, 1.128 lb),
# inner "brake clearance" half 10x6 (6.000 in, 2.888 lb), bead diameter
# 9.975 in, brake clearance (the inner half's barrel ID) 9.625 in, flange
# OD 10.933 in, 12 x 0.281 in holes on a 6.750 in PCD, the flanges' bore
# 6.255 in. The halves mate face to face at the STEP's z = 0; our centre's
# 0.25 in clamp ring goes between them, which makes the rim 7.5 in between
# the bead flanges (inside the tire's 6-8 in).
RIM_BOUGHT = {
    "name": "Keizer 10in 12-bolt shells, outer 10x1.25 + inner 10x6 bc",
    "bead_diameter_mm": 253.4,            # 9.975 in
    "width_mm": 190.5,                    # 1.25 + 6.0 + 0.25 in
    "brake_clearance_d_mm": 244.5,        # 9.625 in, the inner half
    "flange_od_mm": 277.7,                # 10.933 in
    "flange_bore_d_mm": 158.9,            # 6.255 in: the halves' mounting
    #                                       flanges reach down to r 79.4
    "bolt_pcd_mm": 171.45, "bolts": 12, "bolt_hole_mm": 7.14,
    "shell_t_mm": 3.2,
    "outer_half_in": 1.25, "inner_half_in": 6.0, "centre_ring_mm": 6.35,
    # u = mm outboard of the rim's centre plane (the wheel-centre plane):
    # the joint (outer half's mating face, centre ring, inner half's)
    "joint_u_mm": (95.25 - 31.75 - 6.35, 95.25 - 31.75),     # 57.15..63.5
    "outer_half_kg": 0.512, "inner_half_kg": 1.310,
    "centre_kg_est": 0.60,    # ESTIMATE: our 7075 centre (Keizer's CL-10
    #                           blank is 0.72 kg in 6061)
    "fasteners_kg_est": 0.10,
}
RIM_BOUGHT["mass_kg"] = round(RIM_BOUGHT["outer_half_kg"]
                              + RIM_BOUGHT["inner_half_kg"]
                              + RIM_BOUGHT["centre_kg_est"]
                              + RIM_BOUGHT["fasteners_kg_est"], 2)   # 2.52
# T 2.6.4: non-rotating parts 5 mm from the rim. Inside the inner half that
# is r <= 122.25 - 5 = 117.2 (was 112 on the generic envelope); at the
# joint, the flanges come down to r 79.4, so nothing non-rotating may be
# within 5 mm of u 57 at r > 74 -- the disc and caliper sit inboard of it.
# The envelope every stage reads (the frame's tire keep-outs, the aero box,
# the undertray's edge): the bought tire's and rim's
TIRE_OD_MM = TIRE_BOUGHT["od_mm"]                        # 411.5
TIRE_WIDTH_MM = TIRE_BOUGHT["section_width_on_rim_mm"]   # 211
RIM_DIAMETER_MM = RIM_BOUGHT["bead_diameter_mm"]         # 253.4
RIM_WIDTH_MM = RIM_BOUGHT["width_mm"]                    # 190.5
RIM_NONROT_R_MAX_MM = RIM_BOUGHT["brake_clearance_d_mm"] / 2 - 5.0
RIM_NONROT_U_MAX_MM = RIM_BOUGHT["joint_u_mm"][0] - 5.0      # 52.2
assert TIRE_BOUGHT["rim_width_range_in"][0] * 25.4 <= RIM_BOUGHT["width_mm"] \
    <= TIRE_BOUGHT["rim_width_range_in"][1] * 25.4


def out_dir():
    """Active stage output directory, honouring lobole.stages and LOBOLE_SCRATCH."""
    try:
        from lobole import stages
        st = stages.current()
        if st is not None:
            return str(st.out)
    except ImportError:
        pass
    base = os.environ.get("LOBOLE_SCRATCH")
    if base:
        return os.path.join(os.path.abspath(base), "fs_ev")
    return os.path.abspath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "..", "scratch",
        "fs_ev"))


def vendor_dir():
    """Vendor data directory, falling back to repo scratch/fs_ev/vendor."""
    cand = os.path.join(out_dir(), "vendor")
    if os.path.isdir(cand):
        return cand
    return os.path.abspath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "..", "scratch",
        "fs_ev", "vendor"))


def code_memo(name, fn):
    """fn() once for every stage of the pipeline: lobole.stages'
    code_memo, reused while every file its code read is unchanged (fn: a
    module-level function of no arguments that asks no app). Outside a
    pipeline, just fn()."""
    try:
        from lobole import stages
        st = stages.current()
    except ImportError:
        st = None
    if st is None:
        return fn()
    return st.code_memo(name, fn)


def load_json(path):
    """`json.load` of a data file (fs_hardpoints.json and the like). In
    build.py's pipeline a stage is keyed on the values it reads of it, not
    on the whole file (lobole.stages.load_json), so an edit to a hardpoint
    no code of the frame reads leaves the frame fresh. Outside, json.load."""
    try:
        from lobole import stages
    except ImportError:
        with open(path) as fh:
            return json.load(fh)
    return stages.load_json(path)


def read_stage_data(name):
    """Load `name`.json's stage payload (unwrapping lobole.stage-receipt/1 `data`)."""
    p = os.path.join(out_dir(), f"{name}.json")
    if not os.path.exists(p):
        return None
    with open(p, encoding="utf-8") as fh:
        rec = json.load(fh)
    if isinstance(rec, dict) and rec.get("schema") == "lobole.stage-receipt/1":
        return rec.get("data") or {}
    return rec


def saved_project(stage):
    """The project stage `stage` saved: the pipeline's path for it, or
    `<stage>.lob` in the output directory outside one."""
    try:
        from lobole import stages
        st = stages.current()
    except ImportError:
        st = None
    if st is not None:
        return st.saved(stage)
    return os.path.join(out_dir(), f"{stage}.lob")


def save_built(d, path, deadline_s=3600.0):
    """save_project once no heavy feature builds off the frame (a part
    saved while one builds holds no baked geometry for it, and whatever
    opens or imports it next builds it again); refused past the
    deadline rather than saved unbaked."""
    import time
    t0 = time.monotonic()
    while True:
        jobs = [j["label"] for j in d.call("background_jobs")["jobs"]
                if j["kind"] == "feature"]
        if not jobs:
            break
        if time.monotonic() - t0 > deadline_s:
            raise SystemExit(f"{path}: still building after {deadline_s:g}"
                             f" s ({', '.join(jobs)}); not saved unbaked")
        time.sleep(0.5)
    return d.call("save_project", path=str(path))


@contextmanager
def probe_muted(d):
    """Temporarily mute the stage RPC observer for intentional probe/retry calls."""
    from lobole.client import pop_observer, push_observer
    noop = lambda *_a: None
    old = getattr(d, "observer", None)
    d.observer = noop
    push_observer(noop)
    try:
        yield
    finally:
        pop_observer(noop)
        d.observer = old


def plain_json(obj):
    """Convert numpy scalars/arrays, sets, tuples, and Paths into plain JSON."""
    if obj is None or type(obj) in (bool, int, float, str):
        return obj
    if isinstance(obj, dict):
        return {str(k): plain_json(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [plain_json(v) for v in obj]
    if hasattr(obj, "tolist"):
        return plain_json(obj.tolist())
    if hasattr(obj, "item"):
        return obj.item()
    return str(obj)


# --- what a body weighs where its material is not it -------------------------
# Every correction to a modelled mass is a mass override in the document
# (docs/inspect/README.md#mass-overrides), set where the part is built, so
# the app's mass, centre and inertia are the car's and the receipt reads
# them back instead of correcting them.
def _override(d, part, body, **kw):
    d.call("set_active_part", part=part)
    r = d.call("set_mass_override", body=body, **kw)
    if not isinstance(r, dict) or r.get("error"):
        raise SystemExit(f"{part} body {body} mass override: {r}")


def part_bodies(d, part):
    """The part's weighed body rows (mass_properties)."""
    return d.call("mass_properties", part=part)["bodies"]


def set_part_density(d, part, kg_m3, pick=None):
    """Every body of `part` (or those `pick(row)` keeps) weighs `kg_m3`:
    its stuff's density, a layup's mass per area over its thickness."""
    n = 0
    for b in part_bodies(d, part):
        if pick is None or pick(b):
            _override(d, part, b["body"], density_kg_m3=float(kg_m3))
            n += 1
    return n


def share_part_mass(d, part, mass_g, by="volume"):
    """`part` weighs `mass_g` in all: each body its share by volume, or
    (`by="mass"`) by what it weighs now, which keeps a part's bodies'
    proportions when they are of different stuff."""
    rows = part_bodies(d, part)
    key = "volume_mm3" if by == "volume" else "mass_g"
    w = [b.get(key) or 0.0 for b in rows]
    if sum(w) <= 0:
        raise SystemExit(f"{part}: nothing to share {mass_g} g over")
    for b, wi in zip(rows, w):
        if wi > 0:
            _override(d, part, b["body"], mass_g=mass_g * wi / sum(w))
    return len(rows)


def weigh_part(d, part, mass_g=None, basis=None, note=None):
    """What the whole of `part` weighs (set_part_mass,
    docs/inspect/README.md#a-parts-mass), shared among its bodies by volume
    at every reading: `mass_g`, or with none the catalogue mass its bought
    source gives (`from_source`, read at every reading, so the mass and the
    purchase order cannot drift apart). A body's own mass override from
    where the part was drawn is cleared first: it would keep its own mass
    and stay out of the sharing."""
    for b in part_bodies(d, part):
        if b.get("mass_source") == "mass_override":
            _override(d, part, b["body"])
    kw = {"mass_g": float(mass_g)} if mass_g is not None else \
        {"from_source": True}
    if basis:
        kw["basis"] = basis
    if note:
        kw["note"] = note
    r = d.call("set_part_mass", part=part, **kw)
    if not isinstance(r, dict) or r.get("error"):
        raise SystemExit(f"{part} part mass: {r}")
    return r


# --- the screws' property classes (T 10.1.2) ------------------------------
# Every metric screw is bought with its class, which is part of its
# designation (ISO 4017 M8x30 - 8.8) and so of its BOM row; the head is
# stamped with it (T 10.1.2: "the strength classification ... must be
# identifiable"). Hex and socket head screws 8.8, zinc plated (ISO 898-1:
# the class T 10.1.2 asks, the stock class of ISO 4017 and of a zinc
# plated ISO 4762, which is not hydrogen-embrittled as an electroplated
# 12.9 can be); ISO 7380 button heads 10.9, the class they are stocked in
# (none is critical: T 10.1.3 does not admit them). An inch screw (ASME
# B18.3) carries no ISO class: its standard makes it alloy steel to ASTM
# A574, 1170 MPa ultimate (fs_critical reads it so).
# ISO 10642 countersunk socket screws 10.9, the class they are stocked in
# (the front rocker's pushrod screw: fs_critical.EQUIVALENT).
SCREW_CLASS = {"iso4017": "8.8", "iso4014": "8.8", "iso4762": "8.8",
               "iso7380": "10.9", "iso10642": "10.9"}


def screw_class(std):
    """The property class a screw of standard `std` is bought in, or None
    (a nut, a washer, an inch screw: the app takes no class on those)."""
    return SCREW_CLASS.get(std)


def with_class(params, std_key="standard"):
    """`params` of an add_fastener / fit_fastener call with the screw's
    property class added (screw_class)."""
    c = screw_class(params.get(std_key))
    return dict(params, property_class=c) if c else params
