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
import math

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
# A 10-inch FS slick (16.0 x 7.5-10 class, the common size on competitive
# cars). Unloaded diameter is the tire's nominal 16.0 in; the loaded radius
# under a quarter of the car is about 6 mm less (tire datasheets give
# 196-200 mm for this class; confirmed or replaced by fs_parts.py).
TIRE_OD_MM = 16.0 * 25.4                  # 406.4, nominal
TIRE_WIDTH_MM = 7.5 * 25.4                # 190.5 section width, nominal
TIRE_LOADED_R_MM = TIRE_OD_MM / 2 - 6.0   # ~197
RIM_DIAMETER_MM = 10.0 * 25.4             # bead seat, 254
RIM_WIDTH_MM = 7.0 * 25.4                 # 177.8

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
