# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Lap time, energy and cell heating of the FS EV: a point-mass
quasi-steady-state (QSS) model, the generator's own (the app has no vehicle
dynamics). It answers one question: what the accumulator's cells allow the
car to do, and which accumulator and power map to build
(README.md#power-and-the-cells).

Run:  tools/nix-run "python3 generators/fs_ev/fs_laptime.py"
Writes scratch/fs_ev/laptime.json. No app instance.

The model, and every assumption in it (each is a constant below with its
source or the word ASSUMPTION):
- the car is a point mass on a path given as curvature against distance;
  the speed is the lower of the lateral limit (grip with downforce) and a
  forward pass (drive: traction per axle with load transfer, motor torque,
  pack power and pack CURRENT) and a backward pass (braking on four tires);
  grip is a friction ellipse (circle) with one mu;
- the pack is an open-circuit voltage against state of charge with a series
  resistance: a cell's DC resistance times series over parallel, plus the
  busbars, fuses, AIRs and connectors; the TSAC's outlet power and current
  are what EV 2.2.1 and the AMS limit (EV 5.8.10);
- each cell is one lumped thermal mass heated by I^2 R, cooled (or not) by a
  conductance to the air in the container.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fs_spec as S  # noqa: E402
import fs_corner as C  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
OUT = S.out_dir()
G = S.G
RHO = 1.20            # air, kg/m^3 (25 deg C)

# --- the car ----------------------------------------------------------------
# Mass: the car's mass as the app weighs it (car_mass: the modelled parts
# and the mass items for what is not modelled), plus the 75 kg driver.
# That car carries pack C as built (the P50B 140s3p in six sections,
# fs_accumulator): each pack's d_mass_kg below is its difference
# from pack C, so C adds nothing (until round 4 C added its 1.4 kg over the
# first round's pack A a second time).


def _car():
    """The car's measured mass and CoG: car_mass's receipt (the car's
    sub-stage that weighs it, so the dynamics after it read this run's
    car), else car.json."""
    try:
        return (S.read_stage_data("car_mass")
                or S.read_stage_data("car") or {})
    except (OSError, ValueError):
        return {}


def external_inputs():
    """What the model reads besides its own code, by value: the car's mass,
    CoG height and front share (car_mass's receipt, else car.json's), the
    aero stage's hand estimate, the CFD's summary, fs_dynamics' lat_grip
    and its LLTD scale (dynamics.json) and the scoring assumptions
    (laptime.json). A memo of anything this model computes is keyed on
    these as well as on its code (stage_accumulator.thermal_receipt): a
    car that weighs more runs its cells hotter."""
    def dig(d, *ks):
        for k in ks:
            if not isinstance(d, dict) or k not in d:
                return None
            d = d[k]
        return d

    def out_json(name):
        try:
            with open(os.path.join(S.out_dir(), name)) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}
    car = _car()
    try:
        aero = S.read_stage_data("aero") or {}
    except (OSError, ValueError):
        aero = {}
    dyn = out_json("dynamics.json")
    return {
        "car": {"mass_kg": dig(car, "mass", "without_driver", "mass_kg"),
                "cog_mm": dig(car, "mass", "with_driver", "cog_mm"),
                "front_pct": dig(car, "splits", "front_pct")},
        "aero_forces": dig(aero, "aero_forces", "rows"),
        "cfd": aero_cfd(),
        "lat_grip": dyn.get("lat_grip"),
        "lat_grip_lltd_scale": dyn.get("lat_grip_lltd_scale"),
        "scoring_assumptions": out_json("laptime.json").get(
            "scoring_assumptions"),
    }


def car_mass_kg():
    try:
        return _car()["mass"]["without_driver"]["mass_kg"]
    except KeyError:
        return S.TARGET["car_mass_kg"]


CFD_JSON = os.path.join(HERE, "cfd", "aero_cfd.json")


def aero_cfd():
    """The CFD's summary (cfd/aero_cfd.json: OpenFOAM on the car as built
    and its diffuser variants, cfd/README.md), or None."""
    try:
        with open(CFD_JSON) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def aero_hand():
    """ClA (m^2) and the front share from the aero stage's HAND ESTIMATE
    (aero.json aero_forces: wings only, 2D section CL 1.8 on the planform,
    no floor; the stage says it can be wrong by a factor of two either
    way), the cross-check of the CFD's."""
    try:
        rows = S.read_stage_data("aero")["aero_forces"]["rows"]
        fw = sum(r["downforce_n"] for r in rows
                 if r["wing"].startswith("Front") and r["speed_m_s"] == 25.0)
        rw = sum(r["downforce_n"] for r in rows
                 if r["wing"].startswith("Rear") and r["speed_m_s"] == 25.0)
        return (fw + rw) / (0.5 * RHO * 25.0 ** 2), fw / (fw + rw)
    except (OSError, TypeError, KeyError, ValueError, ZeroDivisionError):
        return 2.4, 0.41


def aero_cla():
    """(ClA, CdA, front share, source): the CFD's for the car as built
    (the whole car: wings, floor, diffuser, body, wheels, driver) when
    cfd/aero_cfd.json is there; else the wings' hand estimate with the
    drag ASSUMED from a lift-to-drag ratio of 2.2 (an FS car with full
    wings, wheels and driver in the open is about 2-2.5)."""
    c = aero_cfd()
    if c:
        b = c["configs"][c["built"]]
        return b["cla_m2"], b["cda_m2"], b["front_pct"] / 100.0, "cfd"
    cla, front = aero_hand()
    return cla, cla / 2.2, front, "hand estimate"


CLA, CDA, AERO_FRONT, AERO_SOURCE = aero_cla()
CRR = 0.015           # ASSUMPTION: rolling resistance of a warm slick
MU = 1.60             # ASSUMPTION: a warm Hoosier-class slick, peak; FS TTC
#                       data put it at 1.5-1.7 at FS loads (sensitivity below)
# MU is the tire's at its static corner load; the four tires' lateral
# capacity after the load transfer, over the point mass's MU x load, is
# fs_dynamics' lat_grip by speed (scratch/fs_ev/dynamics.json, from the
# springs, bars and roll centres as built), which scales MU in the lateral
# limit and the friction ellipse; 1.0 where the file is missing.


def _lat_grip_table():
    try:
        with open(os.path.join(S.out_dir(), "dynamics.json")) as f:
            d = json.load(f)
        return sorted((float(k), float(v)) for k, v in d["lat_grip"].items())
    except (OSError, ValueError, KeyError):
        return None


LAT_GRIP = _lat_grip_table()
USE_LAT_GRIP = LAT_GRIP is not None
LAT_GRIP_SCALE = 1.0      # the sensitivity's distribution +-2 % moves it


def lat_grip(v):
    """The lateral capacity over the point mass's at speed v (m/s)."""
    if not USE_LAT_GRIP or not LAT_GRIP:
        return 1.0
    t = LAT_GRIP
    if v <= t[0][0]:
        f = t[0][1]
    elif v >= t[-1][0]:
        f = t[-1][1]
    else:
        for (v0, f0), (v1, f1) in zip(t, t[1:]):
            if v0 <= v <= v1:
                f = f0 + (f1 - f0) * (v - v0) / (v1 - v0)
                break
    return f * LAT_GRIP_SCALE


MU_ENDURANCE = 0.92   # ASSUMPTION: endurance runs at this share of the grip
#                       limit (driver margin over 22 km, tire wear, traffic)
def _cog_front():
    """The CoG height (m) and the static front share with the driver, the
    car stage's (car.json); the targets' where it has not run."""
    c = _car()
    try:
        return (c["mass"]["with_driver"]["cog_mm"][2] / 1000.0,
                c["splits"]["front_pct"] / 100.0)
    except KeyError:
        return (S.TARGET["cog_height_mm"] / 1000.0,
                sum(S.TARGET["front_weight_pct"]) / 200.0)


H_COG, FRONT = _cog_front()
L_WB = S.WHEELBASE_MM / 1000.0

# Driveline: four AMK DD5-14-10-POW through the stepped planetary
# (fs_corner.choose_gears: 12.43:1).
GEARS = C.choose_gears()
RATIO = GEARS["ratio"]
R_WHEEL = C.WHEEL_R_M
T_MOTOR = C.MOTOR["T_max_nm"]           # 21 Nm, AMK datasheet A2370DD
P_MOTOR = C.MOTOR["P_peak_kw"] * 1000   # 35 kW peak each
# the power map's peak at the TSAC outlet for acceleration, skidpad and
# autocross (fs_spec.POWER_MAP: 77.5 kW, EV 2.2.1's 80 less the margin for
# the logger's and the car's sensors)
P_MAP = S.POWER_MAP["acceleration_kw"] * 1e3
N_MAX = C.MOTOR["n_max_rpm"]
V_TOP = N_MAX / RATIO * 2 * math.pi / 60 * R_WHEEL
ETA_GEAR = 0.97       # fs_corner's 0.97 (two meshes)
ETA_MOTOR_INV = 0.90  # ASSUMPTION: motor 0.93 x inverter 0.97 averaged over
#                       a lap (AMK quotes up to 0.96 at its best point)
ETA = ETA_GEAR * ETA_MOTOR_INV          # TSAC outlet -> tire, each way
# Rotating inertia as mass: the motor's rotor (2.74 kg cm^2, AMK) through the
# ratio, and the wheel and tire (ASSUMPTION 0.14 kg m^2: a 4.5 kg tire at a
# 0.16 m radius of gyration plus the rim), per corner, over r^2.
J_ROTOR = 2.74e-4
J_WHEEL = 0.14
M_ROT = 4 * (J_ROTOR * RATIO ** 2 + J_WHEEL) / R_WHEEL ** 2

# --- the pack ------------------------------------------------------------
# Open-circuit voltage against state of charge: a GENERIC high-power
# NMC/Si-graphite 21700 table (ASSUMPTION: neither Molicel datasheet gives
# the curve; its mean over the full discharge is 3.69 V, against the
# datasheets' 3.6 V nominal measured under load).
OCV = [(0.00, 3.00), (0.05, 3.25), (0.10, 3.36), (0.20, 3.48), (0.30, 3.56),
       (0.40, 3.63), (0.50, 3.70), (0.60, 3.78), (0.70, 3.86), (0.80, 3.95),
       (0.90, 4.04), (0.95, 4.10), (1.00, 4.17)]
R_INTERCONNECT = 0.030   # ohm, ASSUMPTION: busbars and cell links of 140
#                          series groups, the fuse, two AIRs, the connectors
CP_CELL = 1.0            # J/(g K), ASSUMPTION: 21700 NMC literature 0.9-1.1
T_START = 30.0           # deg C, ASSUMPTION: a summer event, pack in the sun
T_AIR = 30.0
# Cooling: forced air through the container. Cross-flow over a 21.4 mm can at
# ~5 m/s gives h ~ 45 W/m^2K (Zukauskas); ASSUMPTION h = 35 W/m^2 K over 60 %
# of the can (holders cover the rest): 0.10 W/K a cell. It needs AIR PATHS
# between cells: the present 22.5 mm pitch leaves ~1 mm (fs_spec
# ACCUMULATOR_SIZE_MM), which carries none.
HA_FORCED = 35.0 * 0.6 * math.pi * 0.0214 * 0.070
# The cells' resistance falls as they warm: ASSUMPTION -1.2 %/K from 25 C
# (a typical NMC 21700's DC resistance at 45 C is ~0.75 x its 25 C value),
# no lower than 0.6 x; applied to the HEAT only (the pack's voltage uses the
# 25 C value, the conservative side for current and sag).
R_TEMP_COEFF = 0.012


def r_factor(t_c):
    return max(0.6, 1.0 - R_TEMP_COEFF * (t_c - 25.0))


T_AMS = 60.0             # EV 5.8.4 (and both datasheets' discharge limit)
T_DESIGN = 52.0          # ASSUMPTION: the lumped mean cell may reach this;
#                          8 K for the hottest cell and the sensor's lag

CELLS = {
    # S.CELL_P45B, Molicel INR21700P45B-01 v0.2 (vendor/molicel_p45b/).
    # DC resistance: the datasheet gives only AC 1 kHz <= 8 mOhm; the P50B's
    # sheet gives DC 12.8 / AC 6.5 typical, so DC ~ 1.6-2 x AC: 13 mOhm
    # (ASSUMPTION). Usable capacity: the 20 A minimum, 4.10 Ah (5.2).
    "P45B": {"ah": S.CELL_P45B["capacity_20a_min_ah"],
             "ah_nominal": S.CELL_P45B["capacity_ah"], "r_dc": 0.013,
             "i_dis": S.CELL_P45B["i_cont_a"],
             "i_chg": 9.0,          # datasheet 4.10: max continuous charge
             "mass_g": S.CELL_P45B["mass_max_g"],
             "v_max": S.CELL_P45B["v_max"]},
    # Molicel P50B product data sheet v1.1 (vendor/molicel_p50b/): 5.0 Ah
    # typ / 4.85 min, 60 A continuous (80 C cut-off), charge 25 A max (70 C
    # cut-off), DC 12.8 mOhm at 50 % SOC, 71 g max, the same 21.55 x 70.15
    # can. Usable at 20 A: 4.85 x 4.10 / 4.35 (the P45B's ratio) = 4.57 Ah.
    "P50B": {"ah": S.CELL_P50B["capacity_min_ah"] * 4.10 / 4.35,
             "ah_nominal": S.CELL_P50B["capacity_ah"],
             "r_dc": S.CELL_P50B["ir_dc_mohm"] / 1000.0,
             "i_dis": S.CELL_P50B["i_cont_a"],
             "i_chg": S.CELL_P50B["i_charge_max_a"],
             "mass_g": S.CELL_P50B["mass_max_g"],
             "v_max": S.CELL_P50B["v_max"]},
}
AMS_MARGIN = 0.95   # the AMS trips at the datasheet's current for > 500 ms
#                     (EV 5.8.10); the controller limits 5 % under it for
#                     the current sensor's accuracy and its own overshoot


def pack(name, cell, n_s, n_p, sections, d_mass_kg=0.0, note=""):
    c = CELLS[cell]
    return {"name": name, "cell": cell, "n_s": n_s, "n_p": n_p,
            "sections": sections, "d_mass_kg": d_mass_kg, "note": note,
            "r_pack": n_s * c["r_dc"] / n_p + R_INTERCONNECT,
            "ah": c["ah"] * n_p,
            "kwh_nominal": n_s * n_p * c["ah_nominal"] * 3.6 / 1000.0,
            "i_dis_max": c["i_dis"] * n_p * AMS_MARGIN,
            "i_chg_max": c["i_chg"] * n_p * AMS_MARGIN,
            "section_mj": max(sections) * n_p * c["v_max"] * c["ah_nominal"]
            * 3600 / 1e6}


PACKS = [
    pack("A: P45B 140s3p, 5 x 28s (the first round's)", "P45B", 140, 3,
         [28] * 5, -1.4, "one wall fewer than C, 420 lighter cells"),
    # 4p: 6 MJ a section (EV 5.3.4) caps a 4p section at 21s; 140s = 7 x 20s.
    # +140 cells (+9.8 kg) and two more walled sections, holders, busbars
    # (ASSUMPTION +3 kg): +12.8 kg.
    pack("B: P45B 140s4p, 7 x 20s", "P45B", 140, 4, [20] * 7, 12.8 - 1.4,
         "560 cells; two more walled sections"),
    # P50B: 21 Wh a cell by EV 5.1.2 caps a 3p section at 26s (5.90 MJ);
    # 140s = 4 x 23s + 2 x 24s, six sections. The same 420 cells, +1 g each,
    # one more wall (ASSUMPTION +1 kg).
    pack("C: P50B 140s3p, 6 x 23-24s (as built)", "P50B", 140, 3,
         [24, 24, 23, 23, 23, 23], 0.0,
         "the car's pack: its mass is in the car's"),
    # P50B 4p: 6 MJ caps a 4p section at 19s (5.75 MJ); 140s = 4 x 18s +
    # 4 x 17s, eight sections. +140 cells (+9.9 kg), three more walls and
    # holders (ASSUMPTION +3.5 kg).
    pack("D: P50B 140s4p, 8 x 17-18s", "P50B", 140, 4, [18] * 4 + [17] * 4,
         13.4 - 1.4, "560 cells; eight walled sections"),
]


def ocv(soc):
    soc = min(max(soc, 0.0), 1.0)
    for (s0, v0), (s1, v1) in zip(OCV, OCV[1:]):
        if soc <= s1:
            return v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
    return OCV[-1][1]


def p_out_max(pk, soc, p_limit):
    """The TSAC outlet's power: the lower of the map's limit and the AMS
    current limit at this state of charge."""
    v = pk["n_s"] * ocv(soc)
    i = pk["i_dis_max"]
    return min(p_limit, v * i - pk["r_pack"] * i * i)


def pack_current(pk, soc, p):
    """Current for outlet power p (W; negative charges)."""
    v, r = pk["n_s"] * ocv(soc), pk["r_pack"]
    if p >= 0:
        disc = v * v - 4 * r * p
        if disc < 0:
            raise ValueError("power past the pack's maximum")
        return (v - math.sqrt(disc)) / (2 * r)
    return -(-v + math.sqrt(v * v + 4 * r * -p)) / (2 * r)


def p_regen_max(pk, soc):
    """Charge power the AMS allows into the pack (outlet, W)."""
    v = pk["n_s"] * ocv(soc)
    i = pk["i_chg_max"]
    return v * i + pk["r_pack"] * i * i


# --- the car's limits at a speed ----------------------------------------
class Car:
    def __init__(self, pk, p_limit, mu=None, regen=True, brake_frac=1.0):
        self.pk, self.p_limit, self.regen = pk, p_limit, regen
        # brake_frac < 1: the driver brakes earlier and more gently than the
        # tires allow (an endurance energy strategy: a lower peak speed on
        # each straight, more of the braking inside the regen limit)
        self.brake_frac = brake_frac
        self.mu = MU if mu is None else mu
        self.m = car_mass_kg() + S.DRIVER_KG + pk["d_mass_kg"]
        self.m_eff = self.m + M_ROT

    def downforce(self, v):
        return 0.5 * RHO * CLA * v * v

    def resist(self, v):
        return 0.5 * RHO * CDA * v * v + CRR * (self.m * G + self.downforce(v))

    def v_lat(self, k):
        k = abs(k)
        if k < 1e-6:
            return V_TOP
        v = V_TOP
        for _ in range(30):         # the grip's factor depends on the speed
            mu = self.mu * lat_grip(v)
            den = self.m * k - mu * 0.5 * RHO * CLA
            if den <= 0:
                return V_TOP
            vn = min(V_TOP, math.sqrt(mu * self.m * G / den))
            if abs(vn - v) < 1e-4:
                break
            v = vn
        return vn

    def ellipse(self, v, k):
        fz = self.m * G + self.downforce(v)
        fy = self.m * v * v * abs(k)
        fmax = self.mu * lat_grip(v) * fz
        return math.sqrt(max(0.0, 1 - (fy / fmax) ** 2)) if fmax > 0 else 0.0

    def motor_force(self, v):
        """Four motors' force at the tires, by torque and motor power."""
        w = max(v, 0.1) / R_WHEEL * RATIO
        t = min(T_MOTOR, P_MOTOR / w)
        if w * 60 / (2 * math.pi) >= N_MAX:
            t = 0.0
        return 4 * t * RATIO * ETA_GEAR / R_WHEEL

    def drive_force(self, v, k, soc):
        """Net forward force available (N) and the tractive force."""
        e = self.ellipse(v, k)
        df = self.downforce(v)
        a = 0.0
        f_tr = 0.0
        f_wheel_cap = self.motor_force(v) / 4
        for _ in range(3):   # longitudinal load transfer, per axle, 4WD
            fz_f = self.m * G * FRONT + df * AERO_FRONT - self.m * a * H_COG / L_WB
            fz_r = self.m * G * (1 - FRONT) + df * (1 - AERO_FRONT) \
                + self.m * a * H_COG / L_WB
            f_tr = 2 * min(self.mu * e * max(fz_f, 0) / 2, f_wheel_cap) \
                + 2 * min(self.mu * e * fz_r / 2, f_wheel_cap)
            p = p_out_max(self.pk, soc, self.p_limit) * ETA_MOTOR_INV * ETA_GEAR
            f_tr = min(f_tr, p / max(v, 0.5))
            a = (f_tr - self.resist(v)) / self.m_eff
        return f_tr - self.resist(v), f_tr

    def brake_force(self, v, k):
        e = self.ellipse(v, k)
        return self.brake_frac * self.mu * e * (self.m * G
                                                 + self.downforce(v)) \
            + self.resist(v)


# --- tracks -------------------------------------------------------------
DS = 0.5


def track(segments):
    """Curvature (1/m) at every DS along a list of segments:
    ("s", length) straight, ("c", radius, degrees) arc (sign = direction),
    ("sl", cones, spacing, amplitude) slalom (a sine through the cones, as
    its peak curvature)."""
    k = []
    for seg in segments:
        if seg[0] == "s":
            k += [0.0] * int(round(seg[1] / DS))
        elif seg[0] == "c":
            r, deg = seg[1], seg[2]
            n = int(round(abs(r) * math.radians(abs(deg)) / DS))
            k += [math.copysign(1.0 / r, deg)] * n
        elif seg[0] == "sl":
            cones, sp, amp = seg[1], seg[2], seg[3]
            w = math.pi / sp               # a half wave per cone gap
            n = int(round(cones * sp / DS))
            # a point mass would speed up and brake between the cones of a
            # sine path; a car holds one speed through a slalom, so each gap
            # is an arc at the sine's peak curvature, alternating
            kp = amp * w * w
            k += [kp if int(i * DS // sp) % 2 == 0 else -kp for i in range(n)]
    return k


# A representative FS Germany-style endurance / autocross lap: ~1 km, no
# straight over 80 m, slaloms at 12-15 m, a 9 m-diameter hairpin (D 6/D 7);
# the radii are the CAR's path (cone radius plus half the car). Built to the
# rules' guidelines, not copied from a published layout.
ENDURANCE_LAP = [
    ("s", 60), ("c", 9.0, 150), ("s", 35), ("sl", 6, 12.0, 1.3), ("s", 30),
    ("c", 20.0, -90), ("s", 70), ("c", 5.5, 180), ("s", 45),
    ("c", 12.0, 30), ("c", 12.0, -60), ("c", 12.0, 30), ("s", 50),
    ("c", 30.0, -120), ("s", 40), ("c", 12.0, 90), ("s", 25),
    ("c", 15.0, -90), ("s", 80), ("sl", 6, 15.0, 1.5), ("c", 8.0, 120),
    ("s", 40), ("c", 18.0, -70), ("s", 55), ("c", 7.0, 160), ("s", 50),
]
SKIDPAD_R = 8.5        # m: the car's path, inner circle 7.625 (D 4) + 0.9
ENDURANCE_KM = S.ENDURANCE_KM
DRIVER_CHANGE_S = 180.0   # D 7: 3 min, no load, the pack cools (forced air)


def qss(car, k, v0=None, soc=1.0, periodic=True):
    """Speeds along curvature k: lateral limit, forward and backward passes.
    periodic: the lap is closed (a flying lap)."""
    n = len(k)
    vl = [car.v_lat(x) for x in k]
    if periodic:   # unroll twice so the lap's end feeds its start
        kk, vll = k + k, vl + vl
    else:
        kk, vll = k, vl
    m = len(kk)
    vf = [0.0] * m
    vf[0] = vll[0] if v0 is None else v0
    for i in range(m - 1):
        f, _ = car.drive_force(vf[i], kk[i], soc)
        v2 = vf[i] ** 2 + 2 * f / car.m_eff * DS
        vf[i + 1] = min(vll[i + 1], math.sqrt(max(v2, 0.0)))
    vb = list(vll)
    vb[-1] = vf[-1]
    for i in range(m - 1, 0, -1):
        b = car.brake_force(vb[i], kk[i])
        v2 = vb[i] ** 2 + 2 * b / car.m_eff * DS
        vb[i - 1] = min(vll[i - 1], math.sqrt(v2))
    v = [min(a, b) for a, b in zip(vf, vb)]
    return v[n:] if periodic else v


COOLING = (("none", 0.0), ("forced air", HA_FORCED))


def run_profile(car, k, v, soc, t_cell, record=False):
    """Integrate time, outlet power, current, state of charge and cell
    temperature (one per COOLING case, t_cell a list) along a speed
    profile."""
    t_cell = list(t_cell)
    pk = car.pk
    c = CELLS[pk["cell"]]
    mcp = c["mass_g"] * CP_CELL
    t = e_out = e_regen = 0.0
    i_sq_t = 0.0
    i_peak = 0.0
    v_min_cell = 9.0
    trace = []
    for j in range(len(v) - 1):
        va, vb_ = v[j], v[j + 1]
        vm = max(0.5 * (va + vb_), 0.3)
        dt = DS / vm
        a = (vb_ * vb_ - va * va) / (2 * DS)
        f = car.m_eff * a + car.resist(vm)
        if f >= 0:
            p = f * vm / ETA
            p = min(p, p_out_max(pk, soc, car.p_limit))
        else:
            # braking: the motors take what the pack may absorb (regen
            # unrestricted in power, EV 2.2.3; the AMS's charge current
            # is the limit) and the motors' torque allows; the rest is
            # the friction brakes
            p_wheel = min(-f, car.motor_force(vm)) * vm
            p = -min(p_wheel * ETA, p_regen_max(pk, soc)) if car.regen else 0
        i = pack_current(pk, soc, p)
        soc -= i * dt / 3600.0 / pk["ah"]
        ic = i / pk["n_p"]
        for n, (_, ha) in enumerate(COOLING):
            q = ic * ic * c["r_dc"] * r_factor(t_cell[n])
            t_cell[n] += (q - ha * (t_cell[n] - T_AIR)) * dt / mcp
        if p >= 0:
            e_out += p * dt
        else:
            e_regen += -p * dt
        i_sq_t += ic * ic * dt
        i_peak = max(i_peak, ic)
        v_term = ocv(soc) - ic * c["r_dc"]
        v_min_cell = min(v_min_cell, v_term)
        t += dt
        if record and j % 4 == 0:
            trace.append((round(t, 2), round(vm, 2), round(p / 1000, 1),
                          round(ic, 1), round(t_cell[1], 2)))
    return {"t": t, "e_out_j": e_out, "e_regen_j": e_regen, "soc": soc,
            "t_cell": t_cell, "i_rms": math.sqrt(i_sq_t / t),
            "i_peak": i_peak, "v_min_cell": v_min_cell, "trace": trace}


def acceleration(pk, p_limit):
    """75 m from 0.3 m behind the line (D 5): the timed 75 m from a
    standing start."""
    car = Car(pk, p_limit)
    k = [0.0] * int(round(76.0 / DS))
    v = qss(car, k, v0=0.0, periodic=False)
    r = run_profile(car, k, v, 1.0, [T_START] * 2)
    # time to 0.3 m and to 75.3 m
    t = 0.0
    times = [0.0]
    for j in range(len(v) - 1):
        t += DS / max(0.5 * (v[j] + v[j + 1]), 0.3)
        times.append(t)
    t03, t753 = times[int(0.3 / DS + 0.5)], times[int(75.3 / DS + 0.5)]
    return {"time_s": round(t753 - t03, 3), "v_end_kmh": round(v[-1] * 3.6, 1),
            "i_cell_peak_a": round(r["i_peak"], 1),
            "i_cell_rms_a": round(r["i_rms"], 1),
            "p_out_max_kw": round(p_out_max(pk, 1.0, p_limit) / 1000, 1),
            "dT_cell_k": round(r["t_cell"][0] - T_START, 2)}


def skidpad(pk):
    car = Car(pk, P_MAP)
    v = car.v_lat(1.0 / SKIDPAD_R)
    return {"time_s": round(2 * math.pi * SKIDPAD_R / v, 3),
            "v_kmh": round(v * 3.6, 1),
            "lat_g": round(v * v / SKIDPAD_R / G, 2)}


def endurance(pk, p_limit, brake_frac=1.0, mu_factor=MU_ENDURANCE,
              record=False):
    car = Car(pk, p_limit, mu=MU * mu_factor, brake_frac=brake_frac)
    k = track(ENDURANCE_LAP)
    lap_m = len(k) * DS
    laps = int(round(ENDURANCE_KM * 1000 / lap_m))
    soc, t_cell = 1.0, [T_START] * len(COOLING)
    tot = {"t": 0.0, "e_out_j": 0.0, "e_regen_j": 0.0}
    i_sq_t, i_peak, v_min = 0.0, 0.0, 9.0
    t_max = list(t_cell)
    laps_rows = []
    mcp = CELLS[pk["cell"]]["mass_g"] * CP_CELL
    for lap in range(laps):
        v = qss(car, k, soc=soc)
        r = run_profile(car, k, v, soc, t_cell,
                        record=record and lap in (0, laps - 1))
        soc, t_cell = r["soc"], r["t_cell"]
        for key in tot:
            tot[key] += r[key]
        i_sq_t += r["i_rms"] ** 2 * r["t"]
        i_peak = max(i_peak, r["i_peak"])
        v_min = min(v_min, r["v_min_cell"])
        t_max = [max(a, b) for a, b in zip(t_max, t_cell)]
        row = {"lap": lap + 1, "t_s": round(r["t"], 2), "soc": round(soc, 3),
               "t_cell_c": [round(x, 1) for x in t_cell]}
        if r["trace"]:
            row["trace (t s, v m/s, P kW, I cell A, T forced C)"] = r["trace"]
        laps_rows.append(row)
        if lap == laps // 2 - 1:      # driver change: no load, cooling
            t_cell = [T_AIR + (x - T_AIR) * math.exp(-ha * DRIVER_CHANGE_S
                                                       / mcp)
                      for x, (_, ha) in zip(t_cell, COOLING)]
    e_used = tot["e_out_j"] - 0.9 * tot["e_regen_j"]     # D 7.9.5
    return {"p_limit_kw": p_limit / 1000, "brake_frac": brake_frac,
            "laps": laps, "lap_m": lap_m, "time_s": round(tot["t"], 1),
            "lap_s_mean": round(tot["t"] / laps, 2),
            "e_out_kwh": round(tot["e_out_j"] / 3.6e6, 3),
            "e_regen_kwh": round(tot["e_regen_j"] / 3.6e6, 3),
            "e_scored_kwh": round(e_used / 3.6e6, 3),
            "soc_end": round(soc, 3),
            "t_cell_max_c": {name: round(x, 1) for (name, _), x
                             in zip(COOLING, t_max)},
            "i_cell_rms_a": round(math.sqrt(i_sq_t / tot["t"]), 1),
            "i_cell_peak_a": round(i_peak, 1),
            "v_cell_min_v": round(v_min, 3),
            "ef": tot["t"] ** 2 * e_used / 3.6e6,   # s^2 kWh
            "laps_rows": laps_rows}


def feasible(e, cooling):
    """Finishes: the mean cell under T_DESIGN, 5 % charge left, no cell
    under the datasheet's 2.5 V (the AMS would open the SDC, EV 5.8.10)."""
    return (e["t_cell_max_c"][cooling] <= T_DESIGN and e["soc_end"] >= 0.05
            and e["v_cell_min_v"] >= 2.5)


def autocross(pk, p_limit):
    car = Car(pk, p_limit)
    k = track(ENDURANCE_LAP)
    v = qss(car, k, soc=1.0)
    r = run_profile(car, k, v, 1.0, [T_START] * 2)
    return {"time_s": round(r["t"], 2), "lap_m": len(k) * DS,
            "v_max_kmh": round(max(v) * 3.6, 1),
            "i_cell_peak_a": round(r["i_peak"], 1),
            "i_cell_rms_a": round(r["i_rms"], 1)}


def sensitivity(p_kw, brake_frac):
    """Pack A's endurance at the chosen map, against mu, the cells' DC
    resistance and the drag."""
    global MU, CDA, LAT_GRIP_SCALE
    sens = []
    lg = _lltd_grip()
    for label, kw in (("as modelled", {}), ("mu 1.5", {"mu": 1.5}),
                      ("mu 1.7", {"mu": 1.7}),
                      ("R_dc 9 mOhm", {"r": 0.009}),
                      ("R_dc 16 mOhm", {"r": 0.016}),
                      ("CdA x 1.3", {"cda": CDA * 1.3}),
                      ("LLTD front +2 %", {"lg": lg.get("+2", 1.0)}),
                      ("LLTD front -2 %", {"lg": lg.get("-2", 1.0)})):
        mu0, r0, c0 = MU, CELLS["P45B"]["r_dc"], CDA
        LAT_GRIP_SCALE = kw.get("lg", 1.0)
        MU = kw.get("mu", mu0)
        CDA = kw.get("cda", c0)
        CELLS["P45B"]["r_dc"] = kw.get("r", r0)
        pk = pack(PACKS[0]["name"], "P45B", 140, 3, [28] * 5)
        e = endurance(pk, p_kw * 1e3, brake_frac)
        sens.append({"case": f"{label}: pack A, {p_kw} kW, brake_frac "
                     f"{brake_frac}", "time_s": e["time_s"],
                     "e_scored_kwh": e["e_scored_kwh"],
                     "t_cell_max_c": e["t_cell_max_c"],
                     "soc_end": e["soc_end"]})
        MU, CELLS["P45B"]["r_dc"], CDA = mu0, r0, c0
        LAT_GRIP_SCALE = 1.0
    return sens


def _lltd_grip():
    """lat_grip with the front's share of the load transfer +-2 % over
    lat_grip as built, at 20 m/s (dynamics.json), as a scale."""
    try:
        with open(os.path.join(S.out_dir(), "dynamics.json")) as f:
            d = json.load(f)
        return d.get("lat_grip_lltd_scale", {})
    except (OSError, ValueError):
        return {}


def with_and_without_lat_grip():
    """Skidpad and an endurance lap with fs_dynamics' lat_grip and with the
    point mass's MU alone."""
    global USE_LAT_GRIP
    out = {}
    keep = USE_LAT_GRIP
    for lab, use in (("with lat_grip", True), ("point mass (MU)", False)):
        USE_LAT_GRIP = use and LAT_GRIP is not None
        pk = PACKS[0]
        e = endurance(pk, 35e3, 0.6)
        out[lab] = {"skidpad_s": skidpad(pk)["time_s"],
                    "autocross_s": autocross(pk, P_MAP)["time_s"],
                    "endurance_s": e["time_s"],
                    "endurance_lap_s": e["lap_s_mean"]}
    USE_LAT_GRIP = keep
    out["lat_grip"] = {f"{v:g}": f for v, f in (LAT_GRIP or [])}
    return out


def mass_price(tmin, ef_min, dm=(-10.0, 10.0),
               maps=((35, 0.4), (35, 0.5), (40, 0.4))):
    """What a kg is worth: the built pack (C) on the car as measured and
    with dm kg off or on, scored against THIS run's yardstick (tmin,
    ef_min held), so the difference is the mass's alone. (The packs'
    points above are relative to the best modelled time, which moves with
    the car: a lighter car's points there barely move.)"""
    pk = PACKS[2]
    efm = 2 * ef_min
    rows = []
    for d in (0.0,) + tuple(dm):
        q = dict(pk, d_mass_kg=pk["d_mass_kg"] + d)
        pts = (score(acceleration(q, P_MAP)["time_s"], tmin["accel"], 50,
                     1.7, 0.05)
               + score(skidpad(q)["time_s"], tmin["skid"], 50, 1.35, 0.05)
               + score(autocross(q, P_MAP)["time_s"], tmin["ax"], 100, 1.4,
                       0.1))
        best = 0.0
        for p_kw, bf in maps:
            e = endurance(q, p_kw * 1e3, bf)
            if feasible(e, "forced air"):
                best = max(best, score(e["time_s"], tmin["end"], 250, 1.5,
                                       0.1)
                           + 75 * ((efm - min(e["ef"], efm))
                                   / (efm - ef_min)) ** 2)
        rows.append({"d_mass_kg": d, "points": round(pts + best, 2)})
    lo, hi = rows[1], rows[2]
    return {"rows": rows, "points_per_kg": round(
        (lo["points"] - hi["points"]) / (hi["d_mass_kg"] - lo["d_mass_kg"]),
        3), "note": "pack C, forced air, the best of the maps listed; the "
        "yardstick is this run's (scoring_assumptions)"}


def _points(q, tmin, ef_min, maps=((35, 0.4), (35, 0.5), (40, 0.4))):
    """Pack q's points over the five dynamic events against a fixed
    yardstick (mass_price's sum)."""
    efm = 2 * ef_min
    pts = (score(acceleration(q, P_MAP)["time_s"], tmin["accel"], 50, 1.7,
                 0.05)
           + score(skidpad(q)["time_s"], tmin["skid"], 50, 1.35, 0.05)
           + score(autocross(q, P_MAP)["time_s"], tmin["ax"], 100, 1.4, 0.1))
    best = 0.0
    for p_kw, bf in maps:
        e = endurance(q, p_kw * 1e3, bf)
        if feasible(e, "forced air"):
            best = max(best, score(e["time_s"], tmin["end"], 250, 1.5, 0.1)
                       + 75 * ((efm - min(e["ef"], efm))
                               / (efm - ef_min)) ** 2)
    return pts + best


def aero_price(tmin, ef_min):
    """What each aero configuration the CFD solved is worth: its ClA, CdA
    and front share in the car, its undertray's mass difference from the
    built one, the built pack (C), scored against THIS run's yardstick so
    the difference is the aero's alone; and the price of a 0.1 m^2 of
    ClA and of CdA on their own."""
    global CLA, CDA, AERO_FRONT
    c = aero_cfd()
    if not c:
        return None
    pk = PACKS[2]
    saved = (CLA, CDA, AERO_FRONT)
    rows = []
    try:
        for name, cf in c["configs"].items():
            CLA, CDA, AERO_FRONT = (cf["cla_m2"], cf["cda_m2"],
                                    cf["front_pct"] / 100.0)
            q = dict(pk, d_mass_kg=pk["d_mass_kg"] + cf.get("d_mass_kg", 0.0))
            rows.append({"config": name, "cla_m2": cf["cla_m2"],
                         "cda_m2": cf["cda_m2"],
                         "front_pct": cf["front_pct"],
                         "d_mass_kg": cf.get("d_mass_kg", 0.0),
                         "points": round(_points(q, tmin, ef_min), 2)})
        CLA, CDA, AERO_FRONT = saved
        base = _points(pk, tmin, ef_min)
        CLA = saved[0] + 0.1
        dcl = _points(pk, tmin, ef_min) - base
        CLA, CDA = saved[0], saved[1] + 0.1
        dcd = _points(pk, tmin, ef_min) - base
    finally:
        CLA, CDA, AERO_FRONT = saved
    return {"rows": rows, "points_per_0_1_cla": round(dcl, 2),
            "points_per_0_1_cda": round(dcd, 2),
            "note": "pack C, forced air, the best of three endurance maps; "
            "the yardstick is this run's (scoring_assumptions); the front "
            "share only moves the traction split here (a point mass: no "
            "balance, no yaw)"}


# --- scoring (D 9.1.1, D 9.4) -------------------------------------------
def score(t, t_min, pmax, tmax_f, pmin_f):
    tmax = tmax_f * t_min
    t = min(t, tmax)
    return (pmax - pmin_f * pmax) * ((tmax - t) / (tmax - t_min)) ** 2 \
        + pmin_f * pmax


# ASSUMPTION: the winner of each event is this much quicker than the best
# option modelled here, and the most efficient car's EF this fraction of
# the best modelled one. They move every option's points together; the
# DIFFERENCES between options are what the decision reads.
WINNER_GAP = 0.04
EF_WINNER = 0.85
P_SWEEP_KW = (25, 30, 35, 40, 45, 50, 60, 80)
BRAKE_SWEEP = (1.0, 0.7, 0.5, 0.4)


def _sweep_one(args):
    i, p_kw, bf = args
    e = endurance(PACKS[i], p_kw * 1e3, bf)
    e.pop("laps_rows")
    return i, e


def main():
    from multiprocessing import Pool
    out = {"label": "generator model (point-mass QSS), not the app; every "
           "assumption is a constant in fs_laptime.py",
           "car": {"mass_kg": round(car_mass_kg(), 1), "driver_kg": S.DRIVER_KG,
                   "m_rot_kg": round(M_ROT, 1), "cla_m2": round(CLA, 2),
                   "aero_front": round(AERO_FRONT, 2), "cda_m2": round(CDA, 2),
                   "aero_source": AERO_SOURCE,
                   "mu": MU, "mu_endurance": round(MU * MU_ENDURANCE, 3),
                   "ratio": round(RATIO, 3), "v_top_kmh": round(V_TOP * 3.6, 1),
                   "eta_outlet_to_tire": round(ETA, 3),
                   "ha_forced_w_k": round(HA_FORCED, 3),
                   "t_start_c": T_START, "t_design_c": T_DESIGN},
           "packs": []}
    jobs = [(i, p_kw, bf) for i in range(len(PACKS)) for p_kw in P_SWEEP_KW
            for bf in BRAKE_SWEEP]
    with Pool(min(8, os.cpu_count() or 2)) as pool:
        results = pool.map(_sweep_one, jobs)
    for i, pk in enumerate(PACKS):
        row = {k: (round(v, 3) if isinstance(v, float) else v)
               for k, v in pk.items()}
        row["p_out_max_full_kw"] = round(p_out_max(pk, 1.0, 1e9) / 1000, 1)
        row["p_out_max_soc20_kw"] = round(p_out_max(pk, 0.2, 1e9) / 1000, 1)
        row["p_regen_max_soc50_kw"] = round(p_regen_max(pk, 0.5) / 1000, 1)
        row["accel"] = acceleration(pk, P_MAP)
        row["skidpad"] = skidpad(pk)
        row["autocross"] = autocross(pk, P_MAP)
        row["endurance_sweep"] = [e for j, e in results if j == i]
        out["packs"].append(row)

    best = {"accel": min(p["accel"]["time_s"] for p in out["packs"]),
            "skid": min(p["skidpad"]["time_s"] for p in out["packs"]),
            "ax": min(p["autocross"]["time_s"] for p in out["packs"])}
    feas = [e for p in out["packs"] for e in p["endurance_sweep"]
            if any(feasible(e, c) for c, _ in COOLING)]
    best["end"] = min(e["time_s"] for e in feas)
    ef_min = min(e["ef"] for e in feas) * EF_WINNER
    tmin = {k: v * (1 - WINNER_GAP) for k, v in best.items()}
    efm = 2 * ef_min
    for p in out["packs"]:
        pts = {"acceleration": score(p["accel"]["time_s"], tmin["accel"], 50,
                                     1.7, 0.05),
               "skidpad": score(p["skidpad"]["time_s"], tmin["skid"], 50,
                                1.35, 0.05),
               "autocross": score(p["autocross"]["time_s"], tmin["ax"], 100,
                                  1.4, 0.1)}
        for e in p["endurance_sweep"]:
            e["feasible"] = {c: feasible(e, c) for c, _ in COOLING}
            e["pts_endurance"] = round(score(e["time_s"], tmin["end"], 250,
                                             1.5, 0.1), 1)
            e["pts_efficiency"] = round(75 * ((efm - min(e["ef"], efm))
                                              / (efm - ef_min)) ** 2, 1)
            e["ef"] = round(e["ef"], 0)
        for cool, _ in COOLING:
            rows = [e for e in p["endurance_sweep"] if e["feasible"][cool]]
            if rows:
                b = max(rows, key=lambda e: e["pts_endurance"]
                        + e["pts_efficiency"])
                pts[f"endurance+efficiency ({cool})"] = round(
                    b["pts_endurance"] + b["pts_efficiency"], 1)
                pts[f"best map ({cool})"] = {"p_limit_kw": b["p_limit_kw"],
                                             "brake_frac": b["brake_frac"]}
            else:
                pts[f"endurance+efficiency ({cool})"] = 0.0
                pts[f"best map ({cool})"] = "none finishes"
        static = pts["acceleration"] + pts["skidpad"] + pts["autocross"]
        for cool, _ in COOLING:
            pts[f"total of the five ({cool})"] = static + \
                pts[f"endurance+efficiency ({cool})"]
        p["points"] = {k: (round(v, 1) if isinstance(v, float) else v)
                       for k, v in pts.items()}
    out["scoring_assumptions"] = {
        "winner_gap": WINNER_GAP, "ef_winner_fraction": EF_WINNER,
        "tmin": {k: round(v, 3) for k, v in tmin.items()},
        "ef_min": round(ef_min, 0),
        "infeasible": "a map that does not finish scores 0 in both"}
    out["mass_price"] = mass_price(tmin, ef_min)
    print("mass price", out["mass_price"])
    out["aero_price"] = aero_price(tmin, ef_min)
    print("aero price", out["aero_price"])
    out["sensitivity"] = sensitivity(35, 0.6)
    out["lat_grip"] = with_and_without_lat_grip()
    print("lat_grip", out["lat_grip"])
    out["lap_trace_pack_A_35kw"] = endurance(PACKS[0], 35e3, 0.6,
                                             record=True)["laps_rows"][0]
    out_dir = S.out_dir()
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "laptime.json"), "w") as f:
        json.dump(out, f, indent=1)
    for p in out["packs"]:
        print(p["name"], "| accel", p["accel"], "| skid", p["skidpad"],
              "| ax", p["autocross"], "| P full/20% kW",
              p["p_out_max_full_kw"], p["p_out_max_soc20_kw"], "regen",
              p["p_regen_max_soc50_kw"], "| mass+", p["d_mass_kg"])
        for e in p["endurance_sweep"]:
            print("   ", e["p_limit_kw"], e["brake_frac"], "t", e["time_s"],
                  "lap", e["lap_s_mean"], "E", e["e_scored_kwh"], "out",
                  e["e_out_kwh"], "regen", e["e_regen_kwh"], "soc",
                  e["soc_end"], "T", e["t_cell_max_c"], "Irms",
                  e["i_cell_rms_a"], "Ipk", e["i_cell_peak_a"], "Vmin",
                  e["v_cell_min_v"], "pts", e["pts_endurance"],
                  e["pts_efficiency"], e["feasible"])
        print("   points", p["points"])
    print(out["car"])
    for r in out["sensitivity"]:
        print(r)
    return out


if __name__ == "__main__":
    main()
