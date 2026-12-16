# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's systems round (docs/plans/formula-student-ev.md): the numbers
behind the inverters, the cooling, the low-voltage system and the harness,
computed here (generator models, no app). stage_systems.py writes them into
its receipt; fs_systems.py places the parts they choose.

    tools/nix-run 'python3 generators/fs_ev/fs_systems_calc.py'

- `drive_trace()`: one endurance lap at the 35 kW map (fs_laptime's own
  point-mass model and car), per step: speed, each motor's torque and
  speed, the TSAC outlet power.
- `losses()`: each motor's loss from the AMK DD5's data sheet (kt 0.26
  Nm/A, terminal resistance 0.135 ohm: copper as 1.5 R_tt I^2) plus an
  iron and friction loss ASSUMED (400 W at the rated 12 000 rpm, ~n^1.6),
  and each inverter channel's at the data sheet's ~98 %.
- `cooling_endurance()`: one of the two identical circuits (an inverter
  unit and the two motors of one side) through 22 laps, a driver change and
  the radiator's air from the duct and the fan; the coolant, the cold
  plate's inlet and the windings, lap by lap.
- `lv_budget()`: the 24 V loads, what endurance draws from the LV battery
  and the battery that carries it; and against it a DC-DC from the TS.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_spec as S          # noqa: E402

# --- the motor (AMK DD5-14-10-POW-18600-B5, part A2370DD, motor data sheet
# 27.11.2018, scratch/fs_ev/vendor/amk_dd5/) -------------------------------
KT = 0.26             # Nm/Arms
R_TT = 0.135          # ohm, terminal (line to line, delta)
N_RATED = 12000.0     # rpm
M_STALL, DT_S1 = 13.8, 100.0   # Nm continuous at standstill, S1 dT = 100 K
# The winding's thermal resistance to the coolant from S1 at standstill
# (no iron loss there): the stall current's copper loss raises it 100 K.
P_STALL = 1.5 * R_TT * (M_STALL / KT) ** 2
R_TH_WINDING = DT_S1 / P_STALL            # K/W, at the data sheet's 4 L/min
P_IRON_RATED = 400.0  # W ASSUMED: iron + friction at 12 000 rpm (the sheet
#                       gives none; with it the rated point is 94.7 %)
IRON_EXP = 1.6        # ASSUMED: iron loss ~ n^1.6 (eddy + hysteresis)
C_WINDING = 600.0     # J/K ASSUMED: ~0.8 kg copper and the stator teeth
T_WINDING_MAX = 155.0  # insulation class F (data sheet); the KTY trips lower
MOTOR_FLOW_MIN = 4.0  # L/min (AMK project manual 2022/15, 6.2.1)
MOTOR_FLOW_TEMP_MAX = 40.0   # C, no derating below (1 %/K to 60 C)

# --- the inverter (AMKmotion RACING KIT 4WD, 2 x 2WD unit, PDK_205481
# 2022/15, scratch/fs_ev/vendor/amk_kw26/) ------------------------------
INV_EFF = 0.98        # "approx. 98 %"
INV_IDLE_W = 20.0     # W per channel ASSUMED (gate drive, switching at 0 A)
INV_FLOW = 10.0       # L/min, minimum through the cold plate
INV_PLATE_MAX = 40.0  # C, cold plate surface ("must be < 40 C")
INV_FLOW_TEMP_RATED = 25.0   # C, the rated data's flow temperature
INV_COLD_PLATE_W = 2000.0    # W it can take at 25 C and 10 L/min

# --- the cooling circuit (one of two, identical) ---------------------------
T_AIR = 30.0          # C, fs_laptime's summer event
CP_W = 4180.0         # J/kg K, plain water (T 7.2.2)
RHO_W = 997.0
FLOW_LPM = 10.0       # per circuit, replaced below by the pump at the
#                       loop's drop (pump())
#                       through the inverter unit's cold plate, then split
#                       to the two motors (6 L/min each, over 4)
WATER_L = 1.3         # per circuit: radiator 0.35, 5.5 m of 3/8 in hose
#                       0.39 + 0.1, cold plate 0.1, two jackets 0.2, tank 0.2
C_LOOP = (WATER_L * RHO_W / 1000 * CP_W   # water
          + 1.3 * 900.0                    # radiator, aluminium
          + 1.5 * 900.0                    # the unit's cold plate (share)
          + 2 * 1.2 * 900.0)               # two motor housings and jackets
# The radiator: a Setrab ProLine STD core, 240 long (vertical, between the
# end tanks) x 154 high (across the sidepod) x 50 deep: the smallest height
# and the longest length of the STD range (210-280 x 154-294), because the
# sidepod is 172-177 mm wide inside. The catalogue STD 125 (210 x 193) is
# 193 across and does not fit; the SLM 250-14 (250 x 122 x 31) fits and
# reaches 45 C water on a 30 C day (cooling_options()). No heat rejection is
# catalogued: the core's conductance by a louvered-fin core taken as typical
# (ASSUMPTIONS, each a constant here):
CORE = {"w": 0.154, "h": 0.240, "d": 0.050,
        "beta": 900.0,      # m^2 of air-side surface per m^3 of core
        "sigma": 0.75,      # free-flow over frontal area
        "j": 0.016,         # Colburn j at Re_Dh ~ 600-1500
        "eta_o": 0.85}      # overall surface efficiency (fins)
K_RAM = 0.30          # ASSUMED: duct face speed / car speed (a sidepod inlet
#                       with the core's and the fan's drop behind it)
V_FAN = 2.4           # m/s through the core on the fan alone: San Ace 140
#                       9GV1424P1G001 (8.8 m^3/min free, 640 Pa) against
#                       the core's drop (~110 Pa at 2.4 m/s, k = 19 v^2):
#                       0.098 m^3/s over 0.0405 m^2
RHO_AIR, CP_AIR = 1.16, 1007.0


def core_conductance(v_face):
    """epsilon * C_min (W/K) of the core at a face speed (m/s), water side
    at FLOW_LPM: crossflow, both unmixed (Kays & London's approximation)."""
    if v_face <= 0.05:
        return 0.0
    a_face = CORE["w"] * CORE["h"]
    G = RHO_AIR * v_face / CORE["sigma"]
    h = CORE["j"] * G * CP_AIR * 0.71 ** (-2.0 / 3.0)
    area = CORE["beta"] * a_face * CORE["d"]
    ua = h * area * CORE["eta_o"] / 1.15     # water side and wall ~15 %
    c_air = RHO_AIR * v_face * a_face * CP_AIR
    c_w = FLOW_LPM / 60000.0 * RHO_W * CP_W
    cmin, cmax = min(c_air, c_w), max(c_air, c_w)
    cr = cmin / cmax
    ntu = ua / cmin
    eps = 1 - math.exp(ntu ** 0.22 / cr * (math.exp(-cr * ntu ** 0.78) - 1))
    return eps * cmin


# --- one lap's drive, from the lap model -----------------------------------
def drive_trace(p_limit_w=None):
    """One endurance lap (fs_laptime.endurance's car: the 35 kW map, the
    endurance grip, regen-first braking), per step: dt, v, per-motor torque
    (Nm, negative in regen) and speed (rpm), outlet power (W)."""
    import fs_laptime as L
    p_limit_w = p_limit_w or S.POWER_MAP["endurance_kw"] * 1000.0
    pk = [p for p in L.PACKS if p["cell"] == "P50B" and p["n_p"] == 3][0]
    car = L.Car(pk, p_limit_w, mu=L.MU * L.MU_ENDURANCE, brake_frac=0.6)
    k = L.track(L.ENDURANCE_LAP)
    soc = 0.6
    v = L.qss(car, k, soc=soc)
    out = []
    for j in range(len(v) - 1):
        va, vb = v[j], v[j + 1]
        vm = max(0.5 * (va + vb), 0.3)
        dt = L.DS / vm
        a = (vb * vb - va * va) / (2 * L.DS)
        f = car.m_eff * a + car.resist(vm)
        w_m = vm / L.R_WHEEL * L.RATIO                  # rad/s, motor
        if f >= 0:
            p = min(f * vm / L.ETA, L.p_out_max(pk, soc, car.p_limit))
            f_w = p * L.ETA / vm
        else:
            p_w = min(-f, car.motor_force(vm)) * vm
            p = -min(p_w * L.ETA, L.p_regen_max(pk, soc))
            f_w = p / L.ETA / vm
        t_m = f_w * L.R_WHEEL / L.RATIO / L.ETA_GEAR / 4.0
        out.append((dt, vm, t_m, w_m * 60 / (2 * math.pi), p))
    return out, {"lap_m": len(k) * L.DS, "car_mass_kg": car.m,
                 "p_limit_kw": p_limit_w / 1000.0}


def motor_loss(t_nm, n_rpm):
    i = abs(t_nm) / KT
    return 1.5 * R_TT * i * i + P_IRON_RATED * (n_rpm / N_RATED) ** IRON_EXP


def inverter_loss(p_el_channel):
    return abs(p_el_channel) * (1 - INV_EFF) + INV_IDLE_W


def losses(trace):
    """Per-step heat per circuit (two motors and one inverter unit = two
    channels) and the lap's means."""
    rows = []
    for dt, v, t_m, n, p in trace:
        pm = 2 * motor_loss(t_m, n)
        pi = 2 * inverter_loss(p / 4.0)
        rows.append((dt, v, pm, pi, motor_loss(t_m, n)))
    T = sum(r[0] for r in rows)
    return rows, {"lap_s": round(T, 1),
                  "motor_w_mean_each": round(sum(r[0] * r[4] for r in rows)
                                             / T, 0),
                  "motor_w_peak_each": round(max(r[4] for r in rows), 0),
                  "inverter_unit_w_mean": round(sum(r[0] * r[3] for r in rows)
                                                / T, 0),
                  "circuit_w_mean": round(sum(r[0] * (r[2] + r[3])
                                              for r in rows) / T, 0),
                  "outlet_kw_mean": round(sum(r[0] * r[4] for r in trace)
                                          / T / 1000.0, 2)}


def cooling_endurance(laps=None, t_air=T_AIR, k_ram=K_RAM, fan=True,
                      flow_lpm=None):
    """Endurance for one circuit: the loop as one lumped water temperature
    (the loop's 1-2 K spread from the cold plate to the motors added after:
    the inverter sees the radiator's outlet), each motor's winding a node
    on R_TH_WINDING. A 3 min driver change at half distance: no load, the
    fan on. Returns the laps' rows and the maxima."""
    global FLOW_LPM
    keep = FLOW_LPM
    if flow_lpm:
        FLOW_LPM = flow_lpm
    import fs_laptime as L
    trace, meta = drive_trace()
    rows, mean = losses(trace)
    n_laps = laps or int(round(S.ENDURANCE_KM * 1000 / meta["lap_m"]))
    tw = t_air            # loop water
    tm = t_air            # motor winding
    c_w = FLOW_LPM / 60000.0 * RHO_W * CP_W
    out = []
    mx = {"water": tw, "inverter_inlet": tw, "motor_inlet": tw,
          "winding": tm}
    for lap in range(n_laps):
        for dt, v, pm, pi, pm1 in rows:
            vf = max(k_ram * v, V_FAN if fan else 0.0)
            q_rad = core_conductance(vf) * (tw - t_air)
            q_in = pm + pi
            tw += (q_in - q_rad) * dt / C_LOOP
            # winding of one motor: loss in, through R_th to the water
            tm += (pm1 - (tm - tw) / R_TH_WINDING) * dt / C_WINDING
            # the radiator's outlet = loop water less the radiator's drop
            t_out = tw - q_rad / c_w / 2.0
            t_motor_in = t_out + pi / c_w
            mx["water"] = max(mx["water"], tw)
            mx["inverter_inlet"] = max(mx["inverter_inlet"], t_out)
            mx["motor_inlet"] = max(mx["motor_inlet"], t_motor_in)
            mx["winding"] = max(mx["winding"], tm)
        out.append({"lap": lap + 1, "water_c": round(tw, 1),
                    "winding_c": round(tm, 1)})
        if lap == n_laps // 2 - 1:          # driver change, 180 s, no load
            for _ in range(180):
                q_rad = core_conductance(V_FAN if fan else 0.0) * (tw - t_air)
                tw -= q_rad / C_LOOP
                tm += (-(tm - tw) / R_TH_WINDING) / C_WINDING
    FLOW_LPM = keep
    return {"laps": out, "max_c": {k: round(v, 1) for k, v in mx.items()},
            "losses": mean, "t_air_c": t_air, "k_ram": k_ram, "fan": fan,
            "core_w_per_k": {f"{v} m/s": round(core_conductance(v), 1)
                             for v in (1.0, V_FAN, 4.0, 6.0)}}


def cooling_options():
    """The radiators that fit the sidepod (or nearly), compared on the
    same endurance: the water's peak on a 30 C day."""
    keep = dict(CORE)
    out = []
    for name, w, h, d in (
            ("Setrab ProLine STD, 240 x 154 x 50 core (chosen)",
             0.154, 0.240, 0.050),
            ("Setrab ProLine SLM 250-14 (53-10745), 250 x 122 x 31 core",
             0.122, 0.250, 0.031),
            ("Setrab ProLine STD 125, 210 x 193 x 50 core (193 across: "
             "does not fit the 172-177 mm sidepod)", 0.193, 0.210, 0.050)):
        CORE.update(w=w, h=h, d=d)
        out.append({"radiator": name, "water_max_c":
                    cooling_endurance()["max_c"]["water"]})
    CORE.update(keep)
    return out


def cooling_report():
    base = cooling_endurance()
    return {
        "what": "one of two identical circuits: one AMK 2WD unit (two "
                "channels) and the two motors of one side; generator model",
        "assumptions": {"iron_loss_w_at_12000rpm": P_IRON_RATED,
                        "iron_exp": IRON_EXP,
                        "inverter_idle_w_channel": INV_IDLE_W,
                        "core": CORE, "k_ram": K_RAM, "v_fan_m_s": V_FAN,
                        "loop_heat_capacity_j_k": round(C_LOOP),
                        "winding_r_th_k_w (from S1 at stall)":
                            round(R_TH_WINDING, 3),
                        "winding_c_j_k": C_WINDING},
        "flow_lpm": FLOW_LPM,
        "endurance_30c": base,
        "endurance_25c": cooling_endurance(t_air=25.0)["max_c"],
        "endurance_35c": cooling_endurance(t_air=35.0)["max_c"],
        "no_fan_30c": cooling_endurance(fan=False)["max_c"],
        "half_ram_30c": cooling_endurance(k_ram=K_RAM / 2)["max_c"],
        "radiators": cooling_options(),
        "pump": pump(),
        "limits": {"motor_flow_temp_c": MOTOR_FLOW_TEMP_MAX,
                   "inverter_plate_c": INV_PLATE_MAX,
                   "inverter_flow_temp_rated_c": INV_FLOW_TEMP_RATED,
                   "winding_c": T_WINDING_MAX},
    }


# --- the pump against the loop ----------------------------------------------
def _hose_bar(q_lpm, d, length):
    v = q_lpm / 60000.0 / (math.pi * d * d / 4)
    re = RHO_W * v * d / 0.00065
    f = 0.316 * re ** -0.25            # Blasius, smooth hose
    return f * length / d * RHO_W * v * v / 2 / 1e5


HOSE_MAIN = (0.0127, 3.5)   # 1/2 in bore, m with fittings: radiator, pump,
#                             cold plate and back
HOSE_BRANCH = (0.0095, 3.5)  # 3/8 in, each motor's flow and return (the
#                              longer, rear one)


def loop_drop_bar(q_lpm):
    """The circuit's pressure drop (bar) at q: the main run in 1/2 in hose,
    each motor's in 3/8 in at half the flow, the cold plate (ASSUMED 0.25
    bar at 10 L/min: AMK give the flow and 1.5 bar as the circuit's
    pressure, not the plate's drop), the motor jackets (ASSUMED 0.10 bar at
    4 L/min), the core (ASSUMED 0.05 bar at 10 L/min). Quadratic in q about
    the assumed points."""
    hose = _hose_bar(q_lpm, *HOSE_MAIN) + _hose_bar(q_lpm / 2, *HOSE_BRANCH)
    plate = 0.25 * (q_lpm / 10.0) ** 2
    jackets = 0.10 * (q_lpm / 2 / 4.0) ** 2
    core = 0.05 * (q_lpm / 10.0) ** 2
    return hose + plate + jackets + core


# Davies Craig EBP40 24 V (9041): 37 L/min free, 35.5 at 0.10 bar, 0.85 bar
# shut-off (Davies Craig spec table); between, a straight line (ASSUMED).
PUMP_CURVE = [(0.0, 0.85), (35.5, 0.10), (37.0, 0.0)]


def pump_head(q):
    for (q0, h0), (q1, h1) in zip(PUMP_CURVE, PUMP_CURVE[1:]):
        if q <= q1:
            return h0 + (h1 - h0) * (q - q0) / (q1 - q0)
    return 0.0


def pump():
    lo, hi = 0.0, 37.0
    for _ in range(60):
        q = (lo + hi) / 2
        if pump_head(q) > loop_drop_bar(q):
            lo = q
        else:
            hi = q
    return {"pump": "Davies Craig EBP40 24 V (9041)", "flow_lpm": round(q, 1),
            "drop_bar": round(loop_drop_bar(q), 3),
            "inverter_lpm": round(q, 1), "each_motor_lpm": round(q / 2, 1),
            "ok": q >= INV_FLOW and q / 2 >= MOTOR_FLOW_MIN}


FLOW_LPM = pump()["flow_lpm"]


# --- the LV system -----------------------------------------------------------
# (name, W while driving, W standing with the TS on, source)
LV_LOADS = [
    ("TSAC fans, 4 x San Ace 9HV0924P1G001", 240.0, 0.0,
     "60 W each rated; off standing (the VCU runs them on the cells' "
     "temperature)"),
    ("radiator fans, 2 x San Ace 9GV1424P1G001", 110.4, 0.0,
     "55.2 W each rated (Sanyo Denki); off standing below 35 C water"),
    ("coolant pumps, 2 x Davies Craig EBP40 24 V", 2 * 24 * 1.6, 2 * 24 * 1.0,
     "2.5 A max; ~1.6 A at the loop's drop (ASSUMED)"),
    ("inverter logic, 2 x AMK 2WD (4 channels)", 4 * 24 * 0.5, 4 * 24 * 0.4,
     "<= 500 mA per inverter at 24 V (PDK_205481)"),
    ("AIR coils, precharge relay", 2 * 8.0 + 2.0, 2 * 8.0 + 2.0,
     "~8 W an EV200-class AIR holding (ASSUMED)"),
    ("VCU AEM VCU200 + dash AiM MXS 1.3 (via the 24-12 V DC-DC)",
     12 * 0.6 + 12 * 0.4, 12 * 0.6 + 12 * 0.4,
     "AiM 400 mA; VCU ~0.6 A (ASSUMED)"),
    ("AMS master, IMD, BSPD, SDC, TSAL, brake light, sensors", 20.0, 15.0,
     "IMD ~2 W; the rest ASSUMED"),
]
DCDC_EFF = 0.90          # 24 -> 12 V converter (ASSUMED)
ENDURANCE_S = 1330.0     # 22 laps (laptime.json's ~1321 s) and margin
STANDING_S = 900.0       # staging, the driver change, the queue: TS on
LFP_CELL = {"name": "A123 ANR26650M1B", "v_nom": 3.3, "ah": 2.5,
            "mass_g": 76.0, "i_cont_a": 52.0, "d_mm": 25.96, "l_mm": 65.15,
            "source": "Lithium Werks 26650 Power Cell data sheet 080322 "
                      "(scratch/fs_ev/vendor/a123_26650/)"}
LV_SERIES = 8            # 8s LFP: 26.4 V nominal, 28.8 V full, 20 V empty:
#                          the AMK logic's 24 V +-15 % holds over 22-28 V


def lv_budget():
    drive = sum(r[1] for r in LV_LOADS)
    stand = sum(r[2] for r in LV_LOADS)
    wh = (drive * ENDURANCE_S + stand * STANDING_S) / 3600.0
    wh_req = wh / 0.8       # 80 % depth of discharge
    rows = []
    for p in (2, 3, 4, 5, 6):
        ah = p * LFP_CELL["ah"]
        e = LV_SERIES * LFP_CELL["v_nom"] * ah
        cells = LV_SERIES * p
        rows.append({"config": f"{LV_SERIES}s{p}p", "wh": round(e, 0),
                     "cells_kg": round(cells * LFP_CELL["mass_g"] / 1000, 2),
                     "i_peak_a": round(drive / (LV_SERIES * 3.0), 1),
                     "i_cont_a": p * LFP_CELL["i_cont_a"],
                     "enough": e >= wh_req})
    pick = [r for r in rows if r["enough"]][0]
    # the alternative: a DC-DC from the TS (after the AIRs, inside the
    # energy the officials' logger counts) and a small battery for the TS-off
    # state
    e_ts_kwh = drive * ENDURANCE_S / 3600.0 / 1000.0 / 0.92
    return {"loads": [{"what": r[0], "drive_w": round(r[1], 1),
                       "standing_w": round(r[2], 1), "why": r[3]}
                      for r in LV_LOADS],
            "drive_w": round(drive, 1), "standing_w": round(stand, 1),
            "endurance_wh": round(wh, 1), "required_wh_at_80pct_dod":
                round(wh_req, 1), "options": rows, "chosen": pick,
            "fans_rated_w_t_11_11_1": 240.0 + 110.4,
            "dcdc_alternative": {
                "ts_energy_kwh_endurance": round(e_ts_kwh, 3),
                "vs_scored_kwh": 3.0,
                "note": "a TS-fed DC-DC would add this to the energy the "
                        "logger counts (D 9 efficiency) to save ~2 kg of "
                        "cells; the battery carries it instead"}}


# --- the harness ---------------------------------------------------------------
# kg per metre (generator estimates from the conductors' copper, the
# insulation, the braid and the jacket, where the vendor gives none)
CABLE = {
    "hv_dc_16": {"what": "Coroplast 9-2611 FHLR2GCB2G 16 mm2, orange, "
                 "shielded, single core", "od_mm": 10.2, "kg_m": 0.221,
                 # Coroflex's technical information 9-2611 / 16 mm2
                 # (index A13, 2020-04-01), page 2/5: "Bend radius: min. 3
                 # x cable dia static installation, min. 6 x dynamic";
                 # nothing here moves. The sheet does not say where the
                 # radius is measured: READ at the inside of the bend, the
                 # stricter (its axis then runs on 35.7)
                 "bend_fixed_mm": 3.0 * 10.2, "bend_moving_mm": 6.0 * 10.2,
                 "source": "Coroflex TI 9-2611 / 16 mm2, A13 (2020-04-01), "
                 "p. 2/5",
                 "why": "ca. 221 g/m (the same sheet, p. 2/5)"},
    # each motor's three phases: LAPP OLFLEX HV EV T6 FHLR2GCB2G 1x4,
    # single-core screened (550000000806: OD 5.4 +-0.4, 85 kg/km, LAPP's
    # data sheet), laid as a trefoil (2.155 x the core: 11.6 mm across);
    # each core bends no tighter than 4 x its OD fixed (LAPP) and 8 x
    # where it moves (Coroplast's FHLR2GCB2G sheets' unfixed laying: the
    # factor, applied to LAPP's OD)
    "hv_phase": {"what": "3 x LAPP OLFLEX HV EV T6 FHLR2GCB2G 1x4 mm2 "
                 "(550000000806), screened, orange, in a trefoil",
                 "od_mm": 11.6, "kg_m": 0.255, "core_od_mm": 5.4,
                 "bend_fixed_mm": 4.0 * 5.4, "bend_moving_mm": 8.0 * 5.4,
                 "why": "3 x 85 kg/km (LAPP's data sheet); the trefoil's "
                 "diameter 2.155 x the core's"},
    "lv_trunk": {"what": "LV trunk: ~30 cores 0.5-1.5 mm2 (FLRY-B), "
                 "DR-25 sleeve", "od_mm": 14.0, "kg_m": 0.30,
                 "why": "estimate"},
    "lv_branch": {"what": "LV branch: 4-8 cores, DR-25 sleeve",
                  "od_mm": 7.0, "kg_m": 0.07, "why": "estimate"},
    "hose": {"what": "3/8 in (9.5 mm) silicone coolant hose, water-filled",
             "od_mm": 16.5, "kg_m": 0.24,
             "why": "silicone 0.17 kg/m (Samco-class 3/8 in) + 0.071 kg/m "
                    "of water"},
}


if __name__ == "__main__":
    import json
    print(json.dumps({"pump": pump(), "cooling": cooling_report(),
                      "lv": lv_budget()}, indent=1)[:6000])
