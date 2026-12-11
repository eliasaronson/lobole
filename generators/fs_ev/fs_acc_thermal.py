# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The accumulator's cooling, row by row (generator model, not the app):

    tools/nix-run "python3 generators/fs_ev/fs_acc_thermal.py"

writes scratch/fs_ev/accumulator_thermal.json (~1 min). The geometry is
fs_accumulator's (the cell bank, the slotted walls, the fans); the duty is
fs_laptime's endurance (pack C, the power map, regen-first braking) run
again with the pack split into the rows the air passes in turn, so the last
rows see air the first ones have warmed. fs_laptime itself holds every cell
at 30 C air and 0.10 W/K (its HA_FORCED); this model is what checks that.

1. The air path: four fans (their catalogue curve) against the system's
   pressure drop (fan inlets, the bay, four slotted walls, fifteen rows of
   an in-line bank, the outlet), solved for the flow.
2. The cells' conductance to the air at that flow: two correlations for an
   in-line bank with the cans almost touching along the lane, the lower one
   is the design value (the other the upper bound).
3. Endurance with rows: each row a lumped mass per cell; the air marches
   through the rows (each an exchanger at the row's cell temperature); the
   power map's derate (POWER_MAP 50 -> 58 C) applied on the hottest row at
   each lap's start, the lap re-solved at the derated power.

Every assumption is a named constant here, marked ASSUMPTION where it is one.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)

import fs_spec as S            # noqa: E402
import fs_accumulator as A     # noqa: E402
import fs_laptime as LT        # noqa: E402

# --- air at the film temperature (~40 C), sea level -------------------------
RHO, MU_AIR, K_AIR, CP_AIR, PR = 1.127, 1.91e-5, 0.0271, 1007.0, 0.71

# --- the fan: Sanyo Denki San Ace 92 9HV0924P1G001 (24 V; the same curve as
# the 12 V 9HV0912P1G001), catalogue C1126B002 p. 136 (scratch/fs_ev/vendor/
# sanace_92hv38/): 5.1 m^3/min free, 1100 Pa shut-off, 60 W at 100 % PWM.
# The 100 % curve READ OFF THE CHART (m^3/min, Pa), +-5 % in pressure.
FAN_CURVE = [(0.0, 1100.0), (0.5, 1000.0), (1.0, 900.0), (1.5, 810.0),
             (2.0, 720.0), (2.5, 630.0), (3.0, 540.0), (3.5, 450.0),
             (4.0, 340.0), (4.5, 210.0), (5.1, 0.0)]
FAN_W = 60.0           # rated input at 100 % duty (catalogue)


def fan_q(dp, duty=1.0):
    """One fan's flow (m^3/s) at a static pressure dp (Pa); a lower duty
    scales the curve by the fan laws (speed ~ duty above 30 %: Q ~ n,
    p ~ n^2), the chart's 50 % line within a few per cent."""
    n = max(duty, 0.3)
    dp_ = dp / (n * n)
    for (q0, p0), (q1, p1) in zip(FAN_CURVE, FAN_CURVE[1:]):
        if p1 <= dp_ <= p0:
            q = q0 + (q1 - q0) * (p0 - dp_) / (p0 - p1)
            return q * n / 60.0
    return 0.0 if dp_ > FAN_CURVE[0][1] else FAN_CURVE[-1][0] * n / 60.0


# --- the bank (fs_accumulator) ---------------------------------------------
D = A.CELL_D / 1000.0              # the can (its maximum), m
ST = A.PT / 1000.0                 # across the air
SL = A.PL / 1000.0                 # along it
N_ROWS = 3 * A.ROWS                # 15 rows in series
N_COLS = 2 * A.COLS                # 16 columns abreast
H = A.BARE_H / 1000.0              # the can in the air, a layer
FACE = N_COLS * ST * H * A.LAYERS  # the bank's frontal area, m^2
AREA_CELL = math.pi * D * H        # a can's surface in the air
SLEEVE_R = 0.10e-3 / 0.19 / AREA_CELL   # K/W: the cell's PVC sleeve,
#                                     ASSUMPTION 0.10 mm at 0.19 W/m K

# losses outside the bank (K on the velocity named), ASSUMPTION each
K_INLET = 1.5          # lid opening + finger guard, on the opening's speed
K_FAN_EXIT = 1.0       # the fans' discharge dumped into the bay
K_SLOT = 1.5           # a slotted wall: contraction + expansion, on the
#                        slots' speed (partition, two cross walls)
K_OUTLET = 1.5         # the rear wall's slots: contraction + exit


def slot_area():
    return sum((b - a) * (z1 - z0) for a, b, z0, z1 in A.rear_slots()) / 1e6


def bank_dp(q):
    """The bank's pressure drop at flow q (m^3/s), two ways; the larger is
    used. Jakob's in-line correlation (as in Holman, Heat Transfer, sec.
    6-5), and the lane as a channel (Dh = 2 x lane) with a sudden
    expansion and contraction at every row, where the lane opens into the
    pocket between two cans. Both are past their data here (the cans are
    0.95 mm apart along the lane): the cooling test measures it."""
    v_max = q / FACE * ST / (ST - D)
    re = RHO * v_max * D / MU_AIR
    a, b = ST / D, SL / D
    f_j = (0.044 + 0.08 * b / (a - 1.0) ** (0.43 + 1.13 / b)) * re ** -0.15
    dp_j = 4.0 * f_j * N_ROWS * 0.5 * RHO * v_max ** 2
    dh = 2.0 * (ST - D)
    re_c = RHO * v_max * dh / MU_AIR
    f_c = 0.316 * re_c ** -0.25 if re_c > 2300 else 96.0 / re_c
    sigma = (ST - D) / ST
    k_row = (1.0 - sigma) ** 2 + 0.5 * (1.0 - sigma)
    dp_c = (f_c * N_ROWS * SL / dh + N_ROWS * k_row) * 0.5 * RHO * v_max ** 2
    return {"v_face": v_max * (ST - D) / ST, "v_max": v_max, "re_max": re,
            "jakob_pa": dp_j, "channel_pa": dp_c, "pa": max(dp_j, dp_c)}


SERIES_EFF = 0.9       # ASSUMPTION: a stacked pair gives 0.9 of twice one
#                        fan's pressure (no straightener between them)


def system_dp(q, n_pos=None):
    n_pos = n_pos or A.FAN["positions"]
    a_in = n_pos * math.pi / 4 * (A.FAN_HOLE / 1000.0) ** 2
    a_fan = n_pos * math.pi / 4 * (0.092 ** 2 - 0.040 ** 2)
    a_slot = slot_area()
    dyn = lambda v: 0.5 * RHO * v * v          # noqa: E731
    rows = {"inlets": K_INLET * dyn(q / a_in),
            "fan_exit": K_FAN_EXIT * dyn(q / a_fan),
            "walls": 3 * K_SLOT * dyn(q / a_slot),
            "outlet": K_OUTLET * dyn(q / a_slot),
            "bank": bank_dp(q)["pa"]}
    rows["total"] = sum(rows.values())
    return rows


def operating_point(n_pos=None, n_ser=None, duty=1.0):
    """The flow where n_pos fan positions (n_ser fans stacked at each)
    meet the system's curve."""
    n_pos = n_pos or A.FAN["positions"]
    n_ser = n_ser or A.FAN["stacked"]
    k_ser = 1.0 if n_ser == 1 else n_ser * SERIES_EFF
    lo, hi = 1e-4, 0.4
    for _ in range(80):
        q = (lo + hi) / 2.0
        if n_pos * fan_q(system_dp(q, n_pos)["total"] / k_ser, duty) > q:
            lo = q
        else:
            hi = q
    q = (lo + hi) / 2.0
    sd = system_dp(q, n_pos)
    return {"q_m3s": q, "q_l_s": round(q * 1000.0, 1),
            "dp_pa": round(sd["total"], 0),
            "dp_rows_pa": {k: round(v, 1) for k, v in sd.items()},
            "per_position_m3_min": round(q / n_pos * 60.0, 2),
            "bank": {k: round(v, 2) for k, v in bank_dp(q).items()},
            "positions": n_pos, "stacked": n_ser, "duty": duty,
            "fan_power_w": round(n_pos * n_ser * FAN_W * duty ** 3, 0)}


def conductance(q):
    """A cell's conductance to the air (W/K) at flow q, two ways:
    Zukauskas' in-line bank (Nu = 0.27 Re^0.63 Pr^0.36, Re_max 1e3-2e5, on
    the can's surface in the air), and the lane as a channel (Gnielinski,
    Dh = 2 x lane, on the same surface). The cans 0.95 mm apart along the
    lane shade each other's fore and aft faces, which Zukauskas' banks
    (pitches >= 1.25 D) do not; the lower of the two is the design value.
    Each with the sleeve in series."""
    b = bank_dp(q)
    v, re = b["v_max"], b["re_max"]
    nu_z = 0.27 * re ** 0.63 * PR ** 0.36
    h_z = nu_z * K_AIR / D
    dh = 2.0 * (ST - D)
    re_c = RHO * v * dh / MU_AIR
    if re_c > 3000:
        f = (0.790 * math.log(re_c) - 1.64) ** -2
        nu_c = (f / 8) * (re_c - 1000) * PR / (
            1 + 12.7 * math.sqrt(f / 8) * (PR ** (2 / 3) - 1))
    else:
        nu_c = 7.54
    h_c = nu_c * K_AIR / dh
    g = lambda h: 1.0 / (1.0 / (h * AREA_CELL) + SLEEVE_R)   # noqa: E731
    return {"h_zukauskas": round(h_z, 1), "h_channel": round(h_c, 1),
            "g_zukauskas_w_k": round(g(h_z), 3),
            "g_channel_w_k": round(g(h_c), 3),
            "g_design_w_k": round(min(g(h_z), g(h_c)), 3),
            "re_max": round(re, 0), "re_channel": round(re_c, 0)}


# --- the rows: cells per row (fs_accumulator.cell_places) -------------------
def row_cells():
    """Cells in each of the 15 rows the air passes (both columns of
    sections, both layers)."""
    n = [0] * N_ROWS
    for k in range(A.SECTIONS):
        r, _ = A.section_rc(k)
        for (layer, i, j) in A.cell_places(A.cells_in_section(k)):
            n[r * A.ROWS + i] += 1
    assert sum(n) == A.CELLS
    return n


def derate(t):
    pm = S.POWER_MAP
    return min(1.0, max(0.0, (pm["derate_zero_c"] - t)
                        / (pm["derate_zero_c"] - pm["derate_start_c"])))


def run_lap(car, k, v, soc, temps, ncell, g, mdot_cp, uniform=False,
            t_air=None):
    """One lap's profile with the row model; returns the lap's figures and
    the new row temperatures (one per row, its cells alike)."""
    t_air = LT.T_AIR if t_air is None else t_air
    pk = car.pk
    c = LT.CELLS[pk["cell"]]
    mcp = c["mass_g"] * LT.CP_CELL
    temps = list(temps)
    t = e_out = e_regen = 0.0
    t_out_max = t_air
    for j in range(len(v) - 1):
        va, vb_ = v[j], v[j + 1]
        vm = max(0.5 * (va + vb_), 0.3)
        dt = LT.DS / vm
        a = (vb_ * vb_ - va * va) / (2 * LT.DS)
        f = car.m_eff * a + car.resist(vm)
        if f >= 0:
            p = min(f * vm / LT.ETA, LT.p_out_max(pk, soc, car.p_limit))
        else:
            p_wheel = min(-f, car.motor_force(vm)) * vm
            p = -min(p_wheel * LT.ETA, LT.p_regen_max(pk, soc))
        i = LT.pack_current(pk, soc, p)
        soc -= i * dt / 3600.0 / pk["ah"]
        ic = i / pk["n_p"]
        temps, t_o = _step(temps, ic, c, mcp, ncell, g, mdot_cp, dt, uniform,
                           t_air)
        t_out_max = max(t_out_max, t_o)
        if p >= 0:
            e_out += p * dt
        else:
            e_regen += -p * dt
        t += dt
    return {"t": t, "e_out_j": e_out, "e_regen_j": e_regen, "soc": soc,
            "temps": temps, "t_air_out_max": t_out_max}


def _step(temps, ic, c, mcp, ncell, g, mdot_cp, dt, uniform, t_air):
    out = []
    ta = t_air
    for tc, n in zip(temps, ncell):
        q = ic * ic * c["r_dc"] * LT.r_factor(tc)
        if uniform:
            q_out = g * (tc - t_air)
        else:
            ntu = n * g / mdot_cp
            t_next = tc - (tc - ta) * math.exp(-ntu)
            q_out = mdot_cp * (t_next - ta) / n
            ta = t_next
        out.append(tc + (q - q_out) * dt / mcp)
    return out, ta


def endurance_rows(g, q, p_kw=None, brake_frac=0.5, use_derate=True,
                   uniform=False, record=True, pk=None, ncell=None):
    """fs_laptime.endurance with the row model: pack C (or `pk`, its cells
    per row `ncell`)."""
    pm = S.POWER_MAP
    p_kw = p_kw or pm["endurance_kw"]
    pk = pk or LT.PACKS[2]
    assert pk["cell"] == "P50B"
    ncell = ncell or row_cells()
    mdot_cp = RHO * q * CP_AIR
    k = LT.track(LT.ENDURANCE_LAP)
    laps = int(round(LT.ENDURANCE_KM * 1000 / (len(k) * LT.DS)))
    soc = 1.0
    temps = [LT.T_START] * N_ROWS
    tot_t = e_out = e_regen = 0.0
    rows, derated_laps, t_hot_max, t_air_out_max = [], 0, 0.0, 0.0
    mcp = LT.CELLS["P50B"]["mass_g"] * LT.CP_CELL
    for lap in range(laps):
        f = derate(max(temps)) if use_derate else 1.0
        if f < 1.0:
            derated_laps += 1
        car = LT.Car(pk, p_kw * 1e3 * max(f, 0.05), mu=LT.MU * LT.MU_ENDURANCE,
                     brake_frac=brake_frac)
        v = LT.qss(car, k, soc=soc)
        r = run_lap(car, k, v, soc, temps, ncell, g, mdot_cp, uniform)
        soc, temps = r["soc"], r["temps"]
        tot_t += r["t"]
        e_out += r["e_out_j"]
        e_regen += r["e_regen_j"]
        t_hot_max = max(t_hot_max, max(temps))
        t_air_out_max = max(t_air_out_max, r["t_air_out_max"])
        if record:
            rows.append({"lap": lap + 1, "t_s": round(r["t"], 2),
                         "derate": round(f, 3), "soc": round(soc, 3),
                         "t_first_row_c": round(temps[0], 1),
                         "t_hottest_c": round(max(temps), 1),
                         "hottest_row": temps.index(max(temps)) + 1,
                         "t_mean_c": round(sum(t * n for t, n in zip(
                             temps, ncell)) / sum(ncell), 1),
                         "t_air_out_max_c": round(r["t_air_out_max"], 1)})
        if lap == laps // 2 - 1:      # driver change: no load, fans on
            dt = 1.0
            for _ in range(int(LT.DRIVER_CHANGE_S)):
                temps, _ = _step(temps, 0.0, LT.CELLS["P50B"], mcp, ncell, g,
                                 mdot_cp, dt, uniform, LT.T_AIR)
    e_used = e_out - 0.9 * e_regen
    return {"p_kw": p_kw, "brake_frac": brake_frac,
            "derate_on": use_derate, "uniform_air": uniform,
            "time_s": round(tot_t, 1),
            "e_scored_kwh": round(e_used / 3.6e6, 3), "soc_end": round(soc, 3),
            "t_hottest_max_c": round(t_hot_max, 1),
            "t_air_out_max_c": round(t_air_out_max, 1),
            "t_rows_end_c": [round(t, 1) for t in temps],
            "laps_derated": derated_laps, "laps": rows}


def pack_d(g_c, q_c):
    """Pack D (P50B 140s4p, eight sections; fs_laptime.PACKS[3]) against
    C on the row model. D is C's bank grown along the air: the same 16
    columns and two layers, 28 cells a row, 20 rows for C's 15 (the box
    1/3 longer, the sections' walls where C's are). The same fans: their
    operating point and the cells' conductance re-solved for the longer
    bank. Both at their lap-model best endurance maps (laptime.json) and
    C's design map, derate on."""
    global N_ROWS
    out = {"how": pack_d.__doc__.split("\n\n")[0].replace("\n", " ")}
    n0 = N_ROWS
    try:
        N_ROWS = n0 * 4 // 3
        op = operating_point()
        cond = conductance(op["q_m3s"])
        ncell = [A.CELLS * 4 // 3 // N_ROWS] * N_ROWS
        out["d_geometry"] = {"rows": N_ROWS, "cells_per_row": ncell[0],
                             "cells": sum(ncell)}
        out["d_operating_point"] = {"q_l_s": op["q_l_s"],
                                    "dp_pa": op["dp_pa"]}
        out["d_conductance_w_k"] = cond["g_design_w_k"]
        rows = []
        for p_kw, bf in ((35.0, 0.5), (50.0, 0.5), (45.0, 0.5)):
            r = endurance_rows(cond["g_design_w_k"], op["q_m3s"],
                               p_kw=p_kw, brake_frac=bf, record=False,
                               pk=LT.PACKS[3], ncell=ncell)
            rows.append({"pack": "D", "endurance_kw": p_kw,
                         "brake_frac": bf, "time_s": r["time_s"],
                         "hottest_c": r["t_hottest_max_c"],
                         "air_out_c": r["t_air_out_max_c"],
                         "laps_derated": r["laps_derated"],
                         "soc_end": r["soc_end"],
                         "e_scored_kwh": r["e_scored_kwh"],
                         "points": points(r)})
    finally:
        N_ROWS = n0
    for p_kw, bf in ((35.0, 0.5), (35.0, 0.4)):
        r = endurance_rows(g_c, q_c, p_kw=p_kw, brake_frac=bf, record=False)
        rows.append({"pack": "C", "endurance_kw": p_kw, "brake_frac": bf,
                     "time_s": r["time_s"],
                     "hottest_c": r["t_hottest_max_c"],
                     "air_out_c": r["t_air_out_max_c"],
                     "laps_derated": r["laps_derated"],
                     "soc_end": r["soc_end"],
                     "e_scored_kwh": r["e_scored_kwh"],
                     "points": points(r)})
    out["runs"] = rows
    return out


def points(r):
    """Endurance and efficiency points (D 9.4) on laptime.json's scoring
    assumptions (the winner's time and EF), so a derate's cost reads in
    points."""
    try:
        sa = json.load(open(os.path.join(S.out_dir(), "laptime.json")))[
            "scoring_assumptions"]
    except (OSError, KeyError, ValueError):
        return None
    t_min, ef_min = sa["tmin"]["end"], sa["ef_min"]
    efm = 2 * ef_min
    ef = r["time_s"] ** 2 * r["e_scored_kwh"]
    pe = LT.score(r["time_s"], t_min, 250, 1.5, 0.1)
    pf = 75 * ((efm - min(ef, efm)) / (efm - ef_min)) ** 2
    return {"endurance": round(pe, 1), "efficiency": round(pf, 1),
            "total": round(pe + pf, 1)}


def main():
    out = {"label": "generator model (no app): the accumulator's cooling "
           "row by row; every assumption is a constant in fs_acc_thermal.py",
           "geometry": {"rows": N_ROWS, "columns": N_COLS,
                        "layers": A.LAYERS, "pitch_across_mm": A.PT,
                        "pitch_along_mm": A.PL, "lane_mm": A.LANE,
                        "can_in_air_mm": A.BARE_H,
                        "bank_face_m2": round(FACE, 4),
                        "slot_area_per_wall_m2": round(slot_area(), 4),
                        "cells_per_row": row_cells()},
           "fan": {"model": A.FAN["name"], "curve_m3min_pa": FAN_CURVE,
                   "source": A.FAN["source"]}}
    op = operating_point()
    out["operating_point"] = op
    q = op["q_m3s"]
    cond = conductance(q)
    out["conductance"] = cond
    g = cond["g_design_w_k"]
    out["needed_w_k"] = S.ACCUMULATOR_PLAN["cooling_w_per_k_cell"]
    # the system curve and both fan counts, for the README's table
    out["system_curve"] = [{"q_l_s": ql, **{k: round(v, 0) for k, v in
                                           system_dp(ql / 1000.0).items()}}
                           for ql in (20, 30, 40, 50, 60, 70, 80)]
    # the lap model's own assumption, reproduced (validation of the loop)
    hf = LT.HA_FORCED
    out["validation_uniform_air"] = {
        k: v for k, v in endurance_rows(hf, q, uniform=True, use_derate=False,
                                        record=False).items()
        if k != "laps"}
    # the fans: the same four San Ace 9HV, arranged three ways
    opts = []
    for label, npos, nser in (("2 side by side", 2, 1),
                              ("4 side by side", 4, 1),
                              ("2 stacks of 2 (design)", 2, 2),
                              ("1 stack of 2 (a stack lost)", 1, 2)):
        o = operating_point(npos, nser)
        c_ = conductance(o["q_m3s"])
        r_ = endurance_rows(c_["g_design_w_k"], o["q_m3s"], record=False)
        r0 = endurance_rows(c_["g_design_w_k"], o["q_m3s"], use_derate=False,
                            record=False)
        opts.append({"fans": label, "count": npos * nser,
                     "q_l_s": o["q_l_s"], "dp_pa": o["dp_pa"],
                     "fan_power_w": o["fan_power_w"],
                     "g_design_w_k": c_["g_design_w_k"],
                     "hottest_no_derate_c": r0["t_hottest_max_c"],
                     "air_out_c": r0["t_air_out_max_c"],
                     "hottest_with_derate_c": r_["t_hottest_max_c"],
                     "laps_derated": r_["laps_derated"],
                     "derate_cost_s": round(r_["time_s"] - r0["time_s"], 1)})
    out["fan_options"] = opts
    runs = {}
    for name, kw in (("design: rows, derate on", {}),
                     ("rows, no derate (what the AMS would see)",
                      {"use_derate": False}),
                     ("upper conductance (Zukauskas), derate on",
                      {"g_over": cond["g_zukauskas_w_k"]}),
                     ("air and start at 35 C, derate on", {"t35": True})):
        gg = kw.pop("g_over", g)
        t35 = kw.pop("t35", False)
        if t35:
            t0 = (LT.T_START, LT.T_AIR)
            LT.T_START = LT.T_AIR = 35.0
        r = endurance_rows(gg, q, **kw)
        if t35:
            LT.T_START, LT.T_AIR = t0
        r["g_w_k"], r["q_l_s"] = gg, round(q * 1000, 1)
        r["points"] = points(r)
        runs[name] = r
        print(f"{name}: {r['time_s']} s, hottest {r['t_hottest_max_c']} C, "
              f"air out {r['t_air_out_max_c']} C, derated laps "
              f"{r['laps_derated']}, points {r['points']}")
    # the power map's endurance limit, with the rows and the derate: the
    # lap model chose 35 kW on 0.10 W/K and uniform 30 C air
    maps = []
    for p_kw in (30.0, 35.0, 40.0, 45.0):
        r = endurance_rows(g, q, p_kw=p_kw, record=False)
        maps.append({"endurance_kw": p_kw, "time_s": r["time_s"],
                     "hottest_c": r["t_hottest_max_c"],
                     "laps_derated": r["laps_derated"],
                     "e_scored_kwh": r["e_scored_kwh"],
                     "soc_end": r["soc_end"], "points": points(r)})
    out["map_sweep_with_derate"] = maps
    out["pack_d"] = pack_d(g, q)
    for r in out["pack_d"]["runs"]:
        print("pack", r["pack"], r["endurance_kw"], "kW:", r["time_s"], "s,",
              "hottest", r["hottest_c"], "C, derated laps",
              r["laps_derated"], "points", r["points"])
    base = runs["rows, no derate (what the AMS would see)"]
    des = runs["design: rows, derate on"]
    out["runs"] = runs
    out["derate_cost_s"] = round(des["time_s"] - base["time_s"], 1)
    out["derate_cost_points"] = (
        round(des["points"]["total"] - base["points"]["total"], 1)
        if des.get("points") and base.get("points") else None)
    out["laptime_reference"] = "scratch/fs_ev/laptime.json pack C, 35 kW, " \
        "brake_frac 0.5: 1321.1 s, mean cell 50.3 C (uniform 30 C air, " \
        "0.10 W/K)"
    print(f"operating point {op['q_l_s']} L/s at {op['dp_pa']} Pa; "
          f"G {cond}")
    out_dir = S.out_dir()
    os.makedirs(out_dir, exist_ok=True)
    p = os.path.join(out_dir, "accumulator_thermal.json")
    with open(p, "w") as fh:
        json.dump(out, fh, indent=1)
    print("receipt:", os.path.relpath(p, ROOT)
          if os.path.abspath(p).startswith(ROOT + os.sep) else p)


if __name__ == "__main__":
    main()
