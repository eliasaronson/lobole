# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""T 2.9.3 / IN 7.1: the tilt test as the rules run it. No app.

IN 7.1.1 "The Tilt Test is conducted with the tallest driver fully
strapped in normal driving position." IN 7.1.2 "... with all vehicle
fluids at their maximum fill level." IN 7.1.3 "The vehicle is placed upon
the tilt table and to an angle of 60 deg ... all wheels must remain in
contact with the tilt table surface."

What the app weighs the car as (car_mass: its total with the driver, its
mass groups), changed to the test's car:

- the driver: the model's driver is Percy-sized (T 4.3's 95th percentile
  male; fs_car.build_driver) but weighs fs_spec.DRIVER_KG (75 kg, the
  team's typical driver, which the mass budget is judged on). The tallest
  driver is taken as the 95th percentile male: the Hybrid III 95th
  percentile male dummy's 101.3 kg (Humanetics / NHTSA 49 CFR 572 subpart O:
  223 lb, 188 cm standing), with his kit (helmet, suit, gloves, boots) 3.2
  kg (ESTIMATE). His centre of mass is the model's driver's, which is
  already his size.
- the fluids at maximum fill that the model does not weigh (`FLUIDS`): the
  hoses carry their coolant (fs_systems' kg/m) and the radiators theirs
  (Setrab's mass with 0.35 L), the brake lines their fluid (fs_brakes);
  the header tanks, the catch cans (full: their maximum fill), the motors'
  jackets, the inverters' cold plates, the brake reservoirs and the
  planetaries' oil are added here, each at its part's centre of mass.
- the roll the springs and tires allow (`roll_model`): the table is a
  lateral acceleration of tan 60 = 1.73 g on a car loaded by cos 60 =
  0.5 g. The body rolls about its roll axis against the springs (fs_dynamics.SETUP's
  springs through the motion ratio) and the ARBs (each bar's
  torsion stiffness times the square of its twist per degree of roll, the
  app's, suspension.json), the normal load acting on the rolled body
  (the m g d phi term); the tires compress (Hoosier's 114 N/mm, fs_spec)
  and deflect sideways (lateral stiffness 100 N/mm a tire, ESTIMATE; at
  the limit one tire an axle carries the axle's side load); every
  displacement moves weight toward the downhill wheels. An axle's uphill
  wheel lifts when the axle's load transfer reaches half its normal load;
  the row passes when neither does at 60 deg, and says the angle at which
  the first would (and the rigid car's, for comparison).

Linear in roll (small angles about the static pose); the dampers' bump
stops and the droop limit are not in it: at the limit the uphill wheel
hangs on its spring, whose preload is not modelled.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "scratch",
                   "fs_ev")
G = 9.81

# the tallest driver (see above)
DRIVER_95_KG = 101.3          # Hybrid III 95th percentile male (49 CFR 572 O)
DRIVER_KIT_KG = 3.2           # helmet 1.4, suit 1.0, boots 0.5, gloves 0.3
#                               (ESTIMATE)
# Fluids at their maximum fill that the mass model does not weigh: (part
# name prefix, litres per part, kg/L, what). Water 0.997, DOT 4 1.05,
# gear oil 0.87.
FLUIDS = [
    ("Header tank", 0.2, 0.997, "coolant: the header tank full "
     "(fs_systems: 0.2 L; the part weighs its 6061 only)"),
    ("Coolant catch can", 0.5, 0.997, "coolant: the catch can at its "
     "maximum fill, full (OBP 0.5 L; bought mass dry)"),
    ("Brake reservoir", None, 1.05, "DOT 4 in the remote reservoir to its "
     "brim (fs_controls.RESERVOIR, 36 x 60 mm, 80 % of its height)"),
]
# Fluids inside parts weighed dry, at their own points (litres, kg/L):
JACKET_L = 0.1                # each motor's water jacket (fs_systems_calc
#                               WATER_L: two jackets 0.2 L a circuit)
COLD_PLATE_L = 0.1            # each circuit's inverter cold plate (the same)
GEAR_OIL_L = 0.05             # each planetary's oil (ESTIMATE)

# rates: the springs and bars are fs_dynamics.SETUP's (spring_n_mm,
# arb_roll_stiffness)


def spring_n_mm(axle):
    import fs_dynamics as DY
    return DY.SPRING[DY.SETUP[axle]["spring"]]["k_n_mm"]


TIRE_K_N_MM = 114.0           # Hoosier 43075 at 10 psi (fs_spec TIRE_BOUGHT)
TIRE_LAT_N_MM = 100.0         # lateral, a 10 in FS slick (ESTIMATE)
STEEL_G_MPA = 80000.0         # 4130's shear modulus
UNSPRUNG_SUSP_SHARE = 0.35    # of the suspension system's mass: the
#                               wishbones', tie rods' and pushrods' outboard
#                               halves, the outboard joints (ESTIMATE)


def _part_points(rows, prefix):
    """(mass, centre) of every mass row whose part name starts with
    `prefix` (one per occurrence: a mirrored pair is two)."""
    out = []
    for r in rows or []:
        if not str(r.get("part", "")).startswith(prefix):
            continue
        m = sum(b[0] for b in r["bodies"])
        if m <= 0:
            continue
        c = sum(b[0] * np.asarray(b[1], float) for b in r["bodies"]) / m
        out.append(c)
    return out


def fluids(rows, mass):
    """Every fluid added, with its point: [(what, kg, [x, y, z])]."""
    import fs_hardpoints as H
    import fs_controls as CT
    out, missing = [], []
    for prefix, litres, rho, what in FLUIDS:
        if litres is None:      # the brake reservoir, from its size
            d_, h_ = CT.RESERVOIR
            litres = math.pi / 4 * d_ ** 2 * h_ * 0.8 * 1e-6
        pts = _part_points(rows, prefix)
        if not pts:
            missing.append(prefix)
        for c in pts:
            out.append((what, litres * rho, c))
    for axle in ("front", "rear"):
        wc = np.asarray(H.corner(axle, H.load()["solution"][axle])["WC"],
                        float)
        for sgn in (1.0, -1.0):
            c = wc * np.array([1.0, sgn, 1.0])
            out.append(("coolant: the motor's water jacket", JACKET_L * 0.997,
                        c))
            out.append(("oil: the planetary (ESTIMATE)", GEAR_OIL_L * 0.87,
                        c))
    inv = (mass.get("by_system") or {}).get("systems: inverters")
    if inv:
        for sgn in (1.0, -1.0):
            c = np.asarray(inv["cog_mm"], float)
            out.append(("coolant: an inverter cold plate", COLD_PLATE_L
                        * 0.997, c))
    else:
        missing.append("systems: inverters (the cold plates' place)")
    return out, missing


def arb_roll_stiffness(axle):
    """N mm / rad of body roll from the ARB: fs_dynamics' (the solid bar
    of SETUP, G J / L times the square of its twist per radian of roll at
    the arm's hole, the twist the app's, suspension.json)."""
    import fs_dynamics as DY
    I = DY.inputs()
    st = DY.SETUP[axle]
    k, tw = DY.bar_roll_stiffness(I, axle, st["bar_mm"], st["hole_mm"])
    return k, {"bar_d_mm": st["bar_mm"], "hole_mm": st["hole_mm"],
               "length_mm": round(I["ax"][axle]["bar_length_mm"], 1),
               "twist_deg_per_deg_roll": round(tw, 3),
               "source": "fs_dynamics.SETUP"}


def axle_data(mass):
    """Per axle: track, roll centre height, roll stiffnesses (N mm/rad)."""
    import fs_hardpoints as H
    import fs_spec as S
    out = {}
    rec = S.read_stage_data("suspension") or {"axles": {}}
    for axle, t in (("front", S.TRACK_F_MM), ("rear", S.TRACK_R_MM)):
        met = rec["axles"].get(axle, {}).get("metrics", {})
        mr = (met.get("motion_ratio") or {}).get("app") or \
            H.TARGETS[axle]["motion_ratio"][0]
        rc = (met.get("rc_height_mm") or {}).get("app") or \
            H.load()["ACHIEVED"][axle]["detail"]["rc_height_mm"]
        kw = spring_n_mm(axle) * mr ** 2
        k_spring = kw * t ** 2 / 2.0
        k_arb, arb = arb_roll_stiffness(axle)
        out[axle] = {"track_mm": t, "rc_height_mm": rc,
                     "motion_ratio": mr, "wheel_rate_n_mm": kw,
                     "k_springs": k_spring, "k_arb": k_arb,
                     "k_susp": k_spring + k_arb,
                     "k_tires": TIRE_K_N_MM * t ** 2 / 2.0, "arb": arb}
    return out


def roll_model(m, cg, mu, hu, ax, theta_deg, wheelbase, rigid=False):
    """Each axle's load transfer over half its normal load on the table at
    `theta_deg` (>= 1: its uphill wheel lifts). m kg, cg [x, y, z] mm, mu
    unsprung kg per axle {front, rear}, hu their height (mm)."""
    th = math.radians(theta_deg)
    ay, gn = G * math.sin(th), G * math.cos(th)
    x, z = cg[0], cg[2]
    fr = {"front": (wheelbase - x) / wheelbase, "rear": x / wheelbase}
    mi = {a: m * fr[a] for a in fr}
    ms = m - sum(mu.values())
    hs = (m * z - sum(mu[a] * hu for a in mu)) / ms
    xs = (m * x - sum(mu[a] * (0.0 if a == "front" else wheelbase)
                      for a in mu)) / ms
    fs_ = {"front": (wheelbase - xs) / wheelbase, "rear": xs / wheelbase}
    msi = {a: ms * fs_[a] for a in fs_}
    hra = (ax["front"]["rc_height_mm"] * fs_["front"]
           + ax["rear"]["rc_height_mm"] * fs_["rear"])
    dd = hs - hra
    out = {}
    if rigid:
        for a in ("front", "rear"):
            t = ax[a]["track_mm"]
            dF = mi[a] * ay * (msi[a] / mi[a] * hs + mu[a] / mi[a] * hu) / t
            out[a] = dF / (mi[a] * gn / 2.0)
        return out, {"phi_body_deg": 0.0}
    K = ax["front"]["k_susp"] + ax["rear"]["k_susp"]
    den = K - ms * gn * dd
    if den <= 0:
        return {a: float("inf") for a in ax}, {"phi_body_deg": float("inf")}
    phi = ms * ay * dd / den                       # rad
    phit = {a: 0.0 for a in ax}
    for _ in range(50):
        new = {}
        for a in ("front", "rear"):
            t = ax[a]["track_mm"]
            hi = (msi[a] * hs + mu[a] * hu) / mi[a]
            ylat = mi[a] * ay / TIRE_LAT_N_MM       # one tire an axle
            # the axle's springs' share of the body's roll moment, the
            # sprung side force through its roll centre, the unsprung
            # masses', and the normal load on what the tires' side
            # deflection and compression moved downhill
            M = (ax[a]["k_susp"] * phi
                 + msi[a] * ay * ax[a]["rc_height_mm"]
                 + mu[a] * ay * hu
                 + mi[a] * gn * (ylat + hi * phit[a]))
            dF = M / t
            new[a] = (dF, 2.0 * dF / TIRE_K_N_MM / t)
        done = max(abs(new[a][1] - phit[a]) for a in ax) < 1e-9
        phit = {a: new[a][1] for a in ax}
        if done:
            break
    for a in ("front", "rear"):
        out[a] = new[a][0] / (mi[a] * gn / 2.0)
    return out, {"phi_body_deg": math.degrees(phi),
                 "phi_tires_deg": {a: round(math.degrees(phit[a]), 3)
                                   for a in phit}}


def _tip_angle(fn):
    lo, hi = 1.0, 89.0
    if max(fn(hi).values()) < 1.0:
        return hi
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if max(fn(mid).values()) >= 1.0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def tilt(mass, rows=None, angle_deg=60.0):
    """The tilt test (T 2.9.3, IN 7.1) from the car's mass as the app
    weighs it: `mass` car_mass's receipt `mass` (with_driver, by_system:
    the mass groups and the driver), `rows` its leaves (each {part,
    bodies: [[kg, centre]]}; for the fluids' places). Returns the receipt row: the car as tested, the rates, each
    axle's load transfer at 60 deg as a fraction of what lifts its uphill
    wheel, the angle each lifts at (compliant and rigid), `pass`, and
    `rule`, the fs_rules.report row."""
    import fs_rules as R
    import fs_spec as S
    wd = mass["with_driver"]
    m0, c0 = wd["mass_kg"], np.asarray(wd["cog_mm"], float)
    drv = (mass.get("by_system") or {}).get("driver")
    if drv is None:
        raise ValueError("the mass model has no driver row (by_system)")
    d_m0, d_c = drv["mass_kg"], np.asarray(drv["cog_mm"], float)
    d_m = DRIVER_95_KG + DRIVER_KIT_KG
    fl, missing = fluids(rows, mass)
    m = m0 - d_m0 + d_m + sum(f[1] for f in fl)
    mom = m0 * c0 - d_m0 * d_c + d_m * d_c + sum(f[1] * np.asarray(f[2])
                                                  for f in fl)
    cg = mom / m
    import fs_hardpoints as H
    hu = float(H.corner("front", H.load()["solution"]["front"])["WC"][2])
    bs = mass.get("by_system") or {}
    mu_tot = (bs.get("corners", {}).get("mass_kg", 0.0)
              + UNSPRUNG_SUSP_SHARE * bs.get("suspension", {}).get(
                  "mass_kg", 0.0))
    # the corners' mass by axle: half each (the corners are alike)
    mu = {"front": mu_tot / 2.0, "rear": mu_tot / 2.0}
    ax = axle_data(mass)
    wb = S.WHEELBASE_MM

    def at(th, rigid=False):
        return roll_model(m, cg, mu, hu, ax, th, wb, rigid)[0]
    ratio, info = roll_model(m, cg, mu, hu, ax, angle_deg, wb)
    ratio_rigid, _ = roll_model(m, cg, mu, hu, ax, angle_deg, wb, True)
    tip = _tip_angle(at)
    tip_rigid = _tip_angle(lambda th: at(th, True))
    ok = bool(max(ratio.values()) < 1.0)
    tmin = min(S.TRACK_F_MM, S.TRACK_R_MM)
    first = max(ratio, key=ratio.get)
    out = {
        "rule": "T 2.9.3 (IN 7.1: tallest driver, fluids full, 60 deg)",
        "criterion": "an axle's uphill wheel lifts when its lateral load "
        "transfer (springs, ARBs, roll centres, unsprung masses, tire "
        "compression and side deflection) reaches half its normal load on "
        "the table: pass when neither axle's does at 60 deg",
        "driver": {"kg": round(d_m, 1), "model_driver_kg": d_m0,
                   "cog_mm": [round(v, 1) for v in d_c],
                   "source": "Hybrid III 95th percentile male 101.3 kg "
                   "(49 CFR 572 subpart O) + kit 3.2 kg ESTIMATE, at the "
                   "Percy-sized model driver's centre of mass"},
        "fluids": [{"what": f[0], "kg": round(f[1], 3),
                    "at_mm": [round(float(v), 1) for v in f[2]]}
                   for f in fl],
        "fluids_kg": round(sum(f[1] for f in fl), 2),
        "fluids_not_placed": missing,
        "mass_kg": round(m, 2), "cog_mm": [round(float(v), 1) for v in cg],
        "h_cog_mm": round(float(cg[2]), 1),
        "limit_mm": round(tmin / 2.0 / math.tan(math.radians(angle_deg)), 1),
        "unsprung_kg_per_axle": {k: round(v, 2) for k, v in mu.items()},
        "rates": {a: {"wheel_rate_n_mm": round(v["wheel_rate_n_mm"], 2),
                      "roll_springs_nm_per_deg": round(
                          v["k_springs"] * 1e-3 * math.pi / 180, 1),
                      "roll_arb_nm_per_deg": round(
                          v["k_arb"] * 1e-3 * math.pi / 180, 1),
                      "roll_tires_nm_per_deg": round(
                          v["k_tires"] * 1e-3 * math.pi / 180, 1),
                      "rc_height_mm": round(v["rc_height_mm"], 1),
                      "track_mm": v["track_mm"], "arb": v["arb"]}
                  for a, v in ax.items()},
        "tire_k_n_mm": TIRE_K_N_MM, "tire_lateral_n_mm": TIRE_LAT_N_MM,
        "at_deg": angle_deg,
        "load_transfer_over_half_axle_load": {
            a: round(float(v), 3) for a, v in ratio.items()},
        "rigid_load_transfer_over_half_axle_load": {
            a: round(float(v), 3) for a, v in ratio_rigid.items()},
        "body_roll_deg": round(info["phi_body_deg"], 2),
        "tire_roll_deg": info.get("phi_tires_deg"),
        "lift_angle_deg": round(tip, 1),
        "rigid_lift_angle_deg": round(tip_rigid, 1),
        "first_to_lift": first,
        "pass": ok,
        "caveat": "linear in roll about the static pose; spring preload, "
        "the droop limit and the bump rubbers are not in it; the tire's "
        "lateral stiffness is an estimate"}
    out["rule_row"] = R.report(
        "T 2.9.3", ok, {"lift_angle_deg": out["lift_angle_deg"],
                        "rigid_lift_angle_deg": out["rigid_lift_angle_deg"],
                        "first_to_lift": first,
                        "at_60": out["load_transfer_over_half_axle_load"],
                        "mass_kg": out["mass_kg"],
                        "h_cog_mm": out["h_cog_mm"]},
        "fs_tilt: 95th percentile driver (104.5 kg), fluids full, the roll "
        "the springs, ARBs and tires allow; an axle lifts at a load "
        "transfer of half its normal load", by="fs_tilt")
    return out


# --- the vents at the tilt -------------------------------------------------
# IN 7.1.2 fills every fluid to its maximum; at 60 deg a vent under its
# fluid's surface is where the car leaks on the table. Each vented volume
# (fs_systems' header tanks and catch cans, the brake reservoirs) as
# coaxial cylinders of its inside, its vent's point and its fill; the
# brake reservoirs from fs_controls.RESERVOIR, the wall and the cap's
# depth ESTIMATED
RES_WALL_MM = 1.5
RES_CAP_MM = 4.0
RES_FILL = 0.8                # fs_tilt.FLUIDS: 80 % of its height
VENT_GRID = (24, 48, 60)      # radial, round, axial samples a section


def reservoirs():
    """The brake reservoirs as vented volumes (their place does not
    change a vent's height over its own fluid: only the axis does)."""
    import fs_controls as CT
    d_, h_ = CT.RESERVOIR
    r = d_ / 2.0 - RES_WALL_MM
    hi = h_ - RES_CAP_MM - RES_WALL_MM
    return [{"name": f"Brake reservoir ({nm})", "origin": [0.0, 0.0, 0.0],
             "axis": [0.0, 0.0, 1.0], "sections": [(r, 0.0, hi)],
             "vent": [0.0, 0.0, hi],
             "vent_what": "the cap's vent in its middle (over the "
             "diaphragm)", "fill": RES_FILL,
             "fill_why": "to its MAX line, 80 % of its height (FLUIDS)",
             "mirror": False} for nm in ("front", "rear")]


def _vessel_cloud(v, n=VENT_GRID):
    """Points filling the vessel's inside and their volumes."""
    a = np.asarray(v["axis"], float)
    a = a / np.linalg.norm(a)
    e1 = np.cross(a, [1.0, 0.0, 0.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross(a, [0.0, 1.0, 0.0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(a, e1)
    o = np.asarray(v["origin"], float)
    nr, nt, nz = n
    P, W = [], []
    for r_, z0, z1 in v["sections"]:
        rr = (np.arange(nr) + 0.5) / nr * r_
        tt = (np.arange(nt) + 0.5) / nt * 2.0 * math.pi
        zz = z0 + (np.arange(nz) + 0.5) / nz * (z1 - z0)
        R, T, Z = np.meshgrid(rr, tt, zz, indexing="ij")
        w = R * (r_ / nr) * (2.0 * math.pi / nt) * ((z1 - z0) / nz)
        pts = (o + R[..., None] * (np.cos(T)[..., None] * e1
                                   + np.sin(T)[..., None] * e2)
               + Z[..., None] * a)
        P.append(pts.reshape(-1, 3))
        W.append(w.reshape(-1))
    return np.concatenate(P), np.concatenate(W)


def vent_margin(v, angle_deg, side):
    """The vent's height over its fluid's surface (mm), the car tilted
    `angle_deg` about its length with side +1 (its left, +y) up or -1."""
    th = math.radians(angle_deg)
    up = np.array([0.0, side * math.sin(th), math.cos(th)])
    P, W = _vessel_cloud(v)
    h = P @ up
    k = np.argsort(h)
    c = np.cumsum(W[k]) / W.sum()
    level = float(h[k][min(np.searchsorted(c, v["fill"]), len(k) - 1)])
    return float(np.asarray(v["vent"], float) @ up) - level


def _mirrored(v):
    m = np.array([1.0, -1.0, 1.0])
    return dict(v, name=v["name"] + " (R)",
                origin=list(np.asarray(v["origin"], float) * m),
                axis=list(np.asarray(v["axis"], float) * m),
                vent=list(np.asarray(v["vent"], float) * m))


def vents(vessels, angle_deg=60.0, roll_deg=0.0):
    """Each vented volume's vent over its fluid at the table's angle (and
    the body's roll on its springs, the same way) to either side, at its
    maximum fill: the T 2.9.3 vents row. A vent under its fluid leaks."""
    import fs_rules as R
    rows = []
    for v in list(vessels) + reservoirs():
        for w in [v] + ([_mirrored(v)] if v.get("mirror") else []):
            m = {s_: vent_margin(w, angle_deg + roll_deg, sg)
                 for s_, sg in (("left up", 1.0), ("right up", -1.0))}
            rows.append({"vessel": w["name"], "fill": round(w["fill"], 3),
                         "fill_why": w["fill_why"], "vent": w["vent_what"],
                         "vent_over_fluid_mm": {k: round(x, 1)
                                                for k, x in m.items()},
                         "pass": min(m.values()) > 0.0})
    ok = bool(rows) and all(r["pass"] for r in rows)
    worst = min(rows, key=lambda r: min(r["vent_over_fluid_mm"].values()))
    out = {"angle_deg": angle_deg, "roll_deg": round(roll_deg, 2),
           "rows": rows, "pass": ok,
           "how": "each vented volume's inside sampled as coaxial "
           "cylinders, tilted about the car's length to either side by "
           "the table's angle plus the body's roll; its fluid fills the "
           "lowest `fill` of it; the vent's height over that surface"}
    out["rule_row"] = R.report(
        "T 2.9.3 vents", ok,
        {"worst": worst["vessel"],
         "worst_mm": min(worst["vent_over_fluid_mm"].values()),
         "vessels": len(rows)},
        "fs_tilt.vents: every vent over its fluid at 60 deg plus the "
        "body's roll, either side, every volume at its maximum fill",
        by="fs_tilt")
    return out


if __name__ == "__main__":
    # from the car's receipt as it stands (without the rows: the fluids
    # whose parts are not found are listed, not placed)
    import fs_spec as S
    car = S.read_stage_data("car")
    print(json.dumps(tilt(car["mass"]), indent=1, default=float))
