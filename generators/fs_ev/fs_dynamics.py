# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The FS EV's ride and roll: what sets the springs, the anti-roll bars and
the dampers' clicks, and the balance they give. No app.

    tools/nix-run "python3 generators/fs_ev/fs_dynamics.py"          # check
    tools/nix-run "python3 generators/fs_ev/fs_dynamics.py --solve"  # choose

`SETUP` is the committed choice an axle (the spring, the bar, the arm's
hole, the four adjusters); the suspension stage builds from it alone and
reads no receipt. `check()` evaluates it on the car as measured: the car
stage's mass, CoG and roll inertia (car.json), the suspension stage's
motion ratios, roll centres, roll camber and bar twist (suspension.json,
the app's motion studies), the CFD's ClA and front share
(cfd/aero_cfd.json), the tire's rate (fs_tilt). Each falls back to the
design's own numbers (fs_hardpoints, fs_spec's targets) where a receipt is
missing, and says so. `--solve` picks SETUP from the catalogues against
TARGETS and prints targets against achieved; `check()` fails a row when
the solve would choose another SETUP than the committed one.

The model, every number in it a constant below with its source or the
word ASSUMPTION:
- ride: each corner's sprung mass on its wheel rate (the spring through
  the motion ratio squared) in series with the tire; the unsprung mass
  between the wheel rate and the tire (wheel hop);
- roll: each axle's springs, bar (G J / L times its twist per degree of
  roll, squared) and tires in series; the load transfer an axle in three
  parts -- elastic (the sprung mass's moment about the roll axis shared by
  roll stiffness), geometric (the axle's sprung share through its roll
  centre), unsprung (at the wheel centre);
- the tire: the friction and the cornering coefficient both fall linearly
  with load (ASSUMPTION: the TTC's data is members-only), anchored at
  fs_laptime.MU at the static corner load; the relative slope is swept;
- the balance: a linear bicycle at 0.5 g, each axle's cornering stiffness
  from its two tires' loads after the transfer, the roll camber's thrust
  against it; and the limit: which axle's grip runs out first;
- the dampers: Öhlins' TTX25 MkII FSAE C12/R12 dyno plots (digitised,
  vendor/ohlins_ttx25_fsae/damper_curves.json), the low-speed bleed and the
  high-speed valve as two paths in parallel, each setting's force at the
  knee (0.05 m/s) and the slope past it (0.10-0.25 m/s) against the target
  damping at the wheel over the motion ratio squared.
"""
import functools
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fs_spec as S  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
OUT = S.out_dir()
VENDOR = S.vendor_dir()
G = S.G
AXLES = ("front", "rear")

# --- targets ----------------------------------------------------------------
# (value, tolerance, why). A row passes inside value +- tolerance; a
# (lo, hi) value is a band (tolerance None); a one-sided row is (">=", v)
# or ("<=", v).
TARGETS = {
    "ride_hz_front": (3.5, 0.2, "the sprung corner on the wheel rate in "
                      "series with the tire; set by the platform: the "
                      "front wing's clearance under 1.5 g braking plus the "
                      "downforce at top speed"),
    "ride_hz_rear": (3.25, 0.2, "lower than the front, so the rear does "
                     "not drive the balance in pitch"),
    "jounce_braking_mm": (("<=", 25.0), None, "front wheel travel at 1.5 "
                          "g braking + downforce at top speed, of the 30 "
                          "the bump rubber leaves: the rubber out of the "
                          "balance"),
    "wing_clearance_braking_mm": ((">=", 10.0), None, "the front wing's "
                                  "lowest point over the ground in that "
                                  "case: the static clearance less the "
                                  "axle's sink and the pitch at the wing"),
    "roll_gradient_deg_per_g": (0.50, 0.05, "at the suspension: with the "
                                "tires' share and the 0.48 deg/deg camber "
                                "recovery the outer wheel keeps negative "
                                "camber to ~1.6 g from -1.0 static"),
    "lltd_front_pct": (None, 1.5, "lateral load transfer distribution: "
                       "neutral is where both axles lose the same share "
                       "of their load (neutral_lltd: from the axles' "
                       "loads with the aero at 20 m/s), two points over "
                       "keeps the limit front-first"),
    "arb_span_front_pct": ((46.0, 54.0), None, "the bars' five arm holes "
                           "an axle reach this band either way"),
    "zeta_ls_rebound": (0.85, 0.05, "low speed, at the knee, of the sprung "
                        "corner's critical damping, at the wheel"),
    "zeta_ls_compression": (0.55, 0.05, "low speed, at the knee"),
    "zeta_hs": (0.35, 0.05, "past the knee (0.10-0.25 m/s), compression "
                "and rebound"),
    "zeta_hop": ((">=", 0.25), None, "the unsprung corner on the wheel "
                 "rate plus the tire, damped by the high-speed slope"),
    "zeta_roll": ((0.6, 0.9), None, "about the roll axis at the low-speed "
                  "setting, the sprung roll inertia from car.json"),
    "understeer_deg_per_g": ((0.0, 1.0), None, "steady state at 0.5 g, at "
                             "10 / 20 / 30 m/s"),
    "limit_front_first_pct": ((0.0, 3.0), None, "at the limit the front "
                              "axle's grip runs out first, by this much"),
    "spring_clear_of_solid_mm": ((">=", 3.0), None, "the spring at full "
                                 "bump (the damper on its bump rubber) "
                                 "longer than its solid height"),
    "collar_on_thread_mm": ((">=", 0.0), None, "the preload collar at "
                            "static load inside the body's thread, 34-81 "
                            "mm from the frame eye (the least margin)"),
    "bar_shear_mpa": (("<=", 300.0), None, "the bar's shear stress at 1.5 "
                      "deg of roll (4130 normalised, yield ~460: 0.65 of "
                      "it)"),
}

# --- the catalogues ---------------------------------------------------------
# Springs for the TTX25 MkII FSAE (36 mm ID: Öhlins' product page and DTC
# slides 2 and 11). Hyperco's Formula SAE line (catalogue p. 16: 4.4 in
# free x 1.45 in ID; Essex, an Öhlins dealer, sells them as 09.03.FSxxx
# "for FSAE TTX25 MKII Ohlins Damper"); OD, solid height and travel from
# the retailers' tables (springrates.com, revlineperformance.com: third
# party), the wire from the rate (no one publishes it). Sources in
# scratch/fs_ev/vendor/hyperco/SOURCES.txt, the table there as
# springs.json. Öhlins' own 18077 series (44-124 N/mm in 4 N/mm steps) is
# 120-130 mm free by the bike retailers: longer than the body's thread
# can take at this damper's length (spring_fit), so it is not offered.
SPRINGS = [
    # part, lbf/in, N/mm, OD, solid, free, wire (mm; the wire ESTIMATED
    # from the rate, +-0.5: the body is bulged)
    ("Hyperco 18FS150", 150, 26.3, 56.5, 34.2, 111.8, 5.4),
    ("Hyperco 18FS175", 175, 30.6, 57.4, 36.0, 111.8, 5.7),
    ("Hyperco 18FS200", 200, 35.0, 56.7, 37.8, 111.8, 5.9),
    ("Hyperco 18FS225", 225, 39.4, 58.6, 39.2, 111.8, 6.1),
    ("Hyperco 18FS250", 250, 43.8, 54.1, 44.8, 111.8, 6.5),
    ("Hyperco 18FS300", 300, 52.5, 53.2, 46.2, 111.8, 6.8),
    ("Hyperco 18FS350", 350, 61.3, 53.5, 48.5, 111.8, 7.1),
    ("Hyperco 18FS400", 400, 70.1, 54.0, 50.4, 111.8, 7.4),
    ("Hyperco 18FS450", 450, 78.8, 55.4, 52.5, 111.8, 7.6),
]
SPRING_ID_MM = 36.83
SPRING = {p[0]: {"part": p[0], "lbf_in": p[1], "k_n_mm": p[2],
                 "od_mm": p[3], "solid_mm": p[4], "free_mm": p[5],
                 "wire_mm": p[6], "id_mm": 36.83}
          for p in SPRINGS}

# The damper (Öhlins TTX25 MkII FSAE, vendor_step.OHLINS): 200 mm eye to
# eye extended, 57 stroke; the spring seat 26 mm from the shaft eye, the
# preload collar (20 long) on the body's thread 34-81 mm from the frame
# eye. Its length at ride height (fs_hardpoints.DAMPER_STATIC_MM) is what
# leaves the spring room to carry the corner on the thread.
SEAT_FROM_SHAFT_EYE = 26.0
COLLAR_L = 20.0
THREAD = (34.0, 81.0)
DAMPER_EXT = 200.0
DAMPER_BUMP = 182.0 - 30.75 * 0.85   # full bump: on the packer under the
#                                     bump rubber (fs_hardpoints.
#                                     DAMPER_CLOSED_MM, BUMP_STOP_MM)

# The bars: solid 4130 rounds (a tube of the old 5/8 x 0.065 was 4-9x what
# the balance needs), turned at their ends to the 61802's 15 mm bore.
BAR_DIAMETERS_MM = (6.0, 6.5, 7.0, 7.5, 8.0, 8.5, 9.0, 9.5, 10.0, 10.5, 11.0, 12.0,
                    12.7)
STEEL_G_MPA = 80000.0         # 4130's shear modulus
# Five holes in each bar's arm for the drop link: the middle at the arm's
# design length (fs_hardpoints.ARB_ARM, 60), 48 and 72 either side, and two
# more inboard on the arm's rod, 39 and 30. The bar's twist per degree of
# roll goes as the design length over the hole's, its rate as the square:
# 30 gives 4x the middle's, 72 0.69x. The three of +-12 moved the front's
# share of the transfer only 48.9-53.0 % (the bars are ~25 % of each
# axle's roll stiffness); a hole past 72 put the arm's eye into the front
# chassis at -3.8 deg of the wishbone's droop, so the span is taken
# inboard: 30-72 reaches both ends of the band (arb_span_front_pct).
ARM_HOLES_MM = (30.0, 39.0, 48.0, 60.0, 72.0)

# The adjusters (Öhlins' naming: low speed in clicks from fully closed,
# high speed in turns from fully open; the plots go to 25 clicks and 4.3
# turns, the ranges are not published).
LS_CLICKS = tuple(range(0, 26))
HS_TURNS = (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.3)
KNEE_M_S = 0.05
HS_SPAN_M_S = (0.10, 0.25)
# Which half of Öhlins' plots is which is not labelled: the upper (the
# stiffer) is read as REBOUND, the usual dyno convention (ASSUMPTION,
# vendor/ohlins_ttx25_fsae/damper_curves.json's sign_convention).
UPPER_IS_REBOUND = True

# The tire (ASSUMPTIONS, swept in the receipt): Hoosier's 114 N/mm
# vertical (fs_tilt); the friction coefficient MU (fs_laptime) at the
# static corner load, falling by MU_SENS of itself for each static load
# more; the cornering stiffness CC0 per rad of slip and per N of load at
# the static load, falling the same way; the camber thrust CGAMMA of the
# cornering stiffness per rad of camber (an FS slick: ~0.1).
MU_SENS = 0.12
MU_SENS_SWEEP = (0.06, 0.12, 0.20)
CC0_PER_RAD = 22.0
CGAMMA = 0.10
SPEEDS_M_S = (10.0, 20.0, 30.0)
LAT_G = 0.5
BRAKE_G = 1.5
RHO = 1.20


def _load(name):
    try:
        with open(os.path.join(S.out_dir(), name)) as f:
            j = json.load(f)
            return j.get("data", j) if isinstance(j, dict) else j
    except (OSError, ValueError):
        return None


def spring_envelope(axle):
    """The committed spring's envelope for fs_hardpoints' layout."""
    return SPRING[SETUP[axle]["spring"]]


# --- inputs -----------------------------------------------------------------

def inputs(car=None):
    """Every number the model reads, with where it came from (`car`: the
    car stage's receipt in the making, else car.json)."""
    import fs_hardpoints as H
    import fs_tilt as TL
    src = {}
    car = car or _load("car.json")
    if car and "mass" in car:
        wd = car["mass"]["with_driver"]
        m, cg = wd["mass_kg"], wd["cog_mm"]
        ixx = wd["inertia_about_cog_kg_m2"]["roll_xx"]
        bs = car["mass"].get("by_system", {})
        corners = bs.get("corners", {}).get("mass_kg")
        susp = bs.get("suspension", {}).get("mass_kg")
        src["mass"] = "car.json (the car stage's mass model, with driver)"
    else:
        m = S.TARGET["car_mass_kg"] + S.DRIVER_KG
        cg = [S.WHEELBASE_MM * (1 - sum(S.TARGET["front_weight_pct"])
                                / 200.0), 0.0, S.TARGET["cog_height_mm"]]
        ixx, corners, susp = 40.0, 60.0, 17.0
        src["mass"] = "fs_spec targets (no car.json)"
    mu_c = (corners + TL.UNSPRUNG_SUSP_SHARE * susp) / 4.0
    wb = S.WHEELBASE_MM
    front = (wb - cg[0]) / wb
    rec = _load("suspension.json") or {"axles": {}}
    ax = {}
    for a, t in (("front", S.TRACK_F_MM), ("rear", S.TRACK_R_MM)):
        met = rec.get("axles", {}).get(a, {}).get("metrics", {})
        det = H.load()["ACHIEVED"][a]["detail"]

        def pick(k):
            v = (met.get(k) or {}).get("app")
            if v is not None:
                return float(v), "suspension.json (app)"
            return float(det[k]), "fs_hardpoints (generator)"
        mr, s_mr = pick("motion_ratio")
        rc, s_rc = pick("rc_height_mm")
        rcam, _ = pick("roll_camber_deg_per_deg")
        tw, s_tw = pick("arb_twist_deg_per_deg_roll")
        g = H.corner(a, H.load()["solution"][a])
        ax[a] = {"track_mm": t, "motion_ratio": mr, "rc_height_mm": rc,
                 "roll_camber_deg_per_deg": rcam, "arb_twist": abs(tw),
                 "bar_length_mm": 2.0 * abs(float(g["ARBC"][1])),
                 "hu_mm": float(g["WC"][2]),
                 "anti_pct": pick("anti_pct")[0],
                 "src": {"motion_ratio": s_mr, "rc_height_mm": s_rc,
                         "arb_twist": s_tw}}
    cfd = None
    try:
        with open(os.path.join(HERE, "cfd", "aero_cfd.json")) as f:
            c = json.load(f)
        b = c["configs"][c["built"]]
        cla, afront = b["cla_m2"], b["front_pct"] / 100.0
        src["aero"] = f"cfd/aero_cfd.json ({c['built']})"
    except (OSError, ValueError, KeyError):
        cla, afront = 1.7, 0.45
        src["aero"] = "ASSUMED (no CFD receipt)"
    gc = (car or {}).get("ground_clearance", {})
    import fs_laptime as LT
    return {"m": m, "cg": cg, "ixx": ixx, "front": front, "mu_c": mu_c,
            "ax": ax, "cla": cla, "aero_front": afront,
            "tire_k": TL.TIRE_K_N_MM, "mu": LT.MU,
            "wing_static_mm": gc.get("front_wing_lowest_mm") or 35.5,
            "wing_x_mm": _wing_x(), "v_top": S.TOP_SPEED_KMH / 3.6,
            "src": src}


def _wing_x():
    """The front wing's lowest point's x: its main element's leading edge
    (fs_aero: the 5 deg main's lowest point is near its LE)."""
    import fs_aero as A
    return float(A.FRONT_TIRE_LE_X - 700.0 + A.MARGIN + 8.0 + 60.0)


# --- the parts of the model -------------------------------------------------

def corner_masses(I):
    """Per axle: static axle load (N), sprung corner (kg), unsprung corner
    (kg)."""
    out = {}
    for a in AXLES:
        frac = I["front"] if a == "front" else 1 - I["front"]
        axle_kg = I["m"] * frac
        out[a] = {"axle_kg": axle_kg, "ms_c": axle_kg / 2 - I["mu_c"],
                  "mu_c": I["mu_c"]}
    return out


def wheel_rate(I, a, setup):
    mr = I["ax"][a]["motion_ratio"]
    return SPRING[setup[a]["spring"]]["k_n_mm"] * mr * mr


def ride(I, setup):
    cm = corner_masses(I)
    out = {}
    for a in AXLES:
        kw = wheel_rate(I, a, setup)
        kt = I["tire_k"]
        kr = kw * kt / (kw + kt)
        ms, mu = cm[a]["ms_c"], cm[a]["mu_c"]
        out[a] = {"wheel_rate_n_mm": kw, "ride_rate_n_mm": kr,
                  "ride_hz": math.sqrt(kr * 1e3 / ms) / (2 * math.pi),
                  "hop_hz": math.sqrt((kw + kt) * 1e3 / mu) / (2 * math.pi),
                  "ms_c_kg": ms, "mu_c_kg": mu,
                  "c_crit_wheel_ns_m": 2 * math.sqrt(kr * 1e3 * ms),
                  "c_crit_hop_ns_m": 2 * math.sqrt((kw + kt) * 1e3 * mu)}
    return out


def bar_roll_stiffness(I, a, d_mm, hole_mm):
    """N mm per rad of body roll from a solid bar of `d_mm` with the drop
    link in the arm's hole at `hole_mm`."""
    import fs_hardpoints as H
    J = math.pi / 32.0 * d_mm ** 4
    L = I["ax"][a]["bar_length_mm"]
    tw = I["ax"][a]["arb_twist"] * H.ARB_ARM / hole_mm
    return STEEL_G_MPA * J / L * tw * tw, tw


def roll(I, setup, holes=None, ay_g=1.0, v=0.0, shift=0.0):
    """Roll stiffness an axle, the load transfer an axle (N) at ay_g and
    speed v, the distribution, the roll gradient."""
    cm = corner_masses(I)
    holes = holes or {a: setup[a]["hole_mm"] for a in AXLES}
    m, h = I["m"], I["cg"][2]
    mu = I["mu_c"]
    hu = {a: I["ax"][a]["hu_mm"] for a in AXLES}
    ms = m - 4 * mu
    hs = (m * h - sum(2 * mu * hu[a] for a in AXLES)) / ms
    msa = {a: 2 * cm[a]["ms_c"] for a in AXLES}
    xs_f = msa["front"] / ms
    hra = I["ax"]["front"]["rc_height_mm"] * xs_f + \
        I["ax"]["rear"]["rc_height_mm"] * (1 - xs_f)
    k = {}
    for a in AXLES:
        t = I["ax"][a]["track_mm"]
        ks = wheel_rate(I, a, setup) * t * t / 2.0
        kb, tw = bar_roll_stiffness(I, a, setup[a]["bar_mm"], holes[a])
        kt = I["tire_k"] * t * t / 2.0
        kss = ks + kb
        k[a] = {"springs": ks, "bar": kb, "tires": kt, "susp": kss,
                "total": kss * kt / (kss + kt), "bar_twist": tw}
    ay = ay_g * G
    Ksus = k["front"]["susp"] + k["rear"]["susp"]
    Ktot = k["front"]["total"] + k["rear"]["total"]
    arm = (hs - hra) * 1e-3
    phi = ms * ay * arm / (Ksus * 1e-3 - ms * G * arm)       # rad
    dF = {}
    parts = {}
    for a in AXLES:
        t = I["ax"][a]["track_mm"] * 1e-3
        el = k[a]["total"] / Ktot * ms * ay * arm / t
        geo = msa[a] * ay * I["ax"][a]["rc_height_mm"] * 1e-3 / t
        uns = 2 * mu * ay * hu[a] * 1e-3 / t
        dF[a] = el + geo + uns
        parts[a] = {"elastic_n": el, "geometric_n": geo, "unsprung_n": uns}
    tot = dF["front"] + dF["rear"]
    if shift:
        dF = {"front": dF["front"] + shift * tot,
              "rear": dF["rear"] - shift * tot}
    lltd = dF["front"] / tot
    return {"k": k, "dF_n": dF, "parts": parts, "lltd_front": lltd,
            "roll_gradient_deg_per_g": math.degrees(phi) / ay_g,
            "hs_mm": hs, "h_roll_axis_mm": hra, "ms_kg": ms}


def axle_loads(I, v):
    """Static axle loads (N) with the downforce at v."""
    df = 0.5 * RHO * I["cla"] * v * v
    W = {"front": I["m"] * G * I["front"] + df * I["aero_front"],
         "rear": I["m"] * G * (1 - I["front"]) + df * (1 - I["aero_front"])}
    return W


def neutral_lltd(I, v=20.0):
    """The front share of the load transfer at which both axles lose the
    same share of their capacity with a tire whose friction falls linearly
    with load: an axle's loss goes as dF^2 / W, so neutral is
    sqrt(W_f) / (sqrt(W_f) + sqrt(W_r)) (independent of the slope)."""
    W = axle_loads(I, v)
    return math.sqrt(W["front"]) / (math.sqrt(W["front"])
                                    + math.sqrt(W["rear"]))


def _tire(I, fz, fz0, sens):
    """(mu, cornering stiffness N/rad) of one tire at load fz."""
    f = 1.0 - sens * (fz - fz0) / fz0
    return I["mu"] * f, CC0_PER_RAD * fz * f


def balance(I, setup, v, ay_g=LAT_G, sens=MU_SENS):
    """The linear bicycle at ay_g and v: understeer gradient (deg/g) from
    the axles' cornering stiffness after the transfer and the roll
    camber's thrust."""
    W = axle_loads(I, v)
    fz0 = {a: I["m"] * G * (I["front"] if a == "front" else
                            1 - I["front"]) / 2.0 for a in AXLES}
    r = roll(I, setup, ay_g=ay_g)
    phi = math.radians(r["roll_gradient_deg_per_g"] * ay_g)
    C = {}
    cam = {}
    for a in AXLES:
        dF = r["dF_n"][a] * ay_g / ay_g
        c_out = _tire(I, W[a] / 2 + dF, fz0[a], sens)[1]
        c_in = _tire(I, W[a] / 2 - dF, fz0[a], sens)[1]
        C[a] = c_out + c_in
        cam[a] = I["ax"][a]["roll_camber_deg_per_deg"]
    m = I["m"]
    mf = W["front"] / G * m * G / (W["front"] + W["rear"])
    mr = m - mf
    k_slip = mf * G / C["front"] - mr * G / C["rear"]           # rad / g
    # the camber thrust: both wheels lean out of the turn by the roll
    # camber, a lateral force against the turn of CGAMMA of the cornering
    # stiffness per rad: worth that many rad of slip more on the axle
    dphi_dg = math.radians(r["roll_gradient_deg_per_g"])
    k_cam = CGAMMA * (cam["front"] - cam["rear"]) * dphi_dg
    return {"understeer_deg_per_g": math.degrees(k_slip + k_cam),
            "slip_part": math.degrees(k_slip),
            "camber_part": math.degrees(k_cam),
            "C_n_per_rad": C}


def limit(I, setup, v, sens=MU_SENS, shift=0.0):
    """The lateral limit at v: each axle's capacity (its two tires' mu
    times load after the transfer) against what it must carry; the car's
    ay where the first runs out, which axle, and by how much it leads.
    Returns also the four tires' grip over the point mass's (lat_grip)."""
    W = axle_loads(I, v)
    fz0 = {a: I["m"] * G * (I["front"] if a == "front" else
                            1 - I["front"]) / 2.0 for a in AXLES}
    share = {a: W[a] / (W["front"] + W["rear"]) for a in AXLES}

    def margin(ay_g):
        r = roll(I, setup, ay_g=ay_g, shift=shift)
        out = {}
        for a in AXLES:
            dF = r["dF_n"][a]
            cap = sum(_tire(I, fz, fz0[a], sens)[0] * fz for fz in
                      (W[a] / 2 + dF, max(W[a] / 2 - dF, 0.0)))
            need = I["m"] * ay_g * G * share[a]
            out[a] = cap / need
        return out
    lo, hi = 0.5, 4.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if min(margin(mid).values()) >= 1.0:
            lo = mid
        else:
            hi = mid
    mg = margin(lo)
    first = min(mg, key=mg.get)
    other = "rear" if first == "front" else "front"
    point = I["mu"] * (W["front"] + W["rear"]) / (I["m"] * G)
    return {"ay_limit_g": lo, "first": first,
            "lead_pct": (mg[other] / mg[first] - 1.0) * 100.0,
            "lat_grip": lo / point}


# --- the dampers ---------------------------------------------------------------

_CURVES = None


def damper_curves():
    """The C12/R12 plots as (v list, {ls clicks: (upper, lower)}, {hs
    turns: (upper, lower)}), forces N > 0; None without the file."""
    global _CURVES
    if _CURVES is not None:
        return _CURVES
    p = os.path.join(VENDOR, "ohlins_ttx25_fsae", "damper_curves.json")
    try:
        d = json.load(open(p))
    except (OSError, ValueError):
        return None
    v = d["velocity_m_s"]

    def table(c):
        return ([(vv, abs(f)) for vv, f in zip(v, c["force_upper_N"])
                 if f is not None],
                [(vv, abs(f)) for vv, f in zip(v, c["force_lower_N"])
                 if f is not None])
    ls = {c["settings"]["lsc_clicks"]: table(c)
          for c in d["low_speed_sweep"]["curves"]}
    hs = {c["settings"]["hsc_turns"]: table(c)
          for c in d["high_speed_sweep"]["curves"]}
    _CURVES = (v, ls, hs, d.get("valving", "C12/R12"))
    return _CURVES


def _v_of_f(tab, F):
    """Velocity at force F on a tabulated curve (v, F): linear, through
    the first segment's slope below it (not below 0), and the last's
    above."""
    if F <= tab[0][1]:
        (v0, f0), (v1, f1) = tab[0], tab[1]
        s = (v1 - v0) / max(f1 - f0, 1e-9)
        return max(0.0, v0 - (f0 - F) * s)
    for (v0, f0), (v1, f1) in zip(tab, tab[1:]):
        if f0 <= F <= f1:
            return v0 + (F - f0) * (v1 - v0) / max(f1 - f0, 1e-9)
    (v0, f0), (v1, f1) = tab[-2], tab[-1]
    return v1 + (F - f1) * (v1 - v0) / max(f1 - f0, 1e-9)


# (a pure function of its arguments and the curves, which are read once: the
# adjusters' search asks the same few settings thousands of times)
@functools.lru_cache(maxsize=None)
def damper_force(side, clicks, turns, vel):
    """The force (N) at shaft velocity `vel` (m/s) on one side
    ('rebound' / 'compression') at `clicks` low speed and `turns` high
    speed: the low-speed bleed and the high-speed valve in parallel, the
    bleed's flow being the low-speed sweep's (at the high-speed adjuster's
    4.3) less the valve's at 4.3; each interpolated between the plotted
    settings."""
    _, ls, hs, _ = damper_curves()
    k = 0 if (side == "rebound") == UPPER_IS_REBOUND else 1
    lk = sorted(ls)
    hk = sorted(hs)
    hs_max = hk[-1]

    def interp(keys, val, fn):
        val = min(max(val, keys[0]), keys[-1])
        for a, b in zip(keys, keys[1:]):
            if a <= val <= b:
                t = (val - a) / (b - a)
                return (1 - t) * fn(a) + t * fn(b)
        return fn(keys[-1])

    def v_total(F):
        v_hs = interp(hk, turns, lambda t: _v_of_f(hs[t][k], F))
        v_hs_max = _v_of_f(hs[hs_max][k], F)
        v_ls = interp(lk, clicks, lambda c: max(
            0.0, _v_of_f(ls[c][k], F) - v_hs_max))
        return v_ls + v_hs
    lo, hi = 0.0, 5000.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if v_total(mid) < vel:
            lo = mid
        else:
            hi = mid
    return lo


def damping(I, setup):
    """Each axle's damper at its setting: the force at the knee and the
    slope past it, as ratios of the critical at the wheel (c at the wheel
    = c at the damper x MR^2); the targets' forces; the hop and roll
    ratios."""
    if damper_curves() is None:
        return None
    rd = ride(I, setup)
    out = {}
    v_k = KNEE_M_S
    va, vb = HS_SPAN_M_S
    for a in AXLES:
        mr = I["ax"][a]["motion_ratio"]
        st = setup[a]
        cc = rd[a]["c_crit_wheel_ns_m"]
        row = {}
        for side, ck, tk, zt in (("rebound", "lsr", "hsr", "zeta_ls_rebound"),
                                 ("compression", "lsc", "hsc",
                                  "zeta_ls_compression")):
            f_k = damper_force(side, st[ck], st[tk], v_k)
            c_ls = f_k / v_k * mr * mr
            fa = damper_force(side, st[ck], st[tk], va)
            fb = damper_force(side, st[ck], st[tk], vb)
            c_hs = (fb - fa) / (vb - va) * mr * mr
            row[side] = {"knee_force_n": f_k,
                         "target_knee_force_n": TARGETS[zt][0] * cc
                         / (mr * mr) * v_k,
                         "zeta_ls": c_ls / cc, "zeta_hs": c_hs / cc,
                         "c_ls_wheel": c_ls, "c_hs_wheel": c_hs}
        c_hs_mean = (row["rebound"]["c_hs_wheel"]
                     + row["compression"]["c_hs_wheel"]) / 2
        row["zeta_hop"] = c_hs_mean / rd[a]["c_crit_hop_ns_m"]
        row["c_ls_mean_wheel"] = (row["rebound"]["c_ls_wheel"]
                                  + row["compression"]["c_ls_wheel"]) / 2
        out[a] = row
    # roll: the low-speed damping at the wheels about the roll axis
    r = roll(I, setup)
    c_roll = sum(out[a]["c_ls_mean_wheel"] * (I["ax"][a]["track_mm"]
                                              * 1e-3) ** 2 / 2 for a in AXLES)
    k_roll = (r["k"]["front"]["susp"] + r["k"]["rear"]["susp"]) * 1e-3
    arm = (r["hs_mm"] - r["h_roll_axis_mm"]) * 1e-3
    mu = I["mu_c"]
    # the body's roll inertia about its roll axis: the car's about its
    # CoG less the unsprung corners' (they do not roll with it), moved to
    # the roll axis
    i_uns = sum(2 * mu * ((I["ax"][a]["track_mm"] / 2e3) ** 2
                          + ((I["ax"][a]["hu_mm"] - I["cg"][2]) * 1e-3) ** 2)
                for a in AXLES)
    i_roll = I["ixx"] - i_uns + r["ms_kg"] * arm ** 2
    out["zeta_roll"] = c_roll / (2 * math.sqrt(k_roll * i_roll))
    out["roll_inertia_kg_m2"] = i_roll
    return out


# --- the spring's fit -----------------------------------------------------------

def spring_fit(I, setup):
    """Per axle: the spring's length at ride height (free less the static
    load over its rate), the collar's place on the thread that gives it,
    the spring at full bump against its solid height."""
    import fs_hardpoints as H
    cm = corner_masses(I)
    out = {}
    for a in AXLES:
        sp = SPRING[setup[a]["spring"]]
        mr = I["ax"][a]["motion_ratio"]
        F = cm[a]["ms_c"] * G / mr                  # at the damper, N
        L_inst = sp["free_mm"] - F / sp["k_n_mm"]
        e2e = H.DAMPER_STATIC_MM
        c_at = e2e - SEAT_FROM_SHAFT_EYE - L_inst - COLLAR_L
        margin = min(c_at - THREAD[0], THREAD[1] - COLLAR_L - c_at)
        L_bump = L_inst - (e2e - H.DAMPER_CLOSED_MM)
        out[a] = {"spring": sp["part"], "static_force_n": F,
                  "installed_mm": L_inst, "damper_static_mm": e2e,
                  "collar_from_frame_eye_mm": c_at,
                  "collar_thread_margin_mm": margin,
                  "at_full_bump_mm": L_bump,
                  "over_solid_mm": L_bump - sp["solid_mm"],
                  "preload_mm": F / sp["k_n_mm"]}
    return out


def braking(I, setup):
    """1.5 g braking at top speed: the front's jounce (the springs carry
    the transfer less the anti-dive's share, and the front's downforce),
    the tires' compression, the rear's rise, the pitch, the wing's
    clearance."""
    v = I["v_top"]
    df = 0.5 * RHO * I["cla"] * v * v
    wb = S.WHEELBASE_MM
    dW = I["m"] * BRAKE_G * G * I["cg"][2] / wb             # N, front gain
    af = I["ax"]["front"]["anti_pct"] / 100.0
    ar = I["ax"]["rear"]["anti_pct"] / 100.0                # anti-lift ~
    kwf = wheel_rate(I, "front", setup)
    kwr = wheel_rate(I, "rear", setup)
    kt = I["tire_k"]
    dz_f_susp = ((1 - af) * dW + df * I["aero_front"]) / 2 / kwf
    dz_f_tire = (dW + df * I["aero_front"]) / 2 / kt
    # the rear unloads by dW, less its downforce; anti-lift ASSUMED as the
    # rear's anti-squat number (outboard brakes: the same side-view arm)
    dz_r_susp = ((1 - ar) * dW - df * (1 - I["aero_front"])) / 2 / kwr
    dz_r_tire = (dW - df * (1 - I["aero_front"])) / 2 / kt
    sink_f = dz_f_susp + dz_f_tire
    rise_r = dz_r_susp + dz_r_tire
    pitch = (sink_f + rise_r) / wb                            # rad
    sink_wing = sink_f + pitch * (0.0 - I["wing_x_mm"])
    return {"v_m_s": v, "downforce_n": df, "transfer_n": dW,
            "jounce_front_mm": dz_f_susp, "tire_front_mm": dz_f_tire,
            "rise_rear_mm": rise_r, "pitch_deg": math.degrees(pitch),
            "wing_sink_mm": sink_wing,
            "wing_clearance_mm": I["wing_static_mm"] - sink_wing,
            "wing_static_mm": I["wing_static_mm"],
            "wing_raise_for_target_mm": max(
                0.0, TARGETS["wing_clearance_braking_mm"][0][1]
                - (I["wing_static_mm"] - sink_wing))}


# --- the rows -------------------------------------------------------------------

def _judge(key, val):
    tv, tol, _ = TARGETS[key]
    if tol is not None:
        return abs(val - tv) <= tol + 1e-9
    if isinstance(tv[0], str):
        op, lim = tv
        return val >= lim - 1e-9 if op == ">=" else val <= lim + 1e-9
    lo, hi = tv
    return lo - 1e-9 <= val <= hi + 1e-9


def evaluate(I, setup, sens=MU_SENS, damped=True):
    """Every target's achieved value(s) for `setup`: {key: [(label, value,
    pass)]}, and the detail. `damped=False` leaves the damping's rows out
    (the springs' and bars' search discards them: they were 2/3 of its
    time)."""
    rows = {}
    rd = ride(I, setup)
    rows["ride_hz_front"] = [("front", rd["front"]["ride_hz"])]
    rows["ride_hz_rear"] = [("rear", rd["rear"]["ride_hz"])]
    br = braking(I, setup)
    rows["jounce_braking_mm"] = [("front", br["jounce_front_mm"])]
    rows["wing_clearance_braking_mm"] = [("front wing",
                                          br["wing_clearance_mm"])]
    r1 = roll(I, setup)
    rows["roll_gradient_deg_per_g"] = [("car", r1["roll_gradient_deg_per_g"])]
    neutral = neutral_lltd(I) * 100.0
    TARGETS["lltd_front_pct"] = (round(neutral + 2.0, 1),) + \
        TARGETS["lltd_front_pct"][1:]
    rows["lltd_front_pct"] = [("front", r1["lltd_front"] * 100.0)]
    span = []
    holes = ARM_HOLES_MM
    for hf, hr, lab in ((holes[0], holes[-1], "front stiffest"),
                        (holes[-1], holes[0], "front softest")):
        span.append((lab, roll(I, setup, {"front": hf, "rear": hr})[
            "lltd_front"] * 100.0))
    rows["arb_span_front_pct"] = [(span[0][0], span[0][1]),
                                  (span[1][0], span[1][1])]
    dm = damping(I, setup) if damped else None
    if dm:
        rows["zeta_ls_rebound"] = [(a, dm[a]["rebound"]["zeta_ls"])
                                   for a in AXLES]
        rows["zeta_ls_compression"] = [(a, dm[a]["compression"]["zeta_ls"])
                                       for a in AXLES]
        rows["zeta_hs"] = [(f"{a} {s}", dm[a][s]["zeta_hs"]) for a in AXLES
                           for s in ("rebound", "compression")]
        rows["zeta_hop"] = [(a, dm[a]["zeta_hop"]) for a in AXLES]
        rows["zeta_roll"] = [("car", dm["zeta_roll"])]
    bal = {v: balance(I, setup, v, sens=sens) for v in SPEEDS_M_S}
    rows["understeer_deg_per_g"] = [(f"{v:g} m/s",
                                     bal[v]["understeer_deg_per_g"])
                                    for v in SPEEDS_M_S]
    lim = {v: limit(I, setup, v, sens) for v in SPEEDS_M_S}
    rows["limit_front_first_pct"] = [
        (f"{v:g} m/s", lim[v]["lead_pct"] if lim[v]["first"] == "front"
         else -lim[v]["lead_pct"]) for v in SPEEDS_M_S]
    sf = spring_fit(I, setup)
    rows["spring_clear_of_solid_mm"] = [(a, sf[a]["over_solid_mm"])
                                        for a in AXLES]
    rows["collar_on_thread_mm"] = [(a, sf[a]["collar_thread_margin_mm"])
                                   for a in AXLES]
    sh = []
    for a in AXLES:
        kb, tw = bar_roll_stiffness(I, a, setup[a]["bar_mm"],
                                    setup[a]["hole_mm"])
        th = math.radians(tw * 1.5)
        tau = STEEL_G_MPA * th * setup[a]["bar_mm"] / 2.0 / \
            I["ax"][a]["bar_length_mm"]
        sh.append((a, tau))
    rows["bar_shear_mpa"] = sh
    judged = {k: [(lab, v, _judge(k, v)) for lab, v in vs]
              for k, vs in rows.items()}
    # the bars' span: the holes reach the band's ends (front stiffest at
    # or over its top, softest at or under its bottom), not stay inside it
    lo_, hi_ = TARGETS["arb_span_front_pct"][0]
    judged["arb_span_front_pct"] = [
        (span[0][0], span[0][1], span[0][1] >= hi_ - 1e-9),
        (span[1][0], span[1][1], span[1][1] <= lo_ + 1e-9)]
    detail = {"ride": rd, "roll": r1, "braking": br, "damping": dm,
              "balance": bal, "limit": lim, "spring_fit": sf,
              "neutral_lltd_front_pct": neutral}
    return judged, detail


def cost(judged):
    """How far a setup is from its targets (0: every row inside)."""
    c = 0.0
    for k, vs in judged.items():
        tv, tol, _ = TARGETS[k]
        for _, v, ok in vs:
            if ok:
                continue
            if tol is not None:
                c += (abs(v - tv) - tol) / tol
            elif isinstance(tv[0], str):
                c += abs(v - tv[1]) / max(abs(tv[1]), 1.0)
            elif k == "arb_span_front_pct":
                c += min(abs(v - tv[0]), abs(v - tv[1])) / max(
                    tv[1] - tv[0], 0.1)
            else:
                c += min(abs(v - tv[0]), abs(v - tv[1])) / max(
                    tv[1] - tv[0], 0.1)
    return c


# --- the committed choice --------------------------------------------------------
# fs_dynamics.py --solve chose this (its print is the receipt's); the
# suspension stage builds the springs and the bars from it.
SETUP = {
    "front": {"spring": "Hyperco 18FS350", "collar_mm": 35.5,
              "bar_mm": 10.0, "hole_mm": 60.0,
              "lsc": 4, "hsc": 4.0, "lsr": 4, "hsr": 4.0},
    # (the rear arm's link in its 48 mm hole: in the middle one no bar
    # held the roll's damping ratio, the balance at the limit and the
    # front's share of the transfer at once on these springs)
    "rear": {"spring": "Hyperco 18FS300", "collar_mm": 41.0,
             "bar_mm": 10.0, "hole_mm": 48.0,
             "lsc": 4, "hsc": 4.3, "lsr": 4, "hsr": 4.0},
}


def _damping_cost(I, base):
    """{axle: {spring: cost}}: how far each axle's own damping rows (the
    low-speed ratios at the knee, the high-speed slopes, the hop) miss on
    that spring with its adjusters at their best. The low-speed adjuster
    clicks: around 0.8 of critical one click moves the ratio by ~0.1, so a
    spring decides whether the band can be met at all."""
    keys = ("zeta_ls_rebound", "zeta_ls_compression", "zeta_hs", "zeta_hop")
    out = {a: {} for a in AXLES}
    if damper_curves() is None:
        return out
    for a in AXLES:
        for sp in SPRING:
            st = {x: dict(base[x]) for x in AXLES}
            st[a]["spring"] = sp
            dm = damping(I, _adjusters(I, st))[a]
            rows = {"zeta_ls_rebound": [dm["rebound"]["zeta_ls"]],
                    "zeta_ls_compression": [dm["compression"]["zeta_ls"]],
                    "zeta_hs": [dm[s_]["zeta_hs"]
                                for s_ in ("rebound", "compression")],
                    "zeta_hop": [dm["zeta_hop"]]}
            out[a][sp] = cost({k: [(a, v, _judge(k, v)) for v in rows[k]]
                               for k in keys})
    return out


def solve(I=None, verbose=True):
    """The springs and the bars (ride, platform, roll, balance, and whether
    each axle's dampers can meet their targets on that spring), then each
    axle's four adjusters against their damping targets."""
    I = I or inputs()
    best = None
    base = {a: dict(SETUP[a]) for a in AXLES}
    dc = _damping_cost(I, base)
    adj = {}
    for sf in SPRING:
        for sr in SPRING:
            for bf in BAR_DIAMETERS_MM:
                for br in BAR_DIAMETERS_MM:
                    st = {"front": dict(base["front"], spring=sf, bar_mm=bf),
                          "rear": dict(base["rear"], spring=sr, bar_mm=br)}
                    j, _ = _eval_no_damping(I, st)
                    c = cost(j) + dc["front"].get(sf, 0.0) + \
                        dc["rear"].get(sr, 0.0)
                    if dc["front"] and (best is None or
                                        round(c, 3) <= best[0][0]):
                        # the roll's damping ratio: the bars' stiffness
                        # against both axles' low-speed damping
                        if (sf, sr) not in adj:
                            adj[(sf, sr)] = _adjusters(I, st)
                        sk = {a: dict(st[a], **{
                            k_: adj[(sf, sr)][a][k_]
                            for k_ in ("lsc", "hsc", "lsr", "hsr")})
                            for a in AXLES}
                        zr = damping(I, sk)["zeta_roll"]
                        c += cost({"zeta_roll": [
                            ("car", zr, _judge("zeta_roll", zr))]})
                    # among equals, the one nearest the targets' middles
                    key = (round(c, 3), _centre(I, st))
                    if best is None or key < best[0]:
                        best = (key, st)
    st = best[1]
    if damper_curves() is not None:
        # the low-speed ratios aimed at their targets less `shift` (0 to
        # the tolerance): the roll's damping ratio grows with them; the
        # shift whose damping rows miss least is taken
        cands = []
        for shift in (0.0, 0.01, 0.02, 0.03, 0.04, 0.05):
            sk = _adjusters(I, st, shift)
            j, _ = evaluate(I, sk)
            c = cost({k: v for k, v in j.items() if k.startswith("zeta")})
            cands.append((round(c, 4), shift, sk))
        st = min(cands, key=lambda t: (t[0], t[1]))[2]
    # the preload collar where the static load puts the spring (0.5 mm)
    sf = spring_fit(I, st)
    for a in AXLES:
        st[a]["collar_mm"] = round(sf[a]["collar_from_frame_eye_mm"] * 2) / 2
    if verbose:
        j, _ = evaluate(I, st)
        print_rows(j)
    return st


def _adjusters(I, st, shift=0.0):
    """Each axle's four adjusters nearest their damping targets (the low
    speed's less `shift`)."""
    st = {a: dict(st[a]) for a in AXLES}
    if True:
        rd = ride(I, st)
        for a in AXLES:
            mr = I["ax"][a]["motion_ratio"]
            cc = rd[a]["c_crit_wheel_ns_m"]
            for side, ck, tk, zt in (("rebound", "lsr", "hsr",
                                      "zeta_ls_rebound"),
                                     ("compression", "lsc", "hsc",
                                      "zeta_ls_compression")):
                bb = None
                for c_ in LS_CLICKS:
                    for t_ in HS_TURNS:
                        fk = damper_force(side, c_, t_, KNEE_M_S)
                        fa = damper_force(side, c_, t_, HS_SPAN_M_S[0])
                        fb = damper_force(side, c_, t_, HS_SPAN_M_S[1])
                        z_ls = fk / KNEE_M_S * mr * mr / cc
                        z_hs = (fb - fa) / (HS_SPAN_M_S[1] - HS_SPAN_M_S[0]) \
                            * mr * mr / cc
                        e = ((z_ls - TARGETS[zt][0] + shift)
                             / TARGETS[zt][1]) ** 2 \
                            + ((z_hs - TARGETS["zeta_hs"][0])
                               / TARGETS["zeta_hs"][1]) ** 2
                        if bb is None or e < bb[0] - 1e-9:
                            bb = (e, c_, t_)
                st[a][ck], st[a][tk] = bb[1], bb[2]
    return st


def _eval_no_damping(I, st):
    """The rows the springs and bars are chosen on: not the damping's
    (the clicks are chosen after), and not the bars' span over their
    holes (a check of the adjustment the choice leaves, reported)."""
    j, d = evaluate(I, st, damped=False)
    return {k: v for k, v in j.items() if not k.startswith("zeta")
            and k != "arb_span_front_pct"}, d


def _centre(I, st):
    """Distance of the ride and roll rows from their targets' middles."""
    rd = ride(I, st)
    r = roll(I, st)
    neutral = neutral_lltd(I) * 100.0 + 2.0
    return (abs(rd["front"]["ride_hz"] - 3.5) / 0.2
            + abs(rd["rear"]["ride_hz"] - 3.25) / 0.2
            + abs(r["roll_gradient_deg_per_g"] - 0.5) / 0.05
            + abs(r["lltd_front"] * 100 - neutral) / 1.5)


def print_rows(judged):
    for k, vs in judged.items():
        tv, tol, _ = TARGETS[k]
        tgt = f"{tv} +- {tol}" if tol is not None else str(tv)
        for lab, v, ok in vs:
            print(f"  {'pass' if ok else 'FAIL':4s} {k:28s} {lab:20s} "
                  f"{v:9.3f}   target {tgt}")


def check(write=True, car=None):
    """SETUP on the car as measured: every row, and whether --solve would
    choose it. Writes scratch/fs_ev/dynamics.json."""
    I = inputs(car)
    judged, det = evaluate(I, SETUP)
    sweep = {}
    for s_ in MU_SENS_SWEEP:
        sweep[str(s_)] = {
            "understeer_deg_per_g": {f"{v:g}": round(balance(
                I, SETUP, v, sens=s_)["understeer_deg_per_g"], 3)
                for v in SPEEDS_M_S},
            "limit": {f"{v:g}": {k: (round(x, 3) if isinstance(x, float)
                                     else x) for k, x in limit(
                I, SETUP, v, s_).items()} for v in SPEEDS_M_S}}
    chosen = solve(I, verbose=False)
    # the same choice: the parts and clicks equal, the preload collar
    # within the 0.5 mm the solve rounds it to (a measured car a kilogram
    # heavier moves it by a few tenths)
    same = all(all(chosen[a][k] == SETUP[a][k] for k in SETUP[a]
                   if k != "collar_mm")
               and abs(chosen[a]["collar_mm"] - SETUP[a]["collar_mm"])
               <= 0.5 for a in AXLES)
    judged["setup_is_the_solve"] = [("both", 1.0 if same else 0.0, same)]
    lat_grip = {f"{v:g}": round(limit(I, SETUP, v)["lat_grip"], 4)
                for v in (5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0)}
    base = limit(I, SETUP, 20.0)["lat_grip"]
    lg_scale = {k: round(limit(I, SETUP, 20.0, shift=sh)["lat_grip"] / base,
                         4) for k, sh in (("+2", 0.02), ("-2", -0.02))}
    out = {"setup": SETUP, "solve_would_choose": chosen,
           "lat_grip_lltd_scale": lg_scale,
           "inputs": {k: v for k, v in I.items() if k != "ax"},
           "axles": I["ax"],
           "targets": {k: {"target": v[0], "tol": v[1], "why": v[2]}
                       for k, v in TARGETS.items()},
           "rows": {k: [{"at": lab, "value": round(v, 4), "pass": ok}
                        for lab, v, ok in vs] for k, vs in judged.items()},
           "pass": all(ok for vs in judged.values() for _, _, ok in vs),
           "detail": _round(det), "mu_sensitivity_sweep": sweep,
           "lat_grip": lat_grip,
           "assumptions": {
               "tire_mu_sens": MU_SENS, "tire_cc0_per_rad": CC0_PER_RAD,
               "camber_thrust": CGAMMA,
               "damper_upper_half_is_rebound": UPPER_IS_REBOUND,
               "unsprung_share_of_suspension": __import__(
                   "fs_tilt").UNSPRUNG_SUSP_SHARE,
               "anti_lift_rear_as_anti_squat": True,
               "aero": I["src"].get("aero")}}
    if write:
        out_dir = S.out_dir()
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, "dynamics.json"), "w") as f:
            json.dump(out, f, indent=1, default=float)
    return out


def _round(o):
    if isinstance(o, float):
        return round(o, 4)
    if isinstance(o, dict):
        return {str(k): _round(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_round(v) for v in o]
    return o


def rule_rows(d=None):
    """The rows for the rules report's extra rules (a stage's
    `extra_rules`: the rulebook carries no dynamics target), from
    dynamics.json (or `d`, check()'s)."""
    d = d or _load("dynamics.json")
    if not d:
        return []
    out = []
    for k, vs in d["rows"].items():
        t = d["targets"].get(k, {"target": "the committed SETUP is what "
                                 "--solve chooses", "tol": None,
                                 "why": ""})
        out.append({"id": f"dyn {k}",
                    "summary": t.get("why") or k,
                    "result": "pass" if all(r["pass"] for r in vs)
                    else "FAIL",
                    "value": {r["at"]: r["value"] for r in vs},
                    "how": f"fs_dynamics: target {t['target']}"
                    + (f" +- {t['tol']}" if t.get("tol") else "")})
    return out


if __name__ == "__main__":
    if "--solve" in sys.argv:
        st = solve()
        print(json.dumps(st, indent=1))
    else:
        d = check()
        I = inputs()
        j, _ = evaluate(I, SETUP)
        print_rows(j)
        print("setup is the solve's:", d["rows"]["setup_is_the_solve"])
        print("lat_grip:", d["lat_grip"])
