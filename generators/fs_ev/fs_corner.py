# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The wheel corner of the FS EV: motor, planetary reduction, hub, wheel
bearings, brake disc and caliper, rim and tire, and the loads the upright
is designed for. Pure python (no app); stage_corner.py builds it.

Layout of a corner along the spin axis (LAYOUT below; u = mm outboard of
the wheel-centre plane, left wheel): the motor INSIDE the upright's sleeve,
its inboard end at u = -108 (anything further inboard swings into the
pushrod, the tie rod and the wishbones when the wheel steers and bumps:
the first layout, motor inboard of the upright, failed exactly that in the
app's clearance requirements); the ball joints and the tie-rod end on arms
off the sleeve (u = -62 / -40 / -67, fs_hardpoints); the carrier's inboard
bearing in the web outboard of the motor; the stepped-planet planetary
(stage 1 then stage 2, the ring FIXED in the upright); the end wall and the
outboard bearing; the brake disc on the hub, the caliper on a lug in a
recess of the end wall; the wheel's centre-lock flange.

Every number carries its source; the corner is the same at both axles (the
rear upright differs only by the steering arm, which becomes a toe-link
arm; one design is checked here at the FRONT, the worst loads).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fs_spec as S  # noqa: E402
import fs_hardpoints as H  # noqa: E402

G = S.G

# --- the motor -----------------------------------------------------------
# AMKmotion DD5-14-10-POW-18600-B5 (part A2370DD), the AMK FS racing-kit hub
# motor. AMK motor data sheet A2370DD, 27.11.2018 (amk-motion.com, fse/
# motor_data_sheet_a2370dd_dd5.pdf): torque max 21 Nm, rated 9.8 Nm,
# continuous stall 13.8 Nm; speed rated 12000, mechanical limit 20000 rpm;
# rated power 12.3 kW; mass 3.55 kg; inertia 2.74 kg cm^2; bearings 6005 /
# 6003. Peak power 35 kW at 600 VDC (arXiv 2211.10476, text). Housing OD
# 95.9 mm (IST Lisbon MSc thesis, Fernandes, Table 3.2). Shaft spline
# W11x0.8x30x12 (DIN 5480; Waikato FS gearbox thesis). The envelope from
# AMK's own STEP (a2370dd_DD5-14-10-POW.stp, the FSE R25 kit's download:
# scratch/fs_ev/vendor/amk_fse_r25/; drawing PDK 205481 p. 19): the stator
# housing 95.9 x 115 mm, behind it the rear (B-side) cover 89.9 x 20 mm
# (the M12 signal connector and the M16 power gland in its end face,
# inside its diameter) and a 2 mm adapter plate with four M4 heads (4.8
# mm in all past the housing's end: 24.8), the splined shaft 26.5 mm
# proud of the A-side face; 166.3 mm overall.
MOTOR = {"name": "AMK DD5-14-10-POW-18600-B5", "T_max_nm": 21.0,
         "T_rated_nm": 9.8, "n_max_rpm": 20000.0, "n_rated_rpm": 12000.0,
         "P_rated_kw": 12.3, "P_peak_kw": 35.0, "mass_kg": 3.55,
         "housing_len_mm": 115.0, "rear_cover": {"od_mm": 89.9,
                                                  "len_mm": 20.0},
         "rear_plate": {"w_mm": 56.0, "len_mm": 4.8},
         "shaft_proud_mm": 26.5, "length_mm": 166.3,
         "od_mm": 95.9, "spline_d_mm": 11.0}

# --- the ratio ----------------------------------------------------------
TOP_SPEED_KMH = S.TOP_SPEED_KMH
WHEEL_R_M = S.TIRE_LOADED_R_MM / 1000.0
WHEEL_RPM_TOP = (TOP_SPEED_KMH / 3.6) / WHEEL_R_M / (2 * math.pi) * 60
RATIO_TARGET = MOTOR["n_max_rpm"] / WHEEL_RPM_TOP   # ~12.39 (fs_spec same)
RATIO_TOL = 0.02          # +-2 %: +-2.4 km/h of top speed
PLANETS = 3

# --- gear strength: Lewis with AGMA factors ------------------------------
# sigma = Ft Kv Ko Km / (b m Y)   (Shigley 10th ed., eq. 14-8 metric with
# AGMA's Kv (2001-D04, Qv 10 ground teeth), Ko = 1.25 (light shock), Km =
# 1.3 (load distribution, narrow face, straddle-mounted planets), and a load
# sharing factor of 1.15 across 3 planets (floating sun).
# Allowable: 18CrNiMo7-6 carburised and hardened ~ AGMA grade 2, St = 65 ksi
# = 448 MPa (Shigley Table 14-3). A SIMPLE planet's teeth bend both ways
# (an idler, x 0.7 by AGMA 2001's note on reversed bending), but each gear
# of a STEPPED planet meshes with one member only -- planet 1 with the sun,
# planet 2 with the ring -- so every tooth here bends one way: no idler
# factor. Required SF >= 1.5 at the motor's PEAK torque (21 Nm), without a
# life factor.
ST_MPA = 448.0
IDLER = 1.0
KO, KM, K_SHARE = 1.25, 1.3, 1.15
SF_MIN = 1.5
# Lewis form factor, 20 deg full depth (Shigley Table 14-2)
LEWIS_Y = [(12, .245), (13, .261), (14, .277), (15, .290), (16, .296),
           (17, .303), (18, .309), (19, .314), (20, .322), (21, .328),
           (22, .331), (24, .337), (26, .346), (28, .353), (30, .359),
           (34, .371), (38, .384), (43, .397), (50, .409), (60, .422),
           (75, .435), (100, .447), (150, .460), (300, .472), (400, .480)]


def lewis_y(z):
    for (z0, y0), (z1, y1) in zip(LEWIS_Y, LEWIS_Y[1:]):
        if z0 <= z <= z1:
            return y0 + (y1 - y0) * (z - z0) / (z1 - z0)
    return LEWIS_Y[-1][1]


def kv_agma(v_ms, qv=10):
    B = 0.25 * (12 - qv) ** (2 / 3)
    A = 50 + 56 * (1 - B)
    return ((A + math.sqrt(200 * v_ms)) / A) ** B


def gear_check(g):
    """Bending SF of the weakest tooth in each stage at peak motor torque,
    and the face widths that reach SF_MIN."""
    zs, zp1, zp2, zr, m1, m2 = (g[k] for k in ("zs", "zp1", "zp2", "zr",
                                              "m1", "m2"))
    T = MOTOR["T_max_nm"] * 1000.0          # N mm
    n_s = MOTOR["n_max_rpm"]
    i = g["ratio"]
    n_c = n_s / i
    rs = m1 * zs / 2
    # stage 1: sun <-> planet 1
    ft1 = T / rs / PLANETS * K_SHARE
    v1 = (n_s - n_c) * 2 * math.pi / 60 * rs / 1000
    # stage 2: planet 2 <-> ring; planet torque = ft1 * r_p1
    rp1, rp2 = m1 * zp1 / 2, m2 * zp2 / 2
    ft2 = ft1 * rp1 / rp2
    v2 = n_c * 2 * math.pi / 60 * (m2 * zr / 2) / 1000
    out = {}
    for st, ft, v, m, zw, idl in (("stage1", ft1, v1, m1, min(zs, zp1), 1.0),
                                  ("stage1_planet", ft1, v1, m1, zp1, IDLER),
                                  ("stage2_planet", ft2, v2, m2, zp2, IDLER)):
        kv = kv_agma(v)
        y = lewis_y(zw)
        allow = ST_MPA * idl
        b = SF_MIN * ft * kv * KO * KM / (m * y * allow)
        out[st] = {"Ft_N": ft, "v_ms": v, "Kv": kv, "Y": y, "z": zw,
                   "allow_mpa": allow, "b_min_mm": b}
    return out


# No undercut without a profile shift at 20 deg: z >= 2 / sin^2(20) = 17.1
# (ISO 21771); 17 is the accepted practical floor.
Z_MIN = 17
# The planetary's axial room (u -66..-14, layout above) less a 2 mm gap
# between the stages and the carrier plates' 6 mm each: 52 - 14 = 38 for
# the two faces; no face wider than 24.
FACE_MAX = 24


def _frac(x):
    return x - math.floor(x)


def planet_phases(g, planets=None):
    """Tooth phases (radians) that make the stepped set mesh with IDENTICAL
    planets (both gears of a planet cut with tooth 0 on one radius): the
    sun's at 0; each planet's turn about its own centre; the ring's. Returns
    None when the planets ask the ring for different phases -- the set does
    not assemble with identical planets."""
    n = planets or PLANETS
    zs, zp1, zp2, zr = g["zs"], g["zp1"], g["zp2"], g["zr"]
    out = {"planets": []}
    rings = []
    for i in range(n):
        th = 2 * math.pi * i / n
        f = _frac(-th * zs / (2 * math.pi))
        phi = th + math.pi + (0.5 - f) * 2 * math.pi / zp1
        out["planets"].append((th, phi))
        q = _frac((th - phi) * zp2 / (2 * math.pi))
        rings.append(_frac((th - q * 2 * math.pi / zr) * zr / (2 * math.pi)))
    for r in rings[1:]:
        dd = abs(r - rings[0])
        if min(dd, 1 - dd) > 1e-9:
            return None
    out["ring"] = rings[0] * 2 * math.pi / zr
    return out


def choose_gears():
    """Stepped-planet (compound) planetary, sun in, ring fixed, carrier
    out: i = 1 + (zr zp1)/(zs zp2). Searched over ISO 54 series-I modules (
    0.8-2.5), tooth counts with the sun on the motor's spline
    (root >= spline + 2 x 2.5 mm), the centre distances equal, the three
    planets identical and assemblable (planet_phases) and
    their tips clear of each other. Smallest radius wins (it sets the
    upright's bore and how far the ball joints must stand off the axis),
    then the narrowest faces."""
    best = []
    for m1 in (0.8, 1.0, 1.25, 1.5):
        for m2 in (1.0, 1.25, 1.5, 2.0, 2.5):
            for zs in range(Z_MIN, 30):
                if m1 * zs - 2.5 * m1 < MOTOR["spline_d_mm"] + 5.0:
                    continue
                for zp1 in range(zs, 80):
                    a = m1 * (zs + zp1) / 2
                    for zp2 in range(Z_MIN, 45):
                        zr2 = 2 * a / m2 + zp2
                        if abs(zr2 - round(zr2)) > 1e-9:
                            continue
                        zr = int(round(zr2))
                        i = 1 + zr * zp1 / (zs * zp2)
                        if abs(i / RATIO_TARGET - 1) > RATIO_TOL:
                            continue
                        if 2 * a * math.sin(math.pi / PLANETS) < m1 * (zp1 + 2) + 2:
                            continue
                        if 2 * a * math.sin(math.pi / PLANETS) < m2 * (zp2 + 2) + 2:
                            continue
                        g = {"m1": m1, "m2": m2, "zs": zs, "zp1": zp1,
                             "zp2": zp2, "zr": zr, "ratio": i, "a": a}
                        # assembles with three IDENTICAL planets (checked
                        # by the phases, not a counting rule)
                        if planet_phases(g) is None:
                            continue
                        chk = gear_check(g)
                        b1 = max(chk["stage1"]["b_min_mm"],
                                 chk["stage1_planet"]["b_min_mm"])
                        b2 = chk["stage2_planet"]["b_min_mm"]
                        # faces: whole mm, no wider than 2.5x... 20 module
                        b1 = math.ceil(b1)
                        b2 = math.ceil(b2)
                        if b1 > FACE_MAX or b2 > FACE_MAX:
                            continue
                        ring_od = m2 * zr + 2.5 * m2 + 2 * 5.0  # 5 mm wall
                        # the gearbox's radius: the ring's outside, or the
                        # stage-1 planets' tips (+3 mm running room) where
                        # they turn beside the ring
                        env_r = max(ring_od / 2, a + m1 * (zp1 + 2) / 2 + 3)
                        best.append((round(env_r, 1), b1 + b2, g, b1, b2, chk,
                                     ring_od))
    best.sort(key=lambda t: (t[0], t[1]))
    env_r, _, g, b1, b2, chk, od = best[0]
    g.update({"b1": b1, "b2": b2, "ring_od": od, "envelope_r": env_r,
              "check": chk})
    # the SF the chosen faces give
    for st, c in chk.items():
        b = b1 if st.startswith("stage1") else b2
        m = g["m1"] if st.startswith("stage1") else g["m2"]
        sigma = c["Ft_N"] * c["Kv"] * KO * KM / (b * m * c["Y"])
        c["sigma_mpa"] = sigma
        c["SF"] = c["allow_mpa"] / sigma
    g["wheel_torque_peak_nm"] = MOTOR["T_max_nm"] * g["ratio"] * 0.97
    g["top_speed_kmh"] = MOTOR["n_max_rpm"] / g["ratio"] * 2 * math.pi \
        / 60 * WHEEL_R_M * 3.6
    g["candidates"] = len(best)
    return g


# --- bought parts (datasheets) ---------------------------------------------
# The carrier (= the hub) runs on two bearings straddling the gearbox:
# OUTBOARD SKF 71816 CDGB/P4, angular contact 15 deg (SKF product
# datasheet, print of skf.com, RS-hosted, 17.11.2026): d 80, D 100, B 10,
# C 15.3 kN, C0 18.3 kN, 0.151 kg, a = 17.1 mm.
# INBOARD SKF 61814-2RS1 thin-section deep groove (distributor listing of
# the SKF part, MROSupply): d 70, D 90, B 10, C 12.1 kN, C0 10 kN.
BEARING = {"name": "SKF 71816 CDGB/P4", "d": 80.0, "D": 100.0, "B": 10.0,
           "C_kn": 15.3, "C0_kn": 18.3, "mass_kg": 0.151, "a_mm": 17.1}
BEARING_IN = {"name": "SKF 61814-2RS1", "d": 70.0, "D": 90.0, "B": 10.0,
              "C_kn": 12.1, "C0_kn": 10.0}
# Brake caliper: ISR 22-049 (FS 2-piston monoblock; HPS catalogue):
# 2 x 25 mm pistons, disc 150-250 mm and 4.6-5.0 mm thick, mounting pitch
# 56 mm (2 x M8), bolts 15 mm off the disc's centre plane, swept height
# 27 mm, 290 g with pads. Its body length and width are NOT published:
# 80 x 46 mm here is an ESTIMATE from the photographs, marked as such.
CALIPER = {"name": "ISR 22-049", "piston_d": 25.0, "pistons": 2,
           "swept_h": 27.0, "pitch": 56.0, "bolt_offset": 15.0,
           "mass_kg": 0.29, "len_est": 80.0, "width_est": 46.0,
           "over_disc_est": 12.0}
# The front's: ISR 22-048 (ISR's product page, isrbrakes.se/products/
# calipers/22-048.html): 4 x 25 mm pistons, two ISR 29-002 pads a side
# (the 22-049's pad), the same 150-250 mm disc, 4.6-5.0 mm thick, the
# same 27 mm swept height, M10 x 1.25 inlet, 0.46 kg with pads; "for
# light-weight cars such as Formula SAE cars", the car version's inlet
# in a cap. Twice the 22-049's piston area a side: the front's larger
# clamp is what moves the brake balance forward (the ideal front share
# 0.74) and lowers the pedal force (fs_controls.pedals). WPI's EV24 runs
# the same pair (4-piston ISR front, 2-piston rear; their brake
# calculations, digital.wpi.edu). Its body length and bolt pitch are NOT
# published: the 22-049's 80 mm and 56 mm, each one pad's length (28 mm,
# the second piston's pitch) longer, are ESTIMATES; its section (width,
# over the disc) the 22-049's, the same pads and pistons.
CALIPER_FRONT = dict(CALIPER, name="ISR 22-048", pistons=4, mass_kg=0.46,
                     len_est=108.0, pitch=84.0)
CALIPERS = {"front": CALIPER_FRONT, "rear": CALIPER}


def caliper(axle):
    """The caliper on `axle`'s corners (front: ISR 22-048, rear: 22-049)."""
    return CALIPERS[axle]


# brake_layout reads the caliper's section, the same on both axles
for _k in ("swept_h", "width_est", "over_disc_est", "piston_d"):
    assert CALIPER_FRONT[_k] == CALIPER[_k], _k
# The disc and the caliper inside the BOUGHT wheel (fs_spec RIM_BOUGHT,
# scratch/fs_ev/wheels.md): brake_layout() below sets the disc's size and
# where the stack sits. CAL_R_IN_MARGIN: the caliper's body reaches 2 mm
# under the pads' swept band (radially); a 2.5 mm steel bell carries the
# disc from the hub over the upright's end wall, 2 mm clear of both.
CAL_R_IN_MARGIN = 2.0
BELL_T = 2.5
RUN_GAP = 2.0          # a rotating part to a still one, radially
DISC_T = 4.8          # inside ISR's 4.6-5.0
MU_PAD = 0.45         # a typical race pad's friction coefficient

# --- loads on a FRONT corner (the worst: braking puts 73 % on the front) --
M_CAR = H.CAR_KG                 # 280 kg with driver
H_COG = H.COG_H / 1000.0
L_WB = S.WHEELBASE_MM / 1000.0
T_F = S.TRACK_F_MM / 1000.0
FZ_STATIC_F = M_CAR * G * H.FRONT_FRAC / 2        # ~645 N per front wheel


def load_cases(axle="front", car=None):
    """`car` = (kg with the driver, CoG height mm, the front axle's share):
    another car than the design's (M_CAR, H_COG, FRONT_FRAC)."""
    if axle == "rear":
        return load_cases_rear(car)
    return load_cases_front(car)


def _car(car):
    """(kg, CoG height m, front share), the design's unless `car` says."""
    return (M_CAR, H_COG, H.FRONT_FRAC) if car is None else \
        (float(car[0]), float(car[1]) / 1000.0, float(car[2]))


FZ_STATIC_R = M_CAR * G * (1 - H.FRONT_FRAC) / 2   # ~728 N per rear wheel
T_R = S.TRACK_R_MM / 1000.0
ACCEL_G = 1.0     # fs_hardpoints.ACCEL_G: a 4WD launch


def load_cases_rear(car=None):
    """Forces ON the tire of the LEFT REAR wheel, car frame, as
    load_cases_front:

    - traction 1.0 g (and regen, its mirror): rear axle load = m g (rear
      share + h/L a); Fx forward on the car (-X), the motor's peak torque
      through the reduction at the tire (it is below mu Fz at mu 1.5), the
      torque reacted by the fixed ring gear in the upright.
    - cornering 1.6 g, the left wheel OUTER: the rear's share of the
      lateral load transfer (by axle load), Fy = 1.6 Fz.
    - bump 3 g: Fz = 3 x the rear static load.
    """
    g = choose_gears()
    a, a_c, n_b = ACCEL_G, 1.6, 3.0
    m, h_cog, ff = _car(car)
    fz_s = m * G * (1 - ff) / 2
    fz_t = m * G * ((1 - ff) + h_cog / L_WB * a) / 2
    fx_motor = g["wheel_torque_peak_nm"] / WHEEL_R_M
    fx = min(fx_motor, 1.5 * fz_t)
    dfz = m * G * a_c * h_cog / T_R * (1 - ff)
    fz_c = fz_s + dfz
    return {
        "traction": {"g": a, "F": [-fx, 0.0, fz_t],
                     "limited_by": "motor" if fx_motor < 1.5 * fz_t
                     else "grip"},
        "cornering": {"g": a_c, "F": [0.0, -a_c * fz_c, fz_c]},
        "bump": {"g": n_b, "F": [0.0, 0.0, n_b * fz_s]},
    }


def load_cases_front(car=None):
    """Forces ON the tire at the contact patch, car frame (X rearward, Y
    left, Z up), on the LEFT front wheel, for each case; no aero (no CFD,
    plan), quasi-static, the spec's mass and CoG.

    - braking 1.5 g: front axle load = m g (front share + h/L 1.5);
      Fx = mu Fz with mu = 1.5, rearward on the car (+X); the brake torque
      reacted by the caliper.
    - cornering 1.6 g, the left wheel OUTER (a right turn): its share of the
      lateral load transfer (front share of the roll moment, by axle load:
      the ARBs set the split, about even here); Fy = 1.6 Fz toward the
      turn's centre (-Y for a right turn).
    - bump 3 g: Fz = 3 x static, nothing else.
    """
    a_b, a_c, n_b = 1.5, 1.6, 3.0
    m, h_cog, ff = _car(car)
    fz_s = m * G * ff / 2
    fz_b = m * G * (ff + h_cog / L_WB * a_b) / 2
    dfz = m * G * a_c * h_cog / T_F * ff
    fz_c = fz_s + dfz
    return {
        "braking": {"g": a_b, "F": [a_b * fz_b, 0.0, fz_b],
                    "brake_torque_nm": a_b * fz_b * WHEEL_R_M},
        "cornering": {"g": a_c, "F": [0.0, -a_c * fz_c, fz_c]},
        "bump": {"g": n_b, "F": [0.0, 0.0, n_b * fz_s]},
    }


def bearing_life_check(axle="front"):
    """Static safety of each bearing under each case. The contact-patch
    force F at the wheel plane (u = 0, radius R below the axis) and its
    moment about the axis's normal (Fy x R) are reacted by the two bearings
    as a beam on two supports (inboard at u1, outboard at u2); the axial
    force by the angular-contact outboard one. s0 = C0 / P0 with SKF's
    P0 = 0.5 Fr + 0.46 Fa (angular 15 deg) or Fr (deep groove, no axial)."""
    u1 = sum(LAYOUT["bearing_in"]) / 2
    u2 = sum(LAYOUT["bearing_out"]) / 2
    span = u2 - u1
    r = WHEEL_R_M * 1000
    out = {}
    for k, c in load_cases(axle).items():
        fx, fy, fz = c["F"]
        fr = math.hypot(fx, fz)
        m = fy * r                       # N mm, about the horizontal
        # moments about each support: radial reactions (magnitudes)
        r2 = abs(fr * (0 - u1) / span) + abs(m) / span
        r1 = abs(fr * (u2 - 0) / span) + abs(m) / span
        out[k] = {"inboard": {"Fr_N": r1, "P0_N": r1,
                              "s0": BEARING_IN["C0_kn"] * 1000 / r1},
                  "outboard": {"Fr_N": r2, "Fa_N": abs(fy),
                               "P0_N": 0.5 * r2 + 0.46 * abs(fy),
                               "s0": BEARING["C0_kn"] * 1000
                               / (0.5 * r2 + 0.46 * abs(fy))}}
    return out


def piston_area_a_side(axle="front"):
    """The pistons' area on ONE side of `axle`'s discs (mm^2): an opposed
    caliper's pistons push the two pads, half of them each, so the clamp on
    each face is the line pressure on half the pistons. (Until 2026-12-14
    this was all the pistons' area, which halved the line pressure and the
    pedal force the brakes were sized at.)"""
    c = caliper(axle)
    return c["pistons"] / 2 * math.pi * c["piston_d"] ** 2 / 4


def brake_check():
    """Pressure in the FRONT circuit for the braking case's torque at the
    effective radius (the front corner's design case)."""
    lc = load_cases("front")["braking"]
    r_eff = DISC_OD / 2 - CALIPER["swept_h"] / 2
    area = piston_area_a_side("front")
    # two pad faces, each pushed by the pistons on its side
    f_clamp = lc["brake_torque_nm"] * 1000 / (2 * MU_PAD * r_eff)
    return {"r_eff_mm": r_eff, "torque_nm": lc["brake_torque_nm"],
            "clamp_N": f_clamp, "line_bar": f_clamp / area * 10,
            "caliper_force_N": lc["brake_torque_nm"] * 1000 / r_eff}


# --- axial layout (u, mm outboard of the wheel-centre plane) -------------
# The stack as first laid out (motor in the upright's sleeve, the inboard
# bearing's web, the stepped planetary, the carrier plate, the end wall with
# the outboard bearing), before the bought wheel moved it: STACK_SHIFT
# (brake_layout) moves all of it inboard together.
_STACK = {
    "motor": (-131.0, -16.0),        # the stator housing (MOTOR), in the sleeve
    "web": (-16.0, -2.0),            # the inboard bearing's seat
    "bearing_in": (-14.0, -4.0),
    "stage1": (-1.0, 15.0),          # b1 = 16 (choose_gears)
    "stage2": (17.0, 41.0),          # b2 = 24
    "carrier_plate": (41.0, 44.0),
    "end_wall": (44.0, 56.0),        # carries the outboard bearing
    "bearing_out": (45.0, 55.0),
}
# the upright's walls round the gearbox (corner_upright.MACH: 3 mm round
# the stage-1 planets' running room, 4 mm over the ring gear's seat, 1 mm
# more for the end wall that holds the ring)
STAGE1_WALL_END_OVER = 5.0       # stage1's end + 1 + 4: the wall's end
SEAT_OVER_RING = 4.0
END_OVER_SEAT = 1.0
NONROT_TO_RIM = 5.0 + 0.5        # T 2.6.4, and 0.5 mm for the facets


def shell_inboard_surface():
    """The inner Keizer half's section in (u, r): what the caliper keeps
    T 2.6.4's 5 mm from (its mounting flange comes down to r 79.4 at the
    joint and its cone runs back inboard to the barrel: at r 114 it is at
    u 45, not the joint's 57)."""
    import corner_wheel as W
    return [(W.JOINT_U[0] + z, r) for r, z in W.INNER_RZ]


def _seg_dist(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy)
                     / (dx * dx + dy * dy or 1.0)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _box_to_poly(u0, u1, r0, r1, poly, n=40):
    pts = []
    for i in range(n + 1):
        t = i / n
        pts += [(u0 + t * (u1 - u0), r0), (u0 + t * (u1 - u0), r1),
                (u0, r0 + t * (r1 - r0)), (u1, r0 + t * (r1 - r0))]
    return min(_seg_dist(p, a, b) for p in pts
               for a, b in zip(poly, poly[1:] + poly[:1]))


def brake_layout(g=None):
    """The disc's size and the stack's shift, from three things in the way:

    - the caliper's body reaches under the pads to r1 = disc r - swept band
      - 2; the disc's bell must pass under its outboard half, over the
      upright's end wall (the ring gear's seat + 1 mm): so r1 >= end wall
      + 2 + bell + 2. That sets the SMALLEST disc: 204 mm.
    - the caliper (its width an estimate) keeps NONROT_TO_RIM from the
      inner shell's section: that sets how far outboard its face may be.
    - the stage-1 gear wall (r 80.5, the planets' tips) is wider than the
      caliper's inner radius, so the caliper sits wholly outboard of it,
      2 mm clear: that sets the stack's shift inboard.
    A bigger disc moves the caliper's top out into the shell's cone and the
    stack further in; the smallest that passes the bell is the choice."""
    g = g or choose_gears()
    ring_r = g["ring_od"] / 2
    end_r = ring_r + SEAT_OVER_RING + END_OVER_SEAT
    bell_in = end_r + RUN_GAP
    bell_out = bell_in + BELL_T
    r1_min = bell_out + RUN_GAP
    disc_r = math.ceil(r1_min + CAL_R_IN_MARGIN + CALIPER["swept_h"])
    r1 = disc_r - CALIPER["swept_h"] - CAL_R_IN_MARGIN
    r2 = disc_r + CALIPER["over_disc_est"]
    shell = shell_inboard_surface()
    w = CALIPER["width_est"]
    u_out = 60.0
    while _box_to_poly(u_out - w, u_out, r1, r2, shell) < NONROT_TO_RIM:
        u_out -= 0.5
    wall_end0 = _STACK["stage1"][1] + STAGE1_WALL_END_OVER
    shift = math.floor((u_out - w) - RUN_GAP - wall_end0)
    return {"disc_od": 2.0 * disc_r, "cal_r": (r1, r2),
            "cal_u": (u_out - w, u_out), "disc_u": u_out - w / 2,
            "bell_r": (bell_in, bell_out), "end_wall_r": end_r,
            "stack_shift": float(shift),
            "to_shell_mm": round(_box_to_poly(u_out - w, u_out, r1, r2,
                                              shell), 2)}


BRAKE = brake_layout()
DISC_OD = BRAKE["disc_od"]
STACK_SHIFT = BRAKE["stack_shift"]
_zc = BRAKE["disc_u"]
LAYOUT = {k: (a + STACK_SHIFT, b + STACK_SHIFT) for k, (a, b) in _STACK.items()}
LAYOUT.update({
    "disc": (_zc - DISC_T / 2, _zc + DISC_T / 2),
    # the hub's flange for the disc's bell, just outboard of the end wall
    "disc_flange": (LAYOUT["end_wall"][1] + 1.0, LAYOUT["end_wall"][1] + 5.0),
    "hub_flange": (84.0, 90.0),      # the wheel centre's face bolts here
})
# The bell: from the hub's disc flange inboard over the end wall to the
# disc's inner edge, rotating with it
BELL_U = (LAYOUT["disc"][0], LAYOUT["disc_flange"][1] + 3.0)
# The wheel's centre (corner_wheel.CENTRE): its clamp ring between the
# shells at the joint, its face on the hub flange
WHEEL_CENTRE_U = (S.RIM_BOUGHT["joint_u_mm"][0], 95.0)
CALIPER_TO_WHEEL_MIN = 3.0   # mm, the caliper to the wheel's centre
# The caliper sits ahead of the axle and above it (the tie rod is behind
# and low, the ball joints top and bottom): its centre line at this angle
# from +X_forward toward up, in the wheel plane.
CALIPER_ANGLE_DEG = 40.0


def caliper_angle(axle):
    """The caliper's centre angle on `axle` (degrees): the front's longer
    ISR 22-048 turned up by its extra half length, so its lower (inlet)
    end stands where the 22-049's does and the hard line's way out of the
    inlet (fs_brakes.upright_line_vias) is the same on both axles."""
    rm = sum(BRAKE["cal_r"]) / 2.0
    extra = (caliper(axle)["len_est"] - CALIPER["len_est"]) / 2.0
    return CALIPER_ANGLE_DEG + math.degrees(extra / rm)

# --- the scatter shield (T 7.3.4 / 7.3.2) ----------------------------------
# T 7.3.4: the motor's housing or a separate shield of non-perforated 2 mm
# Al 6061-T6 (or 2 x 1 mm). T 7.3.2/7.3.3: exposed rotating final drive
# (here the planetary) shielded by 2 mm steel or 3 mm 6061-T6. The motor's
# own housing is not published as 2 mm 6061: so a separate 2 mm 6061-T6
# sleeve round the motor, and the planetary inside the upright's 7075 bore
# wall (>= 3 mm, checked in the app) plus the hub.
SHIELD_T = 2.0
SHIELD_GAP = 1.5      # radial gap motor housing -> sleeve
GEARBOX_WALL_MIN = 3.0


if __name__ == "__main__":
    import json
    g = choose_gears()
    print(json.dumps({k: v for k, v in g.items() if k != "check"},
                     indent=1, default=float))
    for st, c in g["check"].items():
        print(st, {k: round(v, 3) for k, v in c.items()})
    print("loads", json.dumps(load_cases(), indent=1))
    print("bearings", json.dumps(bearing_life_check(), indent=1))
    print("brake", brake_check(), "disc", DISC_OD)
