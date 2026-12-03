# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Round 4's safety parts, as fs_systems DATA (fs_systems.design() calls
`design` here; stage_systems builds them in `Systems (car)`): the impact
attenuator and its anti-intrusion plate (T 3.17), the driver's six-point
harness and its anchors (T 4.5, T 5), the rear jacking bar (T 13.2) and
the push bar's tow eyes (T 13.1).

Coordinates are the car's (x rearward from the front axle, y to the
driver's left, z up; mm). Each choice says why; `numbers()` holds the
hand checks the README quotes.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_systems as FS               # noqa: E402

G = 9.81

# --- the impact attenuator (T 3.17, T 3.19) ----------------------------------
# The standard FSAE IA (Type 12, Impaxx 700, 0.7 kg; fsaeonline.com
# FSAE_Spec_IA_TYPE_12) is 14 x 12 in at its base, 10 in deep. On this
# bulkhead (outside 395 x 340 mm, its floor at z 55 for the CoG) its base
# is 305 mm tall, so it stands from z <= 78 up; the front wing's main
# element runs under the nose to 11 mm ahead of the AIP at z 99 (its
# trailing edge): the standard IA would sit in the wing. And it cannot be
# trimmed (no change but the drawing's radii). So the IA is our own,
# tested (T 3.19): a pre-crushed aluminium honeycomb block, bought cut to
# size with a certified crush strength, bonded to the AIP, with a closed
# front (T 3.17.2). Sized here:
IA_W, IA_H, IA_L = 220.0, 110.0, 230.0   # y, z, x: over T 3.17.2's 200 x 100
#                                          x 200, inside the nose's tip
IA_Z = (163.0, 273.0)                    # over the wing (99), under 350
IA_CRUSH_MPA = 2.0                       # certified crush strength (290 psi)
IA_STROKE = 0.70                         # Plascore's minimum stroke
IA_DENSITY = 72.0                        # kg/m^3: ~4.5 pcf 5052 for that
#                                          crush strength (an estimate)
IA_DYNAMIC = 1.15                        # crush strength at 7 m/s over the
#                                          quasi-static (an assumption)
IA_TEST_KG, IA_TEST_V = 300.0, 7.0       # T 3.19.1
AIP_T = 1.5                              # T 3.17.3: steel baseline


def ia_numbers():
    a = IA_W * IA_H                      # mm^2
    f = IA_CRUSH_MPA * a                 # N, quasi-static
    stroke = IA_STROKE * IA_L
    e = f * stroke / 1000.0              # J
    e_need = 0.5 * IA_TEST_KG * IA_TEST_V ** 2
    g_avg = f * IA_DYNAMIC / (IA_TEST_KG * G)
    return {"section_mm": [IA_W, IA_H], "length_mm": IA_L,
            "crush_mpa": IA_CRUSH_MPA, "force_kn": round(f / 1000.0, 1),
            "stroke_mm": round(stroke, 1),
            "energy_j": round(e, 0), "energy_needed_j": round(e_need, 0),
            "avg_decel_g_dynamic": round(g_avg, 1),
            "limits": "T 3.19.1: >= 7350 J, <= 20 g average, <= 40 g peak",
            "mass_kg": round(IA_W * IA_H * IA_L * 1e-9 * IA_DENSITY, 3),
            "pass": e >= e_need and g_avg <= 20.0,
            "note": "the honeycomb's constant crush force over 70 % of its "
            "length; the dynamic factor and the density are assumptions "
            "the drop test (T 3.19.2, with this AIP and its welds as on "
            "the car) settles"}


def ia_aip(D, g):
    """The AIP (1.5 mm steel on the bulkhead's front face, welded along
    its perimeter to the bulkhead tubes, out to their centrelines: T
    3.17.3) and the IA bonded to it, its front closed by a 1 mm sheet."""
    import fs_frame as F
    L = g.lay
    r = F.R_TUBE
    xb = L["x_bulkhead"]
    zf = L["z_floor"]
    half = F.BULK_HALF
    x_face = xb - r - FS.WELD_GAP           # the AIP's back on the tubes
    AIP = "AIP 1.5 mm steel (frame weld-on)"
    D.part(AIP, "steel", FS.made("sheet", "1.5 mm steel, laser-cut, "
           "welded round its perimeter to the bulkhead (T 3.17.3)"),
           sheet={"material": "steel", "gauge": "1.5mm"})
    # u = z, v = y: n = u x v = -x, out of the frame; o on the bottom tube
    D.body(AIP, FS.plate("AIP", (x_face, 0.0, zf), (0, 0, 1), (0, 1, 0),
                         FS.rect(0.0, F.BULK_TOP_Z - zf, -half, half),
                         AIP_T))
    x_front = x_face - AIP_T
    IA = "Impact attenuator (Plascore CrushLite)"
    nums = ia_numbers()
    D.part(IA, "aluminum_6061_t6", FS.bought(
        "Plascore", "CrushLite PACL-XR1-4.5-1/4-25-P-5052, pre-crushed, "
        "crush strength certified 2.0 MPa (ASTM D7336), cut to "
        f"{IA_L:.0f} x {IA_W:.0f} x {IA_H:.0f} mm", None, None,
        "the block's density for that strength ESTIMATED (4.5 pcf); its "
        "mass by override", verified=False), mass_g=1000.0 * nums["mass_kg"])
    D.body(IA, FS.box("honeycomb block", (x_front - IA_L, x_front),
                      (-IA_W / 2.0, IA_W / 2.0), IA_Z))
    FP = "Impact attenuator front plate"
    D.part(FP, "aluminum_6061_t6", FS.made("sheet", "1 mm 5052, laser-cut; "
           "the IA's closed front (T 3.17.2)"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    D.body(FP, FS.box("front plate", (x_front - IA_L - 1.0, x_front - IA_L),
                      (-IA_W / 2.0, IA_W / 2.0), IA_Z))
    zc = sum(IA_Z) / 2.0
    D.joint("bond", (IA, (x_front, 0.0, zc), "plane", None, (1, 0, 0)),
            (AIP, (x_front, 0.0, zc), "plane", None, (-1, 0, 0)),
            "the IA bonded to the AIP (3M DP460, 31 MPa lap shear: over "
            "T 3.17.7's 24 MPa)")
    D.joint("bond", (FP, (x_front - IA_L, 0.0, zc), "plane", None,
                     (1, 0, 0)),
            (IA, (x_front - IA_L, 0.0, zc), "plane", None, (-1, 0, 0)),
            "the front plate bonded over the honeycomb's cells")
    return {"aip_x": [round(x_front, 2), round(x_face, 2)],
            "aip_yz": [[-half, half], [zf, F.BULK_TOP_Z]],
            "ia_x": [round(x_front - IA_L, 2), round(x_front, 2)],
            "ia_yz": [[-IA_W / 2.0, IA_W / 2.0], list(IA_Z)],
            "numbers": nums}


# --- the harness (T 4.5, T 5) ------------------------------------------------
# A six-point FHR harness to FIA 8853/2016 (T 5.2.1): 3 in lap belts, 2 in
# shoulder straps (allowed with a frontal head restraint, T 5.2.1), 2 in
# crotch straps; one camlock. The seat back is at 50 deg (T 5.1.4,
# reclined): the lap belt 60-80 deg in side view (T 5.4.5), the crotch
# straps at the lap anchors with the driver sitting on them (T 5.6.1's
# second setup; T 5.2.1: reclined, so the crotch straps carry tilt-lock
# adjusters). The anchors are the frame's (fs_frame: the lap node, the
# shoulder harness bar at the struts' nodes, 200 mm apart, T 5.5.4).
HARNESS = "Driver harness (Schroth Profi II-6 FHR)"
HARNESS_KG = 1.5           # ESTIMATE (no catalogue mass given)
STRAP_T = 1.3
LAP_W, SH_W, AS_W = 75.0, 50.0, 50.0
BUCKLE = (70.0, 80.0, 15.0)    # along the trunk, across, thick
EYE_Y = 233.0              # the lap eye bolts: outboard of the seat's side
#                            (229), inboard of the lower rail (248.4)
BOSS = (22.0, 22.0, 25.0)  # x, y, z: the eye bolts' welded bosses
EYE = {"shank_d": 11.11, "ring_od": 32.0, "ring_id": 16.0, "ring_t": 10.0,
       "shoulder": 4.0}    # 7/16-20 UNF eye bolt
HOOK = (20.0, 8.0, 18.0)   # the snap hook's envelope (x, y, z)
SH_TAB_T = 5.0             # the shoulder tabs, 4130 (T 4.5.5: >= 1.6 steel)
SH_HOLE_UP = 25.0          # the shoulder strap's bolt over the bar's axis
SH_HOLE_FWD = 8.0          # and ahead of it
SH_FIT_T = 4.0             # the strap's bolt-in fitting


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def harness_geometry(g):
    """The harness's points in the car (left side; the right mirrors)."""
    L = g.lay
    p = L["percy"]
    hip = np.array([p["hip"][0], 0.0, p["hip"][1]])
    sh = np.array([p["shoulder"][0], 0.0, p["shoulder"][1]])
    a = unit(sh - hip)                       # up the trunk
    n = np.array([-a[2], 0.0, a[0]])         # out of the chest
    r = p["r_small"]                         # the driver's trunk radius
    bc = hip + a * 60.0 + n * r              # the buckle's back, on the
    #                                          trunk below the ribs
    sc = FS.member(g, "Seat cross")
    x_sc, z_sc = sc["points"][0][0], sc["points"][0][2]
    boss_z = (z_sc + sc["od"] / 2.0 + FS.WELD_GAP,
              z_sc + sc["od"] / 2.0 + FS.WELD_GAP + BOSS[2])
    eye_c = np.array([x_sc, EYE_Y, boss_z[1] + EYE["shoulder"]
                      + EYE["ring_od"] / 2.0])
    hook_z = (eye_c[2] + EYE["ring_od"] / 2.0,
              eye_c[2] + EYE["ring_od"] / 2.0 + HOOK[2])
    hook_top = np.array([x_sc, EYE_Y, hook_z[1]])
    bar = FS.member(g, "Shoulder harness bar")
    xb, zb = bar["points"][0][0], bar["points"][0][2]
    rb = bar["od"] / 2.0
    hole = np.array([xb - SH_HOLE_FWD, 100.0, zb + SH_HOLE_UP])
    s_top = np.array([p["shoulder"][0], 100.0, p["shoulder"][1] + r])
    side = bc + n * BUCKLE[2] / 2.0
    lap_end = side + np.array([0.0, BUCKLE[1] / 2.0, 0.0])
    groin = np.array([p["hip"][0] - 120.0, 40.0,
                      p["seat_bottom_z"] + 0.1])
    b_bot = side - a * BUCKLE[0] / 2.0 + np.array([0.0, 20.0, 0.0])
    b_top = side + a * BUCKLE[0] / 2.0 + np.array([0.0, 25.0, 0.0])
    chest = hip + a * 320.0 + n * (r + 1.5) + np.array([0.0, 60.0, 0.0])
    deg = math.degrees
    lap_dir = lap_end - hook_top
    return {"hip": hip, "shoulder": sh, "a": a, "n": n, "buckle": bc,
            "boss_z": boss_z, "eye": eye_c, "hook_z": hook_z,
            "hook_top": hook_top, "bar": (xb, zb, rb), "hole": hole,
            "shoulder_top": s_top, "lap_end": lap_end, "groin": groin,
            "buckle_bottom": b_bot, "buckle_top": b_top, "chest": chest,
            "angles": {
                # T 5.4.5 (reclined): the lap belt in side view
                "lap_deg": round(deg(math.atan2(
                    lap_dir[2], -lap_dir[0])), 1),
                # T 5.5.5: shoulder to the mounting point, + above
                "shoulder_deg": round(deg(math.atan2(
                    hole[2] - s_top[2], hole[0] - s_top[0])), 1),
                # T 5.5.4: the shoulder mounts' centres apart
                "shoulder_mounts_apart_mm": 2.0 * hole[1],
                # T 5.6.1: second setup, the anchors at the lap's
                "antisub_anchor": "at the lap anchors (T 5.6.1, 2nd)"}}


def _strap(name, p0, p1, w, wdir, up=None):
    """A strap from p0 to p1, w wide, its width along wdir (made square to
    the strap), STRAP_T thick to the side `up` (a world direction) if
    given."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    u = unit(p1 - p0)
    v = unit(np.asarray(wdir, float) - (np.asarray(wdir, float) @ u) * u)
    nn = np.cross(u, v)
    if up is not None and float(nn @ np.asarray(up, float)) < 0:
        v = -v
    o = p0 - v * w / 2.0
    return FS.plate(name, o, u, v, FS.rect(0.0, float(np.linalg.norm(
        p1 - p0)), 0.0, w), STRAP_T)


def _arc_poly(c, R, a0, a1, step=10.0):
    """Points on a circle (x, z) round c from a0 to a1 deg, set out so the
    chords stay outside radius R (vertices at R / cos(step / 2))."""
    n = max(2, int(abs(a1 - a0) / step) + 1)
    rv = R / math.cos(math.radians(abs(a1 - a0) / (n - 1) / 2.0))
    return [(c[0] + rv * math.cos(math.radians(a0 + (a1 - a0) * k
                                                / (n - 1))),
             c[1] + rv * math.sin(math.radians(a0 + (a1 - a0) * k
                                               / (n - 1))))
            for k in range(n)]


def harness(D, g):
    """The harness (one bought part: straps, adjusters, camlock, fittings),
    its anchors (eye bolts in bosses welded on the seat cross; bolt-in
    fittings on tabs welded on the shoulder bar), and the joint that
    holds the driver: the buckle on the driver's trunk (a clamp: the belts
    worn tight, T 5.2.3)."""
    H = harness_geometry(g)
    a, n = H["a"], H["n"]
    D.part(HARNESS, "rubber", FS.bought(
        "Schroth Racing", "Profi II-6 FHR, FIA 8853/2016 (3 in lap, 2 in "
        "shoulder and crotch straps, tilt-lock adjusters)", None, None,
        "part number to confirm with Schroth; the straps as plates on "
        "their lines (they wrap the driver), the mass an ESTIMATE by "
        "override", verified=False), mass_g=1000.0 * HARNESS_KG)
    # the camlock on the driver's belly: its back on the trunk's surface
    D.body(HARNESS, FS.plate("camlock", H["buckle"], a, (0, 1.0, 0),
                             FS.rect(-BUCKLE[0] / 2, BUCKLE[0] / 2,
                                     -BUCKLE[1] / 2, BUCKLE[1] / 2),
                             BUCKLE[2]))
    hx = H["hook_top"][0]
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        m = np.array([1.0, s, 1.0])
        # the snap hook on the eye
        # (a forged hook: its side profile rounded, 8 mm thick)
        import fs_shapes as SH
        z0h, z1h = H["hook_z"]
        D.body(HARNESS, SH.rplate(
            f"snap hook {tag}", (hx - HOOK[0] / 2, s * EYE_Y + HOOK[1] / 2,
                                 z0h), (1, 0, 0), (0, 0, 1),
            FS.rect(0, HOOK[0], 0, z1h - z0h), HOOK[1],
            [6.0, 6.0, 4.0, 4.0], look=SH.STEEL))
        ht = H["hook_top"] * m
        lap0 = ht + unit(H["lap_end"] * m - ht) * 25.0
        D.body(HARNESS, FS.cyl(f"lap belt adjuster {tag}", ht, lap0, 6.0))
        D.body(HARNESS, _strap(f"lap belt {tag}", lap0, H["lap_end"] * m,
                               LAP_W, a))
        D.body(HARNESS, _strap(f"crotch strap {tag} (under the thigh)", ht,
                               H["groin"] * m, AS_W, (0, 0, 1.0), up=(0, 0,
                                                                        1)))
        D.body(HARNESS, _strap(f"crotch strap {tag} (up to the camlock)",
                               H["groin"] * m, H["buckle_bottom"] * m,
                               AS_W, (0, 1.0, 0)))
        # the shoulder strap: its fitting on the tab's inboard face, then
        # forward over the shoulder and down the chest
        hole = H["hole"] * m
        d0 = unit(H["shoulder_top"] - H["hole"])
        y_fit = 100.0 - SH_TAB_T / 2.0 - SH_FIT_T       # left, inboard
        fit_y = (y_fit, y_fit + SH_FIT_T) if s > 0 else \
            (-y_fit - SH_FIT_T, -y_fit)
        f0 = H["hole"] + d0 * 30.0                     # the fitting's nose
        D.body(HARNESS, FS.plate(
            f"shoulder fitting {tag}", (0.0, fit_y[1], 0.0), (1, 0, 0),
            (0, 0, 1), [(H["hole"][0] + 14.0, H["hole"][2] - 9.0),
                        (H["hole"][0] + 14.0, H["hole"][2] + 14.0),
                        (f0[0], f0[2] + 14.0), (f0[0], f0[2] - 14.0)],
            SH_FIT_T, [(H["hole"][0], H["hole"][2], FS.HOLE["M12"])]))
        p1 = np.array([f0[0], s * (y_fit + SH_FIT_T / 2.0), f0[2]])
        D.body(HARNESS, _strap(f"shoulder strap {tag} (to the shoulder)",
                               p1, H["shoulder_top"] * m, SH_W,
                               (0, 1.0, 0)))
        D.body(HARNESS, _strap(f"shoulder strap {tag} (over the chest)",
                               H["shoulder_top"] * m, H["chest"] * m, SH_W,
                               (0, 1.0, 0)))
        D.body(HARNESS, _strap(f"shoulder strap {tag} (to the camlock)",
                               H["chest"] * m, H["buckle_top"] * m, SH_W,
                               (0, 1.0, 0)))
        # the fitting's bolt: M12 8.8 through the tab and the fitting
        D.bolt(np.array([hole[0], s * (100.0 + SH_TAB_T / 2.0), hole[2]]),
               (0, -s, 0), SH_TAB_T + SH_FIT_T, size="M12", std="iso4017",
               why=f"shoulder strap {tag} to its tab")
    # the shoulder tabs: on the bar's top at the struts' nodes, welded
    ST = "Harness shoulder tabs (welded to the bar)"
    D.part(ST, "steel", FS.made("sheet", "5 mm 4130, laser-cut, welded "
           "to the shoulder harness bar"), mirror=True,
           sheet={"material": "steel", "gauge": "5mm"})
    xb, zb, rb = H["bar"]
    hx_, hz_ = H["hole"][0], H["hole"][2]
    # its bottom edge round the bar's top from 75 deg (clear of the
    # strut, which leaves the bar's rear-bottom at the node) to 175 deg
    arc = _arc_poly((xb, zb), rb + FS.WELD_GAP, 75.0, 175.0)
    poly = arc + [(hx_ - 20.0, hz_ - 2.0), (hx_ - 12.0, hz_ + 20.0),
                  (hx_ + 12.0, hz_ + 20.0), (hx_ + 20.0, hz_)]
    D.body(ST, FS.plate("shoulder tab", (0.0, 100.0 + SH_TAB_T / 2.0, 0.0),
                        (1, 0, 0), (0, 0, 1), poly, SH_TAB_T,
                        [(hx_, hz_, FS.HOLE["M12"])]))
    q = (xb + (rb + FS.WELD_GAP) * math.cos(math.radians(120.0)), 100.0,
         zb + (rb + FS.WELD_GAP) * math.sin(math.radians(120.0)))
    D.joint("weld", (ST, q, None, None, None),
            ({"ext": ["Frame (car)", "Frame"]}, q, "cylinder", rb, None),
            "the shoulder tab welded to the bar", mirror=True)
    # the lap anchors: an eye bolt in a boss welded on the seat cross
    BS = "Harness eye bosses (welded on)"
    D.part(BS, "steel", FS.made("machined", "4130 block, drilled and "
           "tapped 7/16-20 UNF; drawing"), mirror=True, drawing=True)
    z0, z1 = H["boss_z"]
    D.body(BS, FS.plate("eye boss", (hx - BOSS[0] / 2, EYE_Y - BOSS[1] / 2,
                                     z0), (1, 0, 0), (0, 1, 0),
                        FS.rect(0, BOSS[0], 0, BOSS[1]), BOSS[2],
                        [(BOSS[0] / 2, BOSS[1] / 2, EYE["shank_d"])]))
    EB = "Harness eye bolt (UNF 7-16)"
    D.part(EB, "steel", FS.bought(
        "Schroth Racing", "eye bolt 7/16-20 UNF, its jam nut (the "
        "harness's bolt-in hardware)", None, None, "envelope ESTIMATED",
        verified=False), mirror=True)
    ec = H["eye"]
    D.body(EB, FS.cyl("shank", (hx, EYE_Y, z0 + 2.0), (hx, EYE_Y, z1),
                      EYE["shank_d"] / 2.0))
    D.body(EB, FS.cyl("collar", (hx, EYE_Y, z1), (hx, EYE_Y, z1 +
                                                  EYE["shoulder"]), 9.0))
    D.body(EB, FS.cyl("eye", (hx, EYE_Y - EYE["ring_t"] / 2, ec[2]),
                      (hx, EYE_Y + EYE["ring_t"] / 2, ec[2]),
                      EYE["ring_od"] / 2.0, EYE["ring_id"] / 2.0))
    D.joint("clamp", (EB, (hx, EYE_Y, (z0 + z1) / 2), "cylinder",
                      EYE["shank_d"] / 2, None),
            (BS, (hx, EYE_Y, (z0 + z1) / 2), "cylinder",
             EYE["shank_d"] / 2, None),
            "the eye bolt threaded into its boss, the jam nut on it",
            mirror=True)
    q = (hx, EYE_Y, z0)
    D.joint("weld", (BS, q, "plane", None, (0, 0, -1.0)),
            ({"ext": ["Frame (car)", "Frame"]}, q, "cylinder",
             FS.member(g, "Seat cross")["od"] / 2.0, None),
            "the boss welded on the seat cross", mirror=True)
    D.joint("clip", (HARNESS, (hx, EYE_Y, H["hook_z"][0]), "plane", None,
                     (0, 0, -1.0)),
            (EB, (hx, EYE_Y, H["hook_z"][0]), "cylinder",
             EYE["ring_od"] / 2, None),
            "the snap hooks on the eye bolt (T 5.4.3: pivots in side view)",
            mirror=True)
    # the driver held: the camlock on the trunk (in `Car with driver`)
    D.joints_driver.append({
        "kind": "clamp",
        "a": (HARNESS, tuple(H["buckle"]), "plane", None, tuple(-n)),
        "b": ({"ext": ["Driver"]}, tuple(H["buckle"]), "cylinder", 100.0,
              None),
        "why": "the harness worn tight round the driver (T 5.2.3)",
        "mirror": False})
    return {k: (v.round(1).tolist() if isinstance(v, np.ndarray) else v)
            for k, v in H.items()}


def seat_cuts(g):
    """Where the harness passes the seat (T 5.3.3, T 5.4.2): a notch at
    each rear corner of the pan for the lap anchor and its belts, and a
    slot in the back for each shoulder strap. Boxes (x, y, z) per side."""
    H = harness_geometry(g)
    hx = H["hook_top"][0]
    out = []
    for s in (1.0, -1.0):
        ys = sorted((s * 212.0, s * 260.0))
        out.append(("harness notch", (hx - 30.0, hx + 25.0), tuple(ys),
                    (50.0, H["hook_z"][1] + 10.0)))
        ys = sorted((s * 65.0, s * 130.0))
        out.append(("shoulder strap slot", (H["hole"][0] - 60.0,
                                            H["hole"][0] + 12.0),
                    tuple(ys), (H["hole"][2] - 25.0,
                                H["hole"][2] + 60.0)))
    return out


# --- the jacks and the push bar (T 13.1, T 13.2) ----------------------------
# All four wheels are driven, so the jacks lift all four 75 mm (T 13.2.1):
# two, a front one under the bulkhead's bottom tube and a rear one under
# a bar behind the rear impact structure, 33 mm over the diffuser's top
# (its saddle slides in there); the pickup points carry T 13.2.4's orange
# triangles. The push bar's pins go through an eye on each rear upright.
JACK = {"x": 1770.0, "z": 100.0, "half": 150.0, "stub_y": 130.0}


def jack_and_tow(D, g):
    rb_ = FS.member(g, "Rear bottom")
    xr, zr = rb_["points"][0][0], rb_["points"][0][2]
    r = rb_["od"] / 2.0
    JB = "Rear jacking bar"
    D.part(JB, "steel", FS.made("weldment", "25.4 x 1.65 4130 bar and "
           "two stubs welded to the rear bottom tube; orange; drawing"),
           drawing=True)
    dd = unit((JACK["x"] - xr, 0.0, JACK["z"] - zr))
    D.body(JB, FS.cyl("bar", (JACK["x"], -JACK["half"], JACK["z"]),
                      (JACK["x"], JACK["half"], JACK["z"]), r, r - 1.65))
    for s in (1.0, -1.0):
        y = s * JACK["stub_y"]
        p0 = np.array([xr, y, zr]) + dd * r
        p1 = np.array([JACK["x"], y, JACK["z"]]) - dd * r
        D.body(JB, FS.cyl(f"stub {'L' if s > 0 else 'R'}", p0, p1, r,
                          r - 1.65))
    p0 = np.array([xr, JACK["stub_y"], zr]) + dd * r
    D.joint("weld", (JB, tuple(p0), None, None, None),
            ({"ext": ["Frame (car)", "Frame"]}, tuple(p0), "cylinder", r,
             None), "the jacking bar's stub welded to the rear bottom tube",
            mirror=True)
    up = FS.member(g, "Rear upright L")
    xu, yu = up["points"][0][0], up["points"][0][1]
    ru = up["od"] / 2.0
    TE = "Push bar eyes (welded on)"
    D.part(TE, "steel", FS.made("sheet", "6 mm 4130, laser-cut, welded "
           "to the rear uprights"), mirror=True,
           sheet={"material": "steel", "gauge": "6mm"})
    x0 = xu + ru + FS.WELD_GAP
    D.body(TE, FS.plate("push bar eye", (x0, yu + 3.0, 175.0), (1, 0, 0),
                        (0, 0, 1), FS.rect(0.0, 32.0, 0.0, 50.0), 6.0,
                        [(20.0, 25.0, 12.5)]))
    q = (x0, yu, 200.0)
    D.joint("weld", (TE, q, "plane", None, (-1.0, 0, 0)),
            ({"ext": ["Frame (car)", "Frame"]}, q, "cylinder", ru, None),
            "the push bar eye welded to the rear upright", mirror=True)
    return {"jack": JACK, "eye_x": [x0, x0 + 32.0], "eye_z": [175.0, 225.0]}


def design(D, g, info):
    """Every round-4 safety part into the systems' Design D."""
    if not hasattr(D, "joints_driver"):
        D.joints_driver = []
    info["ia_aip"] = ia_aip(D, g)
    info["harness"] = harness(D, g)
    info["jack_tow"] = jack_and_tow(D, g)
    return info
