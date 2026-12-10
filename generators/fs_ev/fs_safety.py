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
# The standard FSAE IA, Type 12 (SAE drawing FSAE-IA-12: Impaxx 700 foam,
# fsaeonline.com/content/FSAE_Spec_IA_TYPE_12.PDF): a frustum 14.0 x 12.0
# in at its base, 10.0 in deep, its sides at 16.7 deg (the 14 in way) and
# 21.8 deg (the 12 in way), so its front is 8.0 x 4.0 in: T 3.17.2's 200 x
# 100. No change but the drawing's radii is allowed. It needs no test
# (T 3.17.7) on a 1.5 mm steel AIP welded round its whole perimeter to a
# steel bulkhead (ours), a bulkhead no wider than 400 / higher than 350
# (ours: 395 x 340 outside; it has a diagonal besides), and no
# non-crushable object in front view of the AIP (T 3.19.4: the front
# wing's main element passes under it, fs_spec.BULKHEAD_LOW_Z).
# It replaced a tested honeycomb block (README "The impact attenuator and
# the AIP").
# (its dimensions are fs_bodywork's: the nose is drawn round it)
from fs_bodywork import IA_BASE, IA_FRONT, IA_L, IN   # noqa: E402
IA_KG = 0.70                              # SAE's Type 12 (Impaxx 700)
IA_PEAK_N = 95000.0                       # T 3.19.4: the standard IA's
IA_TEST_KG, IA_TEST_V = 300.0, 7.0        # T 3.19.1
AIP_T = 1.5                               # T 3.17.3: steel baseline
# The IA to the AIP (T 3.17.5): "a minimum of four 8 mm metric grade 8.8
# bolts" (critical fasteners, T 10), or adhesive that carries 60 kN in any
# direction; for the standard IA T 3.17.7 asks an adhesive of >= 24 MPa
# shear, and T 3.2.8 halves every nominal adhesive value. A structural
# epoxy's 31 MPa (3M DP460) is 15.5 halved: under 24. So BOLTS: eight
# M8 8.8 through the drawing's eight holes (12.0 x 9.8 in pattern, the
# corners and the sides' middles), counterbored into the foam to a flat
# seat IA_CB from the AIP, an ISO 7093 washer under the head and a nyloc
# on the AIP's back. (Bonded as well would be 60 kN / 15.5 MPa = 3870
# mm^2 of bond at the least, against the 108 400 mm^2 base: what holds is
# the foam's own tensile strength, which SAE's sheet does not give.)
IA_HOLES = [(sy * 6.0 * IN, sz * 4.9 * IN) for sy, sz in
            ((1, 1), (-1, 1), (1, -1), (-1, -1), (0, 1), (0, -1),
             (1, 0), (-1, 0))]
IA_HOLE_D = 9.0                           # M8 clearance (ISO 273 medium)
IA_CB_D, IA_CB = 26.0, 50.0               # counterbore: an M8 ISO 7093
#                                           washer (24) on a flat seat 50
#                                           mm from the AIP


def ia_numbers():
    """T 3.17.5 / T 3.17.7 / T 3.19.1 by hand: the attachment and the
    standard IA's energy."""
    e_need = 0.5 * IA_TEST_KG * IA_TEST_V ** 2
    as_m8, fub = 36.6, 800.0                    # mm^2, MPa (8.8)
    shear = len(IA_HOLES) * 0.6 * fub * as_m8   # single shear at the AIP
    tension = len(IA_HOLES) * 0.9 * fub * as_m8
    return {"ia": "FSAE standard Type 12 (Impaxx 700), SAE FSAE-IA-12",
            "base_mm": [round(v, 1) for v in IA_BASE],
            "front_mm": [round(v, 1) for v in IA_FRONT],
            "length_mm": IA_L, "mass_kg": IA_KG,
            "peak_n": IA_PEAK_N, "energy_needed_j": round(e_need, 0),
            "attachment": {
                "chosen": f"{len(IA_HOLES)} x M8 8.8 (T 3.17.5: >= 4)",
                "bolt_shear_kn": round(shear / 1000.0, 1),
                "bolt_tension_kn": round(tension / 1000.0, 1),
                "adhesive_rule": "T 3.17.5: 60 kN any direction; T 3.17.7: "
                "shear >= 24 MPa; T 3.2.8: nominal values halved",
                "dp460_nominal_mpa": 31.0, "dp460_halved_mpa": 15.5,
                "adhesive_ok_t3177": 15.5 >= 24.0,
                "bond_area_for_60kn_mm2": round(60000.0 / 15.5),
                "base_area_mm2": round(IA_BASE[0] * IA_BASE[1])},
            "pass": len(IA_HOLES) >= 4,
            "note": "the standard IA needs no test data (T 3.19.1); its "
            "peak 95 kN is what T 3.19.4's third method adds the wing "
            "mounts to"}


def ia_aip(D, g):
    """The AIP (1.5 mm steel on the bulkhead's front face, welded along
    its perimeter to the bulkhead tubes, out to their centrelines: T
    3.17.3) and the standard IA bolted to it (T 3.17.5, T 3.17.7)."""
    import fs_frame as F
    L = g.lay
    r = F.R_TUBE
    xb = L["x_bulkhead"]
    zf = L["z_bulk_low"]                    # the bulkhead's bottom member
    half = F.BULK_HALF
    x_face = xb - r - FS.WELD_GAP           # the AIP's back on the tubes
    zc = (zf + F.BULK_TOP_Z) / 2.0          # the IA centred on the AIP
    AIP = "AIP 1.5 mm steel (frame weld-on)"
    D.part(AIP, "steel", FS.made("sheet", "1.5 mm steel, laser-cut, "
           "welded round its perimeter to the bulkhead (T 3.17.3), eight "
           "9 mm holes for the IA's bolts"),
           sheet={"material": "steel", "gauge": "1.5mm"})
    # u = z, v = y: n = u x v = -x, out of the frame; o on the bottom tube
    D.body(AIP, FS.plate("AIP", (x_face, 0.0, zf), (0, 0, 1), (0, 1, 0),
                         FS.rect(0.0, F.BULK_TOP_Z - zf, -half, half),
                         AIP_T, [(zc + hz - zf, hy, IA_HOLE_D)
                                 for hy, hz in IA_HOLES]))
    x_front = x_face - AIP_T
    IA = "Impact attenuator (FSAE standard, Type 12)"
    nums = ia_numbers()
    if IA_BASE[0] / 2.0 > half or IA_BASE[1] / 2.0 > (F.BULK_TOP_Z - zf) / 2:
        raise SystemExit("the standard IA is wider or higher than the AIP "
                         "(T 3.17.2)")
    D.part(IA, "plastic_white", FS.bought(
        "SAE International (FSAE standard IA)", "FSAE-IA-12 (Type 12), "
        "Impaxx 700 foam; drilled for its eight mounting holes (the "
        "drawing's reference holes, counterbored)", 1000.0 * IA_KG,
        "https://fsaeonline.com/content/FSAE_Spec_IA_TYPE_12.PDF",
        "the drawing's dimensions; the mass SAE's", verified=True),
        mass_g=1000.0 * IA_KG)
    D.body(IA, {"k": "frustum", "name": "Impaxx 700 frustum",
                "x": [x_front - IA_L, x_front], "c": [0.0, zc],
                "front": list(IA_FRONT), "base": list(IA_BASE),
                "holes": [[hy, zc + hz, IA_HOLE_D] for hy, hz in IA_HOLES],
                "counterbores": [[hy, zc + hz, IA_CB_D, x_front - IA_CB]
                                 for hy, hz in IA_HOLES]})
    for hy, hz in IA_HOLES:
        D.bolt((x_front - IA_CB, hy, zc + hz), (1, 0, 0), IA_CB + AIP_T,
               size="M8", std="iso4017", why="the standard IA to the AIP "
               "(T 3.17.5: M8 8.8, critical: T 10)")
    # (the IA's base on the AIP is held by those eight bolts: fasteners,
    # not a joint -- a `contact` joint was refused, there is no such kind)
    return {"aip_x": [round(x_front, 2), round(x_face, 2)],
            "aip_yz": [[-half, half], [zf, F.BULK_TOP_Z]],
            "ia_x": [round(x_front - IA_L, 2), round(x_front, 2)],
            "ia_yz": [[-IA_BASE[0] / 2.0, IA_BASE[0] / 2.0],
                      [zc - IA_BASE[1] / 2.0, zc + IA_BASE[1] / 2.0]],
            "ia_front_yz": [[-IA_FRONT[0] / 2.0, IA_FRONT[0] / 2.0],
                            [zc - IA_FRONT[1] / 2.0, zc + IA_FRONT[1] / 2.0]],
            "standard": True, "numbers": nums}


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
BOSS = (22.0, 22.0, 25.0)  # x, y, z: the lap anchor's stack over the seat
#                            cross (its pad, the bracket's flange and neck)
# T 4.5.2: a harness fastened to the primary structure through brackets
# takes two M8 8.8 or stronger at each. The lap anchor: a welded pad on the
# seat cross (LAP_PAD, tapped M8 twice along x, either side of the eye),
# the eye bracket's flange on it with two M8 8.8 socket heads, its eye a
# ring where the eye bolt's was (the snap hook pivots on it as before, T
# 5.4.3). The shoulder anchor: the strap's end fitting on its tab with two
# M8 8.8 along the strap (SH_BOLT_PITCH apart).
LAP_PAD = (56.0, 18.0)     # x, y: the pad and the bracket's flange
LAP_FLANGE_T = 6.0
LAP_NECK_H = 4.0           # the eye's collar between the flange and the ring
LAP_BOLT_DX = 20.0         # the two M8 either side of the eye, along x
LAP_BOLT_LEN = 16.0        # ISO 4762 M8 x 16: 10 mm of thread in the pad
LAP_PAD_T = 12.0           # the pad's tapped block over its saddle
LAP_SADDLE_OVER = 3.0      # the saddle's top over the tube's top
LAP_COLLAR_R = 11.0
SH_BOLT_PITCH = 22.0
EYE = {"shank_d": 11.11, "ring_od": 32.0, "ring_id": 16.0, "ring_t": 10.0,
       "shoulder": 4.0}    # 7/16-20 UNF eye bolt
# The snap hook (Schroth's forged hook with its spring gate, the strap
# sewn round its bar): drawn in its own plane, `a` across (along the eye's
# axis), `h` along the pull from the eye's centre. Its bottom bar passes
# through the eye (6 mm thick, its top edges on the eye's bore), its
# opening round the eye's ring, the strap's slot and the bar the strap
# loops round at the top, as wide as the lap belt.
HOOK_T = 6.0                            # the forging's thickness
HOOK_BAR = (1.5, None)                  # the bottom bar's h span (top: on
#                                         the eye's bore, harness_geometry)
HOOK_OPEN = (6.5, 19.5)                 # the opening's half-width, its top
HOOK_SIDE = 11.5                        # the hook's half-width at the eye
HOOK_SLOT = (26.0, 30.5)                # the strap's slot (h)
HOOK_TOP = 36.0                         # the top bar's outer edge (h)
SH_TAB_T = 5.0             # the shoulder tabs, 4130 (T 4.5.5: >= 1.6 steel)
SH_HOLE_UP = 32.0          # the shoulder fitting's bolts' middle over the
#                            bar's axis: the rear bolt's washer 7 mm over
#                            the bar's top
SH_HOLE_FWD = 8.0          # and ahead of it
SH_FIT_T = 4.0             # the strap's bolt-in fitting (Schroth's, steel)
SH_FIT_SLOT = (25.5, 30.5, 36.0)   # its slot (from the bolt, along the
#                                    strap) and its end: the bar the strap
#                                    loops round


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
    bar = FS.member(g, "Shoulder harness bar")
    xb, zb = bar["points"][0][0], bar["points"][0][2]
    rb = bar["od"] / 2.0
    hole = np.array([xb - SH_HOLE_FWD, 100.0, zb + SH_HOLE_UP])
    s_top = np.array([p["shoulder"][0], 100.0, p["shoulder"][1] + r])
    # the fitting's two M8 along the strap, either side of `hole`
    d_s = unit(s_top - hole)
    sh_bolts = [hole - d_s * SH_BOLT_PITCH / 2.0,
                hole + d_s * SH_BOLT_PITCH / 2.0]
    side = bc + n * BUCKLE[2] / 2.0
    lap_end = side + np.array([0.0, BUCKLE[1] / 2.0, 0.0])
    groin = np.array([p["hip"][0] - 120.0, 40.0,
                      p["seat_bottom_z"] + 0.1])
    b_bot = side - a * BUCKLE[0] / 2.0 + np.array([0.0, 20.0, 0.0])
    b_top = side + a * BUCKLE[0] / 2.0 + np.array([0.0, 25.0, 0.0])
    chest = hip + a * 320.0 + n * (r + 1.5) + np.array([0.0, 60.0, 0.0])
    # the eye bolt is turned in its boss until the eye's ring stands in
    # the vertical plane of the lap belt (as one is set up: the hook then
    # pivots on the ring in side view, T 5.4.3, and lies in the belt's
    # line); the hook hangs on it along the belt's pull
    pull = unit(lap_end - eye_c)
    e_ax = unit(np.cross([pull[0], pull[1], 0.0], [0.0, 0.0, 1.0]))
    nh = unit(np.cross(e_ax, pull))          # the hook's thickness
    # the bottom bar's top edges on the eye's bore (its 6 mm across the
    # bar's thickness), 0.02 off: a hook bearing on its eye
    bar_top = math.sqrt((EYE["ring_id"] / 2.0) ** 2
                        - (HOOK_T / 2.0) ** 2) - 0.02
    hook_top = eye_c + pull * (HOOK_TOP + STRAP_T)   # the strap leaves here
    hook_z = (float(min(eye_c[2] + pull[2] * HOOK_BAR[0]
                        - abs(nh[2]) * HOOK_T / 2,
                        eye_c[2] - EYE["ring_od"] / 2.0)),
              float(eye_c[2] + pull[2] * (HOOK_TOP + STRAP_T)
                    + abs(e_ax[2]) * LAP_W / 2 + abs(nh[2]) * HOOK_T))
    # the crotch strap leaves the hook's bar down to the pan, inside the
    # seat's side, and runs on it to the groin
    pan_z = p["seat_bottom_z"] + 0.1
    pan_in = np.array([x_sc - 40.0, EYE_Y - 40.0, pan_z])
    deg = math.degrees
    lap_dir = lap_end - eye_c
    return {"hip": hip, "shoulder": sh, "a": a, "n": n, "buckle": bc,
            "boss_z": boss_z, "eye": eye_c, "hook_z": hook_z,
            "hook_top": hook_top, "pull": pull, "eye_axis": e_ax,
            "hook_n": nh, "hook_bar_top": bar_top, "pan_in": pan_in,
            "bar": (xb, zb, rb), "hole": hole, "sh_bolts": sh_bolts,
            "shoulder_top": s_top, "lap_end": lap_end, "groin": groin,
            "buckle_bottom": b_bot, "buckle_top": b_top, "chest": chest,
            "angles": {
                # T 5.4.5 (reclined): the lap belt in side view, from
                # the eye it pivots on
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


def _mirror_body(b):
    """A plate or cylinder body (fs_systems' dicts) mirrored in y: a plate's
    origin, u and n reflected and its outline's v negated (u x v must stay
    the extrusion's direction), a cylinder's ends reflected."""
    M = np.array([1.0, -1.0, 1.0])
    b = dict(b, name=b["name"])
    if b["k"] == "plate":
        b["o"] = [float(v) for v in np.asarray(b["o"]) * M]
        b["u"] = [float(v) for v in np.asarray(b["u"]) * M]
        b["n"] = [float(v) for v in np.asarray(b["n"]) * M]
        b["poly"] = [(a, -c) for a, c in b["poly"]]
        b["holes"] = [(a, -c, dd) for a, c, dd in b["holes"]]
        b["loops"] = [[(a, -c) for a, c in lp] for lp in b["loops"]]
    elif b["k"] == "cyl":
        b["a"] = [float(v) for v in np.asarray(b["a"]) * M]
        b["b"] = [float(v) for v in np.asarray(b["b"]) * M]
    else:
        raise ValueError(f"cannot mirror a {b['k']} body")
    return b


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
    import fs_shapes as SH
    ec, pull, e_ax, nh = H["eye"], H["pull"], H["eye_axis"], H["hook_n"]
    hx = ec[0]
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        m = np.array([1.0, s, 1.0])

        def put(b):
            D.body(HARNESS, b if s > 0 else _mirror_body(b))
        # the snap hook on the eye: drawn across (e_ax) and along the pull
        # in its plane, HOOK_T thick about it
        bt = H["hook_bar_top"]
        hw = LAP_W / 2.0 + 4.0
        outer = [(-HOOK_SIDE, HOOK_BAR[0]), (HOOK_SIDE, HOOK_BAR[0]),
                 (HOOK_SIDE, HOOK_OPEN[1] - 1.5), (hw, HOOK_SLOT[0] - 2.0),
                 (hw, HOOK_TOP), (-hw, HOOK_TOP), (-hw, HOOK_SLOT[0] - 2.0),
                 (-HOOK_SIDE, HOOK_OPEN[1] - 1.5)]
        opening = [(-HOOK_OPEN[0], bt), (HOOK_OPEN[0], bt),
                   (HOOK_OPEN[0], HOOK_OPEN[1]),
                   (-HOOK_OPEN[0], HOOK_OPEN[1])]
        slot_ = [(-LAP_W / 2 - 0.5, HOOK_SLOT[0]),
                 (LAP_W / 2 + 0.5, HOOK_SLOT[0]),
                 (LAP_W / 2 + 0.5, HOOK_SLOT[1]),
                 (-LAP_W / 2 - 0.5, HOOK_SLOT[1])]
        # (plate: o + a u + b v, extruded along u x v = -nh; o half the
        # thickness to +nh so it is centred on the eye)
        put(SH.rplate(f"snap hook {tag}", ec - nh * HOOK_T / 2.0, e_ax,
                      pull, outer, HOOK_T,
                      [2.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0, 3.0],
                      holes=[(0.0, 0.0, 0.0, opening),
                             (0.0, 0.0, 0.0, slot_)], look=SH.STEEL))
        # the lap belt sewn round the top bar: a loop through the slot and
        # round the bar, then the belt along its pull, across the eye's
        # axis (the hook's plane is the belt's)
        ring = []
        for k, (ha, hb) in enumerate(((HOOK_SLOT[1], HOOK_TOP),)):
            ring = [(ha - STRAP_T, -HOOK_T / 2 - STRAP_T),
                    (hb + STRAP_T, -HOOK_T / 2 - STRAP_T),
                    (hb + STRAP_T, HOOK_T / 2 + STRAP_T),
                    (ha - STRAP_T, HOOK_T / 2 + STRAP_T)]
            inner = [(ha, -HOOK_T / 2), (hb, -HOOK_T / 2),
                     (hb, HOOK_T / 2), (ha, HOOK_T / 2)]
        put(FS.plate(f"lap belt loop {tag}", ec - e_ax * LAP_W / 2.0, pull,
                     nh, ring, LAP_W, [(0.0, 0.0, 0.0, inner)]))
        lap0 = H["hook_top"]
        lap_end = H["lap_end"] * np.array([1.0, 1.0, 1.0])
        put(_strap(f"lap belt {tag}", lap0, lap_end, LAP_W, e_ax))
        # the adjuster on the belt, 30 mm up from the hook
        adj = lap0 + pull * 30.0
        put(FS.plate(f"lap belt adjuster {tag}",
                     adj - e_ax * (LAP_W / 2 + 3.0) + nh * (STRAP_T / 2),
                     pull, e_ax, FS.rect(0.0, 28.0, 0.0, LAP_W + 6.0), 4.0))
        # the crotch strap sewn in the same loop: from the bar's end down
        # inside the seat's side to its pan, along the pan (the driver
        # sits on it, T 5.6.1's second setup) to the groin, up to the
        # camlock
        pin, groin = H["pan_in"], H["groin"]
        # (sewn to the lap belt's underside 20 mm up from the loop, so it
        # leaves the belt along a seam: started in the loop, its edge cut
        # through the loop and the belt as a fin)
        # Its width lies along the eye's axis, as the belt's does (a width
        # square to its own line stood out of the belt as a fin), so its
        # line is made square to that axis: the seam 15 mm off the
        # belt's middle, the foot on the pan 10.5 mm the other way
        c0 = lap0 + pull * 20.0 - nh * STRAP_T
        k = float((pin - c0) @ e_ax)
        c0 = c0 + e_ax * k * 15.0 / 25.5
        pin = pin - e_ax * float((pin - c0) @ e_ax)
        put(_strap(f"crotch strap {tag} (to the pan)", c0, pin, AS_W,
                   e_ax, up=(0, 0, 1.0)))
        put(_strap(f"crotch strap {tag} (under the thigh)", pin, groin,
                   AS_W, np.cross([0.0, 0.0, 1.0], groin - pin),
                   up=(0, 0, 1.0)))
        # (its width level: a width square to the strap only, tilted by
        # its rake, put a corner into the pan)
        put(_strap(f"crotch strap {tag} (up to the camlock)", groin,
                   H["buckle_bottom"], AS_W,
                   np.cross([0.0, 0.0, 1.0], H["buckle_bottom"] - groin),
                   up=(0, 0, 1.0)))
        # the shoulder strap: Schroth's bolt-in end fitting on the tab's
        # inboard face, the strap looped through its slot round its end
        # bar, flat on the fitting (edge-on, the M12 horizontal), turning
        # through 90 deg to lie flat over the shoulder, down the chest
        hole = H["hole"] * m
        y_fit = 100.0 - SH_TAB_T / 2.0 - SH_FIT_T       # left, inboard
        hl = H["hole"]
        d0 = unit(H["shoulder_top"] - hl)               # in xz (y = 100)
        e0 = unit(np.cross([0.0, 1.0, 0.0], d0))        # in xz, across
        u2 = lambda v: (float(v[0]), float(v[2]))       # noqa: E731
        sw = SH_W / 2.0 + 5.0
        P = lambda dd, ee: hl + d0 * dd + e0 * ee       # noqa: E731
        # (two M8 along the strap, SH_BOLT_PITCH apart about `hole`; its
        # tail 10 mm under the bolts, clear of the bar under it, and 12.5
        # behind the rear one; the outline running out to the slot's width
        # ahead of the front one)
        hb = SH_BOLT_PITCH / 2.0
        fit = [u2(P(-hb - 12.5, -10.0)), u2(P(-hb - 12.5, 12.0)),
               u2(P(SH_FIT_SLOT[0] - 6.0, sw)), u2(P(SH_FIT_SLOT[2], sw)),
               u2(P(SH_FIT_SLOT[2], -sw)),
               u2(P(SH_FIT_SLOT[0] - 6.0, -sw)), u2(P(hb, -10.0))]
        slot_f = [u2(P(SH_FIT_SLOT[0], -SH_W / 2 - 1.0)),
                  u2(P(SH_FIT_SLOT[1], -SH_W / 2 - 1.0)),
                  u2(P(SH_FIT_SLOT[1], SH_W / 2 + 1.0)),
                  u2(P(SH_FIT_SLOT[0], SH_W / 2 + 1.0))]
        put(FS.plate(f"shoulder fitting {tag}",
                     (0.0, y_fit + SH_FIT_T, 0.0), (1, 0, 0), (0, 0, 1),
                     fit, SH_FIT_T,
                     [(q[0], q[2], FS.HOLE["M8"]) for q in H["sh_bolts"]]
                     + [(0.0, 0.0, 0.0, slot_f)]))
        # the loop round the fitting's end bar (through the slot)
        ha, hb = SH_FIT_SLOT[1], SH_FIT_SLOT[2]
        loop = [(ha - STRAP_T, y_fit - STRAP_T),
                (hb + STRAP_T, y_fit - STRAP_T),
                (hb + STRAP_T, y_fit + SH_FIT_T + STRAP_T),
                (ha - STRAP_T, y_fit + SH_FIT_T + STRAP_T)]
        barq = [(ha, y_fit), (hb, y_fit), (hb, y_fit + SH_FIT_T),
                (ha, y_fit + SH_FIT_T)]
        # (u = d0, v = y; extruded along d0 x y, across the strap)
        nrm = unit(np.cross(d0, [0.0, 1.0, 0.0]))
        o_l = hl * np.array([1.0, 0.0, 1.0]) - nrm * SH_W / 2.0
        put(FS.plate(f"shoulder strap {tag} (loop)", o_l, d0,
                     (0.0, 1.0, 0.0), loop, SH_W, [(0.0, 0.0, 0.0, barq)]))
        # flat on the fitting's inboard face from the slot, then turning
        p_a = hl + d0 * (SH_FIT_SLOT[0] + 1.0)
        p_a[1] = y_fit
        p_b = p_a + d0 * 40.0
        put(_strap(f"shoulder strap {tag} (on the fitting)", p_a, p_b, SH_W,
                   e0, up=(0.0, -1.0, 0.0)))
        # the turn as short flat lengths, each 15 deg on from the last
        # (three plates read as loose slivers over the seat's back)
        n_tw = 6
        p_c = p_b + (H["shoulder_top"] - p_b) * 0.6
        for k in range(n_tw):
            q0 = p_b + (p_c - p_b) * k / n_tw
            q1 = p_b + (p_c - p_b) * (k + 1) / n_tw
            ang = math.radians(90.0 * (k + 0.5) / n_tw)
            tw = math.cos(ang) * e0 + math.sin(ang) * np.array([0, 1.0, 0])
            put(_strap(f"shoulder strap {tag} (turning {k + 1})", q0, q1,
                       SH_W, tw, up=(0.0, -1.0, 1.0)))
        put(_strap(f"shoulder strap {tag} (to the shoulder)", p_c,
                   H["shoulder_top"], SH_W, (0, 1.0, 0)))
        D.body(HARNESS, _strap(f"shoulder strap {tag} (over the chest)",
                               H["shoulder_top"] * m, H["chest"] * m, SH_W,
                               (0, 1.0, 0)))
        D.body(HARNESS, _strap(f"shoulder strap {tag} (to the camlock)",
                               H["chest"] * m, H["buckle_top"] * m, SH_W,
                               (0, 1.0, 0)))
        # the fitting's bolts: two M8 8.8 through the tab and the fitting
        # (T 4.5.2)
        for k, q in enumerate(H["sh_bolts"]):
            D.bolt(np.array([q[0], s * (100.0 + SH_TAB_T / 2.0), q[2]]),
                   (0, -s, 0), SH_TAB_T + SH_FIT_T, size="M8",
                   std="iso4017",
                   why=f"shoulder strap {tag} to its tab ({k + 1} of 2)")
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
    # (two M8 along the strap: the outline 13 mm round each hole, the
    # front one's 3 mm higher and 10.5 ahead, the rear one's over the bar)
    (fx, fz), (rx, rz) = sorted(((q[0], q[2]) for q in H["sh_bolts"]))
    poly = arc + [(fx - 13.0, fz - 6.0), (fx - 8.0, fz + 13.0),
                  (rx + 8.0, rz + 13.0), (rx + 14.0, rz - 4.0)]
    D.body(ST, FS.plate("shoulder tab", (0.0, 100.0 + SH_TAB_T / 2.0, 0.0),
                        (1, 0, 0), (0, 0, 1), poly, SH_TAB_T,
                        [(q[0], q[2], FS.HOLE["M8"])
                         for q in H["sh_bolts"]]))
    q = (xb + (rb + FS.WELD_GAP) * math.cos(math.radians(120.0)), 100.0,
         zb + (rb + FS.WELD_GAP) * math.sin(math.radians(120.0)))
    D.joint("weld", (ST, q, None, None, None),
            ({"ext": ["Frame (car)", "Frame"]}, q, "cylinder", rb, None),
            "the shoulder tab welded to the bar", mirror=True)
    # the lap anchors (T 4.5.2): a pad welded on the seat cross, tapped
    # M8 twice along x; the eye bracket's flange on it with two M8 8.8
    # socket heads, its collar and its ring where the eye bolt's were
    BS = "Harness lap pads (welded on)"
    D.part(BS, "steel", FS.made("machined", "4130 block, drilled and "
           "tapped M8 twice; drawing"), mirror=True, drawing=True)
    z0, z1 = H["boss_z"]
    zp = z1 - LAP_FLANGE_T - LAP_NECK_H        # the pad's top
    zs = zp - LAP_PAD_T                         # its saddle's top
    px, py = LAP_PAD
    bx = [hx - LAP_BOLT_DX, hx + LAP_BOLT_DX]
    D.body(BS, FS.plate("lap pad", (hx - px / 2, EYE_Y - py / 2, zs),
                        (1, 0, 0), (0, 1, 0), FS.rect(0, px, 0, py),
                        LAP_PAD_T, taps=[(x_ - hx + px / 2, py / 2, "M8",
                                          LAP_PAD_T - 1.0) for x_ in bx]))
    # (tapped blind, 1 mm short of the saddle under the pad)
    # the saddle under it, coped round the seat cross's top half (welded
    # along both flanks and round both faces' arcs: fs_joints)
    sc_ = FS.member(g, "Seat cross")
    z_sc, r_c = sc_["points"][0][2], sc_["od"] / 2.0 + FS.WELD_GAP
    sad = ([(hx + px / 2, zs), (hx + px / 2, z_sc)] +
           _arc_poly((hx, z_sc), r_c, 0.0, 180.0) +
           [(hx - px / 2, z_sc), (hx - px / 2, zs)])
    D.body(BS, FS.plate("lap pad saddle", (0.0, EYE_Y + py / 2, 0.0),
                        (1, 0, 0), (0, 0, 1), sad, py))
    EB = "Harness lap eye brackets"
    D.part(EB, "steel", FS.made("machined", "4130: a flange with two M8 "
           "clearance holes, a collar and the eye's ring in one; drawing"),
           mirror=True, drawing=True)
    D.body(EB, FS.plate("flange", (hx - px / 2, EYE_Y - py / 2, zp),
                        (1, 0, 0), (0, 1, 0), FS.rect(0, px, 0, py),
                        LAP_FLANGE_T, [(x_ - hx + px / 2, py / 2,
                                        FS.HOLE["M8"]) for x_ in bx]))
    D.body(EB, FS.cyl("collar", (hx, EYE_Y, zp + LAP_FLANGE_T),
                      (hx, EYE_Y, z1 + EYE["shoulder"]), LAP_COLLAR_R))
    D.body(EB, FS.cyl("eye", ec - e_ax * EYE["ring_t"] / 2,
                      ec + e_ax * EYE["ring_t"] / 2,
                      EYE["ring_od"] / 2.0, EYE["ring_id"] / 2.0))
    for k, x_ in enumerate(bx):
        D.bolt((x_, EYE_Y, zp + LAP_FLANGE_T), (0, 0, -1.0), LAP_FLANGE_T,
               size="M8", std="iso4762", nut=False, washer=False,
               length=LAP_BOLT_LEN, both=True,
               why=f"lap eye bracket to its pad ({k + 1} of 2)")
    # (the saddle's chord at 85 deg, square to its radius, on the tube)
    a_ = math.radians(85.0)
    q = (hx + r_c * math.cos(a_), EYE_Y, z_sc + r_c * math.sin(a_))
    D.joint("weld", (BS, q, "plane", None, (-math.cos(a_), 0.0,
                                            -math.sin(a_))),
            ({"ext": ["Frame (car)", "Frame"]}, q, "cylinder",
             FS.member(g, "Seat cross")["od"] / 2.0, None),
            "the pad welded on the seat cross", mirror=True)
    # the hook's bottom bar on the eye's bore (its top face's edges)
    q = ec + pull * H["hook_bar_top"]
    D.joint("clip", (HARNESS, tuple(q), "plane", None, tuple(pull)),
            (EB, tuple(q), "cylinder", EYE["ring_id"] / 2, None),
            "the snap hook on the eye bolt (T 5.4.3: pivots in side view)",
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
    each rear corner of the pan for the lap anchor, its hook and the
    belts' loop on it (the hook lies in the belt's line, so its 83 mm bar
    stands across the side: the notch is as long), and a slot in the back
    for each shoulder strap, edge-on there off its fitting. Boxes (x, y,
    z) per side."""
    H = harness_geometry(g)
    hx = H["eye"][0]
    out = []
    for s in (1.0, -1.0):
        ys = sorted((s * 205.0, s * 260.0))
        out.append(("harness notch", (hx - 50.0, hx + 35.0), tuple(ys),
                    (50.0, H["hook_z"][1] + 10.0)))
        ys = sorted((s * 65.0, s * 130.0))
        out.append(("shoulder strap slot", (H["hole"][0] - 110.0,
                                            H["hole"][0] + 26.0),
                    tuple(ys), (H["hole"][2] - 40.0,
                                H["hole"][2] + 70.0)))
    return out


# --- the jacks and the push bar (T 13.1, T 13.2) ----------------------------
# All four wheels are driven, so the jacks lift all four 75 mm (T 13.2.1):
# two, a front one under the bulkhead's bottom tube and a rear one under
# a bar behind the rear impact structure, 33 mm over the diffuser's top
# (its saddle slides in there); the pickup points carry T 13.2.4's orange
# triangles. The push bar's pins go through an eye on each rear upright.
# The stubs stand outboard of the jack's saddle (fs_equipment.SADDLE_W,
# +-100) and of the rear plane's outer diagonals' feet: on the plane
# widened to 290 those leave the posts' feet (|y| 97) up and outward, and
# met the stubs at 130; at 150 the stubs pass under them and under the
# rungs (|y| >= 123, z 92) with 3 mm to spare.
JACK = {"x": 1770.0, "z": 100.0, "half": 175.0, "stub_y": 150.0}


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
