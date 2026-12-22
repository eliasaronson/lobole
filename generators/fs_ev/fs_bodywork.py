# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The bodywork of the Formula Student EV (docs/plans/formula-student-ev.md):
the undertray with its diffuser, the nose over the impact attenuator, and
the sidepods round the side impact structure. DRAWN and rule-checked, not
evaluated: the app has no CFD, so nothing here claims a downforce.

Its own module, not fs_aero.py: fs_hardpoints.py imports fs_aero (the
wing pylons are obstacles to its rocker search), so a change to fs_aero
re-keys every stage from the frame on. The bodywork is read by the aero
stage and the car only.

- **Undertray**: a flat floor from behind the front tires' keep-out to the
  frame's rear plane, its underside the car's lowest point at static ride
  height (RIDE_Z, above T 2.2.1's 30 mm and the 35 mm target). Under the
  frame it is a 5 mm CFRP/Nomex sandwich (the lower rails' underside is
  42.3 mm up, so 5 mm is what fits); outboard of the frame, where nothing
  sits over it but the sidepods, a 10 mm one. Behind the frame a diffuser
  ramp (10 mm sandwich) rises to T 8.2.3a's limit, with a wall along each
  outer edge (DIFFUSER; its `tunnels` build, walled tunnels from ahead of
  the rear axle, is the CFD's variant, not built). Mounted at the lower rails and the floor
  crosses (FEM supports; the tabs are not modelled, as the wings' are not).
- **Nose**: a 1.2 mm CFRP shell over the impact attenuator, from a blunt
  tip to the AIP's plane, open at the back. Its front edges are rounded to
  NOSE_EDGE_R (T 2.3.4: >= 38 mm where the surface faces more than 45 deg
  forward); every other surface of it slopes less than 45 deg.
- **Sidepods**: 1.2 mm CFRP shells outboard of the side impact structure
  from behind the front tires' keep-out to the main hoop, open toward the
  frame and at the bottom (they sit on the undertray).

Coordinates are fs_spec's: x rearward from the front axle, y to the
driver's left, z up from the road; mm.
"""
import functools
import math
import os

import numpy as np

import fs_spec as S
import fs_templates as T

# --- the rules' numbers -------------------------------------------------------
NOSE_EDGE_MIN = 38.0      # T 2.3.4
NOSE_SLOPE_MAX = 45.0     # T 2.3.4: "tangent of surface above 45 deg"
EDGE_FWD, EDGE_OTHER = 3.0, 1.0   # T 2.4.1
VENT_D_MIN = 25.0         # T 2.3.3

# --- materials ------------------------------------------------------------------
# A sandwich is two CFRP skins on a Nomex core. The app has no laminate
# and no shells: the build model is the panel's solid volume (weighing its
# layup by a density override, panel_density_kg_m3), the FEM model a solid
# of the same outline whose modulus gives it the sandwich's bending
# stiffness.
SKIN_E_GPA = 50.0         # quasi-isotropic T700/epoxy, as fs_aero.CFRP_QI
SKIN_KG_M3 = 1550.0
FACE = 0.6                # mm, each sandwich face (two 0.3 mm plies)
CORE_KG_M3 = 48.0         # Nomex honeycomb 3.2 mm cell, 48 kg/m^3
SHELL = 0.9               # mm, nose and sidepod skins, four 0.22 mm plies
#                           (1.2 until the mass round; solid CFRP: the
#                           app weighs them as built)

# --- the design -----------------------------------------------------------------
RIDE_Z = 36.0             # the undertray's underside at static ride height
#                           with driver: T 2.2.1's 30 + 6 (1 mm over the
#                           35 mm target)
THIN = 5.0                # the sandwich under the frame (RIDE_Z + THIN =
#                           41, 1.3 mm under the rails' 42.3)
THICK = 10.0              # outboard of the frame, and the diffuser
STEP_GAP = 8.0            # the thick zone's inner edge, outboard of the
#                           lower rails' outer face
FLOOR_TIRE_GAP = 10.0     # the floor's outer edge inside the rear tires'
#                           inboard plane (T 2.1.3b): roll and the
#                           carcass's bulge under load
FLOOR_HALF = S.TRACK_R_MM / 2.0 - S.TIRE_WIDTH_MM / 2.0 - FLOOR_TIRE_GAP
X_FLOOR0 = 290.0          # behind the front tires' 75 mm keep-out (278)
#                           and their sweep at full lock
DIFF_GAP = 3.0            # the centre ramp starts this far behind the rear
#                           plane's tubes (undertray()["x_diff0"])
FENCE = 3.0               # mm, CFRP plate (solid): the diffuser's walls
#
# The diffuser (the CFD round 2, cfd/README.md): two side tunnels outboard
# of the rear bay's rails from ahead of the rear axle, between a wall on
# the floor's outer edge and one at TUNNEL_Y_IN, split by strakes; a
# centre ramp behind the rear plane between the inner walls, split by
# strakes too. The walls and strakes stand from the floor's underside
# plane (RIDE_Z) to the roof: each channel is closed at its sides down to
# the floor's level, so the air under the floor cannot spill in from the
# side as it expands. A tunnel's roof rises gently (a1) under the rear
# lower wishbone (its legs cross it, at droop, with a tube's radius and
# 10 mm to spare over the roof's top) and steeply (a2) behind its rear leg.
DIFFUSER = {
    "tunnel_x0": 1200.0,      # the tunnels' kick: behind the main hoop
    #                           (1153), 340 mm ahead of the rear axle
    "tunnel_y_in": 335.0,     # the inner wall: 27 mm outboard of the rear
    #                           bay's lower rail at the kick (y 295 + 12.7)
    "a1_deg": 2.0,            # under the lower wishbone
    "x_a1_end": None,         # the a1 kick ends here, flat on to x_kink
    #                           (None: a1 runs to x_kink)
    "x_kink": 1650.0,         # behind its rear leg at |y| >= 330 (1633)
    "a2_deg": 16.0,           # behind it, to the trailing edge
    "centre_deg": 12.0,       # the centre ramp, behind the rear plane
    "strakes_side": 2,        # strakes in each tunnel
    "strakes_centre": 0,      # in the centre ramp
    "walls": True,            # the outer and inner walls
    "wall_top_te": 170.0,     # the outer wall's top at the trailing edge
    "wall_over_roof": 5.0,    # its top over the roof's under the wishbone
    "tunnels": False,         # False: one ramp across the floor's width
    #                           behind the rear plane (round 1's diffuser)
    "wall_x0": 1620.0,        # without tunnels: the walls' front, behind
    #                           the rear lower wishbone's rear leg
    "wall_top0": 120.0,       # without tunnels: the walls' top there
}
EDGE_R = 1.2              # every undertray edge (T 2.4.1 "other")
VENTS = [(700.0, 120.0), (700.0, -120.0), (725.0, 390.0), (725.0, -390.0)]
VENT_D = 30.0

# The impact attenuator the nose is drawn round: the FSAE standard IA,
# Type 12 (fs_safety places it): a frustum 14 x 12 in at its base on the
# AIP, 8 x 4 in at its front, 10 in deep
IN = 25.4
IA_BASE = (14.0 * IN, 12.0 * IN)          # y, z at the AIP
IA_FRONT = (8.0 * IN, 4.0 * IN)           # y, z at its front
IA_L = 10.0 * IN                          # x
NOSE_IA_GAP = 3.0         # the nose's inside off the IA
NOSE_TIP_AHEAD = 42.0     # the tip ahead of the IA's front
NOSE_TIP = {"half": 125.0, "z": (-67.5, 77.5)}   # z from the IA's centre
#                           (nose_tip): round its 4 in high front
NOSE_WING_GAP = 5.0       # its underside over the front wing's main element
NOSE_CORNER_R = 45.0      # the sections' corners
NOSE_EDGE_R = 40.0        # the tip's perimeter fillet (T 2.3.4: >= 38)

POD_X0 = 320.0            # behind the front tire keep-out
POD_REAR_GAP = 1.0        # the rear cap this far ahead of the main hoop's
#                           front face (8 mm left a slot into the cockpit)
POD_GAP = 12.0            # inner edge outboard of the side impact tubes:
#                           1-7 mm outside the side panels' outer face
#                           (they lean out to the top)
POD_OUT = (480.0, 480.0)  # outer face |y|, front and rear: straight, on
#                           the floor's edge (479.5); the front was 465,
#                           which left the front motor's coolant tails
#                           21 mm between the radiator and the wall: the
#                           length they need over the lock had nowhere to
#                           lie (T 7.2, README "Cooling")
POD_TOP_UNDER = 0.5       # the top this far under the cockpit surround,
#                           which laps over its inner edge
POD_R = 30.0              # the outer-top corner's radius: the flat
#                           under it holds the university's name within
#                           T 12.3.2's 50 mm of the top (the outer
#                           face meets the floor square: it sits on it)
POD_FRONT_R = 20.0        # the front's perimeter fillet (T 2.4.1 >= 3)
POD_REAR_R = 10.0


def _member(g, name):
    for m in g.members:
        if m["name"] == name:
            return m
    raise SystemExit(f"fs_bodywork: the frame has no member {name!r}")


def _y_on(m, x):
    (x0, y0, _), (x1, y1, _) = m["points"][0], m["points"][-1]
    t = (x - x0) / (x1 - x0)
    return y0 + t * (y1 - y0)


def rail_y(g, x):
    """The left lower rail's centreline y at x (front rail to the main
    hoop, the rear lower rail behind it)."""
    fr, rr = _member(g, "Lower rail L"), _member(g, "Rear lower rail L")
    return _y_on(fr if x <= rr["points"][0][0] else rr, x)


def step_y(g, x):
    """The thick zone's inner edge: the lower rail's outer face (the main
    hoop's foot where it is wider) plus STEP_GAP."""
    r = F_R(g, "Lower rail L")
    y = rail_y(g, x) + r
    mh = _member(g, "Main hoop")
    if abs(x - mh["points"][0][0]) < mh["od"] / 2.0 + STEP_GAP:
        y = max(y, abs(mh["points"][0][1]) + mh["od"] / 2.0)
    return y + STEP_GAP


def F_R(g, name):
    return _member(g, name)["od"] / 2.0


def under_z(g, x):
    """The lower rails' underside at x, as the floor under them lies: the
    plane tangent to the level rails' bottoms, and ahead of the kink the
    plane tangent to the lower front rails' (an inclined tube's tangent
    plane stands r / cos(slope) under its axis), whichever is higher (the
    floor's sheet is bent where they meet, floor_bend_x)."""
    lv = _member(g, "Lower rail L")
    z = lv["points"][0][2] - lv["od"] / 2.0
    if g.lay.get("x_rail_kink") is None:
        return z
    m = _member(g, "Lower front rail L")
    a, b = m["points"][0], m["points"][-1]
    t = (x - a[0]) / (b[0] - a[0])
    cos = abs(b[0] - a[0]) / math.hypot(b[0] - a[0], b[2] - a[2])
    # (FLOOR_FRONT_AIR under the inclined tubes: tangent to them, and
    # 0.15 under, the car's exact interference read the sheet into both
    # along their length, 136 and 121 mm^3: friction-front.md)
    return max(z, a[2] + t * (b[2] - a[2]) - m["od"] / 2.0 / cos
               - FLOOR_FRONT_AIR)


def floor_bend_x(g):
    """Where the floor's two planes meet (just ahead of the rail's kink)."""
    xk = g.lay["x_rail_kink"]
    lo, hi = g.lay["x_bulkhead"], xk
    z0 = under_z(g, xk + 10.0)
    for _ in range(60):
        m = (lo + hi) / 2.0
        if under_z(g, m) > z0 + 1e-9:
            lo = m
        else:
            hi = m
    return lo


def side_y(g, x):
    """The side impact structure's outermost tube face at x (the SIS upper
    rail runs wider than the lower one ahead of the main hoop)."""
    up = _member(g, "SIS upper L")
    lo = _member(g, "Lower rail L")
    return max(_y_on(up, x) + up["od"] / 2.0, _y_on(lo, x) + lo["od"] / 2.0)


def undertray(g, cfg=None):
    """The floor's zones in plan (x, y) and the diffuser as plates (each a
    sketch on a plane extruded to a thickness), with the numbers the checks
    read. `cfg` overrides DIFFUSER's keys (the CFD's variants,
    cfd/geometry.py); {"none": True} is no diffuser: the floor ends at the
    rear plane."""
    c = dict(DIFFUSER, **(cfg or {}))
    none = bool(c.get("none"))
    tun = bool(c["tunnels"]) and not none
    xs = [X_FLOOR0]
    mh_x = _member(g, "Main hoop")["points"][0][0]
    rr = _member(g, "Rear lower rail L")
    for x in (mh_x - 30.0, mh_x, mh_x + 30.0, rr["points"][-1][0]):
        xs.append(x)
    x_d0 = g.lay["x_rear"] + F_R(g, "Rear bottom") + DIFF_GAP
    xs.append(x_d0)
    xs = sorted(set(xs))
    inner = [(x, step_y(g, min(x, rr["points"][-1][0]))) for x in xs]
    centre = inner + [(x, -y) for x, y in reversed(inner)]
    x0, y_in = c["tunnel_x0"], c["tunnel_y_in"]
    if not tun:
        outer_l = [(X_FLOOR0, FLOOR_HALF), (x_d0, FLOOR_HALF)] + \
            list(reversed(inner))
    else:
        if not inner[0][1] + 15.0 < y_in < FLOOR_HALF - 60.0 or \
                step_y(g, x0) + 10.0 > y_in:
            raise SystemExit(f"undertray: the tunnel's inner wall at |y| "
                             f"{y_in} leaves no outboard floor beside it")
        outer_l = [(X_FLOOR0, FLOOR_HALF), (x0, FLOOR_HALF), (x0, y_in),
                   (x_d0, y_in)] + list(reversed(inner))
    outer_r = [(x, -y) for x, y in outer_l]
    import fs_aero as A
    x_te = A.REAR_TIRE_TE_X + 250.0 - A.MARGIN - 38.0   # behind the tires,
    #                 short of T 8.2.3a with the walls' rounds to spare
    t1 = math.tan(math.radians(c["a1_deg"]))
    t2 = math.tan(math.radians(c["a2_deg"]))
    tc = math.tan(math.radians(c["centre_deg"]))
    xk = c["x_kink"]
    x1 = c["x_a1_end"] or xk
    zk = RIDE_Z + (x1 - x0) * t1
    z_te = zk + (x_te - xk) * t2
    zc_te = RIDE_Z + (x_te - x_d0) * tc

    def side_under(x):
        if x <= x0:
            return RIDE_Z
        if x <= xk:
            return RIDE_Z + (min(x, x1) - x0) * t1
        return zk + (x - xk) * t2

    def centre_under(x):
        return RIDE_Z + max(0.0, x - x_d0) * tc

    plates = [{"name": "Floor centre (5 mm sandwich)", "plane": "xy",
               "at": RIDE_Z, "poly": centre, "t": THIN, "layup": "thin",
               "area": poly_area(centre)}]
    for tag, pl in (("L", outer_l), ("R", outer_r)):
        plates.append({"name": f"Floor outboard {tag} (10 mm sandwich)",
                       "plane": "xy", "at": RIDE_Z, "poly": pl, "t": THICK,
                       "layup": "thick", "area": poly_area(pl)})
    walls = []
    if not none and not tun:
        ramp = [(x_d0, RIDE_Z), (x_te, zc_te), (x_te, zc_te + THICK),
                (x_d0, RIDE_Z + THICK)]
        plates.append({"name": "Diffuser ramp (10 mm sandwich)",
                       "plane": "xz", "at": FLOOR_HALF, "poly": ramp,
                       "t": 2 * FLOOR_HALF, "layup": "thick",
                       "area": (x_te - x_d0) / math.cos(math.atan(tc))
                       * 2 * FLOOR_HALF, "shell_slopes": [c["centre_deg"]]})
        if c["walls"]:
            wx = c["wall_x0"]
            ow = [(wx, RIDE_Z), (x_d0, RIDE_Z), (x_te, zc_te),
                  (x_te, c["wall_top_te"]), (wx, c["wall_top0"])]
            walls += [("Diffuser outer wall L", FLOOR_HALF, ow),
                      ("Diffuser outer wall R", -FLOOR_HALF + FENCE, ow)]
        nc = c["strakes_centre"]
        xc0 = x_d0 + 30.0
        stc = [(xc0, RIDE_Z), (x_te, RIDE_Z), (x_te, zc_te + 1.0),
               (xc0, centre_under(xc0) + 1.0)]
        h_ = FLOOR_HALF - FENCE
        for i in range(nc):
            yc = -h_ + 2 * h_ * (i + 1) / (nc + 1)
            walls.append((f"Diffuser strake {i + 1}", yc + FENCE / 2.0, stc))
    if tun:
        roof = [(x0, RIDE_Z), (x1, zk), (xk, zk), (x_te, z_te),
                (x_te, z_te + THICK), (xk, zk + THICK), (x1, zk + THICK),
                (x0, RIDE_Z + THICK)]
        if x1 >= xk - 1e-6:
            roof = [q for i, q in enumerate(roof) if i not in (2, 5)]
        w = FLOOR_HALF - y_in
        rl = math.hypot(x1 - x0, zk - RIDE_Z) + (xk - x1) + \
            math.hypot(x_te - xk, z_te - zk)
        for tag, yp in (("L", FLOOR_HALF), ("R", -y_in)):
            plates.append({"name": f"Diffuser tunnel {tag} (10 mm "
                           f"sandwich)", "plane": "xz", "at": yp,
                           "poly": roof, "t": w, "layup": "thick",
                           "area": rl * w, "shell_slopes":
                           [c["a1_deg"], c["a2_deg"]]})
        ramp = [(x_d0, RIDE_Z), (x_te, zc_te), (x_te, zc_te + THICK),
                (x_d0, RIDE_Z + THICK)]
        plates.append({"name": "Diffuser centre ramp (10 mm sandwich)",
                       "plane": "xz", "at": y_in, "poly": ramp,
                       "t": 2 * y_in, "layup": "thick",
                       "area": (x_te - x_d0) / math.cos(math.atan(tc))
                       * 2 * y_in, "shell_slopes": [c["centre_deg"]]})
        if c["walls"]:
            ov = c["wall_over_roof"]
            ow = [(x0, RIDE_Z), (x_te, RIDE_Z), (x_te, c["wall_top_te"]),
                  (xk, zk + THICK + ov), (x0, RIDE_Z + THICK + ov)]

            def inner_top(x):
                ct = centre_under(x) + THICK if x >= x_d0 else \
                    RIDE_Z + THICK
                return max(side_under(x) + THICK, ct)
            # the inner wall's top: the higher roof's top, at the break
            # points and where the two roofs' tops cross
            bx = sorted({x0, xk, x_d0, x_te})
            fine = list(np.linspace(x0, x_te, 200))
            for i in range(len(fine) - 1):
                f0 = side_under(fine[i]) - (centre_under(fine[i])
                                            if fine[i] >= x_d0 else RIDE_Z)
                f1 = side_under(fine[i + 1]) - (
                    centre_under(fine[i + 1]) if fine[i + 1] >= x_d0
                    else RIDE_Z)
                if f0 * f1 < 0:
                    bx.append(fine[i] + (fine[i + 1] - fine[i])
                              * f0 / (f0 - f1))
            bx = sorted(set(round(x, 3) for x in bx))
            iw = [(x0, RIDE_Z), (x_te, RIDE_Z)] + \
                [(x, inner_top(x)) for x in reversed(bx)]
            walls += [("Diffuser outer wall L", FLOOR_HALF, ow),
                      ("Diffuser outer wall R", -FLOOR_HALF + FENCE, ow),
                      ("Diffuser inner wall L", y_in + FENCE, iw),
                      ("Diffuser inner wall R", -y_in, iw)]
        # the strakes: from the floor's plane up 1 mm into the roof
        ns = c["strakes_side"]
        ylo = y_in + (FENCE if c["walls"] else 0.0)
        yhi = FLOOR_HALF - (FENCE if c["walls"] else 0.0)
        xs0 = x0 + 100.0
        st = [(xs0, RIDE_Z), (x_te, RIDE_Z), (x_te, z_te + 1.0),
              (xk, zk + 1.0)] + ([(x1, zk + 1.0)] if xs0 < x1 < xk else
                                 []) + [(xs0, side_under(xs0) + 1.0)]
        for i in range(ns):
            yc = ylo + (yhi - ylo) * (i + 1) / (ns + 1)
            for tag, sg in (("L", 1.0), ("R", -1.0)):
                walls.append((f"Diffuser strake {tag}{i + 1}",
                              sg * yc + FENCE / 2.0, st))
        nc = c["strakes_centre"]
        xc0 = x_d0 + 30.0
        stc = [(xc0, RIDE_Z), (x_te, RIDE_Z), (x_te, zc_te + 1.0),
               (xc0, centre_under(xc0) + 1.0)]
        for i in range(nc):
            yc = -y_in + 2 * y_in * (i + 1) / (nc + 1)
            walls.append((f"Diffuser centre strake {i + 1}",
                          yc + FENCE / 2.0, stc))
    for nm, yp, poly in walls:
        # the face the shell study puts the wall's plies on: the one that
        # faces into its channel (its other face lies on the roof's or
        # the ramp's end, one face with it to the app)
        if "outer wall" in nm:
            sy = yp - FENCE if yp > 0 else yp
        elif "inner wall" in nm:
            sy = yp if yp > 0 else yp - FENCE
        else:
            sy = yp
        plates.append({"name": nm, "plane": "xz", "at": yp, "poly": poly,
                       "t": FENCE, "layup": "fence",
                       "area": poly_area(poly), "shell_y": sy})
    vents = sum(math.pi * VENT_D ** 2 / 4.0 for _ in VENTS)
    areas = {"thin_5mm": 0.0, "thick_10mm": 0.0, "diffuser_10mm": 0.0,
             "walls_3mm": 0.0}
    for p_ in plates:
        k = {"thin": "thin_5mm", "fence": "walls_3mm"}.get(p_["layup"])
        if k is None:
            k = "diffuser_10mm" if p_["plane"] == "xz" else "thick_10mm"
        areas[k] += p_["area"] * 1e-6
    areas["vents"] = vents * 1e-6
    if none:
        x_te, z_te = x_d0, RIDE_Z
    if not tun:
        z_te = zc_te
    return {"centre": centre, "outer_l": outer_l, "outer_r": outer_r,
            "plates": plates, "x_te": x_te, "z_te": z_te, "zc_te": zc_te,
            "x_diff0": x_d0, "tunnel_x0": x0 if tun else None,
            "tunnel_y_in": y_in, "x_kink": xk, "z_kink": zk,
            "cfg": c, "none": none, "tunnels": tun,
            "expansion": None if none else round(z_te / RIDE_Z, 2),
            "areas_m2": areas}


def poly_area(p):
    a = 0.0
    for i in range(len(p)):
        x0, y0 = p[i]
        x1, y1 = p[(i + 1) % len(p)]
        a += x0 * y1 - x1 * y0
    return abs(a) / 2.0


def sandwich_kg_m2(t):
    return (2 * FACE * SKIN_KG_M3 + (t - 2 * FACE) * CORE_KG_M3) * 1e-3


def sandwich_e_gpa(t):
    """The modulus a SOLID plate t thick needs for the sandwich's bending
    stiffness: D = E_f t_f d^2 / 2 (thin faces, d between their centres)
    over t^3 / 12. Core shear is ignored (it softens a sandwich under a
    point load): the FEM's deflections are low by that much."""
    d = t - FACE
    return SKIN_E_GPA * FACE * d * d / 2.0 / (t ** 3 / 12.0)


def undertray_layup_kg(u):
    a = u["areas_m2"]
    m = (a["thin_5mm"] * sandwich_kg_m2(THIN)
         + (a["thick_10mm"] + a["diffuser_10mm"]) * sandwich_kg_m2(THICK)
         + a["walls_3mm"] * FENCE * SKIN_KG_M3 * 1e-3
         - a["vents"] * sandwich_kg_m2(THICK))
    return m


def fem_material():
    """One material per study: the SMALLER equivalent modulus (the 10 mm
    zones'), so the 5 mm centre and the 3 mm solid fences are softer than
    built and the deflections are upper bounds (but for core shear)."""
    e = min(sandwich_e_gpa(THIN), sandwich_e_gpa(THICK))
    return {"young_gpa": round(e, 3), "poisson": 0.30,
            "density_kg_m3": 1550.0, "yield_mpa": 300.0}


# The undertray's mounts (the mounting round, fs_car_mount): a 4 mm steel
# tab welded beside a frame tube, its underside on the rails' underside
# (the floor closeout's top), and an ISO 7380 M6 from above through it
# into an insert bonded in the 5 mm sandwich: nothing stands below the
# floor. Beside each lower rail (inboard) and ahead of each floor cross
# on the centre line; clear of the nodes (the crosses, the main hoop's
# base, the rear bottom).
UT_TAB_T = 4.0
UT_TAB_Z = S.FRAME_FLOOR_Z - S.TUBE["impact"][0] / 2.0   # 42.3
UT_TAB_BOLT = 11.0        # the screw this far out from the tab's weld
#                           edge: its middle (the tab 22 out, 30 along)
UT_RAIL_X = (330.0, 620.0, 900.0, 1110.0, 1250.0, 1520.0, 1660.0)
UT_KNEE_X = 1600.0        # behind this the rear floor's knee runs inboard of
#                           the rail (fs_frame.rear_floor): the tab is on it
UT_CROSSES = ("Seat cross", "MH base", "Rear bay floor cross 1",
              "Rear bay floor cross 2", "Rear bottom")


def _tab_bolt(a, b, r, at, lat):
    """fs_mount.tube_tab's bolt point for a tab under the tube's
    underside level (the same arithmetic, without the app)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = (b - a) / np.linalg.norm(b - a)
    lat = np.asarray(lat, float)
    lat = lat - (lat @ u) * u
    lat[2] = 0.0
    lat /= np.linalg.norm(lat)
    c = a + ((np.asarray(at, float) - a) @ u) * u
    z0, z1 = UT_TAB_Z, UT_TAB_Z + UT_TAB_T
    dz = 0.0 if z0 <= c[2] <= z1 else min(abs(z0 - c[2]), abs(z1 - c[2]))
    e = math.sqrt(r * r - dz * dz) + WELD_GAP
    p = c + lat * (e + UT_TAB_BOLT)
    return float(p[0]), float(p[1])


def mount_specs(g):
    """Per mount (mount_points' order): the tube its tab is welded to and
    the side it stands on (inboard of a rail, ahead of a cross)."""
    rr = _member(g, "Rear lower rail L")
    out = []
    for x in UT_RAIL_X:
        nm = "Lower rail" if x <= rr["points"][0][0] else \
            "Rear lower rail" if x < UT_KNEE_X else "Rear floor knee"
        out += [(f"{nm} L", (0.0, -1.0, 0.0)), (f"{nm} R", (0.0, 1.0, 0.0))]
    for nm in UT_CROSSES:
        out.append((nm, (-1.0, 0.0, 0.0)))
    return out


def mount_points(g):
    """Where the undertray is held: each mount's screw (x, y), on the
    5 mm zone's top (the T 8.3 study's fixed patches are here)."""
    pts = []
    for nm, lat in mount_specs(g):
        m = _member(g, nm)
        a, b = m["points"][0], m["points"][-1]
        if len(pts) < 2 * len(UT_RAIL_X):
            x = UT_RAIL_X[len(pts) // 2]
            at = (x, _y_on(m, x), a[2])
        else:
            at = (a[0], 0.0, a[2])
        pts.append(_tab_bolt(a, b, m["od"] / 2.0, at, lat))
    return pts


def ia_front_x(g):
    """The standard IA's front (fs_safety.ia_aip: on the AIP's face)."""
    import fs_frame as F
    return g.lay["x_bulkhead"] - F.R_TUBE - 1.5 - IA_L


def ia_centre_z(g):
    import fs_frame as F
    return (g.lay["z_bulk_low"] + F.BULK_TOP_Z) / 2.0


def nose_rear_x(g):
    import fs_frame as F
    return g.lay["x_bulkhead"] - F.R_TUBE - 1.5 - NOSE_GAP


def nose_tip(g):
    """The nose's front station: NOSE_TIP's heights from the IA's
    centre (it rose with the bulkhead)."""
    zc = ia_centre_z(g)
    return {"half": NOSE_TIP["half"],
            "z": (zc + NOSE_TIP["z"][0], zc + NOSE_TIP["z"][1])}


def nose_rear_z0(g, half):
    """The highest the nose's rear station's bottom may be for the IA's
    base (NOSE_IA_GAP inside the skin) to lie inside it, the station
    `half` wide with NOSE_CORNER_R corners; and, where the front wing's
    main element is under the nose in plan, no lower than NOSE_WING_GAP
    over it (it runs under the nose since the bulkhead was raised)."""
    import fs_aero as A
    r, s_ = NOSE_CORNER_R, SHELL
    hy = IA_BASE[0] / 2.0 + NOSE_IA_GAP
    zc_ = ia_centre_z(g) - IA_BASE[1] / 2.0 - NOSE_IA_GAP  # IA's corner
    dx = hy - (half - r)          # past the corner round's centre
    if dx <= 0.0:
        z_ia = zc_ - s_
    else:
        if dx >= r - s_:
            raise SystemExit(f"nose: a rear station {half} wide cannot "
                             f"hold the IA's base ({IA_BASE[0]} wide)")
        z_ia = zc_ - r + math.sqrt((r - s_) ** 2 - dx * dx)
    sec = A.design()["Front wing"]["sections"]["FW main"]
    if any(min(abs(a), abs(b)) < half for a, b in
           sec["element"]["span"]):
        o = np.asarray(sec["outline"])
        x0, x1 = ia_front_x(g) - NOSE_TIP_AHEAD, nose_rear_x(g)
        zt = nose_tip(g)["z"][0]
        need = -1e9
        for x, z in o:
            if x0 < x <= x1:
                f = (x - x0) / (x1 - x0)
                need = max(need, zt + (z + NOSE_WING_GAP - zt) / f)
        if need > z_ia:
            raise SystemExit(f"nose: the front wing's main element under "
                             f"it needs its bottom at z >= {need:.1f}, "
                             f"the IA at <= {z_ia:.1f}")
    return math.floor(z_ia)


def nose(g, P=None):
    """The nose's two stations (front view rounded rectangles) and the
    numbers T 2.3.4 reads. The rear station encloses, in front view, the
    front ends of the panels behind it (P, from panels(g)): their
    forward-facing ends are behind the nose, not struck first."""
    P = P or panels(g)
    x0, x1 = ia_front_x(g) - NOSE_TIP_AHEAD, nose_rear_x(g)
    ys, zs = [], []
    for nm in ("Side panel front", "Slant panel", "Top panel"):
        p = P[nm]
        pl = p["plane"]
        for q in p["corners"]:
            if q[0] < x1 + 40.0:
                qo = q + pl.n * PANEL_T
                ys.append(abs(qo[1]))
                zs.append(qo[2])
    half = math.ceil(max(ys) + NOSE_COVER)
    z0 = nose_rear_z0(g, half)
    top = max(math.ceil(max(zs) + NOSE_COVER),
              math.ceil(ia_centre_z(g) + IA_BASE[1] / 2.0 + NOSE_IA_GAP
                        + SHELL + NOSE_CORNER_R * (1 - math.sqrt(0.5))))
    rear = {"half": half, "z": (float(z0), top)}
    a, b = nose_tip(g), rear
    L = x1 - x0
    slopes = {
        "sides_deg": math.degrees(math.atan((b["half"] - a["half"]) / L)),
        "top_deg": math.degrees(math.atan((b["z"][1] - a["z"][1]) / L)),
        "bottom_deg": math.degrees(math.atan((a["z"][0] - b["z"][0]) / L))}
    return {"tip": a, "rear": b, "x": (x0, x1),
            "corner_r": NOSE_CORNER_R, "edge_r": NOSE_EDGE_R,
            "slopes": slopes}


def pod_x(g):
    return (POD_X0, g.lay["x_mh"] - _member(g, "Main hoop")["od"] / 2.0
            - POD_REAR_GAP)


def sidepod(g):
    """Each sidepod's front and rear section (left side; the right is the
    mirror): inner edge outboard of the side impact structure."""
    st = []
    for i, x in enumerate(pod_x(g)):
        y_in = side_y(g, x) + POD_GAP
        st.append({"x": x, "y_in": y_in, "y_out": POD_OUT[i],
                   "zb": RIDE_Z + THICK + 1.0,
                   "zt": g.lay["z_sis"] + F_R(g, "SIS upper L") + STANDOFF
                   - POD_TOP_UNDER})
    return st


def design(g):
    """Everything the bodywork builds, from the frame g: the undertray,
    the nose, the sidepods, the panels (both sides, with their openings
    and fasteners) and the floor closeout."""
    PS, fl = panel_set(g)
    return {"undertray": undertray(g), "nose": nose(g, PS_left(PS)),
            "sidepod": sidepod(g), "mounts": mount_points(g),
            "panels": PS, "floor": fl}


def PS_left(PS):
    """The left panels under their design names (nose() reads them)."""
    return {k[:-2] if k.endswith(" L") else k: v for k, v in PS.items()
            if not k.endswith(" R")}


# --- building -------------------------------------------------------------------
def _ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def _add(d, feat, what=None):
    return _ok(d.call("add_feature", feature=feat), what or feat["name"])["id"]


def _sketch(d, name, plane, ents):
    return _add(d, {"type": "Sketch", "name": name, "plane": plane,
                    "entities": ents})


def _extrude(d, name, sk, dist, mode="new_body"):
    return _add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                    "distance": float(dist), "mode": mode,
                    "end_mode": "blind"})


def _arc(c, r, a0, a1):
    return {"type": "arc", "center": [float(c[0]), float(c[1])],
            "radius": float(r), "start_angle_deg": float(a0),
            "end_angle_deg": float(a1)}


def _line(a, b):
    return {"type": "line", "a": [float(a[0]), float(a[1])],
            "b": [float(b[0]), float(b[1])]}


def rounded_rect(u0, u1, v0, v1, r):
    return [_line((u0 + r, v0), (u1 - r, v0)), _arc((u1 - r, v0 + r), r, -90, 0),
            _line((u1, v0 + r), (u1, v1 - r)), _arc((u1 - r, v1 - r), r, 0, 90),
            _line((u1 - r, v1), (u0 + r, v1)), _arc((u0 + r, v1 - r), r, 90, 180),
            _line((u0, v1 - r), (u0, v0 + r)), _arc((u0 + r, v0 + r), r, 180, 270)]


def pod_section(s, side, inner=False):
    """A sidepod's section in its YZ plane (u = y), left side mirrored by
    `side`: square at the inner and bottom edges (open: the frame and the
    floor close them), the outer-top corner rounded POD_R. `inner`: the
    skin's inside, moved in SHELL from the outer face and the top and
    carried 5 mm through the open sides so the cut opens them."""
    rt = POD_R
    yi, yo, zb, zt = s["y_in"], s["y_out"], s["zb"], s["zt"]
    if inner:
        yi, yo, zb, zt, rt = yi - 5.0, yo - SHELL, zb - 5.0, zt - SHELL, \
            rt - SHELL
    pts = [((yi, zb), (yo, zb)), ((yo, zb), (yo, zt - rt)),
           ((yo - rt, zt), (yi, zt)), ((yi, zt), (yi, zb))]
    arc = ((yo - rt, zt - rt), rt, 0.0, 90.0)
    if side < 0:
        pts = [((-a[0], a[1]), (-b[0], b[1])) for a, b in pts]
        arc = ((-arc[0][0], arc[0][1]), rt, 90.0, 180.0)
    return [_line(a, b) for a, b in pts] + [_arc(*arc)]


def pod_station(st, x):
    """The section at x, linear between the front and rear stations."""
    a, b = st
    t = (x - a["x"]) / (b["x"] - a["x"])
    return {k: a[k] + t * (b[k] - a[k]) for k in a}


def faces_of(d):
    return [f for b in d.call("list_elements")["bodies"]
            for f in b.get("faces", [])]


def edges_of(d):
    return [e for b in d.call("list_elements")["bodies"]
            for e in b.get("edges", [])]


def _fillet_in_halves(d, name, eds, radius):
    """Round `eds` in several fillets when one will not build: a group
    that does not build is split in two, an edge that does not build
    alone is left sharp (named). Edges are found again on the body each
    fillet leaves by their midpoint and length (a fillet renames its
    body's edges' owner and moves the ends of the edges beside it).
    Returns the last fillet's answer (None when none built)."""
    groups = [[(tuple(e["midpoint"]), e.get("length_mm", 0.0))
               for e in eds]]
    last, k, sharp = None, 0, []
    while groups:
        grp = groups.pop(0)
        body = d.call("list_elements")["bodies"][0]
        cur = [e for e in body["edges"] if not e.get("smooth")]
        pick = []
        for mp, ln in grp:
            best = min(cur, key=lambda e: sum((a - b) ** 2 for a, b in
                                              zip(e["midpoint"], mp)))
            dd = sum((a - b) ** 2 for a, b in zip(best["midpoint"], mp))
            if dd ** 0.5 <= radius and abs(best.get("length_mm", 0.0)
                                            - ln) <= 2 * radius + 0.5:
                pick.append(best)
        if not pick:
            continue
        try:
            with S.probe_muted(d):
                last = d.call("add_feature", feature={
                    "type": "Fillet", "name": f"{name} {k}", "radius": radius,
                    "edges": [_ref(e, body["created_by"]) for e in pick]})
            k += 1
        except Exception as ex:  # noqa: BLE001 - split it, try the halves
            import re
            m = re.search(r"edges? ((?:'[^']+'(?:, )?)+) do(?:es)? not "
                          r"build either", str(ex))
            if m:
                bad = set(re.findall(r"'([^']+)'", m.group(1)))
                keep = [q for q, e in zip(grp, pick) if e["name"] not in bad]
                sharp += [[round(v, 1) for v in e["midpoint"]]
                          for e in pick if e["name"] in bad]
                if len(keep) < len(grp) and len(pick) == len(grp):
                    if keep:
                        groups.insert(0, keep)
                    continue
            if len(grp) == 1:
                sharp.append([round(v, 1) for v in grp[0][0]])
                continue
            h = len(grp) // 2
            groups[:0] = [grp[:h], grp[h:]]
    if sharp:
        print(f"{name}: {len(sharp)} edges left sharp (no round builds on "
              f"them): {sharp}", flush=True)
    return last


def _ref(e, owner=None):
    """An element reference: by the feature that CREATED its body (what
    a Fillet or Shell resolves the body by), else the one that made it."""
    return {"feature_id": owner or e["made_by"], "element": e["name"]}


def plane_faces(faces, normal, on=None, tol=0.5):
    """Planar faces with this normal (and, with `on`, through that point)."""
    out = []
    for f in faces:
        n = f.get("normal")
        if f.get("kind") != "plane" or not n:
            continue
        if sum(a * b for a, b in zip(n, normal)) < 0.999:
            continue
        if on is not None and abs(sum((c - p) * a for c, p, a in zip(
                f["centroid"], on, normal))) > tol:
            continue
        out.append(f)
    return out


def _nose_solid(d, name, x0, x1, tip, rear, r, edge_r):
    """A loft between two rounded rectangles (front view), its tip face's
    perimeter filleted edge_r. Returns (loft id, fillet id)."""
    s0 = _sketch(d, name + " tip section", T._plane_yz(x0),
                 rounded_rect(-tip["half"], tip["half"], tip["z"][0],
                              tip["z"][1], r))
    s1 = _sketch(d, name + " rear section", T._plane_yz(x1),
                 rounded_rect(-rear["half"], rear["half"], rear["z"][0],
                              rear["z"][1], r))
    lo = _add(d, {"type": "Loft", "name": name, "sketch_ids": [s0, s1],
                  "mode": "new_body"})
    body = [b for b in d.call("list_elements")["bodies"]
            if any(f.get("made_by") == lo for f in b.get("faces", []))]
    if len(body) != 1:
        raise SystemExit(f"{name}: the loft made {len(body)} bodies")
    tipf = plane_faces(body[0]["faces"], [-1.0, 0.0, 0.0], (x0, 0.0, 0.0))
    if len(tipf) != 1:
        raise SystemExit(f"{name}: expected one tip face, got {tipf}")
    eds = [e for e in body[0].get("edges", [])
           if tipf[0]["name"] in e.get("faces", [])]
    if not eds:
        raise SystemExit(f"{name}: no edges round the tip face")
    fl = _add(d, {"type": "Fillet", "name": name + " tip round",
                  "radius": float(edge_r), "edges": [_ref(e, lo) for e in eds]})
    return lo, fl


def nose_inner(N, ext=5.0):
    """The skin's inside: each station moved in by SHELL, carried linearly
    ext mm past the rear station so the cut opens the back."""
    (x0, x1), a, b = N["x"], N["tip"], N["rear"]
    L = x1 - x0
    t = (L + ext) / L

    def lerp(p, q):
        return p + (q - p) * t
    tip = {"half": a["half"] - SHELL, "z": (a["z"][0] + SHELL,
                                           a["z"][1] - SHELL)}
    rear = {"half": lerp(a["half"], b["half"]) - SHELL,
            "z": (lerp(a["z"][0], b["z"][0]) + SHELL,
                  lerp(a["z"][1], b["z"][1]) - SHELL)}
    return x0 + SHELL, x1 + ext, tip, rear


def build_nose(d, N):
    """The nose's 1.2 mm skin: the outer loft (its tip rounded NOSE_EDGE_R)
    less the same loft moved in by the skin. (A Shell of the filleted loft
    does not build: the kernel finds no wall down to 0.03 mm.)"""
    x0, x1 = N["x"]
    lo, fl = _nose_solid(d, "Nose", x0, x1, N["tip"], N["rear"],
                         N["corner_r"], N["edge_r"])
    xi0, xi1, ti, ri = nose_inner(N)
    li, fi = _nose_solid(d, "Nose inside", xi0, xi1, ti, ri,
                         N["corner_r"] - SHELL, N["edge_r"] - SHELL)
    cut = _add(d, {"type": "Boolean", "name": "Nose skin", "target_id": lo,
                   "tool_id": li, "op": "subtract"})
    return {"loft": lo, "fillet": fl, "skin": cut}


def _pod_solid(d, name, secs, side, rounds, inner=False):
    """A loft through the sidepod's sections, its front and rear caps'
    edges filleted `rounds` (front, rear) except where they meet the open
    (inner and bottom) faces. Returns the loft's id (its body's)."""
    sk = [_sketch(d, f"{name} section {i}", T._plane_yz(s["x"]),
                  pod_section(s, side, inner)) for i, s in enumerate(secs)]
    lo = _add(d, {"type": "Loft", "name": name, "sketch_ids": sk,
                  "mode": "new_body"})
    y_mid = (secs[0]["y_in"] + secs[0]["y_out"]) / 2.0
    for (x, nrm), r in zip(((secs[0]["x"], -1.0), (secs[-1]["x"], 1.0)),
                           rounds):
        body = [b for b in d.call("list_elements")["bodies"]
                if b.get("created_by") == lo]
        if len(body) != 1:
            raise SystemExit(f"{name}: {len(body)} bodies")
        fs = body[0]["faces"]
        cap = plane_faces(fs, [nrm, 0.0, 0.0], (x, 0.0, 0.0))
        if len(cap) != 1:
            raise SystemExit(f"{name}: cap at x {x}: {cap}")
        opens = {f["name"] for f in fs if f.get("normal") and (
            (abs(f["normal"][1]) > 0.95 and abs(f["centroid"][1]) < y_mid)
            or f["normal"][2] < -0.999)}
        eds = [e for e in body[0]["edges"]
               if cap[0]["name"] in e.get("faces", [])
               and not opens.intersection(e.get("faces", []))]
        if not eds:
            raise SystemExit(f"{name}: no edges at x {x}")
        _add(d, {"type": "Fillet", "name": f"{name} round x {x:.0f}",
                 "radius": float(r), "edges": [_ref(e, lo) for e in eds]})
    return lo


def build_sidepod(d, st, side):
    """One sidepod's 1.2 mm skin: the outer loft (front rounded
    POD_FRONT_R, rear POD_REAR_R) less its inside (the same, moved in by
    the skin, through the open sides). A Shell of the rounded loft does
    not build (the kernel hands it back unchanged)."""
    tag = "L" if side > 0 else "R"
    lo = _pod_solid(d, f"Sidepod {tag}", st, side,
                    (POD_FRONT_R, POD_REAR_R))
    ins = [pod_station(st, st[0]["x"] + SHELL),
           pod_station(st, st[1]["x"] - SHELL)]
    li = _pod_solid(d, f"Sidepod {tag} inside", ins, side,
                    (POD_FRONT_R - SHELL, POD_REAR_R - SHELL), inner=True)
    cut = _add(d, {"type": "Boolean", "name": f"Sidepod {tag} skin",
                   "target_id": lo, "tool_id": li, "op": "subtract"})
    inlet = systems_snapshot().get("sidepod_inlet")
    if inlet:
        # the radiator's inlet in the front cap (fs_systems: the cooling
        # round), a rounded rectangle cut through the cap's flat face
        y0, y1 = inlet["y"]
        z0, z1 = inlet["z"]
        ys = (y0, y1) if side > 0 else (-y1, -y0)
        x0 = st[0]["x"]
        sk = _sketch(d, f"Sidepod {tag} inlet", T._plane_yz(x0 - 5.0),
                     rounded_rect(ys[0], ys[1], z0, z1, inlet["r"]))
        _add(d, {"type": "Extrude", "name": f"Sidepod {tag} inlet cut",
                 "sketch_id": sk, "distance": 5.0 + SHELL + 3.0,
                 "mode": "cut", "end_mode": "blind"})
    port = systems_snapshot().get("sidepod_rear_port")
    if port:
        # where the hoses to the rear motor leave through the rear cap
        y0, y1 = port["y"]
        z0, z1 = port["z"]
        ys = (y0, y1) if side > 0 else (-y1, -y0)
        x1 = st[-1]["x"]
        sk = _sketch(d, f"Sidepod {tag} rear port", T._plane_yz(x1 - 4.0),
                     rounded_rect(ys[0], ys[1], z0, z1, port["r"]))
        _add(d, {"type": "Extrude", "name": f"Sidepod {tag} rear port cut",
                 "sketch_id": sk, "distance": 4.0 + SHELL + 4.0,
                 "mode": "cut", "end_mode": "blind"})
    return {"loft": lo, "skin": cut}


def systems_snapshot():
    """fs_snapshots.systems_snapshot (the systems' asks of the bodywork)."""
    import fs_snapshots
    return fs_snapshots.systems_snapshot()


def systems_obstacles():
    """The harness's pass-throughs as obstacles (both hands)."""
    out = []
    for p in systems_snapshot().get("passes", []):
        pts = [np.asarray(q, float) for q in p["points"]]
        for s in (1.0, -1.0) if p.get("mirror", True) else (1.0,):
            m = np.array([1.0, s, 1.0])
            out.append((f"{p['name']} ({'L' if s > 0 else 'R'})", "harness",
                        [(a * m, b * m) for a, b in zip(pts, pts[1:])],
                        p["r"]))
    return out


def build_undertray(d, U, fem=False):
    """The undertray as ONE body: its plates (the 5 mm centre, the 10 mm
    outboard zones, the tunnels' roofs and the centre ramp, the walls and
    strakes) fused; its edges rounded and its vents cut (not in the FEM
    model: cosmetic there)."""
    ids = {}
    parts, walls = [], []
    for p_ in U["plates"]:
        plane = T._plane_xy(p_["at"]) if p_["plane"] == "xy" else \
            T._plane_xz(p_["at"])
        if p_["layup"] == "fence" and not fem and U["tunnels"]:
            walls.append((p_, plane))       # built after the round
            continue
        sk = _sketch(d, p_["name"] + " outline", plane, T._poly(p_["poly"]))
        parts.append(_extrude(d, p_["name"], sk, p_["t"]))
    ids["centre"] = parts.pop(0)
    target = ids["centre"]
    for tool in parts:
        target = _add(d, {"type": "Boolean", "name": f"fuse {tool}",
                          "target_id": target, "tool_id": tool, "op": "union"})
    ids["body"] = target
    if fem:
        return ids
    body = [b for b in d.call("list_elements")["bodies"]]
    if len(body) != 1:
        raise SystemExit(f"undertray: {len(body)} bodies after the fuse")
    eds = [e for e in body[0]["edges"] if not e.get("smooth")]
    # An edge the app says starts no blend (its faces meet tangentially:
    # a floor outline that lands on a frame member's line does that) is
    # left out, named, and the fillet tried again
    import re
    r = None
    for _ in range(40):
        try:
            with S.probe_muted(d):
                r = d.call("add_feature", feature={
                    "type": "Fillet", "name": "Undertray edges",
                    "radius": EDGE_R,
                    "edges": [_ref(e, body[0]["created_by"]) for e in eds]})
        except Exception as ex:  # noqa: BLE001 - the refusal names the edge
            m = re.search(r"edge '([^']+)' starts no blend", str(ex))
            if m:
                eds = [e for e in eds if e["name"] != m.group(1)]
                continue
            # edges no radius builds on alone (a wall's or a strake's end
            # where it meets a roof at a shallow angle): left out, named
            m = re.search(r"edges? ((?:'[^']+'(?:, )?)+) do(?:es)? not "
                          r"build either", str(ex))
            if m:
                bad = set(re.findall(r"'([^']+)'", m.group(1)))
                print(f"undertray: {len(bad)} edges left sharp (no round "
                      f"builds on them alone): {sorted(bad)}", flush=True)
                keep = [e for e in eds if e["name"] not in bad]
                if len(keep) < len(eds):
                    eds = keep
                    continue
            # a sliver the radius does not fit in (the frame's rear plane
            # left one at the floor's corner): the edges there are left out
            m = re.search(r"near \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)",
                          str(ex))
            if not m:
                # "fewer edges in one fillet usually builds": in halves
                r = _fillet_in_halves(d, "Undertray edges", eds, EDGE_R)
                break
            p = [float(v) for v in m.groups()]
            keep = [e for e in eds if sum((a - b) ** 2 for a, b in
                                          zip(e["midpoint"], p)) ** 0.5
                    > max(5.0, e.get("length_mm", 0.0) / 2 + 1.0)]
            if len(keep) == len(eds):
                r = None
                break
            eds = keep
            continue
        break
    if r is None:
        # On the frame round's rear plane the floor's end and the
        # diffuser's start leave a 1.7 mm step whose edges no radius
        # builds on: the floor goes unrounded (the aero stage's to fix:
        # scratch/fs_ev/coordination.md), the rest of it as designed
        print("undertray: no edge fillet builds (a 1.7 mm step at the "
              "rear plane); left sharp", flush=True)
        ids["round"] = None
    else:
        ids["round"] = _ok(r, "Undertray edges")["id"]
    # the diffuser's walls and strakes: each its own laid-up plate, its
    # edges rounded alone (one round over the fused body's walls and roofs
    # does not build: their shallow meetings leave it no blend), then
    # bonded on (fused): the seams are inside corners, no edge a hand meets
    for p_, plane in walls:
        sk = _sketch(d, p_["name"] + " outline", plane, T._poly(p_["poly"]))
        w_ = _extrude(d, p_["name"], sk, p_["t"])
        b_ = [b for b in d.call("list_elements")["bodies"]
              if b.get("created_by") == w_]
        if b_:
            e_ = [e for e in b_[0]["edges"] if not e.get("smooth")]
            try:
                with S.probe_muted(d):
                    d.call("add_feature", feature={
                        "type": "Fillet", "name": f"round {w_}",
                        "radius": EDGE_R,
                        "edges": [_ref(e, w_) for e in e_]})
            except Exception as ex:  # noqa: BLE001 - said, left sharp
                print(f"undertray: wall {w_} left sharp: {str(ex)[:160]}",
                      flush=True)
        body = d.call("list_elements")["bodies"]
        main = [b for b in body if b.get("created_by") != w_]
        if len(main) != 1:
            raise SystemExit(f"undertray: {len(main)} bodies besides {w_}")
        _add(d, {"type": "Boolean", "name": f"fuse {w_}",
                 "target_id": main[0]["created_by"], "tool_id": w_,
                 "op": "union"})
    sk = _sketch(d, "Vents (T 2.3.3)", T._plane_xy(RIDE_Z - 5.0),
                 [T._circle(c, VENT_D / 2.0) for c in VENTS])
    ids["vents"] = _extrude(d, "Vents", sk, THICK + 10.0, mode="cut")
    return ids


# --- the T 8.3 cases on the undertray (an aero device: T 8.1.1) ---------------
T831_N, T831_MAX_MM = 200.0, 10.0
T832_N, T832_MAX_MM = 50.0, 25.0
T831_R = math.sqrt(225.0 * 100.0 / math.pi) + 1.5   # as fs_aero.T831_R
POINT_R = 10.0        # a "point" (T 8.3.2): the facets within 10 mm (a
#                     10 mm mesh leaves none within the wings' 6 mm on a flat face)


def face_on(faces, normal, p, what, largest=False):
    """The planar face with this normal through p, nearest p (`largest`:
    the biggest of them, where a small face's centroid sits nearer)."""
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    c = []
    for f in faces:
        fn = f.get("normal")
        if not fn or float(np.dot(fn, n)) < 0.999:
            continue
        if abs(float(np.dot(np.asarray(f["centroid"]) - p, n))) > 0.5:
            continue
        c.append(f)
    if not c:
        raise SystemExit(f"undertray: no face for {what} at {p}")
    if largest:
        return max(c, key=lambda f: f["area_mm2"])["name"]
    return min(c, key=lambda f: math.dist(f["centroid"], p))["name"]


def tunnel_z(U, x, top=True):
    """A tunnel roof's underside (top: its top) at x."""
    c = U["cfg"]
    x0, xk = U["tunnel_x0"], U["x_kink"]
    if x <= xk:
        z = RIDE_Z + (x - x0) * math.tan(math.radians(c["a1_deg"]))
    else:
        z = U["z_kink"] + (x - xk) * math.tan(math.radians(c["a2_deg"]))
    return z + (THICK if top else 0.0)


def ramp_z(U, x, top=True):
    """The centre ramp's underside (top: its top) at x."""
    a = math.radians(U["cfg"]["centre_deg"])
    return RIDE_Z + (x - U["x_diff0"]) * math.tan(a) + (
        THICK if top else 0.0)


def undertray_supports(D, faces):
    """Fixed patches (r 12 mm) on the 5 mm zone's top at each mount: the
    GPU solver declines Pin supports, and a bolted insert on a tab holds
    the panel about as rigidly as a fixed patch says."""
    z = RIDE_Z + THIN
    return [{"type": "fixed",
             "face": face_on(faces, [0, 0, 1], np.array([x, y, z]),
                             "a mount"),
             "region": {"center_mm": [x, y, z], "radius_mm": 12.0}}
            for x, y in D["mounts"]]


def undertray_cases(D, faces):
    """(case, rule, load, limit): 200 N down over 225 cm^2 where the panel
    is least supported (the outboard zone's middle, the centre between
    the floor crosses, the diffuser's trailing half), 50 N at the points
    that move most (the diffuser's trailing corner down, a fence's top
    rear corner inboard, the floor's front outer corner down)."""
    U = D["undertray"]
    zt = RIDE_Z + THICK
    xt = U["x_te"]
    out = []

    def slope_n(deg):
        a = math.radians(deg)
        return [-math.sin(a), 0.0, math.cos(a)]

    def case(name, rule, normal, p, n, direction, r, lim, largest=False):
        out.append((name, rule, {
            "type": "force", "face": face_on(faces, normal, np.array(p),
                                             name, largest),
            "magnitude": n, "direction": direction,
            "region": {"center_mm": [float(v) for v in p],
                       "radius_mm": r}}, lim))
    case("T 8.3.1 200 N on the outboard floor between mounts", "T 8.3.1",
         [0, 0, 1], (900.0, FLOOR_HALF - T831_R - 4.0, zt), T831_N,
         [0.0, 0.0, -1.0], T831_R, T831_MAX_MM)
    case("T 8.3.1 200 N on the centre floor between the crosses", "T 8.3.1",
         [0, 0, 1], (910.0, 0.0, RIDE_Z + THIN), T831_N, [0.0, 0.0, -1.0],
         T831_R, T831_MAX_MM)
    if not U["none"]:
        c = U["cfg"]
        yt = (U["tunnel_y_in"] + FLOOR_HALF) / 2.0
        xr = xt - T831_R - 6.0
        if U["tunnels"]:
            case("T 8.3.1 200 N on a tunnel's roof, its trailing half",
                 "T 8.3.1", slope_n(c["a2_deg"]), (xr, yt, tunnel_z(U, xr)),
                 T831_N, [0.0, 0.0, -1.0], T831_R, T831_MAX_MM)
        case("T 8.3.1 200 N on the centre ramp, its trailing half",
             "T 8.3.1", slope_n(c["centre_deg"]), (xr, 0.0, ramp_z(U, xr)),
             T831_N, [0.0, 0.0, -1.0], T831_R, T831_MAX_MM)
        xc = xt - 8.0
        case("T 8.3.2 50 N down at the diffuser's trailing corner",
             "T 8.3.2", slope_n(c["a2_deg" if U["tunnels"] else
                                  "centre_deg"]),
             (xc, FLOOR_HALF - FENCE - 8.0, tunnel_z(U, xc) if U["tunnels"]
              else ramp_z(U, xc)), T832_N,
             [0.0, 0.0, -1.0], POINT_R, T832_MAX_MM)
        if c["walls"]:
            case("T 8.3.2 50 N inboard at an outer wall's top rear corner",
                 "T 8.3.2", [0, 1, 0], (xt - 10.0, FLOOR_HALF,
                                        c["wall_top_te"] - 10.0),
                 T832_N, [0.0, -1.0, 0.0], POINT_R, T832_MAX_MM,
                 largest=True)
    else:
        # no diffuser: the floor's trailing edge, behind its last mounts
        xr = xt - T831_R - 6.0
        case("T 8.3.1 200 N on the centre floor at its trailing edge",
             "T 8.3.1", [0, 0, 1], (xr, 0.0, RIDE_Z + THIN), T831_N,
             [0.0, 0.0, -1.0], T831_R, T831_MAX_MM)
        case("T 8.3.2 50 N down at the floor's rear outer corner",
             "T 8.3.2", [0, 0, 1], (xt - 8.0, FLOOR_HALF - 8.0, zt), T832_N,
             [0.0, 0.0, -1.0], POINT_R, T832_MAX_MM)
    case("T 8.3.2 50 N down at the floor's front outer corner", "T 8.3.2",
         [0, 0, 1], (X_FLOOR0 + 8.0, FLOOR_HALF - 8.0, zt), T832_N,
         [0.0, 0.0, -1.0], POINT_R, T832_MAX_MM)
    return out


# --- the body panels (the cockpit's closeout) -------------------------------
# A panel is a flat plate in a plane laid outside a face of the frame: its
# inner face STANDOFF off the outermost tube there (a tab's thickness), its
# outline the face's tubes projected onto it, an opening wherever a
# suspension or steering part (anywhere in its travel), a pickup's
# hardware or a frame member passes through it. Each is built in the app
# as a sketch on that plane extruded PANEL_T outward, the openings cut, the
# outer face's edges rounded PANEL_R.
#
# The panel: a 3.5 mm sandwich, two 0.3 mm CFRP faces on 2.9 mm of
# Rohacell 51 foam: 1.08 kg/m^2. A 1 mm solid CFRP skin weighs 1.55 and
# a 1 mm 5052 sheet 2.68; neither can carry T 2.4.1's rounds (a 1 mm edge
# rounds to 0.5 at most, a forward-facing edge needs 3), and the
# sandwich is 17 times the 1 mm CFRP's bending stiffness (D = E_f t_f d^2
# / 2 against E t^3 / 12): it needs no ribs between its tabs.
PANEL_T = 3.5
PANEL_FACE = 0.3
# T 7.2.3's cover ahead of the coolant shield (fs_systems.coolant_shield):
# the footwell's side and slant panels and the side panel behind the front
# hoop, between the radiators and the driver's legs. Their layup is
# specified for it: faces of Hexcel HexPly 8552 (180 C cure, service to
# 121 C) on Rohacell 51 IG-F (processed at up to 180 C): permanently rated
# past 100 C, rigid (the sandwich) and screwed to the frame's tabs
# (fs_car.PANEL_SERVICE records it on each part).
COOLANT_COVER_PANELS = ("Side panel front", "Slant panel", "Side panel rear",
                        "Cockpit surround")
PANEL_CORE_KG_M3 = 52.0   # Rohacell 51 IG-F (Evonik datasheet)
PANEL_R = 3.2             # outer-face edges (T 2.4.1: >= 3 forward-facing;
#                           a 3.0 round reads 2.9999999 in min_radius)
PLAN_R = 8.0              # an outline's convex corners, in its plane
# An opening's corners, in the sheet's plane: arcs, so the loop the outer
# face's R3.2 round runs on is tangent all the way. Round a polygon whose
# sides meet at a few degrees (a hull of discs) the blend at each vertex
# left tolerances closing a 0.2-0.3 mm gap, which the app refuses
# (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused): the
# front side panel, on main's layout as on this one. 4 mm takes at most 1.7 mm off
# OPEN_GAP at a square corner, under a tenth of a millimetre at a hull's.
OPEN_CORNER_R = 4.0
STANDOFF = 2.0            # inner face off the outermost tube: the tab
NODE_EXTRA = 1.5          # the slant's plane, over the bulkhead's top
#                           corner, this much more (the tube ends there
#                           stand a little proud of the node's centrelines)
NODE_CLEAR = 30.0         # no tab this close to a frame node (the tube
#                           ends' copes and overruns)
OPEN_GAP = 6.0            # radial clearance round a part through an opening
PASS_GAP = 3.0            # a part this clear of the panel needs no opening
OPEN_MERGE = 2 * PANEL_R + 4.0   # openings closer than this are one
SIDE_X_END = POD_X0 + 60.0      # the side panels run 60 mm under the
#                                  sidepods' fronts (the 1-5 mm channel
#                                  between them is closed by the overlap)
NOSE_GAP = 3.0            # the nose's rear rim ahead of the AIP (1.5 mm)
NOSE_COVER = 4.0          # the nose's rear section outside the panels'
#                           front ends (front view, T 2.3.4)
INCLINE_DEG = 45.0        # a side panel's front edge below the nose: at
#                           45 deg from the vertical its end face is not
#                           "above 45 deg" (T 2.3.4), and the front wing's
#                           main element hides most of it
# The floor closeout (T 4.7): 0.5 mm 5052-H32 aluminium under the lower
# rails, from the bulkhead to the firewall. T 4.7.3 asks a solid,
# non-brittle material: aluminium is that without a reading (a CFRP
# sheet is brittle; an aramid hybrid passes by argument). Nothing rests
# on it -- the heels on the pedal tray, the seat on its cross -- and from
# x X_FLOOR0 back the undertray's 5 mm sandwich lies 0.3 mm under it, so
# the thinnest sheet stocked is the choice: 1.34 kg/m^2.
FLOOR_T = 0.5
FLOOR_FRONT_AIR = 2.5     # the footwell's inclined part this far under the
#                           lower front rails (under_z)
FLOOR_KG_M3 = 2680.0      # 5052-H32
TAB_T_MIN = STANDOFF      # a tab fills the gap from its tube to the panel
WELD_GAP = 0.05           # a tab's face short of its tube
TAB_W, TAB_L = 20.0, 27.0    # along the tube, across it (5 mm past the
#                              nut: the surround's tabs stay out of the
#                              sidepods' top)
SCREW_DEPTH = 9.0         # how far the screw's tip and nut reach under the
#                           tube's tangent plane
SCREW_OFF = 17.0          # the screw's axis from the tube's tangent line:
#                           its weld nut (M5: 8 across flats, 9.2 corners,
#                           4.7 high) clears the 12.7 mm tube
FASTENER_PITCH = 170.0    # tabs no closer than this along a panel
ISO7380_M5_L = (6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0)


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def member_segs(g, names):
    """(member, a, b, r) for each straight piece of the named members."""
    out = []
    by = {m["name"]: m for m in g.members}
    for nm in names:
        m = by[nm]
        p = m["points"]
        for i in range(len(p) - 1):
            out.append((nm, np.asarray(p[i], float),
                        np.asarray(p[i + 1], float), m["od"] / 2.0))
    return out


class Plane:
    """A panel's plane: origin o on the INNER face, normal n outward, u in
    the plane, v = n x u (the app's sketch axes: uAxis u, V = normal x u)."""

    def __init__(self, n, d_in, u_hint):
        self.n = _unit(n)
        u = np.asarray(u_hint, float)
        u = u - (u @ self.n) * self.n
        self.u = _unit(u)
        self.v = np.cross(self.n, self.u)
        self.o = self.n * d_in
        self.d_in = d_in

    def st(self, q):
        q = np.asarray(q, float) - self.o
        return (float(q @ self.u), float(q @ self.v))

    def h(self, q):
        return float((np.asarray(q, float) - self.o) @ self.n)

    def at(self, s, t, h=0.0):
        return self.o + s * self.u + t * self.v + h * self.n

    def sketch_plane(self, h=0.0):
        return {"origin": [float(c) for c in self.o + h * self.n],
                "normal": [float(c) for c in self.n],
                "uAxis": [float(c) for c in self.u]}


def fit_plane(segs, outward, u_hint, keep=lambda p: True, n=None,
              extra=0.0):
    """The plane laid on these tubes: the least-squares plane of their
    centrelines (or normal `n`), moved out until every tube is inside it,
    plus STANDOFF. Returns (Plane, {member: least gap to the inner face})."""
    pts, rs, who = [], [], []
    for nm, a, b, r in segs:
        for t in np.linspace(0.0, 1.0, 25):
            p = a + t * (b - a)
            if keep(p):
                pts.append(p)
                rs.append(r)
                who.append(nm)
    P = np.asarray(pts)
    if n is None:
        c = P.mean(axis=0)
        n = np.linalg.svd(P - c)[2][-1]
    n = _unit(n)
    if n @ np.asarray(outward, float) < 0:
        n = -n
    d = max(float(p @ n) + r for p, r in zip(P, rs)) + STANDOFF + extra
    pl = Plane(n, d, u_hint)
    gaps = {}
    for p, r, nm in zip(P, rs, who):
        gp = d - (float(p @ n) + r)
        gaps[nm] = min(gaps.get(nm, 1e9), gp)
    return pl, {k: round(v, 1) for k, v in gaps.items()}


def _hull2(pts):
    pts = sorted(set((round(a, 3), round(b, 3)) for a, b in pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return _no_short_sides(lo[:-1] + hi[:-1], PANEL_R)


def _no_short_sides(poly, side):
    """A convex polygon with each side shorter than `side` merged away:
    its two neighbours run on to where they meet, which lies outside it, so
    the opening only grows (by a fraction of a millimetre on a hull of
    discs). The hull of two discs' points that nearly meet has sides of a
    few micrometres, and the outer face's round (PANEL_R) of an opening
    with one closes that corner with a vertex whose tolerance reaches the
    panel's inner face: a solid that crosses itself, which the app refuses
    (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused;
    tests/fixtures/occ/fillet-hole-short-sides.brep is one)."""
    P = [tuple(p) for p in poly]
    while len(P) > 3:
        n = len(P)
        for i in sorted(range(n),
                        key=lambda i: math.dist(P[i], P[(i + 1) % n])):
            A, B = P[i], P[(i + 1) % n]
            if math.dist(A, B) >= side:
                return P
            a, b = P[i - 1], P[(i + 2) % n]
            d1 = (A[0] - a[0], A[1] - a[1])
            d2 = (B[0] - b[0], B[1] - b[1])
            den = d1[0] * d2[1] - d1[1] * d2[0]
            if abs(den) < 1e-12:
                continue
            t = ((b[0] - a[0]) * d2[1] - (b[1] - a[1]) * d2[0]) / den
            X = (a[0] + t * d1[0], a[1] + t * d1[1])
            if t < 1.0 - 1e-9 or \
                    max(math.dist(X, A), math.dist(X, B)) > side:
                continue   # its neighbours meet far off: the side stays
            P[i] = X
            del P[(i + 1) % n]
            break
        else:
            return P
    return P


def _inside2(pt, poly):
    x, y = pt
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and \
                x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def _seg_pt_dist2(p, a, b):
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    ab = b - a
    t = max(0.0, min(1.0, float((p - a) @ ab) / max(float(ab @ ab), 1e-12)))
    return float(np.linalg.norm(p - (a + t * ab)))


def _poly_dist2(pa, pb):
    """The least distance between two polygons' boundaries (0 when one's
    vertex lies inside the other)."""
    if any(_inside2(p, pb) for p in pa) or any(_inside2(p, pa) for p in pb):
        return 0.0
    d = 1e9
    for P, Q in ((pa, pb), (pb, pa)):
        # every vertex of P against every edge of Q at once (it was a
        # point-segment call each: 12 M calls, half the car stage's
        # bodywork step)
        P_ = np.asarray(P, float)[:, None, :]
        A_ = np.asarray(Q, float)
        B_ = np.roll(A_, -1, axis=0)
        ab = (B_ - A_)[None, :, :]
        t = np.clip(((P_ - A_[None]) * ab).sum(-1) /
                    np.maximum((ab * ab).sum(-1), 1e-12), 0.0, 1.0)
        q = A_[None] + t[..., None] * ab
        d = min(d, float(np.sqrt(((P_ - q) ** 2).sum(-1)).min()))
    return d


def _circle_pts(c, r, n=12):
    return [(c[0] + r * math.cos(2 * math.pi * k / n),
             c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def _outline_dist(pt, poly):
    return min(_seg_pt_dist2(pt, poly[i], poly[(i + 1) % len(poly)])
               for i in range(len(poly)))


# --- what passes through the panels ------------------------------------------
@functools.lru_cache(maxsize=None)
def suspension_obstacles(axle):
    """Every moving suspension and steering part near the frame, each as
    (name, kind, [(a, b) over its travel], radius): the wishbone legs, the
    tie rod / toe link, the pushrod, the rocker's arms, the damper, the
    drop link, the ARB's arm and bar, over jounce/droop (and the rack to
    either lock, front), both sides; and the frame-fixed hardware at each
    pickup (the tab from its tube, the joint's housing) as a static one."""
    import fs_hardpoints as H
    g = H.corner(axle, H.load()["solution"][axle])
    lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"] \
        if axle == "front" else 0.0
    poses = [(tz, rk) for tz in (-H.DROOP_MM, -15.0, 0.0, 15.0, H.JOUNCE_MM)
             for rk in ((-lock, 0.0, lock) if lock else (0.0,))]
    parts = {}

    def add(name, kind, a, b, r):
        parts.setdefault(name, [kind, [], r])[1].append(
            (np.asarray(a, float), np.asarray(b, float)))
    for tz, rk in poses:
        x = H.solve_pose(g, tz, rk)
        _, f = H.pose_points(g, x)
        lbj, ubj, tro = f(g["LBJ"]), f(g["UBJ"]), f(g["TRO"])
        add("lower wishbone front leg", "suspension", g["LIF"], lbj, H.LEG_R)
        add("lower wishbone rear leg", "suspension", g["LIR"], lbj, H.LEG_R)
        add("upper wishbone front leg", "suspension", g["UIF"], ubj, H.LEG_R)
        add("upper wishbone rear leg", "suspension", g["UIR"], ubj, H.LEG_R)
        tri = g["TRI"] + np.array([0.0, rk, 0.0])
        add("tie rod" if axle == "front" else "toe link",
            "steering" if axle == "front" else "suspension", tri, tro, 8.0)
        if axle == "front":
            # the rack's end and its clevis travel with the rack
            add("rack end", "steering", tri - [0.0, 30.0, 0.0], tri, 15.0)
        if rk == 0.0:
            rs = H.rocker_state(g, tz)
            b = rs["rocker"]
            rkp = H.rot_axis(g["RKP"], g["RKA"], g["RKU"], b)
            add("pushrod", "suspension", rs["PRL"], rkp, 15.88 / 2)
            add("rocker", "suspension", g["RKA"], rkp, 13.0)
            # (the damper arm to its own eye in the rocker's plane, then
            # the outrigger and the damper's eye beside it, DOFF along the
            # axis: an arm straight to the damper's eye left the arm's
            # real end outside the side panel's opening)
            gp = g if tz == 0.0 else H.posed(g, tz)
            rkd0 = gp.get("RKD0", rs["RKD"])
            add("rocker", "suspension", g["RKA"], rkd0, 13.0)
            add("rocker", "suspension", rkd0, rs["RKD"], 13.0)
            # the outrigger plate that makes the damper eye's clevis, the
            # far side of the eye from the rocker (fs_hardpoints
            # moving_parts' "rocker outrigger")
            if gp.get("DOFF"):
                ou = H.unit(gp["RKU"]) * H._outrigger_u(gp)
                rka = np.asarray(gp["RKA"], float)
                add("rocker", "suspension",
                    rka + 0.58 * (rkd0 - rka) + ou, rkd0 + ou, 13.0)
            add("rocker", "suspension", g["RKA"], rs["RKB"], 13.0)
            add("damper", "suspension", g["DMF"], rs["RKD"], 25.0)
            add("drop link", "suspension", rs["RKB"], g["ARBE"], 6.0)
    add("anti-roll bar arm", "suspension", g["ARBC"], g["ARBE"], 8.0)
    cbar = np.array(g["ARBC"], float)
    cbar[1] = 0.0
    add("anti-roll bar", "suspension", g["ARBC"], cbar, 15.88 / 2 + 4.0)
    out = []
    for nm, (kind, segs, r) in parts.items():
        out.append((nm, kind, segs, r))
        m = [(np.array([a[0], -a[1], a[2]]), np.array([b[0], -b[1], b[2]]))
             for a, b in segs]
        out.append((nm, kind, m, r))
    # each frame pickup's hardware: the joint's housing (a sphere of
    # PIVOT_R round the point) and its tab back to the nearest tube
    import fs_frame as F
    gr = F.design()
    for key in ("UIF", "UIR", "LIF", "LIR", "RKA", "DMF", "ARBC"):
        p = np.asarray(g[key], float)
        best = None
        for m in gr.members:
            if F.is_bolted(m):
                continue
            q = m["points"]
            for i in range(len(q) - 1):
                a, b = np.asarray(q[i], float), np.asarray(q[i + 1], float)
                ab = b - a
                t = max(0.0, min(1.0, float((p - a) @ ab) / float(ab @ ab)))
                c = a + t * ab
                dd = float(np.linalg.norm(p - c)) - m["od"] / 2.0
                if best is None or dd < best[0]:
                    best = (dd, c)
        for s in (1.0, -1.0):
            pp = p * [1.0, s, 1.0]
            cc = best[1] * [1.0, s, 1.0]
            out.append((f"pickup {key} hardware", "suspension",
                        [(cc, pp), (pp, pp)], H.PIVOT_R))
    return out


def member_obstacles(g, names):
    """Frame members that pass through a panel (the rear bay's struts and
    braces through the TS cover)."""
    return [(nm, "frame member", [(a, b)], r + 1.0)
            for nm, a, b, r in member_segs(g, names)]


def openings(pl, outline, obstacles, gap=OPEN_GAP):
    """The openings a panel needs: where any obstacle, in any of its
    poses, comes within PASS_GAP of the panel's slab (inner face to outer),
    a disc of its radius + gap round it in the plane; per obstacle the
    hull of its discs, then any two closer than OPEN_MERGE made one."""
    holes = []
    for name, kind, segs, r in obstacles:
        disc = []
        for a, b in segs:
            for t in np.linspace(0.0, 1.0, 41):
                q = a + t * (b - a)
                hq = pl.h(q)
                dh = max(0.0, -hq, hq - PANEL_T)
                if dh >= r + PASS_GAP:
                    continue
                rad = math.sqrt(max((r + gap) ** 2 - dh * dh, 1.0))
                c = pl.st(q)
                if _inside2(c, outline) or _outline_dist(c, outline) < rad:
                    disc.extend(_circle_pts(c, rad))
        if disc:
            holes.append({"through": [f"{name} ({kind})"],
                          "kind": {kind}, "poly": _hull2(disc)})
    merged = True
    while merged:
        merged = False
        for i in range(len(holes)):
            for j in range(i + 1, len(holes)):
                if _poly_dist2(holes[i]["poly"], holes[j]["poly"]) \
                        < OPEN_MERGE:
                    a, b = holes[i], holes.pop(j)
                    a["poly"] = _hull2(a["poly"] + b["poly"])
                    a["through"] = sorted(set(a["through"] + b["through"]))
                    a["kind"] = a["kind"] | b["kind"]
                    merged = True
                    break
            if merged:
                break
    for h in holes:
        h["kind"] = sorted(h["kind"])
        # an opening that reaches the outline, or nearly (a web thinner
        # than two rounds), is opened through it: a notch whose sides
        # cross the outline squarely
        near = [v for v in h["poly"] if not _inside2(v, outline)
                or _outline_dist(v, outline) < OPEN_MERGE]
        h["breaks_outline"] = bool(near)
        if near:
            ext, deep = [], []
            for v in near:
                best = None
                for i in range(len(outline)):
                    a, b = np.asarray(outline[i]), \
                        np.asarray(outline[(i + 1) % len(outline)])
                    ab = b - a
                    t = max(0.0, min(1.0, float((np.asarray(v) - a) @ ab)
                                     / float(ab @ ab)))
                    foot = a + t * ab
                    dd = float(np.linalg.norm(np.asarray(v) - foot))
                    if best is None or dd < best[0]:
                        best = (dd, foot, ab)
                _, foot, ab = best
                nrm = _unit([ab[1], -ab[0]])
                if _inside2(tuple(foot + nrm * 1.0), outline):
                    nrm = -nrm
                ext.append(tuple(foot + nrm * 15.0))
                # (one closer than two rounds moved OPEN_MERGE deep: kept
                # where it was, 1.8 mm inside the edge, it left a 1.8 mm side
                # inside the panel, which neither the notch's corner round
                # nor the 3.2 mm one fits, and the panel's rounds were
                # halved over for half an hour)
                if _inside2(tuple(v), outline) and \
                        float(np.linalg.norm(np.asarray(v) - foot)) \
                        < 2 * PANEL_R:
                    deep.append((tuple(v), tuple(foot - nrm * OPEN_MERGE)))
            moved = [v for v, _ in deep]
            h["poly"] = _hull2([v for v in h["poly"] if v not in moved]
                               + [q for _, q in deep] + ext)
        h["area_mm2"] = round(poly_area(h["poly"]), 0)
    return holes


def _meet_at_x(planes, x):
    """The point where two planes' inner faces meet, at this x."""
    A = np.array([planes[0].n, planes[1].n, [1.0, 0.0, 0.0]])
    return np.linalg.solve(A, np.array([planes[0].d_in, planes[1].d_in,
                                        float(x)]))


def _at_xz(pl, x, z):
    """The point of the plane's inner face at this x and z."""
    n = pl.n
    return np.array([x, (pl.d_in - n[0] * x - n[2] * z) / n[1], z])


def _at_xy(pl, x, y):
    n = pl.n
    return np.array([x, y, (pl.d_in - n[0] * x - n[1] * y) / n[2]])


def _on(pl, q):
    """q moved along the plane's normal onto its inner face."""
    q = np.asarray(q, float)
    return q - pl.h(q) * pl.n


def _rounded(poly, r=PLAN_R):
    """A polygon's convex corners as arcs of r (sketch entities), as
    T._poly would draw the plain polygon. Concave corners stay sharp
    (they bound no edge a pedestrian reaches)."""
    import fs_templates as T
    n = len(poly)
    area2 = sum(poly[i][0] * poly[(i + 1) % n][1]
                - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    ccw = area2 > 0
    pts = []
    for i in range(n):
        p0, p1, p2 = (np.asarray(poly[(i - 1) % n]), np.asarray(poly[i]),
                      np.asarray(poly[(i + 1) % n]))
        a, b = _unit(p0 - p1), _unit(p2 - p1)
        crs = (p1 - p0)[0] * (p2 - p1)[1] - (p1 - p0)[1] * (p2 - p1)[0]
        convex = (crs > 0) == ccw
        ang = math.acos(max(-1.0, min(1.0, float(a @ b))))
        L0 = np.linalg.norm(p0 - p1) / 2.0
        L1 = np.linalg.norm(p2 - p1) / 2.0
        rr = r
        if convex and ang < math.pi - 1e-3:
            t = rr / math.tan(ang / 2.0)
            if t > min(L0, L1):
                t = min(L0, L1)
                rr = t * math.tan(ang / 2.0)
            if rr > 0.5:
                pts.append(("arc", p1 + a * t, p1 + b * t, rr, ang))
                continue
        pts.append(("pt", p1))
    ents = []
    for i in range(len(pts)):
        cur, nxt = pts[i], pts[(i + 1) % len(pts)]
        end = cur[2] if cur[0] == "arc" else cur[1]
        start = nxt[1]
        if np.linalg.norm(end - start) > 1e-6:
            ents.append(_line(end, start))
        if nxt[0] == "arc":
            _, ta, tb, rr, ang = nxt
            p1 = None
            # the arc's centre: on the bisector, rr from both tangents
            k = (i + 1) % len(pts)
            p1 = np.asarray(poly[k])
            bis = _unit((ta - p1) + (tb - p1))
            c = p1 + bis * (rr / math.sin(ang / 2.0))
            a0 = math.degrees(math.atan2(ta[1] - c[1], ta[0] - c[0]))
            a1 = math.degrees(math.atan2(tb[1] - c[1], tb[0] - c[0]))
            # the arc runs ccw from a0 to a1 when the turn is ccw
            if not ccw:
                a0, a1 = a1, a0
            ents.append(_arc(c, rr, a0, a1))
    return ents


def _node(g, name, k):
    for m in g.members:
        if m["name"] == name:
            return np.asarray(m["points"][k], float)
    raise SystemExit(f"fs_bodywork: the frame has no member {name!r}")


def panels(g):
    """The panels' planes, outlines and openings (left side; the right
    ones are their mirrors), with the numbers the checks read.

    - side front: the footwell's side, from the AIP to the front hoop, up
      to the fold from the bulkhead's top corner to the hoop's bend (the
      support upper and the posts lie under it);
    - slant: the triangle from the bulkhead's top corner to the hoop
      between its bend and its top;
    - top: the footwell's top, on the front hoop braces, between the two
      slants;
    - side rear: the front hoop to under the sidepod's front, up to the
      SIS upper;
    - surround: a strip on each SIS upper from the front hoop to the main
      hoop, the cockpit opening's edge (it overlaps the sidepod's top);
    - TS cover: the rear bay's lid, on the rear upper rails, from the
      firewall to the rear plane."""
    L = g.lay
    xb, xfh, xmh = L["x_bulkhead"], L["x_fh"], L["x_mh"]
    r = F_R(g, "Lower rail L")
    x_front = xb - r                       # the bulkhead's (the AIP's) face
    z_bot = L["z_floor"] - r + 0.1         # the rails' underside (the
    #                                        panels' bottom edge 0.1 over the
    #                                        floor they stand on: they lean)
    fh = member_segs(g, ["Front hoop"])
    fhL = [s for s in fh if s[1][1] > 0 and s[2][1] > 0]
    hoop_low = [s for s in fhL if min(s[1][2], s[2][2]) < 100.0]
    hoop_mid = [s for s in fhL if min(s[1][2], s[2][2]) >= 100.0 and
                abs(s[1][2] - s[2][2]) > 1.0]
    hoop_top = [s for s in fh if abs(s[1][2] - s[2][2]) < 1.0]
    B_ = _node(g, "Bulkhead support upper front L", 0)   # bulkhead top
    #                                                      corner
    H_ = np.asarray(hoop_mid[0][1], float)              # hoop's bend
    K_ = np.asarray(hoop_mid[0][2], float)              # hoop top corner
    E_ = _node(g, "FH brace L", 0)
    Fb = _node(g, "FH brace L", -1)
    out = {}

    # side front: on the footwell's side tubes and the hoop up to its bend
    names = ["Bulkhead side L", "Lower front rail L", "Lower rail L",
             "Bulkhead support upper front L", "Bulkhead support upper L",
             "Footwell post 1 L", "Footwell post 2 L",
             "Footwell diagonal 1 L", "Footwell diagonal 2 L",
             "Footwell diagonal 3 L"]
    segs = member_segs(g, names) + hoop_low
    ps_f, gap_f = fit_plane(segs, (0, 1, 0), (1, 0, 0),
                            lambda p: xb - 1 <= p[0] <= xfh + 1)
    # slant: through the bulkhead's top corner, the hoop's bend and top
    n_sl = np.cross(H_ - B_, K_ - B_)
    segs_sl = hoop_mid + [s for s in member_segs(
        g, ["Bulkhead top", "Bulkhead support upper front L",
            "Bulkhead support upper L", "Bulkhead side L"])]
    ps_s, gap_s = fit_plane(segs_sl, (0, 1, 1), (1, 0, 0),
                            lambda p: np.linalg.norm(p - B_) < 80.0
                            or p[0] > xfh - 1, n=n_sl, extra=NODE_EXTRA)
    segs_t = member_segs(g, ["FH brace L", "FH brace R",
                             "Footwell top diagonal", "Bulkhead top"]) \
        + hoop_top
    ps_t, gap_t = fit_plane(segs_t, (0, 0, 1), (1, 0, 0),
                            lambda p: abs(p[1]) <= abs(Fb[1]) + 1)
    # the folds' front ends on the AIP's plane, their rear ends at the hoop
    pB = _meet_at_x([ps_f, ps_s], x_front)
    pBt = _meet_at_x([ps_s, ps_t], x_front)
    pH = _meet_at_x([ps_f, ps_s], H_[0])
    pK = _meet_at_x([ps_s, ps_t], K_[0])
    # the side front's outline (3D, on its inner face)
    # (the nose's bottom at the rear is at most this: its rear station
    # comes down round the IA's base, nose_rear_z0)
    zn = math.floor(ia_centre_z(g) - IA_BASE[1] / 2.0 - NOSE_IA_GAP - SHELL)
    a_top = _at_xz(ps_f, x_front, zn)
    # its bottom edge on the rails' underside: level behind the lower
    # rail's kink, rising with the lower front rail ahead of it
    xk = floor_bend_x(g) if L.get("x_rail_kink") is not None else x_front

    def zu(x):
        return under_z(g, x) + 0.1
    tn = math.tan(math.radians(INCLINE_DEG))
    lo_, hi_ = x_front, xk
    for _ in range(60):                   # the front edge meets the bottom
        m_ = (lo_ + hi_) / 2.0
        if zn - (m_ - x_front) / tn > zu(m_):
            lo_ = m_
        else:
            hi_ = m_
    a_low = _at_xz(ps_f, hi_, zu(hi_))
    k_low = _at_xz(ps_f, xk, z_bot)
    d_low = _at_xz(ps_f, xfh, z_bot)
    side_f3 = [pB, pH, d_low] + ([k_low] if xk > hi_ + 1.0 else []) + \
        [a_low, a_top]
    out["Side panel front"] = {"plane": ps_f, "gaps": gap_f,
                               "corners": side_f3, "outward": (0, 1, 0)}
    out["Slant panel"] = {"plane": ps_s, "gaps": gap_s,
                          "corners": [pB, pH, pK, pBt],
                          "outward": (0, 1, 1)}
    # the top: between the slants (both sides), the bulkhead top to the
    # hoop top
    pBr, pKr = pBt * [1, -1, 1], pK * [1, -1, 1]
    out["Top panel"] = {"plane": ps_t, "gaps": gap_t, "symmetric": True,
                        "corners": [pBt, pK, pKr, pBr],
                        "outward": (0, 0, 1)}
    # side rear: the hoop to under the sidepod, the rails to the SIS upper
    segs_r = member_segs(g, ["Lower rail L", "SIS upper L",
                             "SIS diagonal front L"]) + hoop_low
    ps_r, gap_r = fit_plane(segs_r, (0, 1, 0), (1, 0, 0),
                            lambda p: xfh - 1 <= p[0] <= SIDE_X_END)
    z_sis = L["z_sis"]
    zb_r = RIDE_Z + THICK + 1.0            # over the undertray's 10 mm zone
    xs_step = X_FLOOR0 - FLOOR_STEP
    side_r3 = [_at_xz(ps_r, xfh, z_sis), _at_xz(ps_r, SIDE_X_END, z_sis),
               _at_xz(ps_r, SIDE_X_END, zb_r), _at_xz(ps_r, xs_step, zb_r),
               _at_xz(ps_r, xs_step, z_bot), _at_xz(ps_r, xfh, z_bot)]
    out["Side panel rear"] = {"plane": ps_r, "gaps": gap_r,
                              "corners": side_r3, "outward": (0, 1, 0)}
    # the surround: flat on the SIS upper, from behind the front hoop to
    # ahead of the main hoop; its inner edge the cockpit's
    up = _member(g, "SIS upper L")
    ru = up["od"] / 2.0
    ps_c = Plane((0, 0, 1), z_sis + ru + STANDOFF, (1, 0, 0))
    x0c = xfh + RH_(g) + 2.0
    x1c = xmh - _member(g, "Main hoop")["od"] / 2.0 - 2.0
    yin = lambda x: _y_on(up, x) - SURROUND_IN          # noqa: E731
    yout = lambda x: side_y(g, x) + POD_GAP + SURROUND_OVER  # noqa: E731
    zc = ps_c.d_in
    out["Cockpit surround"] = {
        "plane": ps_c, "gaps": {"SIS upper L": STANDOFF},
        "corners": [np.array([x0c, yin(x0c), zc]),
                    np.array([x1c, yin(x1c), zc]),
                    np.array([x1c, yout(x1c), zc]),
                    np.array([x0c, yout(x0c), zc])],
        "outward": (0, 0, 1)}
    # the TS cover: on the rear upper rails, from behind the firewall to
    # the rear plane, between the rails' centrelines
    segs_ts = member_segs(g, ["Rear upper rail L", "Rear upper rail R"])
    ps_ts, gap_ts = fit_plane(segs_ts, (0, 0, 1), (1, 0, 0))
    rur = _member(g, "Rear upper rail L")
    x0t = fw_x(g) + 2.0 * STANDOFF + 0.5
    x1t = L["x_rear"]
    out["TS cover"] = {
        "plane": ps_ts, "gaps": gap_ts, "symmetric": True,
        "corners": [_at_xy(ps_ts, x0t, _y_on(rur, x0t)),
                    _at_xy(ps_ts, x1t, _y_on(rur, x1t)),
                    _at_xy(ps_ts, x1t, -_y_on(rur, x1t)),
                    _at_xy(ps_ts, x0t, -_y_on(rur, x0t))],
        "outward": (0, 0, 1)}
    for nm, p in out.items():
        pl = p["plane"]
        p["outline"] = [pl.st(q) for q in p["corners"]]
        p["area_m2"] = round(poly_area(p["outline"]) * 1e-6, 4)
    return out


FLOOR_STEP = 5.0          # the floor steps in to the rails this far ahead
#                           of the undertray (whose 10 mm zone starts 8 mm
#                           outside them)
SURROUND_IN = 6.0         # the surround's inner edge inboard of the SIS
#                           upper's centreline (the opening template is
#                           12 mm further in at its widest)
# The sidepod's top screwed up into the surround where they overlap
# (fs_car_mount.sidepod_screws): an M5 4 mm in from the pod's inner edge
# (its nut under the pod's top, inboard of the coolant shield's lid: at
# 10 mm the nut met the lid), and 2 d from the surround's outer edge,
# whose top edge is rounded PANEL_R (the screw's head, 4.75 mm round,
# stays on the flat: at 10 mm over the pod the hole ran into the round)
POD_SCREW_IN = 4.0
SURROUND_OVER = POD_SCREW_IN + 2 * 5.0   # its outer edge over the pod's top


def RH_(g):
    return _member(g, "Front hoop")["od"] / 2.0


def fw_x(g):
    """The firewall's TS-side face (fs_controls.firewall's place + its
    two layers)."""
    import fs_controls as C
    x = g.lay["x_mh"] + S.TUBE["main_hoop"][0] / 2.0 + C.FW_STANDOFF
    return x + C.FW_INSULATOR + C.FW_AL


LEAK_MAX = 0.001          # T 2.3.1's rays: at most this fraction leaks
#                           (grazing through the panels' standoff gaps)

TS_COVER_MEMBERS = ["Harness strut L", "Harness strut R",
                    "Harness plane V (bolted) L", "Harness plane V (bolted) R",
                    "MH brace L", "MH brace R",
                    "MH top stay L", "MH top stay R"]


def rear_wing_obstacles():
    """The rear wing's pylons where they stand on the rear bay: each a
    plate PYLON thick (fs_aero), as a run of segments along its foot."""
    import fs_aero as A
    dw = A.design()["Rear wing"]
    w = dw["wing"]
    y0, y1 = w["pylon_y"]
    ym = (y0 + y1) / 2.0
    poly = dw["pylon"]
    out = []
    for s in (1.0, -1.0):
        segs = [(np.array([a[0], s * ym, a[1]]), np.array([b[0], s * ym, b[1]]))
                for a, b in zip(poly, poly[1:] + poly[:1])]
        # its inside too: lines across it at a few heights
        zs = [q[1] for q in poly]
        for z in np.linspace(min(zs), min(zs) + 60.0, 4):
            xs = [q[0] for q in poly]
            segs.append((np.array([min(xs), s * ym, z]),
                         np.array([max(xs), s * ym, z])))
        out.append(("rear wing pylon", "aero mount", segs,
                    (y1 - y0) / 2.0 + 1.0))
    return out


WING_MOUNT_T = 4.0        # the wings' mounts: 4 mm steel plates


# The front wing's second bolt a side: 5 d ahead of the first, and the
# flange round it 2 d out from its centre
FW_BOLT_PITCH = 5 * 6.0
FW_FLANGE_EDGE = 2 * 6.0


def _band(outline, x):
    """The (low, high) z a closed side profile (x, z) spans at x."""
    zs = []
    for (xa, za), (xb, zb) in zip(outline, outline[1:] + outline[:1]):
        if xa != xb and min(xa, xb) <= x <= max(xa, xb):
            zs.append(za + (zb - za) * (x - xa) / (xb - xa))
    if len(zs) < 2:
        raise SystemExit(f"the profile does not reach x {x:.1f}")
    return min(zs), max(zs)


def _band_mid(outline, x):
    lo, hi = _band(outline, x)
    return 0.5 * (lo + hi)


def wing_mount_boxes(g):
    """The wings' mounts (the mounting round; fs_car_mount builds them and
    the panels open round them): per side, the front wing's bracket (a web
    over the lower rail, its edge welded along the rail's side, and a
    flange on the pylon's inner face, the M6 through both at the pylon's
    fix: the aero study's fixed patch) and the rear wing's two clevises
    (two ears either side of the pylon, standing on the rear top cross
    and on the rear top, an M6 through each). Returns {"front": [(name,
    xs, ys, zs, union_with_previous)], "rear": [...], "bolts":
    [(wing, head, out, grip)]}."""
    import fs_aero as A
    D = A.design()
    t = WING_MOUNT_T
    out = {"front": [], "rear": [], "bolts": []}
    fw = D["Front wing"]["wing"]
    pylon = D["Front wing"]["pylon"]
    fx, fz = fw["pylon_fix"]
    py0, py1 = fw["pylon_y"]
    import fs_frame as F
    lo = _member(g, F.lower_rail_name(g, fx))
    r = lo["od"] / 2.0
    # the rail's axis under the web's front end (the lower front rail
    # rises forward: there it is highest)
    zw = F.lower_rail_z(fx - 16.0)
    for side, s in (("L", 1.0), ("R", -1.0)):
        # (the rail widens rearward: its widest under the web is at the
        # web's rear end, where the edge meets it)
        ry = abs(_y_on(lo, fx - 8.0))
        # the web 7-12 mm over the rail's axis at its front end: its edge
        # on the rail's side there
        e = math.sqrt(r * r - 7.0 ** 2) + WELD_GAP
        yw = sorted((s * (ry + e), s * (py0 - t)))
        out["front"].append((f"front wing mount {side} web",
                             (fx - 16.0, fx - 4.0), yw, (zw + 7.0, zw + 12.0),
                             False))
        # (the flange under the flap's lower surface, which crosses the
        # pylon's inner face just above it: 16 mm ahead of the bolt to
        # 20 behind, 18 under it to 9 over)
        yf = sorted((s * (py0 - t), s * py0))
        out["front"].append((f"front wing mount {side} flange",
                             (fx - 16.0, fx + 20.0), yf, (fz - 18.0, fz + 9.0),
                             True))
        # a second M6 forward and down the pylon's foot, on its band's
        # middle: two holes on one axis (one a side) left the wing free
        # to pitch about it. Its own patch of flange round it, under the
        # pylon's top edge (the flap is over that), joined to the first
        x2, z2 = fx - FW_BOLT_PITCH, _band_mid(pylon, fx - FW_BOLT_PITCH)
        x2a = x2 - FW_FLANGE_EDGE
        top2 = min(z2 + FW_FLANGE_EDGE, _band(pylon, x2a)[1] - 1.0)
        out["front"].append((f"front wing mount {side} flange fore",
                             (x2a, fx - 10.0), yf,
                             (z2 - FW_FLANGE_EDGE, top2), True))
        for xb, zb_ in ((fx, fz), (x2, z2)):
            out["bolts"].append(("Front wing", (xb, s * py1, zb_),
                                 (0.0, s, 0.0), t + (py1 - py0)))
    rw = D["Rear wing"]["wing"]
    ry0, ry1 = rw["pylon_y"]
    cross = _member(g, "Rear top cross (bolted)")
    top = _member(g, "Rear top")
    zc = cross["points"][0][2] + cross["od"] / 2.0 + WELD_GAP
    zt = top["points"][0][2] + top["od"] / 2.0 + WELD_GAP
    xc, xt = cross["points"][0][0], top["points"][0][0]
    zb = rw["pylon_foot_z"] + 14.0
    for side, s in (("L", 1.0), ("R", -1.0)):
        for ear, (ya, yb) in (("inner", (ry0 - t, ry0)),
                              ("outer", (ry1, ry1 + t))):
            ys = sorted((s * ya, s * yb))
            out["rear"].append((f"rear wing clevis {side} front {ear}",
                                (xc - 12.0, xc + 18.0), ys, (zc, zb + 14.0),
                                False))
            out["rear"].append((f"rear wing clevis {side} rear {ear}",
                                (xt - 38.0, xt + 2.0), ys, (zt, zb + 14.0),
                                False))
        for x in (xc + 5.0, xt - 27.0):
            out["bolts"].append(("Rear wing", (x, s * (ry1 + t), zb),
                                 (0.0, s, 0.0), 2 * t + ry1 - ry0))
    return out


def wing_mount_obstacles(g):
    """The wings' mounts where they cross a panel: each box's centre line
    across its thinnest way, as segments (with the bolt's nut and head)."""
    out = []
    W = wing_mount_boxes(g)
    for nm, xs, ys, zs, _ in W["front"] + W["rear"]:
        c = [(xs[0] + xs[1]) / 2.0, (ys[0] + ys[1]) / 2.0,
             (zs[0] + zs[1]) / 2.0]
        ext = [xs[1] - xs[0], ys[1] - ys[0], zs[1] - zs[0]]
        k = int(np.argmax(ext))
        segs = []
        # lines along the longest extent, spread over the second one
        j = sorted(range(3), key=lambda i: ext[i])[1]
        for f in np.linspace(-0.5, 0.5, 5):
            a, b = list(c), list(c)
            a[k] -= ext[k] / 2.0
            b[k] += ext[k] / 2.0
            a[j] += f * ext[j]
            b[j] += f * ext[j]
            segs.append((np.array(a), np.array(b)))
        rad = min(ext) / 2.0 + 7.0       # the plate, and a nut beside it
        out.append((nm, "aero mount", segs, rad))
    return out


def panel_openings(g, P):
    """Every panel's openings (panels() + the parts through each)."""
    hw = hardware_obstacles() + systems_obstacles()
    front = suspension_obstacles("front") + hw
    wm = wing_mount_obstacles(g)
    front = front + wm
    import fs_lugs
    rear = suspension_obstacles("rear") + hw + member_obstacles(
        g, TS_COVER_MEMBERS) + rear_wing_obstacles() + wm + \
        fs_lugs.obstacles(fs_lugs.laid())
    for nm, p in P.items():
        obs = rear if nm == "TS cover" else front
        p["openings"] = openings(p["plane"], p["outline"], obs)
        p["open_area_m2"] = round(sum(h["area_mm2"] for h in p["openings"])
                                  * 1e-6, 4)
    return P


TAB_GAP_MAX = 12.0        # a tube this far under a panel takes a tab
SCREW_EDGE = 11.0         # a screw's axis this far inside the outline
SCREW_OPEN = 14.0         # and from an opening
N_FASTENERS = (3, 8)      # a panel's fewest and most


def _tab_lateral0(gap, r):
    """How far from a tube's tangent line a tab TAB_T_MIN thick may start
    when the tube sits `gap` under the panel (< TAB_T_MIN: the tab beside
    it, welded along that line; else it rests on the tube)."""
    if gap >= TAB_T_MIN:
        return -5.0
    k = r - (TAB_T_MIN - gap)
    return math.sqrt(max(r * r - k * k, 0.0)) + 0.05


def screw_off(r):
    """The screw's axis from its tube's tangent line: where the tube's
    surface is SCREW_DEPTH under the tangent, plus the nut's corner (4.6)
    and 0.6 (17 mm on a 25.4 tube, 18.4 on the hoops' 30)."""
    k = max(r - SCREW_DEPTH, 0.0)
    return math.sqrt(r * r - k * k) + 5.2


def tab_len(r, l0):
    return max(l0, 0.0) + screw_off(r) + 5.5 - l0


def _tab_hits(pl, c, d2, lat, l0, gap, segs, others=(), r=12.7):
    """Whether a tab so placed would run into a tube: its plate's and its
    web's volume sampled (corners and edges included)."""
    on_tube = gap >= TAB_T_MIN - 0.1
    t0 = min(TAB_T_MIN, max(gap, TAB_T_MIN) - WELD_GAP) if on_tube \
        else TAB_T_MIN
    pts = []
    for fl_ in np.linspace(0.0, 1.0, 7):
        for fa in np.linspace(-0.5, 0.5, 5):
            p2 = c + lat * (l0 + fl_ * tab_len(r, l0)) + d2 * fa * TAB_W
            for hh in np.linspace(-t0, 0.0, 3):
                pts.append(pl.at(p2[0], p2[1], hh))
    # the screw and its nut below the tab: a column of the nut's corner
    # radius from the tab's back down past the screw's tip
    sc = c + lat * (max(l0, 0.0) + screw_off(r))
    for k in range(8):
        a_ = 2 * math.pi * k / 8
        p2 = sc + 4.7 * np.array([math.cos(a_), math.sin(a_)])
        for hh in np.linspace(-t0, -t0 - 8.0, 4):
            pts.append(pl.at(p2[0], p2[1], hh))
    if on_tube and gap - WELD_GAP > t0 + 0.05:
        for fa in np.linspace(-0.5, 0.5, 5):
            for fl_ in (-1.0, 0.0, 1.0):
                p2 = c + lat * fl_ + d2 * fa * TAB_W
                for hh in np.linspace(-(gap - WELD_GAP), -t0, 4):
                    pts.append(pl.at(p2[0], p2[1], hh))
    Q = np.asarray(pts)
    # nor into another panel (a tab beside a fold reaches under the next)
    for pl2, poly2 in others:
        h2 = (Q - pl2.o) @ pl2.n
        near = (h2 > -1.0) & (h2 < PANEL_T + 1.0)
        if near.any():
            ss = (Q - pl2.o) @ pl2.u
            tt = (Q - pl2.o) @ pl2.v
            if (near & _pip(ss, tt, poly2)).any():
                return True
    A_, B_, R_ = _seg_arrays(segs)
    AB = B_ - A_
    L2 = np.maximum(np.einsum("ij,ij->i", AB, AB), 1e-12)
    W = Q[:, None, :] - A_[None, :, :]
    t = np.clip(np.einsum("qsj,sj->qs", W, AB) / L2, 0.0, 1.0)
    D = np.linalg.norm(W - t[..., None] * AB[None], axis=2)
    return bool((D < R_[None, :] - 0.01).any())


def _seg_arrays(segs):
    return (np.array([a for _, a, _, _ in segs]),
            np.array([b for _, _, b, _ in segs]),
            np.array([r for _, _, _, r in segs]))


def fasteners(g, P, floor=None):
    """Where each panel is held: a steel tab welded to a tube under it,
    an ISO 7380 M5 button-head screw through the panel and the tab into
    an M5 weld nut on the tab's back (the panels need no insert and come
    off from outside). Per panel, the tubes within TAB_GAP_MAX of its
    inner face, sampled; a screw SCREW_OFF beside the tube's line, inside
    the outline and clear of the openings; farthest-point picks at least
    FASTENER_PITCH apart. Returns {panel: [fastener]}; each has the tab's
    outline in the panel's (s, t), its thickness and back-face height,
    the screw's point and length."""
    segs = []
    for m in g.members:
        q = m["points"]
        for i in range(len(q) - 1):
            segs.append((m["name"], np.asarray(q[i], float),
                         np.asarray(q[i + 1], float), m["od"] / 2.0))
    out = {}
    items = list(P.items()) + ([("Floor closeout", floor)] if floor else [])
    if floor and floor.get("front"):
        items.append((FLOOR_FRONT, floor["front"]))
    nodes = np.asarray([np.asarray(m["points"][k], float)
                        for m in g.members for k in (0, -1)])
    # a bent member's arcs: its polyline's corner is not on the tube (the
    # bend cuts inside it), so no tab within the arc's reach of a corner
    # (a tab there stood 1.4-3.5 mm off the front hoop: no weld)
    import fs_frame as F
    bends = []
    for m in g.members:
        q = m["points"]
        for i in range(1, len(q) - 1):
            t, _ = F.bend_tangent(q[i - 1], q[i], q[i + 1],
                                  m.get("former") or 0.0)
            bends.append((m["name"], np.asarray(q[i], float),
                          t + TAB_W / 2.0 + 2.0))
    from fs_systems import SHIELD
    x_seal = (SHIELD["x_front"], SHIELD["x_front"] + 5.0)
    # nor on a bolted member's end: the tube stops at its joint, and the
    # joint is in the way of a tab on the tubes beside it
    import fs_lugs as J
    lugs, stops = [], []
    for j, s_b in J.laid():
        st = J.stations(j, s_b)
        lugs.append((j["name"], j["p"], j["p"] + j["u"] * st["tail"], 25.0))
        stops.append((j["member"]["name"], j["p"],
                      st["tail"] + TAB_W / 2.0 + 2.0))
    allp = [(k, q) for k, q in items]
    for k, q in list(P.items()):
        if not q.get("symmetric"):
            allp.append((k + " (mirror)", mirror_panel(q)))
    for nm, p in items:
        pl, poly = p["plane"], p["outline"]
        others = [(q["plane"], q["outline"]) for k, q in allp if k != nm]
        c2 = np.mean(np.asarray(poly), axis=0)
        cand = []
        for mn, a, b, r in segs:
            L = float(np.linalg.norm(b - a))
            if abs(float((b - a) @ pl.n)) / max(L, 1e-9) > 0.3:
                continue            # a tube end-on to the panel: no tab
            if nm.startswith("Floor closeout") and min(a[0], b[0]) > \
                    X_FLOOR0:
                continue
            for t in np.arange(0.0, 1.0, min(1.0, 10.0 / max(L, 1.0))):
                q = a + t * (b - a)
                if np.sqrt(((nodes - q) ** 2).sum(axis=1)).min() < \
                        NODE_CLEAR:
                    continue
                if any(bn == mn and np.linalg.norm(q - bv) < reach
                       for bn, bv, reach in bends + stops):
                    continue
                du = (b - a) / L * (TAB_W / 2.0)
                top = max(pl.h(q + du), pl.h(q - du), pl.h(q)) + r
                gap = -top
                if gap < -0.05 or gap > TAB_GAP_MAX:
                    continue
                c = np.asarray(pl.st(q))
                d2 = np.asarray(pl.st(b)) - np.asarray(pl.st(a))
                if np.linalg.norm(d2) < 1e-6:
                    continue
                d2 = d2 / np.linalg.norm(d2)
                lat = np.array([-d2[1], d2[0]])
                if lat @ (c2 - c) < 0:
                    lat = -lat
                l0 = _tab_lateral0(gap, r)
                screw = c + lat * (max(l0, 0.0) + screw_off(r))
                if not _inside2(tuple(screw), poly) or \
                        _outline_dist(tuple(screw), poly) < SCREW_EDGE:
                    continue
                if any(_inside2(tuple(screw), h["poly"]) or
                       _outline_dist(tuple(screw), h["poly"]) < SCREW_OPEN
                       for h in p.get("openings", [])):
                    continue
                if nm.startswith("Floor closeout") and pl.at(*screw)[0] > \
                        X_FLOOR0 - SCREW_EDGE:
                    continue
                # nor where its nut meets the coolant shield's front seal,
                # which runs up the side panel's inner face; the cockpit
                # surround's nut hangs into its top end from above
                xs_, _, z_s = pl.at(*screw)
                if nm.startswith(("Side panel", "Cockpit surround")) and \
                        x_seal[0] - 6.0 < xs_ < x_seal[1] + 6.0 and \
                        z_s < SHIELD["z_top"] + 12.0:
                    continue
                # the tab's far corners inside the outline (its near edge
                # may stand under the tube, past a panel's edge)
                TL = tab_len(r, l0)
                ends = [c + lat * (l0 + TL) + d2 * TAB_W / 2.0,
                        c + lat * (l0 + TL) - d2 * TAB_W / 2.0]
                if not all(_inside2(tuple(e), poly) for e in ends):
                    continue
                # the tab's plate (and its web) clear of every tube: each
                # stands WELD_GAP off its own
                if _tab_hits(pl, c, d2, lat, l0, gap, segs + lugs, others, r):
                    continue
                cand.append({"member": mn, "at": q, "gap": gap, "r": r,
                             "c": c, "dir": d2, "lat": lat, "l0": l0,
                             "screw": screw})
        if not cand:
            out[nm] = []
            continue
        corner = np.asarray(poly[0])
        pick = [min(cand, key=lambda f: np.linalg.norm(f["screw"] - corner))]
        while len(pick) < N_FASTENERS[1]:
            best = max(cand, key=lambda f: min(np.linalg.norm(
                f["screw"] - q["screw"]) for q in pick))
            dmin = min(np.linalg.norm(best["screw"] - q["screw"])
                       for q in pick)
            if dmin < FASTENER_PITCH and len(pick) >= N_FASTENERS[0]:
                break
            if dmin < 40.0:
                break
            pick.append(best)
        rows = []
        for f in pick:
            # the tab: TAB_W along the tube, from l0 to l0 + TAB_L across,
            # its back face on the tube's top (or, beside it, TAB_T_MIN
            # under the panel)
            gp = max(f["gap"], TAB_T_MIN)
            c, d2, lat, l0 = f["c"], f["dir"], f["lat"], f["l0"]
            tab = [tuple(c + lat * l0 + d2 * TAB_W / 2.0),
                   tuple(c + lat * (l0 + tab_len(f["r"], l0)) + d2 * TAB_W
                         / 2.0),
                   tuple(c + lat * (l0 + tab_len(f["r"], l0)) - d2 * TAB_W
                         / 2.0),
                   tuple(c + lat * l0 - d2 * TAB_W / 2.0)]
            # the screw grips the panel and the tab's 2 mm plate
            grip = (FLOOR_T if nm.startswith("Floor closeout") else PANEL_T) \
                + TAB_T_MIN
            need = grip + 4.7 + 1.0          # through the M5 nut (m 4.7)
            length = min((x for x in ISO7380_M5_L if x >= need),
                         default=ISO7380_M5_L[-1])
            rows.append({"member": f["member"], "gap_mm": round(f["gap"], 2),
                         "tab": tab, "tab_t": round(gp, 2),
                         "screw_st": tuple(f["screw"]), "length": length})
        out[nm] = rows
    return out


def floor_closeout(g, P=None):
    """T 4.7: one 0.5 mm 5052 sheet under the lower rails (touching them:
    its top on their underside), from the bulkhead's front face to the
    firewall, out to the rails' outer faces. Fastened ahead of the
    undertray (x < X_FLOOR0) by screws from below into tabs beside the
    rails; behind it the undertray's mounts clamp it."""
    import fs_controls as C
    L = g.lay
    r = F_R(g, "Lower rail L")
    z_top = L["z_floor"] - r
    pl = Plane((0.0, 0.0, -1.0), -z_top, (1.0, 0.0, 0.0))
    x_aip = L["x_bulkhead"] - r
    # level from the lower rail's kink back; ahead of it the footwell's
    # floor rises with the lower front rails (footwell_floor), the sheet
    # bent along the kink's line
    x0 = floor_bend_x(g) if L.get("x_rail_kink") is not None else x_aip
    x1 = L["x_mh"] + S.TUBE["main_hoop"][0] / 2.0 + C.FW_STANDOFF
    # out to the rails' outer faces; under the side panels, where they
    # come down to it, out to their outer faces (the standoff's gap
    # between a rail and its panel is closed at the bottom)
    half = []
    if P is not None:
        sf, sr = P["Side panel front"], P["Side panel rear"]
        xa = min(q[0] for q in sf["corners"] if abs(q[2] - z_top) < 1.0)
        xs_step = X_FLOOR0 - FLOOR_STEP

        def under(x):
            p = sf if x <= L["x_fh"] else sr
            return float(_at_xz(p["plane"], x, z_top)[1]) + PANEL_T - 0.5
        xa = max(xa, x0)
        half = ([(x0, rail_y(g, x0) + r)] if xa > x0 + 1.0 else []) + [
                (xa, rail_y(g, xa) + r),
                (xa, under(xa)), (L["x_fh"], under(L["x_fh"] - 0.01)),
                (L["x_fh"], under(L["x_fh"] + 0.01)),
                (xs_step, under(xs_step)), (xs_step, rail_y(g, xs_step) + r)]
        half += [(x, rail_y(g, min(x, L["x_mh"])) + r)
                 for x in sorted({L["x_mh"], x1})]
    else:
        half = [(x, rail_y(g, min(x, L["x_mh"])) + r)
                for x in sorted({x0, x1, L["x_fh"], L["x_mh"]})]
    poly3 = [np.array([x, y, z_top]) for x, y in half] + \
        [np.array([x, -y, z_top]) for x, y in reversed(half)]
    out = {"plane": pl, "corners": poly3, "outline": [pl.st(q) for q in
                                                      poly3],
           "openings": [], "z_top": z_top, "x": (x0, x1)}
    out["area_m2"] = round(poly_area(out["outline"]) * 1e-6, 4)
    out["mass_kg"] = round(out["area_m2"] * FLOOR_T * 1e-3 * FLOOR_KG_M3, 3)
    out["front"] = footwell_floor(g, P) if x0 > x_aip + 1.0 else None
    if out["front"]:
        out["x"] = (out["front"]["x"][0], x1)
        out["area_m2"] = round(out["area_m2"] + out["front"]["area_m2"], 4)
        out["mass_kg"] = round(out["mass_kg"] + out["front"]["mass_kg"], 3)
    return out


def footwell_floor(g, P=None):
    """The floor closeout's front part (T 4.7): the same sheet under the
    lower front rails, from the bulkhead's front face to the lower rail's
    kink, in their underside's plane (it rises to the bulkhead with them),
    out to the rails' outer faces and, where the front side panel comes
    down to it, to its outer face."""
    L = g.lay
    r = F_R(g, "Lower front rail L")
    x0 = L["x_bulkhead"] - r
    xk = floor_bend_x(g)
    za, zk = under_z(g, x0), under_z(g, xk)
    # the plane through the rails' underside line: n outward (down and
    # forward), its inner face on the rails
    t = np.array([xk - x0, 0.0, zk - za])
    n = np.cross(t, np.array([0.0, 1.0, 0.0]))
    if n[2] > 0:
        n = -n
    n = n / np.linalg.norm(n)
    q0 = np.array([x0, 0.0, za])
    pl = Plane(n, float(q0 @ n), (1.0, 0.0, 0.0))

    def zt(x):
        return za + (zk - za) * (x - x0) / (xk - x0)
    half = [(x0, rail_y(g, x0) + r)]
    if P is not None:
        sf = P["Side panel front"]
        low = [q for q in sf["corners"]
               if abs(q[2] - zt(q[0])) < 1.0 and q[0] < xk - 1.0]
        if low:
            xa = min(q[0] for q in low)

            def under(x):
                return float(_at_xz(sf["plane"], x, zt(x))[1]) + \
                    PANEL_T - 0.5
            half += [(xa, rail_y(g, xa) + r), (xa, under(xa)),
                     (xk, under(xk))]
        else:
            half += [(xk, rail_y(g, xk) + r)]
    else:
        half += [(xk, rail_y(g, xk) + r)]
    poly3 = [np.array([x, y, zt(x)]) for x, y in half] + \
        [np.array([x, -y, zt(x)]) for x, y in reversed(half)]
    out = {"plane": pl, "corners": poly3,
           "outline": [pl.st(q) for q in poly3], "openings": [],
           "z_top": (round(za, 2), round(zk, 2)), "x": (x0, xk)}
    out["area_m2"] = round(poly_area(out["outline"]) * 1e-6, 4)
    out["mass_kg"] = round(out["area_m2"] * FLOOR_T * 1e-3 * FLOOR_KG_M3, 3)
    return out


def panel_layup_kg_m2():
    return (2 * PANEL_FACE * SKIN_KG_M3 + (PANEL_T - 2 * PANEL_FACE)
            * PANEL_CORE_KG_M3) * 1e-3


# --- building the panels -------------------------------------------------------
def _mirror_y(q):
    q = np.asarray(q, float)
    return np.array([q[0], -q[1], q[2]])


def mirror_panel(p):
    """The right-hand twin of a left panel: its plane, outline, openings
    and fasteners mirrored in y = 0."""
    pl = p["plane"]
    n = _mirror_y(pl.n)
    pm = Plane(n, pl.d_in, _mirror_y(pl.u))
    corners = [_mirror_y(q) for q in p["corners"]]
    q = dict(p, plane=pm, corners=corners,
             outline=[pm.st(c) for c in corners])

    def m2(st):
        return pm.st(_mirror_y(pl.at(*st)))
    q["openings"] = [dict(h, poly=[m2(v) for v in h["poly"]])
                     for h in p.get("openings", [])]
    if "fasteners" in p:
        q["fasteners"] = [dict(f, tab=[m2(v) for v in f["tab"]],
                               screw_st=m2(f["screw_st"]))
                          for f in p["fasteners"]]
    return q


def panel_set(g):
    """Every panel as built: {part name: panel}, left and right, each
    with its openings and fasteners."""
    P = panel_openings(g, panels(g))
    fl = floor_closeout(g, P)
    fs = fasteners(g, P, fl)
    for nm, p in P.items():
        p["fasteners"] = fs.get(nm, [])
    fl["fasteners"] = fs.get("Floor closeout", [])
    if fl.get("front"):
        fl["front"]["fasteners"] = fs.get(FLOOR_FRONT, [])
    out = {}
    for nm, p in P.items():
        if p.get("symmetric"):
            out[nm] = p
        else:
            out[nm + " L"] = p
            out[nm + " R"] = mirror_panel(p)
    return out, fl


MISFIT_TRIALS = 48    # a panel's halving search for the edges its round
#                       does not fit, at most this many trial fillets (each
#                       a regeneration, ~3 s): past it, the edges not yet
#                       cleared count as misfits and are rounded alone with
#                       the largest radius that fits each (the front side
#                       panel's openings round the moved pickups took 430
#                       trials and half an hour)


def _fillet_misfits(d, name, eds, radius, owner, budget=None):
    """The edges of `eds` a fillet of `radius` does not fit, found by
    halving: a half that takes it is undone and cleared. `budget` ([n]):
    trials left; at 0 the rest are returned as misfits untried."""
    if budget is not None:
        if budget[0] <= 0:
            return list(eds)
        budget[0] -= 1
    try:
        with S.probe_muted(d):
            r = d.call("add_feature", feature={
                "type": "Fillet", "name": name + " (trial)",
                "radius": float(radius),
                "edges": [_ref(e, owner) for e in eds]})
            d.call("delete_feature", feature_id=r["id"])
        return []
    except Exception:  # noqa: BLE001 - refused: the doc is unchanged
        if len(eds) == 1:
            return list(eds)
    h = len(eds) // 2
    return _fillet_misfits(d, name, eds[:h], radius, owner, budget) + \
        _fillet_misfits(d, name, eds[h:], radius, owner, budget)


def _fillet_retry(d, name, eds, radius, owner, tries=16):
    """A fillet over these edges; an edge the kernel refuses (no blend,
    or the radius does not fit there) is left out, named, and the rest
    tried again. Returns (feature id or None, edges left out, notes):
    notes["refusals"] the app's refusals in order, notes["reduced"] {edge:
    radius} for the edges rounded alone under `radius`. What is left out
    is the caller's to report (build_panel fails on it)."""
    import re
    dropped = []
    misfit = []
    notes = {"refusals": [], "reduced": {}}
    eds = list(eds)
    budget = [MISFIT_TRIALS]
    for _ in range(tries):
        if not eds:
            return None, dropped, notes
        try:
            with S.probe_muted(d):
                r = d.call("add_feature", feature={
                    "type": "Fillet", "name": name, "radius": float(radius),
                    "edges": [_ref(e, owner) for e in eds]})
        except Exception as ex:  # noqa: BLE001 - the refusal names the edge
            msg = str(ex)
            notes["refusals"].append(msg[:400])
            m = re.search(r"edge '([^']+)'", msg)
            if m and any(e["name"] == m.group(1) for e in eds):
                dropped.append(m.group(1))
                eds = [e for e in eds if e["name"] != m.group(1)]
                continue
            # (a radius that does not fit, the edge unnamed -- a new
            # opening's short edge: the edges that will not take it found by
            # halving the set, each trial undone, and left out)
            if "does not fit" in msg and len(eds) > 1:
                bad = _fillet_misfits(d, name, eds, radius, owner, budget)
                if bad:
                    misfit += bad
                    eds = [e for e in eds if e not in bad]
                    continue
            m = re.search(r"near \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)", msg)
            if m:
                p = np.array([float(v) for v in m.groups()])
                near = min(eds, key=lambda e: np.linalg.norm(
                    np.asarray(e["midpoint"]) - p))
                dropped.append(near["name"])
                eds = [e for e in eds if e is not near]
                continue
            raise
        failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
            else []
        if r.get("error") or failed:
            raise SystemExit(f"{name}: {failed or r}")
        # the edges the radius did not fit: rounded on their own with the
        # largest radius that fits them (an edge left sharp read 0 mm)
        for e in misfit:
            rr = radius
            for _ in range(3):
                try:
                    with S.probe_muted(d):
                        d.call("add_feature", feature={
                            "type": "Fillet", "name": name + " (short edge)",
                            "radius": float(rr), "edges": [_ref(e, owner)]})
                    if rr < radius:
                        notes["reduced"][e["name"]] = round(rr, 3)
                    break
                except Exception as ex:  # noqa: BLE001 - its radius said
                    m = re.search(r"largest radius that fits is "
                                  r"([\d.]+) mm", str(ex))
                    if not m or float(m.group(1)) < 0.3:
                        dropped.append(e["name"])
                        break
                    rr = 0.95 * float(m.group(1))
        return r["id"], dropped, notes
    return None, dropped, notes


def build_panel(d, name, p, thick=PANEL_T, rounds=True):
    """One panel in the active part: its outline (convex corners PLAN_R)
    on the plane's inner face extruded `thick` outward, each opening cut,
    the vertical edges where an opening breaks the outline rounded
    PLAN_R / 2, the outer face's edges rounded PANEL_R. Returns the body's
    feature id and what the rounds could not take."""
    import fs_templates as T  # noqa: F401
    pl = p["plane"]
    sk = _sketch(d, f"{name} outline", pl.sketch_plane(0.0),
                 _rounded(p["outline"]))
    body = _extrude(d, name, sk, thick)
    for i, h in enumerate(p.get("openings", [])):
        # (its corners arcs of OPEN_CORNER_R: the outer face's round then
        # runs on a loop whose edges meet tangent)
        sk = _sketch(d, f"{name} opening {i + 1}", pl.sketch_plane(-1.0),
                     _rounded(h["poly"], OPEN_CORNER_R))
        _extrude(d, f"{name} opening {i + 1} ({', '.join(h['through'])})"
                 [:120], sk, thick + 2.0, mode="cut")
    rep = {"dropped": []}
    if not rounds:
        return body, rep
    bod = [b for b in d.call("list_elements")["bodies"]
           if b.get("created_by") == body or b.get("name") == name]
    if len(bod) != 1:
        raise SystemExit(f"{name}: {len(bod)} bodies after its openings")
    owner = bod[0]["created_by"]
    poly = p["outline"]
    vert = [e for e in bod[0]["edges"] if not e.get("smooth")
            and e.get("kind") == "line"
            and abs(e.get("length_mm", 0.0) - thick) < 0.05
            and _outline_dist(pl.st(e["midpoint"]), poly) < 0.5]
    rep["reduced"] = {}

    def kept(what, fid, dr, notes, n):
        # a round not made, or made without some of its edges, fails the
        # stage here, naming the panel and the app's refusal: left to the
        # rules' rows, a panel unrounded read as one with no forward-facing
        # edge, and a drop showed nowhere
        if fid is None or dr:
            why = notes["refusals"][0] if notes["refusals"] else "?"
            raise SystemExit(
                f"{name}: its {what} round "
                + ("was not made" if fid is None else
                   f"left {len(dr)} of {n} edges out ({', '.join(dr[:4])}"
                   + (", ..." if len(dr) > 4 else "") + ")")
                + f"; the app said: {why}")
        rep["reduced"].update(notes["reduced"])
        for e, rr in notes["reduced"].items():
            print(f"   {name}: edge {e} rounded R{rr:g}, under its "
                  f"{what} round's")
    if vert:
        fid, dr, notes = _fillet_retry(d, f"{name} notch corners", vert,
                                       PLAN_R / 2.0, owner)
        kept(f"R{PLAN_R / 2.0:g} notch corners", fid, dr, notes, len(vert))
        rep["dropped"] += dr
        bod = [b for b in d.call("list_elements")["bodies"]
               if b.get("created_by") == owner]
    outer = [f for f in bod[0]["faces"] if f.get("normal") and
             float(np.dot(f["normal"], pl.n)) > 0.999 and
             abs(pl.h(f["centroid"]) - thick) < 0.05]
    names = {f["name"] for f in outer}
    eds = [e for e in bod[0]["edges"] if names.intersection(e.get("faces", []))
           and not e.get("smooth")]
    fid, dr, notes = _fillet_retry(d, f"{name} outer edges R{PANEL_R:g}",
                                   eds, PANEL_R, owner)
    kept(f"R{PANEL_R:g} outer edges", fid, dr, notes, len(eds))
    rep["dropped"] += dr
    rep["rounded"] = fid is not None
    rep["edges"] = len(eds)
    return owner, rep


def build_tabs(d, p, name):
    """A panel's tabs in the active part (steel): each a 2 mm plate under
    the panel (its screw's hole is the panel's pattern's: tab_pattern),
    and, where its tube sits
    deeper than that, a 2 mm web standing on the tube's top line up to
    the plate (a solid block the gap's thickness weighed 1.2 kg for the
    car's 50 tabs)."""
    pl = p["plane"]
    for i, f in enumerate(p.get("fasteners", [])):
        # 0.05 mm short of the tube it stands on (the weld's root gap: a
        # tangent face leaves the kernel's booleans a sliver of overlap)
        on_tube = f["gap_mm"] >= TAB_T_MIN - 0.1
        t0 = min(TAB_T_MIN, f["tab_t"] - WELD_GAP) if on_tube else TAB_T_MIN
        sk = _sketch(d, f"{name} tab {i + 1}", pl.sketch_plane(-t0),
                     [_line(f["tab"][k], f["tab"][(k + 1) % 4])
                      for k in range(4)])
        _extrude(d, f"{name} tab {i + 1} ({f['member']})", sk, t0)
        if on_tube and f["tab_t"] - WELD_GAP > t0 + 0.05:
            # the web: along the tube's line (the tab's near edge is 5 mm
            # behind it), 2 mm wide, from the tube's top to the plate
            a, b, c, e = (np.asarray(v) for v in f["tab"])
            along = (a - e) / max(np.linalg.norm(a - e), 1e-9)
            lat = (b - a) / max(np.linalg.norm(b - a), 1e-9)
            m0 = e + lat * 5.0
            web = [m0 - lat, m0 - lat + along * TAB_W,
                   m0 + lat + along * TAB_W, m0 + lat]
            hw = f["tab_t"] - WELD_GAP
            sk = _sketch(d, f"{name} tab {i + 1} web",
                         pl.sketch_plane(-hw),
                         [_line(web[k], web[(k + 1) % 4]) for k in range(4)])
            _extrude(d, f"{name} tab {i + 1} web", sk, hw - t0)


PANEL_PREFIX = ("Side panel", "Slant panel", "Top panel", "Cockpit surround",
                "TS cover")
FLOOR_PART = "Floor closeout"
FLOOR_FRONT = "Floor closeout (footwell)"   # its front part: a body of
#                                             FLOOR_PART, the sheet bent
TABS_PART = "Bodywork tabs"


def floor_items(DB):
    """The floor closeout's sheets as (name, panel): the level one and,
    with the raised bulkhead, the footwell's."""
    fl = DB["floor"]
    return [(FLOOR_PART, fl)] + ([(FLOOR_FRONT, fl["front"])]
                                 if fl.get("front") else [])
PANEL_MATERIAL = "carbon_fibre"   # its density overridden by the layup's
#                                   (panel_density_kg_m3)
FLOOR_MATERIAL = "aluminum_6061_t6"   # stands in for 5052 (2700 against
#                                       2680 kg/m^3)
TAB_MATERIAL = "steel"


def is_panel(part):
    return part.startswith(PANEL_PREFIX)


def panel_density_kg_m3():
    """The panels' layup as a density of their PANEL_T solid."""
    return panel_layup_kg_m2() / PANEL_T * 1000.0


def joint_items(DB):
    """Every sheet the tabs hold, as (name, panel, part): the panels and
    the floor closeout's sheets (the footwell's a body of FLOOR_PART)."""
    return [(nm, p, nm) for nm, p in DB["panels"].items()] + \
        [(nm, p, FLOOR_PART) for nm, p in floor_items(DB)]


def _joint_frame(d, name, pl):
    """A Frame in the panel's plane, on its inner face: X the plane's u,
    Z its outward normal, so a point's (x, y) is the panel's (s, t)."""
    r = _add(d, {"type": "Frame", "name": name, "kind": "explicit",
                 "origin": [float(c) for c in pl.o],
                 "z_axis": [float(c) for c in pl.n],
                 "x_axis": [float(c) for c in pl.u]}, name)
    return r


def tab_pattern(d, nm, p):
    """The joint of one sheet and its tabs, in the ACTIVE part (the tabs):
    a Frame in the sheet's plane, the tab screws' points on it as an M5
    HolePattern (docs/modeling/holes-and-threads.md#hole-patterns), and
    the tabs drilled on it at the normal clearance, TAB_T_MIN + 1 deep
    (blind: a through hole would go on through the tabs of the panel
    opposite). Returns the pattern's id."""
    fr = _joint_frame(d, f"{nm} joint", p["plane"])
    pat = _add(d, {"type": "HolePattern", "name": f"{nm} tab screws",
                   "anchor": {"frame": fr},
                   "points_mm": [[float(f["screw_st"][0]),
                                  float(f["screw_st"][1])]
                                 for f in p["fasteners"]],
                   "origin_mm": [0.0, 0.0], "rotation_deg": 0.0,
                   "thread": "M5"}, f"{nm} tab screws")
    _add(d, {"type": "Hole", "name": f"{nm} tab screw holes",
             "pattern": pat, "fit": {"kind": "normal"},
             "depth": TAB_T_MIN + 1.0}, f"{nm} tab holes")
    return pat


def panel_pattern(d, nm, p, tabs_part, source):
    """The sheet's side of its joint, in the ACTIVE part: the same Frame
    (the panel is drawn in the car's frame, as the tabs are), a copy of
    the tabs' pattern on it (`facing: same`: both parts carry the joint's
    Frame), drilled through at the normal M5 clearance. Returns the
    copy's id."""
    fr = _joint_frame(d, f"{nm} joint", p["plane"])
    pat = _add(d, {"type": "HolePattern", "name": f"{nm} screws",
                   "anchor": {"frame": fr}, "facing": "same",
                   "origin_mm": [0.0, 0.0], "rotation_deg": 0.0,
                   "source": {"part": tabs_part, "pattern": source}},
               f"{nm} screws")
    _add(d, {"type": "Hole", "name": f"{nm} screw holes", "pattern": pat,
             "fit": {"kind": "normal"}, "through": True}, f"{nm} holes")
    return pat


def build_body_panels(d, DB, set_material=None):
    """The panels, the floor closeout and the tabs, a part each (the tabs
    all in one), and each sheet's joint with its tabs: a pattern in the
    tabs part, its copy in the sheet (tab_pattern, panel_pattern).
    Returns {part: build report}; DB["patterns"] = {sheet: (part,
    pattern id, copy id)}."""
    rep = {}
    for nm, p in DB["panels"].items():
        d.call("add_part", name=nm)
        d.call("set_active_part", part=nm)
        _, rep[nm] = build_panel(d, nm, p)
    d.call("add_part", name=FLOOR_PART)
    d.call("set_active_part", part=FLOOR_PART)
    _, rep[FLOOR_PART] = build_panel(d, FLOOR_PART, DB["floor"], FLOOR_T,
                                     rounds=False)
    if DB["floor"].get("front"):
        build_panel(d, FLOOR_FRONT, DB["floor"]["front"], FLOOR_T,
                    rounds=False)
    d.call("add_part", name=TABS_PART)
    d.call("set_active_part", part=TABS_PART)
    for nm, p, _ in joint_items(DB):
        build_tabs(d, p, nm)
    src = {nm: tab_pattern(d, nm, p) for nm, p, _ in joint_items(DB)
           if p.get("fasteners")}
    tabs_id = {q["name"]: q["id"] for q in
               d.call("list_parts")["parts"]}[TABS_PART]
    DB["patterns"] = {}
    for nm, p, part in joint_items(DB):
        if nm not in src:
            continue
        d.call("set_active_part", part=part)
        DB["patterns"][nm] = (part, src[nm],
                              panel_pattern(d, nm, p, tabs_id, src[nm]))
    if set_material:
        for nm in DB["panels"]:
            set_material(d, nm, PANEL_MATERIAL)
        set_material(d, FLOOR_PART, FLOOR_MATERIAL)
        set_material(d, TABS_PART, TAB_MATERIAL)
    # each panel weighs its layup: the sandwich's mass per area over the
    # 3.5 mm solid it is modelled as (a density override)
    for nm in DB["panels"]:
        S.set_part_density(d, nm, panel_density_kg_m3())
    return rep


def place_fasteners(d, DB):
    """Each sheet placed on its tabs and screwed to them, in the ACTIVE
    assembly (which holds the tabs and the sheets, as occurrences named
    after their parts): the sheet's occurrence freed, an `add_mate
    {patterns}` of its copy on the tabs' pattern (the floor's two sheets
    in one call: one part), and an ISO 7380 M5 button head with an ISO
    4032 M5 weld nut in every hole (fs_fit.fill: fit_fastener {pattern}).
    Returns how many screws."""
    import fs_fit as FIT
    occ = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    tabs = occ[TABS_PART]
    by_part = {}
    for nm, (part, src, cp) in DB["patterns"].items():
        by_part.setdefault(part, []).append((nm, src, cp))
    n = 0
    for part, js in by_part.items():
        d.call("set_occurrence_fixed", id=occ[part], fixed=False)
        r = d.request("add_mate", {"patterns": [
            {"a": {"occurrence": tabs, "pattern": src},
             "b": {"occurrence": occ[part], "pattern": cp}}
            for _, src, cp in js], "name": f"{part} on its tabs"})
        bad = [q for q in r.get("patterns", []) if q.get("error")]
        if bad:
            raise SystemExit(f"{part} on its tabs: {bad}")
        for nm, _, cp in js:
            n += FIT.fill(d, occ[part], cp, "M5", "iso7380",
                          nut_std="iso4032", label=f"{nm} tab screw")
    return n


def body_parts(DB):
    return list(DB["panels"]) + [FLOOR_PART, TABS_PART]


# --- T 2.3.1: no openings into the cockpit but the cockpit opening ----------
def _pip(px, py, poly):
    """Vectorised point-in-polygon (even-odd) for arrays px, py."""
    inside = np.zeros(px.shape, bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cond = (y1 > py) != (y2 > py)
        with np.errstate(divide="ignore", invalid="ignore"):
            xc = (x2 - x1) * (py - y1) / (y2 - y1) + x1
        inside ^= cond & (px < xc)
    return inside


def cockpit_origins(g):
    """T 2.3.1's origins: a grid inside the cockpit (the bulkhead to the
    firewall, inside the frame, clear of every tube by 15 mm), the
    generator's reading of 'inside the cockpit'."""
    import fs_controls as C
    L = g.lay
    xb, xfh, xmh = L["x_bulkhead"], L["x_fh"], L["x_mh"]
    x_fw = C.firewall(L)["x"]
    r = F_R(g, "Lower rail L")
    segs = [(np.asarray(m["points"][i], float),
             np.asarray(m["points"][i + 1], float), m["od"] / 2.0)
            for m in g.members for i in range(len(m["points"]) - 1)]
    org = []
    for x in np.arange(xb + 30.0, x_fw - 15.0, 55.0):
        half = rail_y(g, min(x, xmh)) - r - 15.0
        top = L["z_sis"] - 20.0 if x > xfh else 330.0
        for y in np.linspace(-half + 10.0, half - 10.0, 5):
            for z in np.arange(under_z(g, x) + r + 30.0, top, 60.0):
                p = np.array([x, y, z])
                if all(_seg_pt_dist2(p, a, b) > rr + 15.0
                       for a, b, rr in segs):
                    org.append(p)
    return np.asarray(org)


def cockpit_escapes(g, DB, O, DV):
    """Where each ray from O[i] along DV[i] that met nothing of the car
    (the app's ray_cast) left it: ('opening', None) up through the cockpit
    opening (over the SIS uppers between the hoops, inside the surrounds'
    inner edges) or past the firewall's top behind the main hoop;
    ('panel opening', what it passes) through one of the openings the
    panels are cut with round the suspension and steering (T 2.3.1's
    'minimal openings'); else ('leak', where it leaves the frame's box,
    to 50 mm). Every ray at once, along each in 10 mm steps."""
    import fs_controls as C
    O = np.asarray(O, float).reshape(-1, 3)
    DV = np.asarray(DV, float).reshape(-1, 3)
    if not len(O):
        return []
    L = g.lay
    xb, xfh, xmh = L["x_bulkhead"], L["x_fh"], L["x_mh"]
    fw = C.firewall(L)
    x_fw = fw["x"]
    fr, rr = _member(g, "Lower rail L"), _member(g, "Rear lower rail L")
    up = _member(g, "SIS upper L")
    z_op = L["z_sis"]
    x_op = (xfh + RH_(g), xmh - _member(g, "Main hoop")["od"] / 2.0)
    steps = np.arange(0.0, 1510.0, 10.0)           # 0 .. 1500
    Q = O[:, None, :] + steps[None, :, None] * DV[:, None, :]
    xr = np.clip(Q[..., 0], xb, xmh)
    ry = np.where(xr <= rr["points"][0][0], _y_on(fr, xr), _y_on(rr, xr))
    out = (np.abs(Q[..., 1]) > ry + 30.0) | (Q[..., 2] < 30.0) | \
        (Q[..., 2] > 700.0) | (Q[..., 0] < xb - 30.0) | \
        (Q[..., 0] > x_fw + 30.0)
    out[:, -1] = True                               # 1500 when never out
    k = out.argmax(axis=1)                          # the first step out
    q = Q[np.arange(len(O)), k]
    inside_op = (Q[..., 2] > z_op) & (Q[..., 0] >= x_op[0]) & \
        (Q[..., 0] <= x_op[1]) & \
        (np.abs(Q[..., 1]) <= _y_on(up, Q[..., 0]) - SURROUND_IN)
    upto = np.arange(len(steps))[None, :] <= k[:, None]
    opening = (inside_op & upto).any(axis=1) | (
        (q[:, 2] >= fw["z_top"] - 5.0) & (x_op[1] <= q[:, 0]) &
        (q[:, 0] <= x_fw + 200.0))
    res = [None] * len(O)
    for i in np.nonzero(opening)[0]:
        res[i] = ("opening", None)
    rest = np.nonzero(~opening)[0]
    for nm, p in DB["panels"].items():
        if not len(rest):
            break
        pl = p["plane"]
        dn = DV[rest] @ pl.n
        ok = np.abs(dn) >= 1e-9
        tp = np.where(ok, -((O[rest] - pl.o) @ pl.n) / np.where(ok, dn, 1.0),
                      -1.0)
        P = O[rest] + tp[:, None] * DV[rest]
        ss, tt = (P - pl.o) @ pl.u, (P - pl.o) @ pl.v
        hit = np.zeros(len(rest), bool)
        for h in p["openings"]:
            m = (tp > 0) & ~hit & _pip(ss, tt, h["poly"])
            for i in rest[m]:
                res[i] = ("panel opening", f"{nm}: {', '.join(h['through'])}")
            hit |= m
        rest = rest[~hit]
    for i in rest:
        x, y, z = q[i]
        res[i] = ("leak", f"({50 * round(x / 50):.0f}, "
                  f"{50 * round(y / 50):.0f}, {50 * round(z / 50):.0f})")
    return res


# --- the suspension's frame-side hardware, as the car builds it --------------
HARDWARE_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             "snapshots", "bodywork_hardware.json")


def snapshot_hardware(d):
    """The suspension's frame-side hardware in the open car project (the
    tabs, brackets, bolts, nuts and washers fs_suspension builds through the
    app): each body's box, placed by its occurrence, as 8 corners in the car
    frame. The panels cut openings round them; the kinematics above model
    the moving links, this the parts the generator cannot rebuild without
    the app. Written to HARDWARE_JSON (refresh it when the suspension
    changes: `python3 fs_bodywork.py --snapshot --port P` with car.lob
    open)."""
    import json
    import fs_tree as TR
    ids = d.call("list_parts")["parts"]
    by_id = {p["id"]: p["name"] for p in ids}
    kinds = {p["name"]: p["type"] for p in ids}
    out = []
    cache = {}
    for top in ("susp_front", "susp_rear"):
        for lf in TR.leaves(d, top, by_id, kinds, path=(top,)):
            pn = lf["part"]
            if not (pn.startswith(("tab_", "ISO ", "ASME ", "bracket", "GE ",
                                   "SAKAC", "SALKAC", "spacer")) or "tab" in pn):
                continue
            if pn not in cache:
                cache[pn] = d.call("mass_properties", part=pn)
            for b in cache[pn]["bodies"]:
                lo, hi = np.array(b["bbox_min"]), np.array(b["bbox_max"])
                cs = np.array([[x, y, z] for x in (lo[0], hi[0])
                               for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
                w = (lf["R"] @ cs.T).T + lf["p"]
                c = w.mean(axis=0)
                if abs(c[1]) > 340.0:        # outboard: the uprights' own
                    continue
                out.append({"part": pn, "occurrence": "/".join(
                    lf["path"] + (lf["occurrence"],)),
                    "corners": [[round(float(v), 2) for v in q] for q in w]})
    os.makedirs(os.path.dirname(HARDWARE_JSON), exist_ok=True)
    with open(HARDWARE_JSON, "w") as fh:
        json.dump({"_doc": snapshot_hardware.__doc__.split("\n\n")[0],
                   "boxes": out}, fh, indent=0)
    return len(out)


def hardware_obstacles():
    """HARDWARE_JSON's boxes as obstacles: each box's 12 edges (and its
    diagonals, so a box through a panel is seen wherever it crosses)."""
    import json
    if not os.path.exists(HARDWARE_JSON):
        return []
    out = []
    E = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7),
         (0, 4), (1, 5), (2, 6), (3, 7), (0, 7), (1, 6), (2, 5), (3, 4)]
    for b in json.load(open(HARDWARE_JSON))["boxes"]:
        c = np.asarray(b["corners"], float)
        out.append((f"{b['part']} (hardware)", "suspension",
                    [(c[i], c[j]) for i, j in E], 1.0))
    return out


if __name__ == "__main__":
    import argparse
    import sys
    ap = argparse.ArgumentParser()
    ap.add_argument("--snapshot", action="store_true")
    ap.add_argument("--port", type=int)
    a = ap.parse_args()
    if a.snapshot:
        sys.path.insert(0, os.path.join(os.path.dirname(
            os.path.abspath(__file__)), "..", "..", "python"))
        from lobole.client import Client
        print(snapshot_hardware(Client(port=a.port, timeout=300)), "boxes")
