# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The bought wheel and the centre the team machines (scratch/fs_ev/
wheels.md, fs_spec TIRE_BOUGHT / RIM_BOUGHT).

Modelled in the WHEEL's own frame: origin at the wheel centre, +Z the spin
axis outboard (u in fs_corner.LAYOUT), so ONE part is placed at all four
corners (the wheel is the same front and rear, and a rotation places it on
either side: no mirror is needed for a body of revolution).

- `wheel`: the Hoosier 43075 16.0x7.5-10 tire, a carcass of revolution
  (OD, section width on our rim, tread width, bead from TIRE_BOUGHT; its
  wall thicknesses are an envelope), weighed by its catalogue mass with a
  mass override; and the two Keizer spun shells, each revolved from the
  section of Keizer's own STEP (KA-08-07-8 inner 10x6 "bc", KA-08-08-9 outer
  10x1.25; scratch/fs_ev/vendor/keizer/step, traced through the axis by the
  app's project_section at 0.05 mm), with the 12 x 0.281 in holes on the
  6.750 in PCD. Their revolved volumes are 0.3 % over the STEP's (the holes
  and the tracing): 1.33 + 0.52 kg of 3003 against Keizer's 1.31 + 0.51.
- `wheelcentre`: ours, 7075-T6: a 0.25 in clamp ring between the shells'
  mounting flanges (the 12 holes), a tube out through the outer half's
  bore, and the face that bolts to the hub's flange (fs_corner LAYOUT
  `hub_flange`, u 84-90; six M8 on a 96 mm PCD, a 60 mm spigot bore).
"""
import math

import numpy as np

import fs_spec as S

TIRE = S.TIRE_BOUGHT
RIM = S.RIM_BOUGHT
# the shells' sections, (r, z) mm in Keizer's STEP frame: the halves mate at
# z = 0, the inner half toward -z, the outer toward +z
INNER_RZ = [
    (129.81, -155.85), (129.56, -155.32), (129.17, -154.86), (127.22,
    -153.59), (126.55, -153.03), (125.66, -152.08), (125.14, -151.38),
    (124.48, -150.25), (123.99, -149.04), (123.75, -148.21), (123.52,
    -146.49), (123.47, -139.33), (122.30, -125.76), (122.24, -123.89),
    (122.24, -26.82), (121.77, -17.24), (121.64, -16.51), (121.36, -15.84),
    (121.08, -15.43), (120.56, -14.91), (119.94, -14.53), (98.78, -4.66),
    (96.80, -3.89), (94.73, -3.40), (92.61, -3.18), (79.82, -3.17), (79.44,
    -2.79), (79.44, -0.38), (79.82, 0.00), (93.26, -0.04), (95.62, -0.33),
    (97.35, -0.74), (98.48, -1.11), (100.13, -1.78), (121.59, -11.80),
    (122.45, -12.36), (123.44, -13.30), (124.21, -14.44), (124.62, -15.39),
    (124.86, -16.39), (124.94, -17.07), (125.41, -26.82), (125.42, -124.44),
    (126.63, -138.96), (126.72, -146.75), (127.03, -148.12), (127.45,
    -149.08), (128.03, -149.96), (129.00, -150.96), (130.18, -151.72),
    (131.49, -152.21), (132.87, -152.40), (134.49, -152.29), (135.06,
    -152.33), (135.88, -152.51), (136.66, -152.86), (137.57, -153.55),
    (138.26, -154.44), (138.69, -155.49), (138.81, -156.05), (138.84,
    -156.80), (138.71, -157.34), (138.44, -157.83), (138.04, -158.23),
    (137.50, -158.59), (136.92, -158.88), (136.00, -159.19), (135.35,
    -159.29), (134.38, -159.31), (133.10, -159.04), (132.50, -158.80),
    (131.66, -158.30), (131.16, -157.88), (130.51, -157.15), (130.16,
    -156.60), (129.81, -155.85)]
OUTER_RZ = [
    (91.19, 3.17), (79.83, 3.17), (79.44, 2.78), (79.44, 0.40), (79.83,
    0.00), (91.50, 0.01), (92.42, 0.10), (93.32, 0.29), (94.20, 0.59),
    (95.03, 0.99), (96.06, 1.67), (96.76, 2.28), (97.57, 3.22), (98.07,
    3.99), (99.19, 6.53), (100.03, 7.82), (100.65, 8.51), (101.35, 9.12),
    (102.38, 9.80), (103.22, 10.20), (104.39, 10.58), (105.92, 10.79),
    (119.46, 10.83), (120.55, 11.01), (121.25, 11.21), (121.94, 11.48),
    (122.91, 11.99), (124.08, 12.88), (125.07, 13.97), (125.84, 15.22),
    (126.37, 16.59), (126.59, 17.68), (126.67, 18.65), (126.72, 26.06),
    (126.99, 27.36), (127.53, 28.57), (128.09, 29.39), (128.77, 30.11),
    (129.56, 30.72), (130.43, 31.19), (131.37, 31.53), (132.34, 31.71),
    (134.36, 31.70), (135.05, 31.80), (135.93, 32.09), (136.92, 32.69),
    (137.42, 33.17), (137.84, 33.73), (138.17, 34.34), (138.41, 34.99),
    (138.53, 35.68), (138.53, 36.44), (138.42, 36.88), (138.12, 37.40),
    (137.81, 37.72), (137.29, 38.02), (136.52, 38.27), (135.72, 38.40),
    (134.31, 38.33), (132.96, 37.89), (132.26, 37.48), (131.48, 36.83),
    (130.84, 36.09), (130.02, 34.85), (129.67, 34.45), (127.89, 33.41),
    (127.06, 32.82), (126.30, 32.14), (125.41, 31.11), (124.67, 29.97),
    (124.23, 29.05), (123.80, 27.76), (123.60, 26.76), (123.51, 25.40),
    (123.50, 18.79), (123.36, 17.66), (123.17, 17.03), (122.78, 16.24),
    (122.25, 15.53), (121.60, 14.94), (120.45, 14.29), (119.16, 13.99),
    (105.79, 13.96), (104.08, 13.76), (102.41, 13.30), (101.22, 12.78),
    (100.10, 12.13), (99.06, 11.35), (98.12, 10.46), (97.29, 9.47), (96.81,
    8.75), (96.18, 7.62), (95.32, 5.57), (94.90, 4.96), (94.39, 4.42),
    (93.65, 3.86), (92.99, 3.53), (92.11, 3.27), (91.19, 3.17)]
JOINT_U = RIM["joint_u_mm"]          # (57.15, 63.5): the centre ring between
# the tire's section (u, r), u >= 0 half, mirrored: bead on the shells' bead
# seats (r 127.0, the seat's taper at the flange) and against the flanges'
# inner faces (u +-95.25); widest (section width on our 7.5 in rim) at
# r 172; the tread (185.4 wide) at the OD. Wall: 5 mm sidewall, 9 mm under
# the tread (an envelope: the mass is the catalogue's, by override).
_TIRE_OUT = [(95.25, 127.0), (95.25, 137.0), (100.5, 147.0),
             (TIRE["section_width_on_rim_mm"] / 2, 172.0), (104.0, 190.0),
             (98.0, 200.0), (TIRE["tread_width_mm"] / 2, TIRE["od_mm"] / 2)]
_TIRE_IN = [(84.0, TIRE["od_mm"] / 2 - 9.0), (89.0, 196.0), (95.0, 188.0),
            (100.5, 172.0), (95.5, 150.0), (89.0, 137.0), (80.0, 127.0)]
CENTRE = {"ring_r": (58.0, 96.0), "tube_r": (58.0, 62.0),
          "face_u": (90.0, 95.0), "face_r_in": 30.0,
          "hub_bolts": 6, "hub_pcd": 96.0, "hub_hole": 8.4}


def tire_section():
    """The tire's closed section (r, u) for a revolve about Z."""
    out = [(u, r) for u, r in _TIRE_OUT]
    inn = [(u, r) for u, r in _TIRE_IN]
    half = out + inn                        # u >= 0, bead base to bead base
    full = half + [(-u, r) for u, r in reversed(half)]
    # (r, z) for the sketch on XZ (U = r, V = z)
    return [(r, u) for u, r in full]


def _shell(rz, z0, tol=0.1):
    """A shell's section placed at the wheel's u: z_step + z0, its traced
    points thinned to `tol` mm (Douglas-Peucker on the closed outline: a
    face per segment is what an exact clearance over a study pays for)."""
    return [(r, z + z0) for r, z in _thin(rz, tol)]


def _thin(pts, tol):
    def dp(seg):
        if len(seg) < 3:
            return seg
        (x0, y0), (x1, y1) = seg[0], seg[-1]
        L = math.hypot(x1 - x0, y1 - y0) or 1e-12
        dmax, k = 0.0, 0
        for i, (x, y) in enumerate(seg[1:-1], 1):
            dd = abs((x1 - x0) * (y0 - y) - (x0 - x) * (y1 - y0)) / L
            if dd > dmax:
                dmax, k = dd, i
        if dmax <= tol:
            return [seg[0], seg[-1]]
        return dp(seg[:k + 1])[:-1] + dp(seg[k:])
    # split the closed outline at its two points farthest apart
    i0 = 0
    i1 = max(range(len(pts)), key=lambda i: math.dist(pts[0], pts[i]))
    a = dp(pts[i0:i1 + 1])
    b = dp(pts[i1:] + [pts[0]])
    return a[:-1] + b[:-1]


def build_wheel(app, name="wheel"):
    import corner_upright as U
    from lobole.sdk import Plane
    p = U.fresh_part(app, name)
    xz = Plane.xz().json()
    U._revolve(p, "tire", tire_section(), xz)
    U._revolve(p, "rim inner half", _shell(INNER_RZ, JOINT_U[0]), xz)
    U._revolve(p, "rim outer half", _shell(OUTER_RZ, JOINT_U[1]), xz)
    holes(p, "rim bolt holes", JOINT_U[0] - 8.0, JOINT_U[1] + 8.0,
          RIM["bolt_pcd_mm"], RIM["bolts"], RIM["bolt_hole_mm"])
    U._add(p, {"type": "Frame", "name": "spin", "kind": "explicit",
               "origin": [0, 0, 0], "z_axis": [0, 0, 1],
               "x_axis": [1, 0, 0]})
    # the shells: spun 3003 (2730 kg/m^3); no 3003 slug, 6061 is 2700
    p.material("aluminum_6061_t6")
    app.call("set_active_part", part=name)
    app.call("set_material", body_name="tire", material="rubber")
    app.call("set_active_part", part=name)
    app.call("set_mass_override", body_name="tire",
             mass_g=TIRE["mass_kg"] * 1000.0)
    return p


def holes(p, name, z0, z1, pcd, n, dia, phase=0.0):
    import corner_upright as U
    ents = [{"type": "circle", "radius": dia / 2.0,
             "center": [pcd / 2 * math.cos(phase + 2 * math.pi * i / n),
                        pcd / 2 * math.sin(phase + 2 * math.pi * i / n)]}
            for i in range(n)]
    sk = U._add(p, {"type": "Sketch", "name": name, "entities": ents,
                    "plane": {"origin": [0, 0, z0], "normal": [0, 0, 1],
                              "uAxis": [1, 0, 0]}})
    return U._add(p, {"type": "Extrude", "name": name, "sketch_id": sk,
                      "distance": z1 - z0, "mode": "cut"})


def build_centre(app, name="wheelcentre"):
    """Our 7075 centre: clamp ring, tube, hub face, one body."""
    import corner_upright as U
    from lobole.sdk import Plane
    c = CENTRE
    p = U.fresh_part(app, name)
    (r0, r1), (t0, t1) = c["ring_r"], c["tube_r"]
    f0, f1 = c["face_u"]
    prof = [(r0, JOINT_U[0]), (r1, JOINT_U[0]), (r1, JOINT_U[1]),
            (t1, JOINT_U[1]), (t1, f1), (c["face_r_in"], f1),
            (c["face_r_in"], f0), (t0, f0)]
    U._revolve(p, "centre", prof, Plane.xz().json())
    holes(p, "rim bolt holes", JOINT_U[0] - 1.0, JOINT_U[1] + 1.0,
          RIM["bolt_pcd_mm"], RIM["bolts"], RIM["bolt_hole_mm"])
    holes(p, "hub bolt holes", f0 - 1.0, f1 + 1.0, c["hub_pcd"],
          c["hub_bolts"], c["hub_hole"], math.pi / c["hub_bolts"])
    U._add(p, {"type": "Frame", "name": "spin", "kind": "explicit",
               "origin": [0, 0, 0], "z_axis": [0, 0, 1],
               "x_axis": [1, 0, 0]})
    p.material("aluminum_7075_t6")
    return p


def placement(wc, axis):
    """(position, orientation) placing a wheel-frame part at a corner: its
    Z on the spin axis, its X on fs_suspension.any_perp(axis) -- the
    suspension upright's own `spin` frame -- so a fastened spin/spin mate
    holds it where it is placed."""
    import fs_suspension as FS
    import corner_assembly as CA
    z = np.asarray(axis, float) / np.linalg.norm(axis)
    x = FS.any_perp(z)
    y = np.cross(z, x)
    return [float(v) for v in wc], CA.quat_from_basis(x, y, z)


def shell_volumes():
    """The revolved sections' volumes (Pappus), mm^3: the receipt's check
    against Keizer's STEP (inner 485092, outer 189524 by the app)."""
    out = {}
    for k, rz in (("inner", INNER_RZ), ("outer", OUTER_RZ)):
        a = m = 0.0
        for (x1, y1), (x2, y2) in zip(rz, rz[1:] + rz[:1]):
            cr = x1 * y2 - x2 * y1
            a += cr
            m += cr * (x1 + x2)
        a /= 2.0
        out[k] = abs(2 * math.pi * m / (6 * a) * a)
    return out
