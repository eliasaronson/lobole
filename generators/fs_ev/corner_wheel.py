# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The bought wheel and the centre the team machines (scratch/fs_ev/
wheels.md, fs_spec TIRE_BOUGHT / RIM_BOUGHT).

Modelled in the WHEEL's own frame: origin at the wheel centre, +Z the spin
axis outboard (u in fs_corner.LAYOUT), so each part is placed at all four
corners (the wheel is the same front and rear, and a rotation places it on
either side: no mirror is needed for a body of revolution).

The wheel is two purchases, so two parts and two BOM rows:

- `tire`: the Hoosier 43075 16.0x7.5-10, a slick's carcass of revolution
  (flat tread, square shoulders, the sidewall over the shells' flange curls
  to the bead on their seats: TIRE_BOUGHT's OD, section and tread widths;
  the carcass's walls typical, 9.5 under the tread and 6 at the sidewall),
  weighed by its catalogue mass with a mass override; its `bead` frame is
  mated on the rim's `bead seats`, and a press joint holds it there.
- `rim`: the two Keizer spun shells (KA-08-07-8 inner 10x6 "bc", KA-08-08-9
  outer 10x1.25), imported from Keizer's own STEP when it is in scratch
  (vendor/keizer/step), turned onto our hole phase; else revolved from the
  sections traced off that STEP (project_section at 0.05 mm) with the 12 x
  0.281 in holes on the 6.750 in PCD (0.3 % over the STEP's volumes).
- `wheelcentre`: ours, 7075-T6: a 0.25 in clamp ring between the shells'
  mounting flanges (the 12 holes), a tube out through the outer half's
  bore, and the face that bolts to the hub's flange (fs_corner LAYOUT
  `hub_flange`, u 84-90; six M8 on a 96 mm PCD, a 60 mm spigot bore, six
  12 mm lightening holes between the studs), anodised.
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
SHELL_FLANGE_T = 0.125 * 25.4   # each Keizer half's flange (their STEP)
# Keizer's STEPs drill the 12 flange holes 0.3125 in, chamfered, where
# their drawings call 0.281 in (9/32: ASME B18.2.8's 1/4 in normal
# clearance, RIM["bolt_hole_mm"]). The STEP's are plugged and drilled
# again to the drawing's: the plug over the hole and its chamfer, and its
# seam past 0.75 d of the 1/4 in bolt, where fs_fit.find_rim stops
# looking for the bolt's rim
STEP_PLUG_MM = 9.6
JOINT_U = RIM["joint_u_mm"]          # (57.15, 63.5): the centre ring between
# The tire's section, (u, r) with its corner radii, from Hoosier's data for
# the 43075 (OD 411.5, tread 185.4, section 211 on our 7.5 in rim:
# TIRE_BOUGHT) and the Keizer shells it sits on (INNER_RZ / OUTER_RZ):
# - the bead on the shells' seats (r 126.6-126.7 from u 81.8 to 89.6), its
#   heel up the seat's fillet to the flanges' inner faces (the shells'
#   metal from u +-95.14 out: the 190.5 mm between flanges), 0.14 mm in
#   from them, then over the flanges' curls (their tops r 138.84 at
#   u 99.65) 1.5 mm clear;
# - the lower sidewall leaving the curl's lip in sight (u 102.5 at the
#   curl's top) and out to the section width (u +-105.5) by r 160, straight
#   from there to the shoulder, a slick's square shoulder (R 13: the tread's
#   185.4 is where it turns down), the tread flat across;
# - inside, the carcass 9.5 mm under the tread, 6 mm at the sidewall,
#   10 mm through the bead (the wire and its filler): so the inertia is
#   where the rubber is. The mass is the catalogue's (override).
# It was a polygon that skipped the tread (the section went from one
# shoulder down the inside, across the bead and up the other side): two
# sidewall discs joined at the bead, the cotton reel the renders showed.
TIRE_R = TIRE["od_mm"] / 2.0                       # 205.75
TIRE_HALF_W = TIRE["section_width_on_rim_mm"] / 2.0   # 105.5
TIRE_SHOULDER_R = 13.0          # TIRE_HALF_W - 13 = 92.5 ~ the tread's 92.7
TIRE_TREAD_T, TIRE_WALL_T = 9.5, 6.0
_BEAD_R = 126.75                # on the seats (126.63-126.72): the bead
#                                 touches the seat (a press joint holds it)
_FLANGE_U = 95.0                # the flanges' inner faces at 95.14-95.3
_CURL_TOP = 140.3               # over the curl's 138.84
_TIRE_OUTER = [((81.0, _BEAD_R), 0.0), ((89.4, _BEAD_R), 0.0),
               ((_FLANGE_U, 134.0), 0.0), ((_FLANGE_U, _CURL_TOP), 1.5),
               ((102.5, _CURL_TOP), 3.0), ((TIRE_HALF_W, 160.0), 20.0),
               ((TIRE_HALF_W, TIRE_R), TIRE_SHOULDER_R)]
_TIRE_INNER = [((TIRE_HALF_W - TIRE_WALL_T, TIRE_R - TIRE_TREAD_T), 6.0),
               ((TIRE_HALF_W - TIRE_WALL_T, 152.0), 10.0),
               ((81.0, 136.0), 3.0)]
CENTRE = {"ring_r": (58.0, 96.0), "tube_r": (58.0, 62.0),
          "face_u": (90.0, 95.0), "face_r_in": 30.0,
          "hub_bolts": 6, "hub_pcd": 96.0, "hub_hole": 8.4,
          "lightening_d": 12.0}


def tire_section():
    """The tire's closed section as ((r, u), corner radius) vertices, for
    a sketch on XZ (U = r, V = u: the wheel's spin axis): the outside from
    the right bead's toe over the tread to the left one's, then the
    carcass's inside back."""
    right = _TIRE_OUTER
    left = [((-u, r), rr) for (u, r), rr in reversed(_TIRE_OUTER)]
    inner_l = [((-u, r), rr) for (u, r), rr in reversed(_TIRE_INNER)]
    inner_r = list(_TIRE_INNER)
    loop = right + left + inner_l + inner_r
    return [((r, u), rr) for (u, r), rr in loop]


def tire_entities():
    import _lib as L
    return L.rounded([((float(r), float(u)), float(rr))
                      for (r, u), rr in tire_section()])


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


KEIZER_STEP = {          # Keizer's own STEPs (the CAD zips on the shell's
    # product page, vendor/keizer/SOURCES.txt), unpacked into scratch: the
    # shells are imported from them when they are there, revolved from the
    # traced sections above when not (the build needs no network)
    "inner": ("rim inner half", "Inner Half - 10x6.STEP", JOINT_U[0],
              INNER_RZ),
    "outer": ("rim outer half", "Outer Half - 10x1.25.STEP", JOINT_U[1],
              OUTER_RZ)}
KEIZER_DIR = None       # set by the caller: <scratch>/fs_ev/vendor/keizer/step


def keizer_dir():
    import os
    if KEIZER_DIR:
        return KEIZER_DIR
    return os.path.join(S.vendor_dir(), "keizer", "step")


# The bead seats: where the tire's beads sit on the shells, u at the
# seats' middle (the inner half's 81.8-89.6 inboard, the outer's 82.2-89.6
# outboard): the tire's `bead` frame and the rim's `bead seats` frame are
# both on the spin axis at the wheel's centre plane, the mate between them
# the tire mounted (fs_suspension.build_assembly)
BEAD_SEATS_U = (-85.7, 85.9)


def build_rim(app, name="rim"):
    """The two Keizer shells (one purchase: KA-08-07-8 + KA-08-08-9): from
    Keizer's STEP when it is in scratch, else revolved from its traced
    sections with the 12 bolt holes. Returns (part, how) -- how says which
    for the receipt."""
    import os
    import corner_upright as U
    from lobole.sdk import Plane
    p = U.fresh_part(app, name)
    xz = Plane.xz().json()
    how = {}
    sdir = keizer_dir()
    for key, (body, fn, z0, rz) in KEIZER_STEP.items():
        path = os.path.join(sdir, fn)
        if os.path.exists(path):
            app.call("set_active_part", part=name)
            r = app.call("import_step", _timeout=600,
                         path=os.path.abspath(path), keep_origin=True,
                         up_axis="none",
                         placement={"translate_mm": [0.0, 0.0, z0],
                                    # its holes at 15 + 30 k deg: turned
                                    # onto ours (0 + 30 k)
                                    "rotate_deg": [0.0, 0.0, 15.0]})
            if r.get("error"):
                raise SystemExit(f"{body}: import_step: {r['error']}")
            dg = r.get("digest") or {}
            added = dg.get("delta", {}).get("added", [])
            if len(added) != 1:
                raise SystemExit(f"{body}: Keizer's STEP came in as "
                                 f"{added}, not one body")
            # (the body keeps the name of the file's product, Keizer's
            # part number: renaming the Import feature does not rename it)
            how[key] = {"from": "Keizer STEP " + fn, "body": added[0],
                        "warning": r.get("warning")}
        else:
            U._revolve(p, body, _shell(rz, z0), xz)
            how[key] = {"from": "revolved from the traced section (the "
                        "STEP is not in " + sdir + ")", "body": body}
    if any(v["from"].startswith("revolved") for v in how.values()):
        holes(p, "rim bolt holes", JOINT_U[0] - 8.0, JOINT_U[1] + 8.0,
              RIM["bolt_pcd_mm"], RIM["bolts"], RIM["bolt_hole_mm"])
    else:
        # the drawing's holes in place of the STEP's (STEP_PLUG_MM)
        holes(p, "clear step holes", JOINT_U[0] - 8.0, JOINT_U[1] + 8.0,
              RIM["bolt_pcd_mm"], RIM["bolts"], STEP_PLUG_MM)
        pcd, n = RIM["bolt_pcd_mm"], RIM["bolts"]
        plugs = [{"type": "circle", "radius": STEP_PLUG_MM / 2.0,
                  "center": [pcd / 2 * math.cos(2 * math.pi * i / n),
                             pcd / 2 * math.sin(2 * math.pi * i / n)]}
                 for i in range(n)]
        for tag, z_base in (("plug inner", JOINT_U[0] - SHELL_FLANGE_T),
                            ("plug outer", JOINT_U[1])):
            sk = U._add(p, {"type": "Sketch", "name": tag, "entities": plugs,
                            "plane": {"origin": [0, 0, z_base],
                                      "normal": [0, 0, 1],
                                      "uAxis": [1, 0, 0]}})
            U._add(p, {"type": "Extrude", "name": tag, "sketch_id": sk,
                       "distance": SHELL_FLANGE_T, "mode": "add"})
        holes(p, "rim bolt holes", JOINT_U[0] - 8.0, JOINT_U[1] + 8.0,
              RIM["bolt_pcd_mm"], RIM["bolts"], RIM["bolt_hole_mm"])
    U._add(p, {"type": "Frame", "name": "spin", "kind": "explicit",
               "origin": [0, 0, 0], "z_axis": [0, 0, 1],
               "x_axis": [1, 0, 0]})
    U._add(p, {"type": "Frame", "name": "bead seats", "kind": "explicit",
               "origin": [0, 0, sum(BEAD_SEATS_U) / 2.0],
               "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]})
    # the shells: spun 3003 (2730 kg/m^3); no 3003 slug, 6061 is 2700
    p.material("aluminum_6061_t6")
    app.call("set_active_part", part=name)
    for b in (v["body"] for v in how.values()):
        app.call("set_appearance", body_name=b, color=[0.62, 0.62, 0.63],
                 roughness=0.35, metallic=1.0)
    return p, how


def build_tire(app, name="tire"):
    """The Hoosier 43075: the slick's section revolved, its beads on the
    Keizer shells' seats; weighed by its catalogue mass (an override)."""
    import corner_upright as U
    from lobole.sdk import Plane
    p = U.fresh_part(app, name)
    xz = Plane.xz().json()
    sk = U._add(p, {"type": "Sketch", "name": "tire profile", "plane": xz,
                    "entities": tire_entities()})
    U._add(p, {"type": "Revolve", "name": "tire", "sketch_id": sk,
               "axis": {"kind": "z"}, "angle_deg": 360.0,
               "mode": "new_body"})
    U._add(p, {"type": "Frame", "name": "bead", "kind": "explicit",
               "origin": [0, 0, sum(BEAD_SEATS_U) / 2.0],
               "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]})
    app.call("set_active_part", part=name)
    app.call("set_material", body_name="tire", material="rubber")
    app.call("set_mass_override", body_name="tire",
             mass_g=TIRE["mass_kg"] * 1000.0)
    # near black and matt
    app.call("set_appearance", body_name="tire", color=[0.018] * 3,
             roughness=0.85, metallic=0.0)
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
    # six lightening holes in the face between the studs (14.6 mm of
    # ligament to each stud's hole, 6 to the bore and to the tube)
    holes(p, "face lightening holes", f0 - 1.0, f1 + 1.0, c["hub_pcd"],
          c["hub_bolts"], c["lightening_d"], 0.0)
    U._add(p, {"type": "Frame", "name": "spin", "kind": "explicit",
               "origin": [0, 0, 0], "z_axis": [0, 0, 1],
               "x_axis": [1, 0, 0]})
    p.material("aluminum_7075_t6")
    app.call("set_active_part", part=name)
    app.call("set_appearance", body=0, color=[0.03, 0.03, 0.035],
             roughness=0.35, metallic=0.6)        # anodised black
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
