# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The driverless hardware (FS Rules 2027 T 14, T 15) as fs_systems data.

The car races in a driverless-only competition, so it carries the
autonomous system (AS) the rules ask of a car that runs in autonomous mode
(T 14.1.1), read plainly:

- **Perception: one stereo camera on the main hoop** (Stereolabs ZED 2i),
  ahead of the hoop's top bar, below the RPE's top (T 11.12.3: inside the
  surface envelope). No lidar: the nose tip stands 15 mm behind the front
  wing's leading edge with the IA under it, so in T 8.2.1a's box (the only
  other place T 11.12.3 allows a sensor ahead of the bulkhead) a lidar
  would sit under the nose, its upper beams on the shell, and on the
  nose's top it is outside both regions. The camera also reads the cones'
  colours, which a lidar reads only from their stripes' intensity.
- **The ASSIs** (T 14.9): three lamps, a printed PETG foot and cap and a
  polycarbonate tube lens (blue and yellow LEDs inside), the TSAL's kind
  made larger for T 11.10's 15 cm2: one on each main hoop brace behind
  the driver's compartment, one on the centreline above the brake light.
- **The RES vehicle module** (T 14.3), bought, on the main hoop's left V
  behind the hoop, its antenna up.

Every part is bolted to a weld-on tab (fs_systems.tab) or to a part that
is, and has its source; what a datasheet does not give is marked
ESTIMATED and the part `verified=False`.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_shapes as SH                 # noqa: E402
import fs_systems as FS                # noqa: E402
from fs_systems import bought, made, rect, tab, HOLE   # noqa: E402

# --- the camera -------------------------------------------------------------
# Stereolabs ZED 2i datasheet: 175.25 x 30.25 x 43.1 mm (w x h x d), 166 g,
# 120 mm baseline, 110 x 70 deg field of view (2.1 mm lenses), depth 0.3-20
# m, a 1/4-20 UNC tripod insert underneath, IP66.
CAMERA = {"part": "AS camera (Stereolabs ZED 2i)", "w": 175.25, "h": 30.25,
          "d": 43.1, "mass_g": 166.0, "baseline": 120.0, "lens_r": 8.0,
          "url": "https://www.stereolabs.com/products/zed-2"}
# on the hoop plane's left crosspiece, UNDER the TSAL's lens (its bottom
# 1063.5): a line from the lens to an eye 1.6 m up only rises, so whatever
# stays under the lens's bottom is in none of them. (On the hoop's top bar
# the bracket hung across the lens and hid 184 directions of EV 4.10.8.)
CAMERA_Y = 45.0
CAMERA_Z0 = 1030.0          # the shelf's top: the camera's underside, its
#                             top 3.2 mm under the lens's bottom
CAMERA_SHELF_T = 3.0

# --- the ASSIs ----------------------------------------------------------------
# T 11.10.1: >= 15 cm2 lit, black background. A 56 mm tube lens 40 mm tall
# shows 22.4 cm2 from any side (its projection); the LEDs (blue and
# yellow, T 14.9.1) on a ring board inside, diffused by the lens.
ASSI = {"lens_r": 28.0, "lens_h": 40.0, "foot_h": 5.0, "cap_h": 4.0,
        "wall": 2.0, "mass_g": 75.0}
ASSI_SIDE_Z = 720.0         # the side lamps' shelf (T 14.9.2: 600 mm up to
#                             160 under the hoop's top, 971), the lamp hung
#                             under its tab on the stay: ON it, it stood
#                             outside the surface envelope (T 11.12.3). At
#                             800 the hoop's brace, 120 mm outboard, ran
#                             across the lens in side view; here it passes
#                             under it. Further back (x 1450) is the rear
#                             wing's main element
ASSI_REAR_Z = 381.0         # the rear lamp's shelf (T 14.9.2: its lens
#                             from 100 mm over the brake light's top, 284:
#                             102 here; at 107 its cap stood 0.5 mm out of
#                             the surface envelope). On the rear top
#                             cross, not the rear top: over the frame's
#                             last member the surface envelope ends at
#                             the member's height (T 1.1.18, T 11.12.3)
# the rear lamp's lens shorter: the surface envelope falls towards the
# frame's rear, and at 40 mm its cap stood 15 mm out of it (T 11.12.3);
# 56 x 30 still shows 16.8 cm2 (T 11.10.1)
ASSI_REAR_LENS_H = 30.0
ARM_T = 5.0                 # the lamps' arms: 6061, machined angles

# --- the RES ------------------------------------------------------------------
# The standard RES the Event Handbook names (T 14.3.1-2: bought by the
# team). ESTIMATED envelope: the handbook does not give one.
RES = {"part": "RES vehicle module (FS Event Handbook standard RES)",
       "box": (40.0, 120.0, 80.0), "mass_g": 350.0,
       "antenna_r": 7.0, "antenna_l": 90.0, "z": 830.0}
# (z: the module's centre; its top 870 stays under the roll bar padding on
# the V, from z 912)


def _lamp(D, part, c, z0, look_lens=SH.LENS_CLEAR, scr_dy=20.0, h=None):
    """A cylindrical status lamp standing on its shelf at z0: foot, tube
    lens, cap, centred at c (x, y); two M4 screws from below into the
    foot's heat-set inserts. Returns the lens's centre and extent."""
    r, fh, ch = ASSI["lens_r"], ASSI["foot_h"], ASSI["cap_h"]
    h = ASSI["lens_h"] if h is None else h
    scr = [(c[0], c[1] - scr_dy), (c[0], c[1] + scr_dy)]
    D.body(part, SH.rplate("foot", (c[0] - r, c[1] - r, z0), (1, 0, 0),
                           (0, 1, 0), rect(0.0, 2 * r, 0.0, 2 * r), fh,
                           r - 0.01, holes=[(r, r, 8.0)],
                           taps=[(x_ - c[0] + r, y_ - c[1] + r, "M4", 4.0,
                                  "near") for x_, y_ in scr],
                           look=SH.BLACK))
    zl = z0 + fh
    D.body(part, SH.rev("lens", (c[0], c[1], zl), (0, 0, 1),
                        [(r - ASSI["wall"], 0.0), (r, 0.0), (r, h),
                         (r - ASSI["wall"], h)], look=look_lens))
    D.body(part, SH.rev("cap", (c[0], c[1], zl + h), (0, 0, 1),
                        [(0.0, 0.0), (r, 0.0), (r, ch - 1.5, 1.5),
                         (0.0, ch)], look=SH.BLACK))
    return {"centre": [float(c[0]), float(c[1]), zl + h / 2.0],
            "r": r, "z": [z0, zl + h + ch], "lens_z": [zl, zl + h],
            "screws": scr, "lit_cm2": round(2 * r * h / 100.0, 1)}


def camera(D, g):
    """The ZED 2i ahead of the main hoop, on a 6061 angle bolted to a tab
    welded to the front of the hoop plane's left crosspiece."""
    xm = g.lay["x_mh"]
    CP, CB, CT = (CAMERA["part"], "AS camera bracket",
                  "AS camera tab (frame weld-on)")
    D.part(CP, "plastic_black", bought(
        "Stereolabs", "ZED 2i (2.1 mm, polarized)", CAMERA["mass_g"],
        CAMERA["url"], "stereo camera, 175.25 x 30.25 x 43.1 mm, 166 g "
        "(datasheet); a 1/4-20 UNC insert underneath"),
        mass_g=CAMERA["mass_g"])
    D.part(CB, "aluminum_6061_t6", made("machined", "6061-T6 angle: a "
           "flange on the crosspiece's tab, a 3 mm shelf under the camera "
           "(its 1/4-20 thumb screw through it); drawing"), drawing=True)
    D.part(CT, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    # the tab on the crosspiece's front face, reaching down (b: -z)
    # (its inner hole 40 mm off the centreline: at 28 its screw and nut met
    # the V, which leaves the post's foot beside the crosspiece)
    m = FS.member(g, "MH crosspiece L")
    P = [np.asarray(q, float) for q in m["points"]]
    P = P[0] + (P[-1] - P[0]) * (CAMERA_Y - P[0][1]) / (P[-1][1] - P[0][1])
    tb = tab(D, g, CT, "MH crosspiece L", tuple(P), (-1, 0, 0), [24.0],
             hole_a=(0.0, 40.0), size="M5", name="camera tab",
             b_hint=(0, 0, -1))
    face = float(tb["o"][0])          # the tab's front face
    hy = [float(h[1]) for h in tb["holes"]]
    hz = [float(h[2]) for h in tb["holes"]]
    fl0 = face - CAMERA_SHELF_T       # the flange's front face
    z_sh = CAMERA_Z0 - CAMERA_SHELF_T
    y0 = CAMERA_Y - CAMERA["w"] / 2.0 + 10.0
    y1 = CAMERA_Y + CAMERA["w"] / 2.0 - 10.0
    # the flange hangs under the shelf, down over the tab's holes
    fz0 = min(hz) - 10.0
    D.body(CB, SH.rplate("flange", (fl0, y0, fz0), (0, 1, 0), (0, 0, 1),
                         rect(0.0, y1 - y0, 0.0, CAMERA_Z0 - fz0),
                         CAMERA_SHELF_T, radii=[4.0, 4.0, 0.0, 0.0],
                         holes=[(y_ - y0, z_ - fz0, HOLE["M5"])
                                for y_, z_ in zip(hy, hz)]))
    x0 = fl0 - CAMERA["d"]
    D.body(CB, SH.rplate("shelf", (x0, y0, z_sh), (1, 0, 0), (0, 1, 0),
                         rect(0.0, fl0 - x0, 0.0, y1 - y0), CAMERA_SHELF_T,
                         radii=[4.0, 0.0, 0.0, 4.0],
                         holes=[(fl0 - x0 - CAMERA["d"] / 2.0,
                                 CAMERA_Y - y0, 7.0)]))
    for y_, z_ in zip(hy, hz):
        D.bolt((fl0, y_, z_), (1, 0, 0), CAMERA_SHELF_T + tb["t"],
               why="camera bracket to its tab on the hoop's crosspiece")
    # the camera: a rounded aluminium body, its two lenses forward
    cx0, cx1 = x0, fl0
    D.body(CP, SH.rplate("body", (cx0, CAMERA_Y - CAMERA["w"] / 2.0,
                                  CAMERA_Z0), (1, 0, 0), (0, 1, 0),
                         rect(0.0, cx1 - cx0, 0.0, CAMERA["w"]),
                         CAMERA["h"], [8.0, 4.0, 4.0, 8.0],
                         look=SH.SATIN_BLACK))
    zc = CAMERA_Z0 + CAMERA["h"] / 2.0
    for s in (-1.0, 1.0):
        yl = CAMERA_Y + s * CAMERA["baseline"] / 2.0
        D.body(CP, SH.rev(f"lens {'LR'[s < 0]}", (cx0, yl, zc), (-1, 0, 0),
                          [(0.0, 0.0), (CAMERA["lens_r"], 0.0),
                           (CAMERA["lens_r"], 1.0), (0.0, 1.0)],
                          look=SH.SCREEN))
    D.joint("clamp", (CP, ((cx0 + cx1) / 2.0, CAMERA_Y, CAMERA_Z0), "plane",
                      None, (0, 0, -1)),
            (CB, ((cx0 + cx1) / 2.0, CAMERA_Y, CAMERA_Z0), "plane", None,
             (0, 0, 1)),
            "the camera on its shelf: a 1/4-20 UNC thumb screw into its "
            "insert")
    return {"box": {"x": [cx0, cx1], "y": [CAMERA_Y - CAMERA["w"] / 2.0,
                                           CAMERA_Y + CAMERA["w"] / 2.0],
                    "z": [CAMERA_Z0, CAMERA_Z0 + CAMERA["h"]]},
            "lenses_x": cx0, "baseline_mm": CAMERA["baseline"],
            "fov_deg": [110.0, 70.0]}


def _point_on(g, mname, z):
    m = FS.member(g, mname)
    p0, p1 = (np.asarray(m["points"][0], float),
              np.asarray(m["points"][-1], float))
    t = (z - p0[2]) / (p1[2] - p0[2])
    return p0 + t * (p1 - p0)


def side_assis(D, g):
    """The two side ASSIs (T 14.9.2: one each side behind the driver's
    compartment, 600 mm up to 160 under the hoop's top): on each of the
    main hoop's top stays, a lamp on an angle hung from a tab on the stay's
    outboard side, its cap under the stay's height. (The hoop's braces are
    the RPE's own edge since round 26: a lamp outboard of them stands
    outside it, T 3.8.7.) Left built, right mirrored."""
    LP, LA, LT = ("AS status indicator (side)", "AS status indicator arm",
                  "AS status indicator tabs (frame weld-on)")
    D.part(LP, "petg", made("printed", "PETG foot and cap (black, T 11.10), "
           "a 56 mm polycarbonate tube lens; the blue and yellow LED ring "
           "board bought to the team's drawing"), mirror=True,
           print_process=("fdm", "petg"))
    D.part(LA, "aluminum_6061_t6", made("machined", "6061-T6 angle: a "
           "flange on the stay's tab, a 5 mm shelf under the lamp; "
           "drawing"), mirror=True, drawing=True)
    D.part(LT, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    zs = ASSI_SIDE_Z
    P = _point_on(g, "MH top stay L", zs + 80.0)
    tb = tab(D, g, LT, "MH top stay L", tuple(P), (0, 1, 0), [24.0, 44.0],
             hole_a=(0.0,), size="M5", name="side ASSI tab",
             b_hint=(0, 0, -1))
    face = float(tb["o"][1])
    hx = [float(h[0]) for h in tb["holes"]]
    hz = [float(h[2]) for h in tb["holes"]]
    r = ASSI["lens_r"]
    # the flange on the tab's outboard face, in the x-z plane, down to
    # the shelf; the shelf outboard under the lamp
    fx0, fx1 = min(hx) - 12.0, max(hx) + 12.0
    fz0, fz1 = zs - ARM_T, max(hz) + 12.0
    # (u z, v x: its n = z x x = +y, outboard off the tab's face)
    D.body(LA, SH.rplate("flange", (fx0, face, fz0), (0, 0, 1), (1, 0, 0),
                         rect(0.0, fz1 - fz0, 0.0, fx1 - fx0), ARM_T,
                         radii=[0.0, 3.0, 3.0, 0.0],
                         holes=[(z_ - fz0, x_ - fx0, HOLE["M5"])
                                for x_, z_ in zip(hx, hz)]))
    xc = 0.5 * (fx0 + fx1)
    c = (xc, face + ARM_T + r + 4.0)
    D.body(LA, SH.rplate("shelf", (xc - r - 4.0, face, zs - ARM_T),
                         (1, 0, 0), (0, 1, 0),
                         rect(0.0, 2 * r + 8.0, 0.0, c[1] + r + 4.0 - face),
                         ARM_T, radii=[0.0, 0.0, r + 3.0, r + 3.0],
                         holes=[(c[0] - (xc - r - 4.0), c[1] - face, 9.0)]
                         + [(c[0] - (xc - r - 4.0), c[1] + s * 20.0 - face,
                             HOLE["M4"]) for s in (-1.0, 1.0)]))
    for x_, z_ in zip(hx, hz):
        D.bolt((x_, face + ARM_T, z_), (0, -1, 0), ARM_T + tb["t"],
               both=True, why="side ASSI arm to its tab on the main hoop's "
               "top stay")
    lamp = _lamp(D, LP, c, zs, scr_dy=20.0)
    for x_, y_ in lamp["screws"]:
        D.bolt((x_, y_, zs - ARM_T), (0, 0, 1), ARM_T, nut=False,
               size="M4", length=8, both=True,
               why="side ASSI's foot on its arm (heat-set inserts)")
    return {"L": lamp, "R": dict(lamp, centre=[lamp["centre"][0],
                                               -lamp["centre"][1],
                                               lamp["centre"][2]])}


def rear_assi(D, g, brake_light):
    """The rear ASSI (T 14.9.2: at the rear on the centreline, from 100 mm
    over the brake light up to 160 under the hoop's top): a lamp on a
    plate standing on two tabs on the rear top cross's back, between the
    harness V's feet, behind the rear axle."""
    LP, LB, LT = ("AS status indicator (rear)", "AS status indicator "
                  "bracket (rear)", "AS status indicator rear tabs (frame "
                  "weld-on)")
    D.part(LP, "petg", made("printed", "as the side ASSIs"),
           print_process=("fdm", "petg"))
    D.part(LB, "aluminum_6061_t6", made("machined", "6061-T6: a 4 mm "
           "plate on the rear top's tabs and a 5 mm shelf under the lamp; "
           "drawing"), drawing=True)
    D.part(LT, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    tabs = []
    for s in (-1.0, 1.0):
        tabs.append(tab(D, g, LT, "Rear top cross (bolted)",
                        (1587.0, s * 40.0, 340.0),
                        (1, 0, 0), [24.0], hole_a=(0.0,), size="M5",
                        name=f"rear ASSI tab {'LR'[s < 0]}",
                        b_hint=(0, 0, 1)))
    face = max(float(t_["o"][0]) for t_ in tabs)
    holes = [h for t_ in tabs for h in t_["holes"]]
    PT = 4.0
    zs = ASSI_REAR_Z
    y0, y1 = -55.0, 55.0
    z0 = min(float(h[2]) for h in holes) - 12.0
    D.body(LB, SH.rplate("plate", (face, y0, z0), (0, 1, 0), (0, 0, 1),
                         rect(0.0, y1 - y0, 0.0, zs - ARM_T - z0), PT,
                         radii=[4.0, 4.0, 0.0, 0.0],
                         holes=[(float(h[1]) - y0, float(h[2]) - z0,
                                 HOLE["M5"]) for h in holes]))
    r = ASSI["lens_r"]
    c = (face + PT + r + 4.0, 0.0)
    D.body(LB, SH.rplate("shelf", (face, -r - 4.0, zs - ARM_T), (1, 0, 0),
                         (0, 1, 0), rect(0.0, c[0] + r + 4.0 - face, 0.0,
                                         2 * r + 8.0), ARM_T,
                         radii=[0.0, r + 3.0, r + 3.0, 0.0],
                         holes=[(c[0] - face, r + 4.0, 9.0)]
                         + [(c[0] - face, r + 4.0 + s * 20.0, HOLE["M4"])
                            for s in (-1.0, 1.0)]))
    for h in holes:
        D.bolt((face + PT, float(h[1]), float(h[2])), (-1, 0, 0),
               PT + tabs[0]["t"], why="rear ASSI bracket to its tabs on "
               "the rear top cross")
    # the TS cover lies on the cross: the bracket and its tabs stand up
    # through it (an opening round them, fs_bodywork via the systems'
    # snapshot)
    xm = 0.5 * (min(float(t_["o"][0]) for t_ in tabs) - 6.0 + face + PT)
    # (a loop from under the cross's top to over it, so the cover's slab
    # meets a segment at full radius wherever it lies)
    za, zb = z0 - 20.0, zs - ARM_T
    D._dv_passes = [{"name": "rear ASSI bracket",
                     "points": [[xm, y0 + 8.0, za], [xm, y0 + 8.0, zb],
                                [xm, y1 - 8.0, zb], [xm, y1 - 8.0, za]],
                     "r": 0.5 * (face + PT - xm) + 8.0 + 14.0,
                     "mirror": False}]
    lamp = _lamp(D, LP, c, zs, scr_dy=20.0, h=ASSI_REAR_LENS_H)
    for x_, y_ in lamp["screws"]:
        D.bolt((x_, y_, zs - ARM_T), (0, 0, 1), ARM_T, nut=False,
               size="M4", length=8,
               why="rear ASSI's foot on its bracket (heat-set inserts)")
    lamp["above_brake_light_mm"] = round(
        lamp["lens_z"][0] - brake_light["z"][1], 1)
    return lamp


def res(D, g):
    """The RES vehicle module on a tab on the main hoop's left V, behind
    the hoop, its antenna standing up from the module's top."""
    RP, RA, RT = (RES["part"], "RES antenna (868 MHz, passive)",
                  "RES tab (frame weld-on)")
    D.part(RP, "plastic_black", bought(
        "FS Event Handbook RES supplier", "standard RES vehicle module",
        RES["mass_g"], None, "the RES the handbook names (T 14.3.1); "
        "ESTIMATED envelope 40 x 120 x 80 mm and 350 g: not published",
        verified=False), mass_g=RES["mass_g"])
    D.part(RA, "plastic_black", bought(
        "FS Event Handbook RES supplier", "RES antenna (with the module)",
        25.0, None, "passive whip, ESTIMATED 14 x 90 mm (T 11.12.4: under "
        "100 mm)", verified=False), mass_g=25.0)
    D.part(RT, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    zc = RES["z"]
    P = _point_on(g, "MH plane V L", zc)
    tb = tab(D, g, RT, "MH plane V L", tuple(P), (1, 0, 0), [-24.0, 24.0],
             hole_a=(0.0,), size="M5", name="RES tab")
    face = float(tb["o"][0])
    hy = [float(h[1]) for h in tb["holes"]]
    hz = [float(h[2]) for h in tb["holes"]]
    bx, by, bz = RES["box"]
    yc, zc = float(np.mean(hy)), float(np.mean(hz))
    D.body(RP, SH.rplate("box", (face, yc - by / 2.0, zc - bz / 2.0),
                         (0, 1, 0), (0, 0, 1), rect(0.0, by, 0.0, bz), bx,
                         4.0, holes=[(y_ - yc + by / 2.0, z_ - zc + bz / 2.0,
                                      HOLE["M5"]) for y_, z_ in zip(hy, hz)],
                         look=SH.BLACK))
    for y_, z_ in zip(hy, hz):
        D.bolt((face + bx, y_, z_), (-1, 0, 0), bx + tb["t"],
               why="RES module through its flange to its tab on the V")
    top = zc + bz / 2.0
    ax, ay = face + bx / 2.0, yc + by / 2.0 - 15.0
    D.body(RA, SH.rev("whip", (ax, ay, top), (0, 0, 1),
                      [(0.0, 0.0), (RES["antenna_r"], 0.0),
                       (RES["antenna_r"], 18.0), (4.0, 24.0),
                       (4.0, RES["antenna_l"] - 3.0, 3.0),
                       (0.0, RES["antenna_l"])], look=SH.BLACK))
    D.joint("clamp", (RA, (ax, ay, top), "plane", None, (0, 0, -1)),
            (RP, (ax, ay, top), "plane", None, (0, 0, 1)),
            "the antenna screwed into the module's SMA socket")
    return {"box": {"x": [face, face + bx], "y": [yc - by / 2.0,
                                                  yc + by / 2.0],
                    "z": [zc - bz / 2.0, top]},
            "antenna_top": [ax, ay, top + RES["antenna_l"]]}


def design(D, g, info):
    """Every driverless part into the systems' Design D (fs_systems.design
    runs it after the shutdown circuit's lamps: the rear ASSI reads the
    brake light's place)."""
    out = {"camera": camera(D, g)}
    out["assi"] = side_assis(D, g)
    out["assi"]["rear"] = rear_assi(D, g, info["safety"]["brake_light"])
    out["res"] = res(D, g)
    return out


def report(D):
    """The rows the layout answers (no app): the RES module fitted (T
    14.3.1) and three ASSIs (T 14.9.1). Where they stand is the app's
    (zones, T 14.9.2; the surface envelope, T 11.12.3), what holds them
    `check_attachment`'s."""
    import fs_rules as R
    dv = D["info"].get("dv") or {}
    parts = D["parts"]
    lamps = {k: v for k, v in (("left", (dv.get("assi") or {}).get("L")),
                               ("right", (dv.get("assi") or {}).get("R")),
                               ("rear", (dv.get("assi") or {}).get("rear")))
             if v}
    return [
        R.report("T 14.3.1", bool(RES["part"] in parts and dv.get("res")),
                 {"module": RES["part"], "box": (dv.get("res") or {}).get(
                     "box")},
                 "the standard RES's vehicle module, bought (T 14.3.2), on "
                 "a tab on the main hoop's left V behind the hoop; its "
                 "envelope ESTIMATED (the handbook gives none)"),
        R.report("T 14.9.1", len(lamps) == 3,
                 {k: [round(c, 1) for c in v["centre"]]
                  for k, v in lamps.items()},
                 "three ASSIs: one on each main hoop brace, one at the rear "
                 "on the centreline (blue and yellow LEDs in each, T "
                 "14.9.1's states are the AS's software)"),
    ]
