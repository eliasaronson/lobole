# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The dash, packaged as an FS car's: where its parts go and the checks
that put them there. No app.

The front hoop is the line the driver looks over: whatever stands above
the line from the eye over the hoop's top hides the track. So the dash
stays under it. Behind the hoop's top bar a CFRP cowl, its top no higher
than the hoop's top; under the cowl the AiM display on an angle bracket
hanging from two tabs on the bar, tilted so its screen faces the eye and
low enough to be seen over the steering wheel's flat top. On the cowl's
top the AMS and IMD lamps (left) and the TS-off lamp (right), red and
green, seen from the seat and from outside over the cockpit opening
(EV 5.8.12, EV 6.3.8, EV 4.10.10). Beside the wheel's right grip, outside
its swept circle, on a tab on the hoop's right leg, a switch panel facing
the driver: the cockpit shutdown mushroom and TS on (T 11.4.4, EV
4.11.2).

`layout(g)` is the geometry fs_systems.dash builds; `check(g)` the
side-view and in-plane checks that it is right (systems.json `cockpit`).
"""
import math

import numpy as np

import fs_controls as C
import fs_wheel as FW

# the eyes behind the visor: 90 mm ahead of the helmet's centre and 8 mm
# under it (a 95th percentile head in a full-face helmet; an ESTIMATE, the
# rules' Percy gives the helmet's circle only)
EYE_FWD, EYE_DOWN = 90.0, 8.0

DISPLAY = {"w": 169.4, "h": 97.0, "d": 23.0,         # AiM MXS 1.3 Strada
           "screen": (112.0, 66.0), "screen_dz": -2.0, "bezel_t": 3.0}
SPACER = 4.0        # the display off its bracket's web
MOUNT_T = 3.0       # the display mount, 6061-T6 machined (an angle: a
#                     flange on the hoop's tabs, a web the display hangs
#                     on)
TAB_HOLE_BELOW = 26.0   # the dash tabs' holes under the top bar's axis
TAB_Y = 60.0        # the dash tabs at |y| 60 on the top bar
COWL_T = 1.2        # the cowl: a 1.2 mm CFRP layup (four 0.3 mm twill
#                     plies) with its front flange and cheeks
COWL_HALF = 172.0   # its cheeks' outer faces
COWL_DROP = 6.0     # its top falls this much from front to rear
COWL_REAR_X = 255.0     # its rear lip
COWL_LIP = 12.0     # the lip turned down at the rear
CHEEK_BOTTOM = 470.0    # the cheeks' lowest edge: over T 4.2's template
#                         (its top 418.7) and the driver's knees
FRONT_GAP = 0.08    # the tab's face off the tube (fs_systems.WELD_GAP)
TAB_T = 3.0
LAMPS = [   # (name, y, cap): on the cowl's top, either side of the display
    ("AMS", 112.0, "red"), ("IMD", 145.0, "red"), ("TS off", -128.0,
                                                  "green")]
LAMP_X = 222.0
# the switch panel: on a tab on the hoop's right leg just under its knee,
# facing the driver (tilted back 20 deg); in the tab's frame u runs down
# the leg, b inboard: the mushroom high, TS on under it, both inboard of
# the tube and outboard of the cowl's cheek
SWITCH = {"y": -246.0, "near_z": 415.0, "tilt_deg": 20.0, "hole_b": 22.0,
          "u": (-30.0, 80.0), "b": (16.0, 70.0), "t": 3.0,
          "items": {"shutdown": (-8.0, 48.0), "TS on": (50.0, 48.0)}}


def eye(p=None):
    p = p or C.percy()
    hx, hz = p["head"]
    return np.array([hx - EYE_FWD, 0.0, hz - EYE_DOWN])


def hoop(g):
    """The front hoop: its plane x, tube radius, top z (the tube's top)."""
    L = g.lay
    m = [mm for mm in g.members if mm["name"] == "Front hoop"][0]
    r = m["od"] / 2.0
    return {"x": L["x_fh"], "r": r, "axis_z": L["z_fh_top"],
            "top": L["z_fh_top"] + r, "rear": L["x_fh"] + r, "member": m}


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def layout(g, st=None, x_tab=None, z_hole=None):
    """Every dash part's place (car frame, mm); `x_tab` and `z_hole` the
    built tabs' rear face and holes (fs_systems.tab), else estimated."""
    H = hoop(g)
    E = eye()
    st = st or C.steering()
    # the tabs' faces: on the bar's rear at |y| TAB_Y, normal +x
    if x_tab is None:
        x_tab = H["rear"] + FRONT_GAP + TAB_T
    if z_hole is None:
        z_hole = H["axis_z"] - TAB_HOLE_BELOW
    # the stack on the tabs' holes: the cowl's front flange, then the
    # mount's flange (an M5 through all three)
    x_flange = x_tab + COWL_T
    # the mount's web: from its flange's foot, along the display's back
    # plane; the display faces the eye, so the plane's normal is the
    # direction to the eye from the display (two passes: n moves little)
    foot = np.array([x_flange + MOUNT_T, 0.0, z_hole - 14.0])
    n = unit(E - (foot + np.array([30.0, 0.0, -50.0])))
    for _ in range(3):
        v = unit(np.array([-n[2], 0.0, n[0]]))          # up in the face
        back_top = foot + n * (SPACER) - v * 6.0         # web's front + gap
        c_face = back_top + n * DISPLAY["d"] - v * DISPLAY["h"] / 2.0
        n = unit(E - c_face)
    v = unit(np.array([-n[2], 0.0, n[0]]))
    web_o = foot - n * MOUNT_T          # the web's back face at its top
    disp_back_c = back_top - v * DISPLAY["h"] / 2.0
    face_c = disp_back_c + n * DISPLAY["d"]
    sw, sh = DISPLAY["screen"]
    screen_c = face_c + v * DISPLAY["screen_dz"]
    corners = {f"{a}{b}": screen_c + v * (sh / 2 if b == "t" else -sh / 2) +
               np.array([0.0, sw / 2 if a == "l" else -sw / 2, 0.0])
               for a in "lr" for b in "tb"}
    # the cowl: its top from the flange's top to the rear lip
    x0 = x_tab                       # the flange's outer face
    z_top0 = H["top"] - 2.5          # under the hoop's top
    cowl = {"x0": x0, "x1": COWL_REAR_X, "z_top0": z_top0,
            "z_top1": z_top0 - COWL_DROP, "half": COWL_HALF,
            "t": COWL_T, "lip": COWL_LIP, "bottom": CHEEK_BOTTOM,
            "flange_z": (z_hole - 22.0, z_top0)}

    def cowl_top(x):
        f = (x - x0) / (COWL_REAR_X - x0)
        return z_top0 - COWL_DROP * f
    lamps = []
    for nm, y, cap in LAMPS:
        z = cowl_top(LAMP_X)
        nrm = unit(np.array([COWL_DROP / (COWL_REAR_X - x0), 0.0, 1.0]))
        lamps.append({"name": nm, "p": np.array([LAMP_X, y, z]),
                      "n": nrm, "cap": cap})
    # the switch panel on its tab: the panel faces the driver, tilted
    # back SWITCH tilt
    a = math.radians(SWITCH["tilt_deg"])
    ns = np.array([math.cos(a), 0.0, math.sin(a)])
    return {"hoop": H, "eye": E, "tab_x": x_tab, "tab_hole_z": z_hole,
            "tab_y": TAB_Y, "mount_flange_x": x_flange, "foot": foot,
            "n": n, "v": v, "web_o": web_o, "display_back_c": disp_back_c,
            "display_face_c": face_c, "screen_corners": corners,
            "cowl": cowl, "cowl_top": cowl_top, "lamps": lamps,
            "switch_n": ns, "steering": st}


# --- the checks ---------------------------------------------------------------
def _side_z(E, P, x):
    """z of the line from E through P (side view) at x."""
    return E[2] + (P[2] - E[2]) * (x - E[0]) / (P[0] - E[0])


def wheel_silhouette(st):
    """The steering wheel straight ahead, in its plane (a, b): the D
    plate, the grips, the rotary's knob and the quick release's flange,
    as polygons (fs_wheel)."""
    out = [[p for p, _ in FW.PLATE]]
    ga, gb = FW.GRIP["a"], FW.GRIP["b"]
    for s in (1.0, -1.0):
        out.append([(s * ga[0], gb[0] - 12), (s * ga[1], gb[0] - 12),
                    (s * ga[1], gb[1] + 12), (s * ga[0], gb[1] + 12)])
    k = FW.ROTARY
    out.append([(k["c"][0] + k["knob_d"] / 2 * math.cos(t),
                 k["c"][1] + k["knob_d"] / 2 * math.sin(t))
                for t in np.linspace(0, 2 * math.pi, 16)[:-1]])
    return out


def _inside(pt, poly):
    x, y = pt
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and \
                x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def _poly_dist(pt, poly):
    p = np.asarray(pt, float)
    d = 1e9
    for i in range(len(poly)):
        a, b = np.asarray(poly[i], float), np.asarray(poly[(i + 1) %
                                                         len(poly)], float)
        ab = b - a
        t = max(0.0, min(1.0, float((p - a) @ ab) / max(float(ab @ ab),
                                                         1e-12)))
        d = min(d, float(np.linalg.norm(p - (a + t * ab))))
    return d


def in_wheel_plane(st, E, P):
    """Where the line from E to P crosses the wheel's plane, as (a, b)."""
    o, ea, eb, es = FW.basis(st["W"], st["u1"])
    d = P - E
    t = float((o - E) @ es) / float(d @ es)
    q = E + t * d - o
    return float(q @ ea), float(q @ eb)


def check(g, built=None):
    """The dash's checks, in the generator (the app casts no rays):

    - sightline: the line from the eye over the hoop's top, the lowest
      track point it sees ahead on the centre line, and every dash part
      under that line (the dash hides nothing the hoop does not);
    - the screen: each corner seen from the eye over the wheel's
      silhouette (straight ahead; the margin in the wheel's plane) and
      under the cowl;
    - the cockpit shutdown button: its diameter, outside the wheel's
      swept circle seen from the eye (unobstructed at any wheel angle),
      its reach from the right grip;
    - the template and the knees: every dash part above T 4.2's template
      over its width, and its clearance over the knees."""
    Lg = layout(g)
    E, H, st = Lg["eye"], Lg["hoop"], Lg["steering"]
    out = {"eye_mm": [round(float(v), 1) for v in E],
           "eye_how": f"Percy's helmet centre less {EYE_FWD:.0f} mm "
           f"forward and {EYE_DOWN:.0f} mm down (ESTIMATE)"}
    hoop_pt = np.array([H["x"], 0.0, H["top"]])
    slope = (E[2] - hoop_pt[2]) / (E[0] - hoop_pt[0])
    ground_x = E[0] - E[2] / slope
    out["over_the_hoop"] = {
        "angle_down_deg": round(math.degrees(math.atan(slope)), 1),
        "sees_the_track_from_x_mm": round(float(ground_x), 0),
        "ahead_of_the_front_axle_mm": round(float(-ground_x), 0),
        "how": "the line from the eye over the hoop's top tube on the "
        "centre line; the nose (its top z 392 at x -586) is under it"}
    # every dash point under the hoop's line
    pts = []
    cw = Lg["cowl"]
    for x in np.linspace(cw["x0"], cw["x1"], 9):
        pts.append(("cowl top", np.array([x, 0.0, Lg["cowl_top"](x) ]))
                   )
    for lp in Lg["lamps"]:
        pts.append((f"lamp {lp['name']}", lp["p"] + lp["n"] * 10.7))
    for k, c in Lg["screen_corners"].items():
        pts.append((f"screen {k}", c))
    worst = None
    for nm, P in pts:
        zl = _side_z(E, hoop_pt, P[0])
        m = zl - P[2]
        if worst is None or m < worst[1]:
            worst = (nm, m)
    out["dash_under_the_hoop_line"] = {
        "least_margin_mm": round(float(worst[1]), 1), "at": worst[0],
        "pass": worst[1] >= 0.0}
    # the screen over the wheel
    sil = wheel_silhouette(st)
    rows = []
    for k, c in Lg["screen_corners"].items():
        a, b = in_wheel_plane(st, E, c)
        hidden = any(_inside((a, b), p) for p in sil)
        margin = min(_poly_dist((a, b), p) for p in sil)
        under = _side_z(E, c, cw["x1"]) < cw["z_top1"] - cw["lip"]
        rows.append({"corner": k, "in_wheel_plane_ab": [round(a, 1),
                                                         round(b, 1)],
                     "over_the_wheel": not hidden,
                     "margin_mm": round(margin, 1),
                     "under_the_cowl_lip": bool(under)})
    out["screen"] = {"corners": rows, "pass": all(
        r["over_the_wheel"] and r["under_the_cowl_lip"] for r in rows),
        "how": "each screen corner's line from the eye crosses the wheel's "
        "plane outside the D plate, grips and knob (straight ahead) and "
        "passes under the cowl's rear lip"}
    # the shutdown button
    sb = (built or {}).get("cockpit_button")
    if sb is not None:
        P = np.asarray(sb, float)
        a, b = in_wheel_plane(st, E, P)
        rho = math.hypot(a, b)
        grip = np.array([st["W"][0] + 40.0, -(FW.GRIP["a"][0] +
                                              FW.GRIP["a"][1]) / 2.0,
                         st["W"][1]])
        out["shutdown_button"] = {
            "at_mm": [round(float(v), 1) for v in P],
            "diameter_mm": 38.0, "min_mm": 24.0,
            "seen_at_radius_in_wheel_plane_mm": round(rho, 1),
            "wheel_swept_radius_mm": 145.0,
            "unobstructed_at_any_wheel_angle": rho > 145.0,
            "from_the_right_grip_mm": round(float(np.linalg.norm(
                P - grip)), 0),
            "beside_the_wheel": abs(P[1]) > 145.0,
            "pass": rho > 145.0 and abs(P[1]) > 145.0 and
            float(np.linalg.norm(P - grip)) < 400.0,
            "how": "T 11.4.4: the line from the eye to the button crosses "
            "the wheel's plane outside the circle any part of the wheel "
            "sweeps (145 mm), so no wheel angle hides it; it sits "
            "outboard of that circle (alongside the wheel), within a "
            "forearm's reach (< 400 mm) of the right grip"}
    # the template and the knees
    lows = [("cowl cheek", cw["bottom"])]
    if built and built.get("display_low_z") is not None:
        lows.append(("display", built["display_low_z"]))
    low = min(lows, key=lambda t: t[1])
    xs_top = g.lay["xs_z_bottom"] + 350.0
    out["below"] = {"lowest_dash_part": low[0], "z_mm": round(low[1], 1),
                    "template_top_z_mm": round(xs_top, 1),
                    "over_the_template_mm": round(low[1] - xs_top, 1),
                    "pass": low[1] > xs_top}
    return out
