# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Round 4's brake lines, as fs_systems DATA (fs_systems.design() calls
`design`): two circuits (T 6.1.2), each from its master cylinder's top
outlet into the BSE manifold (fs_systems: a sensor on each circuit),
hard lines out of it along the footwell and the cockpit's side to a
bulkhead union on a welded tab at each corner, and a braided flex hose
from the union to the caliper. The front circuit tees in the manifold,
the rear one in a tee on the firewall's TS face.

The flex hoses move with the uprights: `hose_check` runs each over the
suspension's travel and the steering's lock (fs_hardpoints' kinematics,
the generator's), for its length (never taut) and its bend (an arc of its
length on the ends' distance; Goodridge's minimum radius).
Coordinates are the car's (x rearward, y left, z up; mm).
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_systems as FS               # noqa: E402

LINE = {"od": 4.76, "wall": 0.71, "kg_m": 0.089, "bend_r": 6.0}
#   3/16 in Cunifer (90/10 copper-nickel) brake line: flares cleanly, no
#   corrosion; 0.080 kg/m of tube and 0.009 of fluid (ESTIMATE)
HOSE = {"od": 7.2, "kg_m": 0.075, "bend_r_min": 51.0}
#   -3 PTFE stainless braided (Goodridge 600 series): OD 7.2, minimum bend
#   radius 2 in; 0.06 kg/m and fluid (ESTIMATE)
UNION = {"r": 4.5, "flange_r": 8.0, "flange_t": 3.0, "in": 12.0,
         "out": 15.0}          # -3AN bulkhead union through a 9 mm hole
MANIFOLD = (-505.0, -465.0, 125.0, 160.0)    # fs_systems.accelerator's
LINE_PART = "Brake line (Cunifer, 4.76 mm)"
HOSE_F = "Brake hose front (Goodridge -3)"
HOSE_R = "Brake hose rear (Goodridge -3)"
UNION_PART = "Brake union (-3AN bulkhead)"
TEE_PART = "Brake tee (-3AN)"
SLACK = 1.08                  # a hose's length over its longest span


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def calipers():
    """Each left caliper's inlet (car frame, static) and its outward
    normal: the inboard half's lower (leading) end face, mid-radius,
    pointing along the disc's circle (forward and down). Its inboard face
    is the upright's side (the lug it bolts to: no room for a fitting), its
    outer face 5.8 mm under the rim (T 2.6.4); the end face has ~9.5 mm to
    the upright and ~25 to the rim, and the upper end's way out met the
    upper ball joint's arm."""
    import fs_corner as C
    import fs_hardpoints as H
    out = {}
    for axle in ("front", "rear"):
        g = H.corner(axle, H.load()["solution"][axle])
        wc = np.asarray(g["WC"], float)
        a = np.asarray(g["axis"], float)              # outboard
        zc = sum(C.LAYOUT["disc"]) / 2.0
        hw = C.CALIPER["width_est"] / 2.0
        gap = C.DISC_T / 2.0 + 1.5
        u_mid = (zc - hw + zc - gap) / 2.0            # the inboard half
        r1, r2 = C.BRAKE["cal_r"]
        rm = (r1 + r2) / 2.0
        th = math.radians(C.CALIPER_ANGLE_DEG) - C.CALIPER["len_est"] / \
            rm / 2.0                                  # its lower end
        r = 96.0
        # the corner's frame in the car (corner_assembly's spin frame):
        # its x is the car's -x, its z the spin axis, y = z x x; the
        # caliper's sector angle from its x toward its y
        cx = np.array([-1.0, 0.0, 0.0])
        cy = np.cross(a, cx)
        p = wc + cx * math.cos(th) * r + cy * math.sin(th) * r + a * u_mid
        t = -(cx * (-math.sin(th)) + cy * math.cos(th))   # out of it
        out[axle] = {"inlet": p, "normal": t, "g": g}
    return out


def _mc_points(pd):
    import fs_controls as C
    x = pd["mc_front_x"] + C.MC["plug_mm"] + C.MC_OUTLET_BEHIND_FRONT
    z = pd["bar"][1] + C.MC["body_d_mm"] / 2.0
    return [(x, y, z) for y in pd["mc_ys"]]


def design(D, g, info, pd):
    """Every brake line part into the systems' Design D."""
    import fs_controls as C
    out = {}
    mx0, mx1, my0, my1 = MANIFOLD
    tz = pd["tray"]["z"][1]
    (x1, y1, z1), (x2, y2, z2) = _mc_points(pd)
    src_line = FS.bought("Cunifer (via Automec)", "3/16 in copper-nickel "
                         "brake pipe by the metre, flared -3AN ends", None,
                         None, "kg/m with fluid ESTIMATED", verified=False)
    routes = {
        # into the manifold's front face, one port a circuit
        "front circuit in": [(x1, y1, z1), (x1, y1, 158.0),
                             (x1, 133.0, 158.0), (x1, 133.0, tz + 14.0),
                             (mx0, 133.0, tz + 14.0)],
        "rear circuit in": [(x2, y2, z2), (x2, y2, 148.0),
                            (x2 + 8.0, y2, 148.0), (x2 + 8.0, 152.0, 148.0),
                            (x2 + 8.0, 152.0, tz + 24.0),
                            (mx0, 152.0, tz + 24.0)],
    }
    # the front circuit tees in the manifold: left out of its left face,
    # right out of its right face, under the pedals on the tray
    UF = front_unions(D, g)
    UR = rear_unions(D, g)
    yl = 150.0
    routes["front left"] = [(mx0 + 10.0, my1, tz + 8.0),
                            (mx0 + 10.0, my1 + 6.0, tz + 8.0),
                            (-140.0, my1 + 6.0, tz + 8.0)] + UF["L"]["line"]
    # (the right one forward under the first cylinder's nose, round the
    # accelerator's stop and its APPS bracket on the tray)
    routes["front right"] = [(mx0 + 5.0, my0, tz + 8.0),
                             (mx0 + 5.0, my0 - 8.0, tz + 8.0),
                             (-545.0, my0 - 8.0, tz + 8.0),
                             (-545.0, -yl, tz + 8.0),
                             (-140.0, -yl, tz + 8.0)] + UF["R"]["line"]
    # the rear circuit: up the footwell's left side, along the cockpit's
    # side under the phase cable, through the firewall to the tee
    tee = rear_tee(D, g)
    routes["rear trunk"] = [(mx1 - 10.0, my1, tz + 22.0),
                            (mx1 - 10.0, my1 + 6.0, tz + 22.0),
                            (-215.0, 166.0, tz + 22.0),
                            (-190.0, 175.0, 280.0), (150.0, 175.0, 285.0),
                            (230.0, 185.0, 287.0), (265.0, 232.0, 290.0),
                            (650.0, 233.0, 290.0), (740.0, 236.0, 285.0),
                            (760.0, 240.0, 240.0),
                            (1100.0, tee["in"][1] + 10.0, tee["in"][2]),
                            (tee["in"][0], tee["in"][1] + 10.0,
                             tee["in"][2]), tee["in"]]
    zt = tee["in"][2]
    routes["rear left"] = [tee["left"], (tee["left"][0] + 12.0,
                                         tee["left"][1], zt)] \
        + UR["L"]["line"]
    routes["rear right"] = [tee["right"], (tee["right"][0], -242.0, zt),
                            (tee["right"][0] + 30.0, -250.0, zt)] \
        + UR["R"]["line"]
    lengths = {}
    for nm, pts in routes.items():
        r = D.route(f"brake line {nm}", "pipe", pts, LINE["od"],
                    wall=LINE["wall"], part=LINE_PART, mirror=False,
                    source=src_line, material="copper", kg_m=LINE["kg_m"],
                    bend_r=LINE["bend_r"])
        lengths[nm] = r["length_mm"]
    out["lines_mm"] = lengths
    # what holds them: each line's flare nut in its port (a clamp), the
    # cylinders' outlets, the manifold's ports, the unions, the tee
    mc_ext = ["Cockpit (car)", C.MC_PART]
    D.joint("clamp", (LINE_PART, (x1, y1, z1), None, None, None),
            ({"ext": mc_ext}, (x1, y1, z1), "cylinder",
             C.MC["body_d_mm"] / 2.0, None),
            "the front circuit's line in its cylinder's top outlet")
    D.joint("clamp", (LINE_PART, (x2, y2, z2), None, None, None),
            ({"ext": ["Cockpit (car)", C.MC_PART + " 2"]}, (x2, y2, z2),
             "cylinder", C.MC["body_d_mm"] / 2.0, None),
            "the rear circuit's line in its cylinder's top outlet")
    D.joint("clamp", (LINE_PART, (mx0, 133.0, tz + 14.0), None, None,
                      None),
            ("BSE manifold block", (mx0, 133.0, tz + 14.0), "plane", None,
             (-1, 0, 0)), "the lines' flare nuts in the manifold's ports")
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        for U in (UF[tag], UR[tag]):
            D.joint("clamp", (LINE_PART, U["line"][-1], None, None, None),
                    (UNION_PART, U["line"][-1], "plane", None, None),
                    f"the line's flare nut on its union ({tag})")
    D.joint("clamp", (LINE_PART, tee["in"], None, None, None),
            (TEE_PART, tee["in"], "plane", None, None),
            "the rear trunk's flare nut in the tee")
    # the flex hoses, union to caliper (front left mirrored as the right)
    cal = calipers()
    out["hoses"] = {}
    for axle, U, part in (("front", UF, HOSE_F), ("rear", UR, HOSE_R)):
        c = cal[axle]
        ck = hose_check(axle, U["L"]["out"], U["L"]["dir"], c,
                        U["L"]["via"])
        pts = hose_points(U["L"]["out"], U["L"]["dir"], c["inlet"],
                          c["normal"], U["L"]["via"])
        D.route(f"brake hose {axle} L", "hose", pts, HOSE["od"],
                part=part, mirror=True, source=FS.bought(
                    "Goodridge", f"600 series -3 PTFE braided hose "
                    f"assembly, {ck['length_mm']:.0f} mm, -3AN female to "
                    "a 10 mm banjo", None, None, "kg/m ESTIMATED",
                    verified=False), material="rubber", kg_m=HOSE["kg_m"],
                bend_r=8.0)
        D.joint("clamp", (part, tuple(U["L"]["out"]), None, None, None),
                (UNION_PART, tuple(U["L"]["out"]), None, None, None),
                f"the {axle} hose on its union", mirror=True)
        D.joint("clamp", (part, tuple(c["inlet"]), None, None, None),
                ({"ext": [f"susp_{axle}", f"caliper_{axle[0].upper()}L"],
                  "ext_r": [f"susp_{axle}",
                            f"caliper_{axle[0].upper()}R"]},
                 tuple(c["inlet"]), "plane", None, tuple(c["normal"])),
                f"the {axle} hose's banjo bolted to its caliper",
                mirror=True)
        out["hoses"][axle] = ck
        # the bodywork opens round the front hose (the footwell's side)
        if axle == "front":
            D._brake_passes = ck["poses_pts"]
    return out


def _union(D, g, tag, mname, near, n, b_hint, hole_b=22.0):
    """A bulkhead union through a weld-on tab: returns the line's end (the
    union's inner face), the hose's end (its outer face) and its axis."""
    TB = "Brake union tabs (frame weld-on)"
    if TB not in D.parts:
        D.part(TB, "steel", FS.made("sheet", "3 mm steel, laser-cut, "
               "welded on"), sheet={"material": "steel", "gauge": "3mm"})
    if UNION_PART not in D.parts:
        D.part(UNION_PART, "steel", FS.bought(
            "Goodridge", "-3AN bulkhead union with its jam nut "
            "(3/8-24 UNF)", None, None, "envelope ESTIMATED",
            verified=False))
    t = FS.tab(D, g, TB, mname, near, n, [hole_b], size="M8",
               name=f"brake union tab {tag}", b_hint=b_hint)
    h = t["holes"][0]
    nn = np.asarray(n, float)
    a = h - nn * (t["t"] + UNION["in"])
    b = h + nn * UNION["out"]
    # the union: its body through the tab, the jam nut (a hex) on the
    # tab's face, the 37 deg cone and its thread at each end
    import fs_shapes as SH
    L = float(np.linalg.norm(b - a))
    r = UNION["r"]
    D.body(UNION_PART, SH.rev(f"union {tag}", a, nn,
                              [(1.0, 0.0), (r - 1.2, 0.0), (r, 2.0),
                               (r, L - 2.0), (r - 1.2, L), (1.0, L)],
                              look=SH.ANOD_BLUE))
    D.body(UNION_PART, {"k": "plate", "name": f"union nut {tag}",
                        "o": [float(v) for v in h], "u": [float(v) for v in
                                                          SH.any_perp(nn)],
                        "n": [float(v) for v in nn],
                        "poly": SH.hexagon(2 * UNION["flange_r"] * 0.87),
                        "t": UNION["flange_t"], "holes": [(0.0, 0.0, 2 * r)],
                        "loops": [], "look": SH.ANOD_BLUE})
    D.joint("clamp", (UNION_PART, tuple(h + SH.any_perp(nn) * 6.0),
                      "plane", None, tuple(-nn)),
            ("Brake union tabs (frame weld-on)", tuple(h + SH.any_perp(nn)
                                                       * 6.0), "plane",
             None, tuple(nn)), f"the union's jam nut on its tab ({tag})")
    return {"line_end": a, "out": b, "dir": nn, "hole": h}


def front_unions(D, g):
    """A union behind each footwell's first post, pointing rearward: the
    hose leaves it toward the caliper, out through the footwell's side."""
    out = {}
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        # low on the post: above, its diagonal to the second post comes
        # down across the hose's way out (z 242 at x -60, 189 at -38)
        u = _union(D, g, f"front {tag}", f"Footwell post 1 {tag}",
                   (-100.0, s * 220.0, 170.0), (1.0, 0, 0), (0, -s, 0))
        # out through the footwell's side under its diagonal, forward of
        # and under the upper wishbone's front leg, inboard of the motor's
        # end and round the upright's front inside the rim
        # (inside the rim: the channel 118 mm off the axis, 10 deg under
        # forward, between the upright (r 109) and the rim (past 127), by the
        # dev loop's radial scans)
        u["via"] = [(-50.0, s * 265.0, 185.0), (-80.0, s * 420.0, 220.0),
                    (-116.2, s * 521.6, 176.7), (-116.2, s * 551.6, 176.7),
                    (-116.2, s * 598.0, 176.7), (-116.0, s * 611.0, 192.0)]
        e = u["line_end"]
        u["line"] = [(-140.0, s * 165.0, 150.0),
                     (e[0] - 20.0, e[1], e[2]), tuple(e)]
        out[tag] = u
    return out


def rear_unions(D, g):
    out = {}
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        u = _union(D, g, f"rear {tag}", f"Rear bay post 1 {tag}",
                   (1334.0, s * 280.7, 240.0), (1.0, 0, 0), (0, -s, 0),
                   hole_b=20.0)
        e = u["line_end"]
        u["line"] = [(e[0] - 30.0, e[1], e[2]), tuple(e)]
        u["via"] = [(1372.0, s * 285.0, 250.0), (1420.0, s * 420.0, 205.0),
                    (1423.8, s * 501.6, 176.7), (1423.8, s * 531.6, 176.7),
                    (1423.8, s * 578.0, 176.7), (1424.0, s * 591.0, 192.0)]
        out[tag] = u
    return out


def rear_tee(D, g):
    """The rear circuit's tee on the firewall's TS face, an M5 through the
    firewall into it."""
    import fs_controls as C
    fw = C.firewall(g.lay)
    x0 = fw["x"] + C.FW_INSULATOR + C.FW_AL       # the TS face
    yc, zc = 250.0, 235.0             # over the TS bay's lid's edge
    D.part(TEE_PART, "aluminum_6061_t6", FS.bought(
        "Goodridge", "-3AN tee with a mounting hole", None, None,
        "envelope ESTIMATED 16 x 20 x 20", verified=False))
    # u = y, v = z: n = +x, from the firewall's face; the M5 tapped in
    D.body(TEE_PART, FS.plate("tee", (x0, yc - 10.0, zc - 10.0), (0, 1, 0),
                              (0, 0, 1), FS.rect(0, 20.0, 0, 20.0), 16.0,
                              [(10.0, 10.0, 5.0)]))
    D.bolt((fw["x"], yc, zc), (1, 0, 0), C.FW_INSULATOR + C.FW_AL,
           size="M5", nut=False, washer=True, length=10.0,
           why="the brake tee through the firewall")
    D.joint("clamp", (TEE_PART, (x0, yc, zc), "plane", None, (-1, 0, 0)),
            ({"ext": ["Cockpit (car)", "Firewall aluminium (TS side)"]},
             (x0, yc, zc), "plane", None, (1, 0, 0)),
            "the tee screwed to the firewall")
    D._fw_screw = (fw["x"], yc, zc)
    return {"in": (x0 + 8.0, yc + 10.0, zc), "left": (x0 + 16.0, yc, zc),
            "screw": (fw["x"], yc, zc),
            "right": (x0 + 8.0, yc - 10.0, zc)}


def hose_points(p0, d0, p1, d1, via):
    """A hose's centreline: straight out of each end 15 mm, through its
    waypoints (over the wishbone and the motor, outside the frame)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    a = p0 + np.asarray(d0, float) * 15.0
    b = p1 + np.asarray(d1, float) * 15.0
    return [tuple(p0), tuple(a)] + [tuple(map(float, v)) for v in via] + \
        [tuple(b), tuple(p1)]


def _len(pts):
    pts = np.asarray(pts, float)
    return float(np.sum(np.linalg.norm(pts[1:] - pts[:-1], axis=1)))


def _arc_radius(chord, length):
    """The radius of a circular arc of `length` on `chord`."""
    if chord >= length - 1e-6:
        return float("inf")
    lo, hi = length / (2 * math.pi) + 1e-9, 1e7
    for _ in range(200):
        mid = (lo + hi) / 2.0
        if 2 * mid * math.sin(length / (2 * mid)) > chord:
            hi = mid
        else:
            lo = mid
    return (lo + hi) / 2.0


def hose_check(axle, union_out, union_dir, cal, via):
    """The hose over the corner's travel (+-30 mm) and, at the front, the
    rack to either lock: the inlet moved with the upright (fs_hardpoints'
    solve_pose: rotation about the wheel centre and its travel), the span
    between the two 15 mm straight ends at each pose; the length is
    SLACK x the longest span (never taut) and the bend at the shortest is
    the arc of that length on it, against the hose's minimum radius."""
    import fs_hardpoints as H
    import json
    g = cal["g"]
    hp = json.load(open(os.path.join(HERE, "fs_hardpoints.json")))
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"] \
        if axle == "front" else 0.0
    racks = (-lock, 0.0, lock) if lock else (0.0,)
    a = np.asarray(union_out, float) + np.asarray(union_dir, float) * 15.0
    rows = []
    poses_pts = []
    for travel in (-H.DROOP_MM, 0.0, H.JOUNCE_MM):
        for rack in racks:
            x = H.solve_pose(g, travel, rack)
            R, f = H.pose_points(g, x)
            p = f(cal["inlet"])
            nrm = R @ cal["normal"]
            b = p + nrm * 15.0
            rows.append({"travel_mm": travel, "rack_mm": rack,
                         "span_mm": round(float(np.linalg.norm(b - a)), 1),
                         "inlet": [round(float(v), 1) for v in p],
                         "_b": b, "_p": p, "_n": nrm})
    span_max = max(r["span_mm"] for r in rows)
    span_min = min(r["span_mm"] for r in rows)
    # its length is its static path's (through the waypoints), at least
    # SLACK x the longest span
    length = max(_len(hose_points(union_out, union_dir, cal["inlet"],
                                  cal["normal"], via)),
                 SLACK * span_max + 30.0)
    length = math.ceil(length / 5.0) * 5.0
    free = length - 30.0
    r_min = _arc_radius(span_min, free)
    for r in rows:
        poses_pts.append([tuple(map(float, q)) for q in hose_points(
            union_out, union_dir, r["_p"], r["_n"], via)])
        for k in ("_b", "_p", "_n"):
            r.pop(k)
    return {"length_mm": length, "span_min_mm": span_min,
            "span_max_mm": span_max,
            "taut_margin": round(free / span_max, 3),
            "bend_r_at_shortest_mm": round(r_min, 1),
            "bend_r_min_mm": HOSE["bend_r_min"],
            "pass": r_min >= HOSE["bend_r_min"] and free >= span_max,
            "poses": rows, "poses_pts": poses_pts,
            "how": "the generator's kinematics (fs_hardpoints.solve_pose) "
            "move the caliper's inlet; the hose between its two 15 mm "
            "straight ends is an arc of its free length on their distance"}
