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

LINE_TYPE = "brake_tube_4_75_cunifer"
LINE = {"od": 4.75, "bend_r": 14.25, "stub": 1.5 * 4.75, "port_bore": 4.8,
        "max_unsupported_mm": 450.0}
#   3/16 in Cunifer (90/10 copper-nickel) brake line: flares cleanly, no
#   corrosion. Its section, mass and minimum bend (3 x its diameter, to the
#   centreline) are the app's route-type library's entry (LINE_TYPE); the
#   stub is the app's default (1.5 x the diameter); a clip at most 450 mm
#   from the next support (the usual 12-18 in of brake-pipe practice, an
#   ESTIMATE, not a rule)
HOSE_TYPE = "brake_hose_3_ptfe"      # the app's route-type library
HOSE = {"od": 7.2, "kg_m": 0.075, "bend_r_min": 50.8}
#   -3 PTFE stainless braided (Goodridge 600 series): OD 7.2, minimum bend
#   radius 2 in; 0.06 kg/m and fluid (ESTIMATE)
UNION = {"r": 4.5, "flange_r": 8.0, "flange_t": 3.0, "in": 12.0,
         "out": 15.0}          # -3AN bulkhead union through a 9 mm hole
MANIFOLD = (-505.0, -465.0, 125.0, 160.0)    # fs_systems.accelerator's
MC_PART = "Master cylinder"            # fs_controls.MC_PART
MC_FRAME = "brake outlet"              # its -3AN top outlet's frame
MANIFOLD_PART = "BSE manifold block"
CLIP_PART = "Brake line clips (P-clip 3/16 in)"
CLIP_TABS = "Brake line clip tabs (frame weld-on)"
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


def corners(a, za, vias, b, zb, R=None, stub=None):
    """A rigid route's corner points as the app bends them
    (docs/assemblies/routing.md#rigid-routes): each end a port at its
    frame's origin with its corner standing out along the frame's Z by the
    stub plus the bend's tangent length (so the straight out of the frame
    is the stub), the via points between. The generator's copy, for what
    reads a line's path before the app has built it (the firewall's
    holes, the clips' places); the app's route is the line."""
    R = LINE["bend_r"] if R is None else R
    stub = LINE["stub"] if stub is None else stub
    a, b = np.asarray(a, float), np.asarray(b, float)
    za, zb = unit(za), unit(zb)
    vias = [np.asarray(v, float) for v in vias]

    def tan_at(u, v):
        th = math.atan2(np.linalg.norm(np.cross(u, v)), float(u @ v))
        return R * math.tan(th / 2.0) if th < math.pi - 1e-3 else 0.0
    ta = tb = 0.0
    for _ in range(12):
        ca, cb = a + za * (stub + ta), b + zb * (stub + tb)
        nxt = vias[0] if vias else cb
        prv = vias[-1] if vias else ca
        na, nb = tan_at(za, nxt - ca), tan_at(cb - prv, -zb)
        if abs(na - ta) < 1e-9 and abs(nb - tb) < 1e-9:
            break
        ta, tb = na, nb
    return [a, a + za * (stub + ta)] + vias + [b + zb * (stub + tb), b]


def straight_point(pts, k, x=None, axis=0, frac=None):
    """The point of the straight pts[k] -> pts[k + 1] at coordinate `x`
    on `axis` (or at fraction `frac`), and its direction; refused when it
    lies on the bend at either end (a clip sits on a straight)."""
    p, q = np.asarray(pts[k], float), np.asarray(pts[k + 1], float)
    t = frac if frac is not None else (x - p[axis]) / (q[axis] - p[axis])
    L = float(np.linalg.norm(q - p))
    c = (q - p) / L
    R = LINE["bend_r"]

    def tl(i):
        if i <= 0 or i >= len(pts) - 1:
            return 0.0
        u = np.asarray(pts[i], float) - np.asarray(pts[i - 1], float)
        v = np.asarray(pts[i + 1], float) - np.asarray(pts[i], float)
        th = math.atan2(np.linalg.norm(np.cross(u, v)), float(u @ v))
        return R * math.tan(th / 2.0)
    s_ = t * L
    if not (tl(k) + 6.5 <= s_ <= L - tl(k + 1) - 6.5):
        raise SystemExit(f"a clip at {np.round(p + c * s_, 1)} is on a bend "
                         f"(straight {k}: {s_:.0f} of {L:.0f} mm, its "
                         f"bends take {tl(k):.0f} and {tl(k + 1):.0f})")
    return p + c * s_, c


def line_plan(pd, UF, UR, tee, g):
    """Each line's ends (part, frame name, origin, Z out of the port), its
    via points on the frame and its clips (a point on a straight and what
    it is fixed to). The bends are the tube's own minimum, 14.25 mm (3 x
    its diameter), so every straight between two bends is at least the
    two bends' tangent lengths and each port keeps its stub: the lines
    leave the manifold's side ports out to ~21 mm before they turn.
    Clips at most LINE['max_unsupported_mm'] apart along the line:
    P-clips on the pedal box's tray, on tabs welded to the frame's tubes
    along the footwell and the side impact structure, and on the
    firewall's TS face."""
    import fs_systems as SY
    mx0, mx1, my0, my1 = MANIFOLD
    tz = pd["tray"]["z"][1]
    (x1, y1, z1), (x2, y2, z2) = _mc_points(pd)
    MC1 = ({"ext": ["Cockpit (car)", MC_PART]}, MC_FRAME)
    MC2 = ({"ext": ["Cockpit (car)", MC_PART + " 2"]}, MC_FRAME)
    up = (0.0, 0.0, 1.0)
    off = LINE["stub"] + LINE["bend_r"]           # a right angle's corner
    zc = z1 + off                                  # out of the MC's top
    man = MANIFOLD_PART
    ports = {"front in": ((mx0, 133.0, tz + 14.0), (-1.0, 0, 0)),
             "rear in": ((mx0, 152.0, tz + 24.0), (-1.0, 0, 0)),
             "front left": ((mx0 + 10.0, my1, tz + 8.0), (0, 1.0, 0)),
             "front right": ((mx0 + 5.0, my0, tz + 8.0), (0, -1.0, 0)),
             "rear out": ((mx1 - 10.0, my1, tz + 22.0), (0, 1.0, 0))}

    def mp(k):
        return ((man, "line " + k), ports[k][0], ports[k][1])

    def un(U, tag):
        return ((UNION_PART, "line " + tag), tuple(U["line_end"]),
                tuple(-U["dir"]))

    def sis(nm, x, dy=-22.0, dz=0.0):
        """A point beside member nm's axis at x (inboard by dy)."""
        m = SY.member(g, nm)
        p = SY.y_on(m, x)
        return (float(p[0]), float(p[1]) + dy, float(p[2]) + dz)
    yl = my1 + off                                 # the tray runs, left
    plan = {
        # over the cylinders, ahead of the second one's outlet and down
        # into the manifold's front face
        "front circuit in": {
            "a": (MC1, (x1, y1, z1), up), "b": mp("front in"),
            "vias": [(x1 - 30.0, y1, zc), (x1 - 30.0, ports["front in"][0][1],
                                           zc)]},
        "rear circuit in": {
            "a": (MC2, (x2, y2, z2), up), "b": mp("rear in"),
            "vias": [(x2, ports["rear in"][0][1], zc)]},
        # out of the manifold's left face, along the tray, up to the
        # union behind the footwell's first post
        "front left": {
            "a": mp("front left"), "b": un(UF["L"], "front L"),
            "vias": [(-150.0, yl, tz + 8.0)],
            "clips": [(1, -430.0, 0, ("plate", "tray", -1.0))]},
        # out of its right face, forward round the accelerator's stop and
        # the APPS bracket, across under the first cylinder's nose, along
        # the tray's right side
        "front right": {
            "a": mp("front right"), "b": un(UF["R"], "front R"),
            "vias": [(-545.0, my0 - off, tz + 8.0), (-545.0, -150.0, tz + 8.0),
                     (-150.0, -150.0, tz + 8.0)],
            "clips": [(2, -40.0, 1, ("plate", "tray")),
                      (3, -400.0, 0, ("plate", "tray"))]},
        # the rear circuit, along the frame's tubes so that it is clipped
        # to them: up the footwell's first left diagonal, along the upper
        # side rails (the bulkhead's support, then the side impact
        # structure's upper tube) inboard of them and over the TS
        # conduit, down through the main hoop's plane under its cross
        # tube and through the firewall into the tee's top
        "rear trunk": {
            "a": mp("rear out"), "b": ((TEE_PART, "in"), tee["in"],
                                       (0, 0, 1.0)),
            "vias": [(-160.0, 190.0, 290.0),
                     sis("Bulkhead support upper L", -60.0, -24.0),
                     sis("Bulkhead support upper L", 140.0, -24.0),
                     sis("SIS upper L", 190.0, -24.0, -4.0),
                     sis("SIS upper L", 1040.0, -24.0, -4.0),
                     (1110.0, tee["in"][1] + 12.0, 352.0)],
            "clips": [(1, -330.0, 0, ("member", "Footwell diagonal 1 L",
                                      -1.0)),
                      (1, -200.0, 0, ("member", "Footwell diagonal 1 L",
                                      -1.0)),
                      (3, 40.0, 0, ("member", "Bulkhead support upper L")),
                      # (its ear up: below, the TS conduit runs under the
                      # rail from x 300 to 640; the others' ears down, the
                      # cockpit surround's flange above)
                      (5, 330.0, 0, ("member", "SIS upper L")),
                      (5, 690.0, 0, ("member", "SIS upper L", -1.0)),
                      (5, 990.0, 0, ("member", "SIS upper L", -1.0))]},
        "rear left": {
            "a": ((TEE_PART, "left"), tee["left"], (1.0, 0, 0)),
            "b": un(UR["L"], "rear L"), "vias": []},
        # across the firewall's TS face to the right union, clipped to it
        "rear right": {
            "a": ((TEE_PART, "right"), tee["right"], (0, -1.0, 0)),
            "b": un(UR["R"], "rear R"),
            # (down to z 272 off the tee: at its height the run met the
            # LV harness's run down the firewall)
            "vias": [(tee["right"][0], 150.0, 272.0),
                     (tee["right"][0], -230.0, 272.0)],
            "clips": [(2, 0.0, 1, ("plate", "firewall"))]},
    }
    for nm, ln in plan.items():
        (ra, pa, za), (rb, pb, zb) = ln["a"], ln["b"]
        ln["corners"] = corners(pa, za, ln["vias"], pb, zb)
        ln["clip_at"] = [straight_point(ln["corners"], k, x=x, axis=ax)
                         + (mount,) for k, x, ax, mount in
                         ln.get("clips", [])]
        # the supports (the ports and the clips) no further apart along
        # the line than it may run unsupported
        P_ = [np.asarray(q, float) for q in ln["corners"]]
        arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(
            np.diff(P_, axis=0), axis=1))])
        at = [0.0, float(arc[-1])]
        for P, c, _ in ln["clip_at"]:
            best = min((float(np.linalg.norm(p_ + np.clip((P - p_) @ (q_ - p_)
                                                          / ((q_ - p_) @ (q_ - p_)), 0, 1) * (q_ - p_) - P)),
                        float(arc[i] + np.linalg.norm(P - p_)))
                       for i, (p_, q_) in enumerate(zip(P_, P_[1:])))
            at.append(best[1])
        at.sort()
        ln["spans_mm"] = [round(b_ - a_, 0) for a_, b_ in zip(at, at[1:])]
        if max(ln["spans_mm"]) > LINE["max_unsupported_mm"]:
            raise SystemExit(f"brake line {nm}: unsupported spans "
                             f"{ln['spans_mm']} (at most "
                             f"{LINE['max_unsupported_mm']:.0f})")
    return plan


def design(D, g, info, pd):
    """Every brake line into the systems' Design D: the lines are the
    assembly's rigid routes (docs/assemblies/routing.md), built by the app
    from the ports' frames and their via points, clipped to the frame."""
    import fs_controls as C
    out = {}
    UF = front_unions(D, g)
    UR = rear_unions(D, g)
    tee = rear_tee(D, g)
    plan = line_plan(pd, UF, UR, tee, g)
    # each port's frame: where a line's flare nut seats, Z out of it
    seen = set()
    for nm, ln in plan.items():
        for (ref, fname), o, z in (ln["a"], ln["b"]):
            if isinstance(ref, dict) or (ref, fname) in seen:
                continue          # the cylinder's outlet: stage_controls'
            seen.add((ref, fname))
            D.frame(ref, fname, o, z, LINE["port_bore"])
    import fs_systems as SY
    src_clip = FS.bought(
        "Automec", "3/16 in brake pipe P-clip, rubber lined, M5 ear (the "
        "set on the car)", None, None, "4.5 g each ESTIMATED (a 12 mm "
        "band, 1.2 mm aluminium)", verified=False)
    lengths = {}
    clips = []
    for nm, ln in plan.items():
        nodes = [{"stop": ln["a"][0], "name": "from"}]
        stops = []
        for k, (P, c, mount) in enumerate(ln["clip_at"]):
            cname = f"clip {nm} {k + 1}"
            line_clip(D, g, P, c, mount, cname, src_clip, pd)
            D.frame(CLIP_PART, cname, P, c, LINE["od"] + 1.2)
            stops.append((P, cname))
            clips.append({"line": nm, "at": [round(float(v), 1) for v in P],
                          "on": mount[1]})
        # the clips in order along the line, among the via points
        seq = [(np.asarray(v, float), {"via": tuple(map(float, v))})
               for v in ln["vias"]]
        pts = ln["corners"]
        arc = [0.0]
        for p_, q_ in zip(pts, pts[1:]):
            arc.append(arc[-1] + float(np.linalg.norm(np.subtract(q_, p_))))

        def along(P):
            best = None
            for i, (p_, q_) in enumerate(zip(pts, pts[1:])):
                p_, q_ = np.asarray(p_, float), np.asarray(q_, float)
                t = float(np.clip((P - p_) @ (q_ - p_) / ((q_ - p_) @
                                                          (q_ - p_)), 0, 1))
                dd = float(np.linalg.norm(p_ + t * (q_ - p_) - P))
                if best is None or dd < best[0]:
                    best = (dd, arc[i] + t * (arc[i + 1] - arc[i]))
            return best[1]
        mids = [(along(P), {"stop": (CLIP_PART, cn), "name": cn})
                for P, cn in stops] + [(along(v), n_) for v, n_ in seq]
        mids.sort(key=lambda m: m[0])
        nodes += [n_ for _, n_ in mids] + [{"stop": ln["b"][0],
                                             "name": "to"}]
        D.app_route(f"Brake line {nm}", "rigid", LINE_TYPE, nodes,
                    ln["corners"], LINE["od"],
                    max_unsupported_mm=LINE["max_unsupported_mm"],
                    source=FS.bought("Automec", "3/16 in (4.75 mm) 90/10 "
                                     "copper-nickel brake pipe by the metre, "
                                     "flared -3AN ends, bent to the route's "
                                     "bend table", None, None, verified=False))
        lengths[nm] = round(SY.route_length(ln["corners"]), 1)
    out["lines_polyline_mm"] = lengths
    out["clips"] = clips
    # (the lines' ends are the routes' stops; the flare nuts' clamps the
    # bodies once carried are what the route's ports say)
    # the flex hoses, union to caliper (front left mirrored as the right)
    cal = calipers()
    out["hoses"] = {}
    for axle, U, part in (("front", UF, HOSE_F), ("rear", UR, HOSE_R)):
        c = cal[axle]
        ck = hose_check(axle, U["L"]["out"], U["L"]["dir"], c,
                        U["L"]["via"])
        pts = hose_points(U["L"]["out"], U["L"]["dir"], c["inlet"],
                          c["normal"], U["L"]["via"])
        # the hose is the car's route (docs/assemblies/routing.md): from
        # the union's frame over the wishbone and through the rim's
        # channel (its points there on the caliper: they move with the
        # upright) to the banjo's frame on the caliper, cut to the length
        # hose_check sizes it to over the travel and the lock
        cal_ext = {"ext": [f"susp_{axle}", f"caliper_{axle[0].upper()}L"],
                   "ext_r": [f"susp_{axle}", f"caliper_{axle[0].upper()}R"]}
        for tag in ("L", "R"):
            D.frame(UNION_PART, f"hose {axle} {tag}", U[tag]["out"],
                    U[tag]["dir"], HOSE["od"] + 0.4)
        D.ext_frame(cal_ext["ext"], cal_ext["ext_r"], "brake inlet",
                    c["inlet"], c["normal"], HOSE["od"] + 0.4)
        v = U["L"]["via"]
        nodes = [{"stop": (UNION_PART, f"hose {axle} L"),
                  "r": (UNION_PART, f"hose {axle} R"), "name": "union"},
                 {"via": v[0]}] + [{"via": q, "on": cal_ext}
                                   for q in v[1:]] + [
                 {"stop": (cal_ext, "brake inlet"), "name": "banjo"}]
        D.app_route(f"Brake hose {axle}", "hose", HOSE_TYPE, nodes, pts,
                    HOSE["od"], mirror=True, source=FS.bought(
                        "Goodridge", f"600 series -3 PTFE braided hose "
                        f"assembly, {ck['length_mm']:.0f} mm, -3AN female "
                        "to a 10 mm banjo", None, None, verified=False),
                    # its static run taut: a fixed length's extra goes where
                    # the run bends least, which in the rim's channel is into
                    # the rim; the cut length is hose_check's, over travel
                    # and lock, until the app checks a route over a motion
                    # (docs/plans/routing.md R4)
                    slack_pct=0.0)
        out["hoses"][axle] = ck
        # the bodywork opens round the front hose (the footwell's side)
        if axle == "front":
            D._brake_passes = ck["poses_pts"]
    return out


SPACER_PART = "Spacer 10 (brake line clips)"
CLIP_G = 4.5


def line_clip(D, g, P, c, mount, name, src, pd):
    """A P-clip round a brake line at P (along c): on a weld-on tab on a
    frame tube (mount ('member', name)), or screwed through the pedal
    box's tray or the firewall (mount ('plate', 'tray' | 'firewall'))."""
    import fs_systems as SY
    import fs_controls as C
    kind, what = mount[:2]
    side = mount[2] if len(mount) > 2 else 1.0
    P, c = np.asarray(P, float), unit(c)
    if kind == "member":
        m = SY.member(g, what)
        Q, ax = SY.closest_on(m, P)
        n = SY.perp(P - Q, ax)
        SY.clip(D, g, what, P, LINE["od"], n, c, side=side,
                name=f"{name} tab",
                part_tab=CLIP_TABS, clip_part=CLIP_PART, clip_source=src,
                per_unit_g=CLIP_G, spacer_part=SPACER_PART)
        return
    if what == "tray":
        tz = pd["tray"]["z"]
        wall_pt, n = (P[0], P[1], tz[1]), np.array([0.0, 0.0, 1.0])
        thick = tz[1] - tz[0]
        ext = {"ext": ["Cockpit (car)", "Pedal box"]}
        why = f"{name}: the P-clip to the pedal box's tray"
    else:
        fw = C.firewall(g.lay)
        x0 = fw["x"] + C.FW_INSULATOR + C.FW_AL
        wall_pt, n = (x0, P[1], P[2]), np.array([1.0, 0.0, 0.0])
        thick = C.FW_INSULATOR + C.FW_AL
        ext = {"ext": ["Cockpit (car)", "Firewall aluminium (TS side)"]}
        why = f"{name}: the P-clip through the firewall"
    r = SY.plate_clip(D, P, LINE["od"], c, wall_pt, n, ext, name, CLIP_PART,
                      src, CLIP_G, SPACER_PART, side=side)
    D.bolt(r["head"], -n, r["grip"] + thick, why=why)
    if what == "firewall":
        D._fw_clips = getattr(D, "_fw_clips", []) + [tuple(r["hole"])]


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
    """A union through a tab on each footwell's first post, pointing
    outboard: the line arrives from inside the footwell, the hose leaves
    straight out of the frame's side toward its wheel (pointing rearward,
    as it once did, the hose turned 90 degrees in 20 mm off it)."""
    out = {}
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        # (its hole behind the post: ahead, the upper wishbone's front
        # pick-up tab is there)
        u = _union(D, g, f"front {tag}", f"Footwell post 1 {tag}",
                   (-100.0, s * 220.0, 170.0), (0, s, 0), (1.0, 0, 0))
        # over the upper wishbone's front leg, then inside the rim (the
        # channel 118 mm off the axis, 10 deg under forward, between the
        # upright (r 109) and the rim (past 127): its two points ride on
        # the caliper) to the banjo
        u["via"] = [(-100.0, s * 420.0, 215.0),
                    (-116.2, s * 521.6, 176.7), (-116.2, s * 551.6, 176.7),
                    (-116.2, s * 598.0, 176.7), (-116.0, s * 611.0, 192.0)]
        out[tag] = u
    return out


def rear_unions(D, g):
    out = {}
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        u = _union(D, g, f"rear {tag}", f"Rear bay post 1 {tag}",
                   (1334.0, s * 280.7, 240.0), (0, s, 0), (-1.0, 0, 0),
                   hole_b=20.0)
        u["via"] = [(1420.0, s * 420.0, 205.0),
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
    # over the TS bay's lid, high enough that the rear trunk comes through
    # the main hoop's plane (over its low V, under its cross tube) and the
    # firewall at a shallow angle and turns down into the tee's top
    yc, zc = 250.0, 300.0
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
    # (its inlet on top: the trunk comes down into it from over the
    # firewall's hole, where a side inlet's stub and bend put the line
    # against the main hoop's leg)
    return {"in": (x0 + 8.0, yc, zc + 10.0), "left": (x0 + 16.0, yc, zc),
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
    # (the static path's polyline is shorter than the smooth run the app
    # builds through the same points: 5 % over it, so the route reaches)
    length = max(1.05 * _len(hose_points(union_out, union_dir, cal["inlet"],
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
