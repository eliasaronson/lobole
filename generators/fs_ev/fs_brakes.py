# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Round 4's brake lines, as fs_systems DATA (fs_systems.design() calls
`design`): two circuits (T 6.1.2), each from its master cylinder's top
outlet into the BSE manifold (fs_systems: a sensor on each circuit),
hard lines out of it along the footwell and the cockpit's side to a
bulkhead union on a welded tab at each corner, a braided flex hose from
that union to a second bulkhead union in an ear of the motor's end cap,
and a short hard line on the corner from there into the caliper. The
front circuit tees in the manifold, the rear one in a tee on the
firewall's TS face.

Why the hard line on the corner: the caliper sits deep inside the bought
rim (fs_corner.brake_layout), its inlet ~25 mm under the rim's barrel,
where a -3 hose cannot turn on its 2 in minimum radius (the route's bend
was 11 mm). The line, bent on its own 3 x OD, runs from the inlet through
the channel between the upright and the rim and inboard along the sleeve
to the ear (corner_mounting.EAR_*), and the hose starts there, outside
the wheel, on a 45 deg hose end -- the hard-line-to-a-bulkhead-on-the-
upright that FS cars with the caliper buried in a 10 in rim use.

The flex hoses move with the uprights: stage_systems checks each over the
suspension's travel and the steering's lock with the app's own hose solve
(the end on the cap moved by fs_hardpoints.solve_pose, the cut length
fixed), for its bend (Goodridge's minimum radius) and its reach.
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
HOSE_LEN = {"front": 396.5, "rear": 248.0}   # front: 485 until the
#   union moved onto the footwell's first diagonal behind the pedal tray
#   (the raised bulkhead): 388 mm at most to reach there, its tightest
#   bend over the travel and the lock 56.5 mm (at x -250 the reach varied
#   too much over the poses: 305 did not reach, 316 bent to 48.5); rear:
#   320 lay on the
#   undertray at static (the route clearance round); 305 still reaches over
#   the travel with 4 % to spare (292.7 mm at most)
#   each flex hose's cut length (fixed: a made-up hose assembly), chosen
#   with stage_systems' check over the travel and the lock (the app's hose
#   solve at each pose): long enough to reach at every pose, short enough
#   to keep its 2 in radius where the ends come closest
HOSE_END = {"nut_l": 16.0, "nut_af": 11.0, "bend_r": 9.0, "tail": 16.0,
            "socket_r": 5.5, "stub": 4.0}
#   Goodridge 600 series -3 45 deg female swivel hose end on the
#   bulkhead's male cone: the nut, the bent stem, the crimped socket
#   (the hose's own straight starts where the socket ends); sizes from
#   photographs, ESTIMATED
HOSE_END_TURN = {"front": (-1.0, 0.0, 0.0), "rear": (-0.3, 0.0, -0.5)}
#   which way (square to the spin axis) each 45 deg end turns the hose:
#   toward its frame union (forward at the front, forward and down at
#   the rear)
UNION_FRONT_X = -330.0   # the front unions on the footwell's first
#                          diagonal (front_unions)
UNION = {"r": 4.5, "flange_r": 8.0, "flange_t": 3.0, "in": 12.0,
         "out": 15.0}          # -3AN bulkhead union through a 9 mm hole
import fs_spec as S                   # noqa: E402
# x from the pedal face, which the pedal box is laid out from (it moved
# 4.7 mm back when the footwell's floor rose: fs_spec.PEDAL_FACE_X)
_PX = S.PEDAL_FACE_X
MANIFOLD = (_PX - 110.7, _PX - 70.7, 115.0, 150.0)  # fs_systems.accelerator's
MC_PART = "Master cylinder"            # fs_controls.MC_PART
MC_FRAME = "brake outlet"              # its -3AN top outlet's frame
MANIFOLD_PART = "BSE manifold block"
FR_X = _PX - 122.7   # the front right line's run across the tray: behind the
#                  braces' feet (x <= -525.6) and ahead of the accelerator
#                  stop's foot (x >= -512.3), under the braces' tubes
HOSE_F = "Brake hose front (Goodridge -3)"
HOSE_R = "Brake hose rear (Goodridge -3)"
UNION_PART = "Brake union (-3AN bulkhead)"
UP_UNION_PART = "Brake union (-3AN bulkhead, end cap)"
HOSE_END_PART = "Brake hose end (-3AN 45 deg)"


def up_union_part(axle):
    """The end cap's union and the hose end on it: one part per axle's
    motors (fs_systems.motor_part), each moving with its corner."""
    return f"{UP_UNION_PART}, {axle}"


def hose_end_part(axle):
    return f"{HOSE_END_PART}, {axle}"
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
        th = math.radians(C.caliper_angle(axle)) - C.caliper(axle)["len_est"] / \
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


def line_plan(pd, UF, UR, tee, g):
    """Each line's ends (part, frame name, origin, Z out of the port) and
    its via points on the frame. The bends are the tube's own minimum,
    14.25 mm (3 x its diameter), so every straight between two bends is
    at least the two bends' tangent lengths and each port keeps its stub:
    the lines leave the manifold's side ports out to ~21 mm before they
    turn. Its clips, at most LINE['max_unsupported_mm'] apart along it,
    are the app's on the built car (fs_clips): on the pedal box's tray,
    on stand-offs welded to the frame's tubes along the footwell and the
    side impact structure, and on the firewall's TS face."""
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
             "rear in": ((mx0, 142.0, tz + 24.0), (-1.0, 0, 0)),
             # (high on the left face: the line turns straight up out of
             # it, inside the footwell's first diagonal, and over it to
             # the union; the block 10 mm further inboard for that)
             "front left": ((mx0 + 10.0, my1, tz + 22.0), (0, 1.0, 0)),
             # (low on the right face, out under the braced pedal box's
             # left brace: FR_X)
             "front right": ((mx0 + 3.0, my0, tz + 7.5), (0, -1.0, 0)),
             # (out of the rear face, inside: out of the left face the
             # trunk climbed across the front left line's union)
             "rear out": ((mx1, my0 + 25.0, tz + 22.0), (1.0, 0, 0))}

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
        # out of the manifold's left face, up over the tray's edge and back
        # to the union on the footwell's first diagonal
        "front left": {
            "a": mp("front left"), "b": un(UF["L"], "front L"),
            "vias": [(mx0 + 10.0, my1 + off, tz + 75.0)]},
        # out of its right face and straight across the tray under the
        # cylinders and both braces (8 mm over the tray, 4 under each
        # brace), ahead of the accelerator's stop, to the right union: the
        # tray's front edge is the braces' feet and front bolts
        # (fs_controls.PEDAL_BOX_BRACED), where it ran before
        "front right": {
            "a": mp("front right"), "b": un(UF["R"], "front R"),
            # (7.5 mm over the tray: at 8 it touched the braced box's
            # right brace where it crosses under it)
            "vias": [(FR_X, my0 - off - 25.0, tz + 7.5),
                     (FR_X, -150.0, tz + 7.5)]},
        # the rear circuit, along the frame's tubes so that it is clipped
        # to them: up the footwell's first left post, along the upper
        # side rails (the bulkhead's support, then the side impact
        # structure's upper tube) inboard of them and over the TS
        # conduit, down into the main hoop's plane between its low V and
        # its cross tube and straight back onto the bulkhead tee's leg
        # ahead of the firewall (rear_tee)
        "rear trunk": {
            "a": mp("rear out"), "b": ((TEE_PART, "in"), tee["in"],
                                       tee["in_dir"]),
            # (back over the tray to the footwell's first post, up beside
            # it to the bulkhead's support: since the bulkhead rose, the
            # first diagonal it ran up came down across it)
            # (over the footwell's side shield: 16 mm up off the support's
            # axis, beside it, so the clips' spacers pass over the shield's
            # top; fs_systems.LEG_SHIELD)
            "vias": [(-130.0, 194.0, 150.0),
                     (-125.0, 197.0, 350.0),
                     sis("Bulkhead support upper L", -60.0, -24.0, 16.0),
                     sis("Bulkhead support upper L", 140.0, -24.0, 16.0),
                     sis("SIS upper L", 190.0, -24.0, -4.0),
                     sis("SIS upper L", 1040.0, -24.0, -4.0),
                     (1100.0, tee["in"][1], tee["in"][2])]},
        # back out of the tee, round and down the gap between the
        # firewall and the HV DC cables to the union under them
        "rear left": {
            "a": ((TEE_PART, "left"), tee["left"], (1.0, 0, 0)),
            "b": un(UR["L"], "rear L"),
            "vias": [(1215.0, 262.0, 265.0), (1186.0, 265.0, 225.0),
                     (1195.0, 268.0, 160.0)]},
        # across the firewall's TS face to the right union, clipped to it
        "rear right": {
            "a": ((TEE_PART, "right"), tee["right"], (0, -1.0, 0)),
            "b": un(UR["R"], "rear R"),
            # (down to z 272 off the tee: at its height the run met the
            # LV harness's run down the firewall)
            "vias": [(tee["right"][0], 150.0, 272.0),
                     (tee["right"][0], -230.0, 272.0)]},
    }
    for nm, ln in plan.items():
        (ra, pa, za), (rb, pb, zb) = ln["a"], ln["b"]
        ln["corners"] = corners(pa, za, ln["vias"], pb, zb)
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
    lengths = {}
    for nm, ln in plan.items():
        # its clips are the app's, on the built car (fs_clips.place_routes)
        nodes = [{"stop": ln["a"][0], "name": "from"}] + \
            [{"via": tuple(map(float, v))} for v in ln["vias"]] + \
            [{"stop": ln["b"][0], "name": "to"}]
        D.app_route(f"Brake line {nm}", "rigid", LINE_TYPE, nodes,
                    ln["corners"], LINE["od"],
                    max_unsupported_mm=LINE["max_unsupported_mm"],
                    source=FS.bought("Automec", "3/16 in (4.75 mm) 90/10 "
                                     "copper-nickel brake pipe by the metre, "
                                     "flared -3AN ends, bent to the route's "
                                     "bend table", None, None, verified=False))
        lengths[nm] = round(SY.route_length(ln["corners"]), 1)
    out["lines_polyline_mm"] = lengths
    # (the lines' ends are the routes' stops; the flare nuts' clamps the
    # bodies once carried are what the route's ports say)
    # on each corner: the union in the end cap's ear, the hard line from
    # the caliper to it, the flex hose from the frame's union to it (front
    # left mirrored as the right)
    cal = calipers()
    out["hoses"] = {}
    out["upright_lines"] = {}
    passes = []
    for axle, U in (("front", UF), ("rear", UR)):
        c = cal[axle]
        bk = upright_bulkhead(D, axle)
        vias, geo = upright_line_vias(axle, bk, c)
        cal_ext = {"ext": [f"susp_{axle}", f"caliper_{axle[0].upper()}L"],
                   "ext_r": [f"susp_{axle}", f"caliper_{axle[0].upper()}R"]}
        D.ext_frame(cal_ext["ext"], cal_ext["ext_r"], "brake inlet",
                    c["inlet"], c["normal"], LINE["port_bore"])
        D.frame(up_union_part(axle), f"line {axle}", bk["line_end"],
                bk["line_dir"], LINE["port_bore"])
        pts = corners(c["inlet"], c["normal"], vias, bk["line_end"],
                      bk["line_dir"])
        # the line rides on the corner: its corners are points of the
        # caliper (they move with it), its ends the caliper's port and the
        # union's cone
        nodes = [{"stop": (cal_ext, "brake inlet"), "name": "caliper"}] + \
            [{"via": tuple(map(float, v)), "on": cal_ext} for v in vias] + \
            [{"stop": (up_union_part(axle), f"line {axle}"),
              "name": "union"}]
        D.app_route(f"Brake line {axle} upright", "rigid", LINE_TYPE, nodes,
                    pts, LINE["od"], mirror=True,
                    max_unsupported_mm=LINE["max_unsupported_mm"],
                    source=FS.bought("Automec", "3/16 in (4.75 mm) 90/10 "
                                     "copper-nickel brake pipe, flared both "
                                     "ends, bent to the route's bend table",
                                     None, None, verified=False))
        out["upright_lines"][axle] = geo | {
            "polyline_mm": round(_len(pts), 1)}
        # the flex hose: the frame union's outer cone to the 45 deg end's
        # socket, cut to HOSE_LEN (fixed: it is a made-up assembly)
        for tag in ("L", "R"):
            D.frame(UNION_PART, f"hose {axle} {tag}", U[tag]["out"],
                    U[tag]["dir"], HOSE["od"] + 0.4)
        D.frame(hose_end_part(axle), f"hose {axle}", bk["hose_end"],
                bk["hose_dir"], HOSE["od"] + 0.4, stub_mm=HOSE_END["stub"])
        L = HOSE_LEN[axle]
        nodes = [{"stop": (UNION_PART, f"hose {axle} L"),
                  "r": (UNION_PART, f"hose {axle} R"), "name": "union"},
                 {"stop": (hose_end_part(axle), f"hose {axle}"),
                  "name": "hose end"}]
        hp = [tuple(U["L"]["out"]), tuple(bk["hose_end"])]
        D.app_route(f"Brake hose {axle}", "hose", HOSE_TYPE, nodes, hp,
                    HOSE["od"], mirror=True, source=FS.bought(
                        "Goodridge", f"600 series -3 PTFE braided hose "
                        f"assembly, {L:.0f} mm, -3AN female straight to "
                        "-3AN female 45 deg", None, None, verified=False),
                    fixed_length_mm=L)
        poses = hose_poses(axle, U["L"]["out"], U["L"]["dir"],
                           bk["hose_end"], bk["hose_dir"], L)
        out["hoses"][axle] = {
            "length_mm": L, "union": [round(float(v), 1)
                                      for v in U["L"]["out"]],
            "union_dir": [round(float(v), 3) for v in U["L"]["dir"]],
            "end": [round(float(v), 1) for v in bk["hose_end"]],
            "end_dir": [round(float(v), 3) for v in bk["hose_dir"]],
            "axle": axle}
        if axle == "front":
            # the bodywork opens round the front hose (the footwell's side)
            # and the union it leaves from (the union through the panel)
            passes = [[tuple(float(v) for v in U["L"]["line_end"])]
                      + [tuple(float(v) for v in q) for q in p_]
                      for p_ in poses]
            D._brake_tab_passes = [[tuple(float(v) for v in q)
                                    for q in U["L"]["tab"]]]
    D._brake_passes = passes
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
    # the tab's extent from the tube's line past the hole (the bodywork
    # opens round it where the panel stands closer than the tab: the
    # front unions')
    tab_ext = [np.asarray(t["o"], float),
               np.asarray(t["o"], float) + np.asarray(t["b"], float)
               * (hole_b + 8.0)]
    return {"line_end": a, "out": b, "dir": nn, "hole": h, "tab": tab_ext}


def front_unions(D, g):
    """A union through a tab on each footwell's first diagonal, behind
    the pedal tray, pointing out of the frame toward the
    hose's other end on the motor's end cap. Placed where the hose's
    length changes least over the travel and the steering's lock: on the
    footwell's first post (as it was) the end cap's swing to either lock
    made the hose 170 to 330 mm taut, so no one cut length kept its 2 in
    radius at every pose; from here it is 380 to 440 (stage_systems'
    check over the motion)."""
    out = {}
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        # (the tab's hole on the tube's lower, inboard side: the union and
        # its tab inside the footwell's side panel, only the hose through
        # it; on the upper side they stood through the panel)
        # (since the bulkhead rose the footwell's first diagonal runs down
        # from its top corner to the rail's kink: the union on it behind
        # the pedal tray, x UNION_FRONT_X; at x -428, where it was, the
        # tray stands over the rail now, and the lines came down through
        # it)
        # (out and down through the footwell's side panel, which is opened
        # round the union, its tab and the hose: write_bodywork_snapshot;
        # pointed out and back, along the chord to the end cap, the hose
        # had no room to bow and folded; out at 32 deg below level, it bent
        # on 50.2 mm at full bump on the far lock against its 50.8: out at
        # 53 deg down and a little aft it keeps 54.1 there, reaching with
        # 2.7 % to spare: stage_systems.routes_over_motion)
        dname = FS.member(g, f"Footwell diagonal @{UNION_FRONT_X:g} "
                          f"{tag}")["name"]
        m = FS.member(g, dname)
        near = tuple(float(v) for v in FS.y_on(m, UNION_FRONT_X))
        n = tuple(FS.unit((0.1, s * 0.6, -0.8)))
        out[tag] = _union(D, g, f"front {tag}", dname,
                          near, n, (0, 0, -1.0))
    return out


def rear_unions(D, g):
    """The rear unions on the rear bay's first post, low, pointing out
    and back toward the end cap. (They were on the bay's first diagonal;
    on the frame the dynamics round settled, that diagonal leaves the
    main hoop's foot, so low down it stands ahead of the firewall and the
    hard lines to it crossed the firewall's panel.)"""
    out = {}
    for s, tag in ((1.0, "L"), (-1.0, "R")):
        m = FS.member(g, f"Rear bay post @1213 {tag}")
        near = (m["points"][0][0], s * abs(m["points"][0][1]), 150.0)
        # (the tab on the post's rear, the hole aft of it, the union
        # pointing out and back: its line side inside the panel, behind
        # the firewall)
        n = (0.6, s * 0.8, 0.0)
        out[tag] = _union(D, g, f"rear {tag}", m["name"], near, n,
                          (1.0, 0, 0), hole_b=22.0)
    return out


def upright_bulkhead(D, axle):
    """The -3AN bulkhead union in the end cap's ear (left corner; the
    right mirrored), its jam nut on the ear's inboard face, and the hose's
    45 deg end on its inboard cone. Returns the line's end (the union's
    outboard cone, Z outboard), the hose's end (the hose end's socket, Z
    along the hose) and the corner's frame."""
    import corner_mounting as CM
    import fs_shapes as SH
    g, wc, lx, ly, lz = FS.corner_frame(axle)
    ex, ey = CM.ear_pt()
    c = wc + lx * ex + ly * ey
    u_in = CM.SLEEVE_END - CM.EAR_T          # the ear's inboard face
    u_out = CM.SLEEVE_END                     # its outboard face
    a = c + lz * (u_out + UNION["in"])        # the line's cone
    m = c + lz * (u_in - UNION["flange_t"] - UNION["out"])  # the hose's
    UPU, HEP = up_union_part(axle), hose_end_part(axle)
    D.part(UPU, "steel", FS.bought(
        "Goodridge", "-3AN bulkhead union with its jam nut "
        "(3/8-24 UNF), through the end cap's ear", None, None,
        "envelope ESTIMATED", verified=False), mirror=True, on_motor=axle)
    D.part(HEP, "steel", FS.bought(
        "Goodridge", "600 series -3 45 deg female swivel hose end "
        "(on the hose assembly)", None, None, "envelope ESTIMATED",
        verified=False), mirror=True, on_motor=axle)
    r = UNION["r"]
    L = float(np.linalg.norm(a - m))
    D.body(UPU, SH.rev(f"union {axle}", m, lz,
                                 [(1.0, 0.0), (r - 1.2, 0.0), (r, 2.0),
                                  (r, L - 2.0), (r - 1.2, L), (1.0, L)],
                                 look=SH.ANOD_BLUE))
    # its body's hex on the ear's outboard face, the jam nut on the inboard
    for nm, u0 in (("hex", u_out), ("jam nut", u_in - UNION["flange_t"])):
        o = c + lz * u0
        D.body(UPU, {
            "k": "plate", "name": f"union {nm} {axle}",
            "o": [float(v) for v in o], "u": [float(v) for v in lx],
            "n": [float(v) for v in lz], "poly": SH.hexagon(
                2 * UNION["flange_r"] * 0.87), "t": UNION["flange_t"],
            "holes": [(0.0, 0.0, 2 * r)], "loops": [], "look": SH.ANOD_BLUE})
    cap = {"ext": [f"susp_{axle}", f"motor end cap {axle[0].upper()}L"],
           "ext_r": [f"susp_{axle}", f"motor end cap {axle[0].upper()}R"]}
    q = c + lz * u_in + ly * 7.0
    D.joint("clamp", (UPU, tuple(q), "plane", None, tuple(lz)),
            (cap, tuple(q), "plane", None, tuple(-lz)),
            f"the {axle} upright union's jam nut on the end cap's ear",
            mirror=True)
    # the 45 deg hose end: its swivel nut over the union's cone, the stem
    # turning 45 deg toward the frame's union, the crimped socket
    HE = HOSE_END
    t = np.asarray(HOSE_END_TURN[axle], float)
    t = unit(t - (t @ lz) * lz)
    e45 = unit(-lz + t)
    n0 = m + lz * (HE["nut_l"] / 2.0)
    D.body(HEP, SH.rev(f"nut {axle}", n0, -lz,
                                 [(r, 0.0), (HE["nut_af"] / 2.0, 0.0),
                                  (HE["nut_af"] / 2.0, HE["nut_l"], 1.0),
                                  (r, HE["nut_l"])], look=SH.ANOD_BLUE))
    k = m - lz * (HE["nut_l"] / 2.0 + HE["bend_r"] * math.tan(
        math.radians(22.5)))                   # the stem's corner
    end = k + e45 * (HE["bend_r"] * math.tan(math.radians(22.5)) +
                     HE["tail"])
    D.body(HEP, {"k": "pipe", "name": f"stem {axle}",
                           "pts": [[float(v) for v in
                                    m - lz * (HE["nut_l"] / 2.0 - 1.0)],
                                   [float(v) for v in k],
                                   [float(v) for v in end - e45 * 8.0]],
                           "od": 6.0, "wall": 1.5, "rb": HE["bend_r"],
                           "look": SH.STEEL})
    D.body(HEP, SH.rev(f"socket {axle}", end - e45 * 12.0, e45,
                                 [(1.6, 0.0), (HE["socket_r"], 0.0),
                                  (HE["socket_r"], 12.0, 0.8), (1.6, 12.0)],
                                 look=SH.STEEL))
    D.joint("clamp", (HEP, tuple(m + any_x(lz) * r), "cylinder",
                      r, None),
            (UPU, tuple(m + any_x(lz) * r), "cylinder", r, None),
            f"the {axle} hose's swivel nut on the upright union's cone",
            mirror=True)
    return {"line_end": a, "line_dir": lz, "hose_end": end, "hose_dir": e45,
            "c": c, "frame": (wc, lx, ly, lz), "g": g}


def any_x(w):
    w = unit(w)
    h = np.array([1.0, 0.0, 0.0]) if abs(w[0]) < 0.9 else \
        np.array([0.0, 1.0, 0.0])
    return unit(h - (h @ w) * w)


def upright_line_vias(axle, bk, cal):
    """The hard line on the corner: from the caliper's inlet straight out
    of it (along the end face, down and forward) to where it meets the
    channel's radius at the ear's angle, inboard along the channel, and
    down to the ear's radius before the union (each in the car's frame at
    static; they ride on the caliper). Corners for the app's bent line."""
    import corner_mounting as CM
    wc, lx, ly, lz = bk["frame"]
    P, z = np.asarray(cal["inlet"], float), unit(cal["normal"])
    ang = math.radians(CM.EAR_ANG)
    w = math.cos(ang) * lx + math.sin(ang) * ly   # the ear's radial
    nrm = unit(np.cross(lz, w))                   # its plane's normal
    s = float((wc - P) @ nrm) / float(z @ nrm)    # inlet line meets it
    C = P + z * s
    r_ch = float((C - wc) @ w)
    if not 108.0 < r_ch < 117.5:
        raise SystemExit(f"brake line {axle}: the channel's radius "
                         f"{r_ch:.1f} (the upright's 109 to the rim less "
                         f"5 mm)")
    u1 = -60.0          # past the upright's body (u -45 inboard of it)
    u2 = -105.0         # out of the rim (its inner bead seat at u -98)
    J1 = wc + w * r_ch + lz * u1
    J2 = wc + w * CM.EAR_R + lz * u2
    return [C, J1, J2], {"channel_r_mm": round(r_ch, 1),
                         "inlet_to_channel_mm": round(s, 1)}


def hose_poses(axle, a, za, b, zb, length, n=24):
    """Polylines of the flex hose at each pose of the travel by the lock
    (for the bodywork's openings): the end on the cap moved with the
    upright (fs_hardpoints.solve_pose), the run a cubic between the ends
    with equal tangents sized to the cut length. The app's own run (its
    least-bending cubic) is what the check reads; this is the opening's
    shape only."""
    import fs_hardpoints as H
    g = H.corner(axle, H.load()["solution"][axle])
    hp = H.load()
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"] \
        if axle == "front" else 0.0
    a, za = np.asarray(a, float), unit(za)
    out = []
    for travel in (-H.DROOP_MM, 0.0, H.JOUNCE_MM):
        for rack in ((-lock, 0.0, lock) if lock else (0.0,)):
            x = H.solve_pose(g, travel, rack)
            R, f = H.pose_points(g, x)
            p1, d1 = f(np.asarray(b, float)), unit(R @ np.asarray(zb, float))
            p0 = a + za * 10.0
            p1b = p1 + d1 * 4.0
            best = None
            for k in np.linspace(0.2, 3.0, 57):
                T = k * float(np.linalg.norm(p1b - p0))
                ts = np.linspace(0.0, 1.0, n)
                pts = [((2 * t**3 - 3 * t**2 + 1) * p0 +
                        (t**3 - 2 * t**2 + t) * T * za +
                        (-2 * t**3 + 3 * t**2) * p1b +
                        (t**3 - t**2) * T * (-d1)) for t in ts]
                ln = _len(np.vstack([[a], pts, [p1]]))
                if best is None or abs(ln - length) < best[0]:
                    best = (abs(ln - length), pts)
            out.append([tuple(map(float, q)) for q in
                        [a] + list(best[1]) + [p1]])
    return out


TEE_LEG = 18.0        # the bulkhead tee's leg ahead of the firewall's
#                       driver face: its jam nut, then its 37 deg flare
TEE_LEG_R = 4.75      # 3/8-24 UNF
TEE_HOLE = 2 * TEE_LEG_R   # its hole through both layers: the leg's
#                       size (a real hole's clearance is under the jam nut
#                       and the tee's face, each seated on a face; only the
#                       leg counts as firewall, fs_sight.firewall_seals)


def rear_tee(D, g):
    """The rear circuit's tee: a -3AN bulkhead tee on the firewall's TS
    face, its run's leg through both layers and a jam nut on the driver
    side, where the trunk ends (T 4.8.2: a solid fitting fills the hole,
    as brake lines through a firewall are done; the hole a grommet sealed
    round the line left the line's bore open to the TS side)."""
    import fs_controls as C
    import fs_shapes as SH
    fw = C.firewall(g.lay)
    x0 = fw["x"] + C.FW_INSULATOR + C.FW_AL       # the TS face
    xd = fw["x"]                                   # the driver face
    # (in the main hoop's plane between its low V and its cross tube, 24
    # mm off each: the leg's end and the trunk's last bend stand there)
    yc, zc = 245.0, 330.0
    D.part(TEE_PART, "aluminum_6061_t6", FS.bought(
        "Goodridge", "-3AN bulkhead tee (run through the panel) with its "
        "jam nut", None, None, "envelope ESTIMATED: a 16 x 20 x 20 body, "
        "its 3/8-24 leg 18 mm past the panel", verified=False))
    # u = y, v = z: n = +x, from the firewall's face
    D.body(TEE_PART, FS.plate("tee", (x0, yc - 10.0, zc - 10.0), (0, 1, 0),
                              (0, 0, 1), FS.rect(0, 20.0, 0, 20.0), 16.0))
    # the leg: from the body's face through the firewall to its flare,
    # solid (its 2 mm fluid passage is not modelled: closed at both ends,
    # by the flare's line and the tee's cross passage, it is no opening
    # through the firewall, where the line's bore through a grommet was)
    D.body(TEE_PART, SH.rev("leg", (xd - TEE_LEG, yc, zc), (1.0, 0.0, 0.0),
                            [(0.0, 0.0), (TEE_LEG_R - 1.0, 0.0),
                             (TEE_LEG_R, 1.5), (TEE_LEG_R, x0 - xd +
                                                TEE_LEG + 0.5),
                             (0.0, x0 - xd + TEE_LEG + 0.5)],
                            look=SH.ANOD_BLUE))
    # its jam nut on the driver face (5/8 in AF)
    D.body(TEE_PART, {"k": "plate", "name": "jam nut",
                      "o": [float(xd), yc, zc], "u": [0.0, 1.0, 0.0],
                      "n": [-1.0, 0.0, 0.0], "poly": SH.hexagon(15.9),
                      "t": 4.0, "holes": [(0.0, 0.0, 2 * TEE_LEG_R)],
                      "loops": [], "look": SH.ANOD_BLUE})
    # the hole the leg passes (stage_controls.build_firewall cuts it)
    D._firewall_extra = getattr(D, "_firewall_extra", []) + [
        (float(yc), float(zc), TEE_HOLE, TEE_PART)]
    D.joint("clamp", (TEE_PART, (x0, yc + 7.0, zc + 7.0), "plane", None,
                      (-1, 0, 0)),
            ({"ext": ["Cockpit (car)", "Firewall aluminium (TS side)"]},
             (x0, yc + 7.0, zc + 7.0), "plane", None, (1, 0, 0)),
            "the bulkhead tee's jam nut drawing it to the firewall")
    return {"in": (xd - TEE_LEG, yc, zc), "in_dir": (-1.0, 0.0, 0.0),
            "left": (x0 + 16.0, yc, zc),
            "right": (x0 + 8.0, yc - 10.0, zc), "x_driver": xd}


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


# --- the brake test (IN 11.1): the pedal force that locks each axle --------
# IN 11.1.1 asks all four wheels locked, IN 11.1.3 the TS off (no
# regenerative torque, no motor drag counted). T 6.1.10's 2 kN is the most
# the pedal is built for, so the test is predicted to pass when both axles
# lock under it at some setting the balance bar allows.
LOCK_PEDAL_MAX_N = 2000.0             # T 6.1.10


def lock_forces(car, pedals, brake, mu=None, shares=None, bar_set=None):
    """The pedal force (N) at which each axle locks, regeneration off.

    `car`: car_mass' data (the mass, CoG and front share with the driver);
    `pedals`: the controls stage's (the pedal ratio, each circuit's master
    cylinder bore, the front circuit's cylinder 1); `brake`: the corner
    stage's (each axle's caliper, the disc's effective radius). `mu` is
    the tire's peak (fs_laptime.MU); the pads' fs_corner.MU_PAD. `shares`:
    the front circuit's share of the bar's push, by default the balance
    bar's two ends, its middle and the setting at the ideal balance when
    the bar reaches it (fs_controls.BIAS_RANGE).

    Per axle, the brake force at the tires is c * F (F the pedal force,
    c = ratio x share / its bore x its circuit's gain: 2 wheels x 2 faces x
    MU_PAD x its caliper's pistons' area a side x r_eff / the loaded
    radius, fs_controls.circuit_gains). Quasi-static, rigid: the
    axle loads move with the deceleration D by m D h / L. The first axle
    locks where its c F meets mu times its load under the deceleration
    both brake; the second where its own c F meets mu times its load at
    the deceleration mu g (the first sliding at mu): front mu (Wf + mu W
    h/L), rear mu (Wr - mu W h/L). All four lock at the second's force."""
    import fs_controls as CT
    import fs_corner as C
    import fs_spec as S
    if mu is None:
        import fs_laptime as LT
        mu = LT.MU
    wd = car["mass"]["with_driver"]
    m, h = wd["mass_kg"], wd["cog_mm"][2] / 1000.0
    L = S.WHEELBASE_MM / 1000.0
    W = m * S.G
    wf = W * car["splits"]["front_pct"] / 100.0
    wr = W - wf
    q = h / L
    gains, _ = CT.circuit_gains(brake)         # N at the tires a MPa
    areas = pedals["bore_areas_mm2"]
    kf = pedals["ratio"] / areas["front"] * gains["front"]
    kr = pedals["ratio"] / areas["rear"] * gains["rear"]
    # the balance at which both lock together: the front's share of mu W
    # at the lock, and the bar's setting that gives it
    ideal = (wf + mu * q * W) / W
    s_ideal = CT.bar_for_share(ideal, gains, areas)
    b = CT.BIAS_RANGE
    in_range = 0.5 - b <= s_ideal <= 0.5 + b
    if shares is None:
        shares = sorted({0.5 - b, 0.5, 0.5 + b}
                        | ({round(s_ideal, 3)} if in_range else set())
                        | ({round(bar_set, 3)} if bar_set is not None
                           else set()))
    rows = []
    for sf in shares:
        cf, cr = kf * sf, kr * (1.0 - sf)
        den = cf - mu * q * (cf + cr)
        first_f = mu * wf / den if den > 0 else math.inf
        first_r = mu * wr / (cr + mu * q * (cf + cr))
        if wr <= mu * q * W:
            raise ValueError("the rear unloads before it locks: mu h/L "
                             f"{mu * q:.3f} of the weight passes its "
                             f"{wr / W:.3f}")
        if first_f <= first_r:
            first, f_lock = "front", first_f
            r_lock = mu * (wr - mu * q * W) / cr
        else:
            first, r_lock = "rear", first_r
            f_lock = mu * (wf + mu * q * W) / cf
        rows.append({"front_share": round(sf, 3), "first_to_lock": first,
                     "front_lock_n": round(f_lock, 1),
                     "rear_lock_n": round(r_lock, 1),
                     "all_four_n": round(max(f_lock, r_lock), 1),
                     "line_bar_front_at_lock": round(
                         max(f_lock, r_lock) * pedals["ratio"] * sf
                         / areas["front"] * 10.0, 1)})
    ends = [rows[0], rows[-1]]
    least = min(rows, key=lambda r: r["all_four_n"])
    # the negative control: at the bar's rear-heavy end the rear locks
    # first, and the row must report the front's (the later) force
    neg = min(rows, key=lambda r: r["front_share"])
    neg_ok = (neg["first_to_lock"] == "rear" and neg["all_four_n"]
              == neg["front_lock_n"] > neg["rear_lock_n"])
    # the pedal force for 1.5 g on the tires with the bar where it is set
    # (set_balance), else at the ideal balance (at its nearer end when it
    # does not reach it)
    s_set = min(max(s_ideal if bar_set is None else bar_set, 0.5 - b),
                0.5 + b)
    pedal_1_5g = 1.5 * W / (kf * s_set + kr * (1.0 - s_set))
    return {
        "pass": least["all_four_n"] <= LOCK_PEDAL_MAX_N and neg_ok,
        "settings": rows, "ends": ends,
        "least_all_four_n": least["all_four_n"],
        "least_at_front_share": least["front_share"],
        "limit_n": LOCK_PEDAL_MAX_N,
        "ideal_front_share": round(ideal, 3),
        "bar_at_ideal": round(s_ideal, 3),
        "bar_brackets_ideal": in_range,
        "bar_brake_share": [round(CT.brake_share(s, gains, areas), 3)
                            for s in (0.5 - b, 0.5 + b)],
        "negative_control": {"front_share": neg["front_share"],
                             "first_to_lock": neg["first_to_lock"],
                             "reported_n": neg["all_four_n"],
                             "front_lock_n": neg["front_lock_n"],
                             "pass": neg_ok},
        "inputs": {"mass_kg": m, "h_cog_mm": round(h * 1000.0, 1),
                   "front_pct": car["splits"]["front_pct"],
                   "wheelbase_mm": S.WHEELBASE_MM, "mu_tire": mu,
                   "mu_pad": C.MU_PAD, "ratio": round(pedals["ratio"], 3),
                   "bore_areas_mm2": areas,
                   "gain_n_per_mpa": {k_: round(v, 1)
                                      for k_, v in gains.items()},
                   "r_eff_mm": brake["r_eff_mm"],
                   "loaded_r_mm": round(S.TIRE_LOADED_R_MM, 1)},
        "pedal_n_at_1_5g": round(pedal_1_5g, 0),
        "pedal_force_target_n": CT.PEDAL_FORCE_TARGET,
        "how": "quasi-static, rigid, regeneration off (IN 11.1.3): the "
        "first axle locks where its brake force meets mu of its load under "
        "the deceleration both brake; the second at mu of its load at mu g "
        "(fs_brakes.lock_forces)"}


# --- the balance the bar is SET to: the fronts lock first at every speed ---
# The ideal balance (both axles at mu together) moves with speed: the
# downforce adds load at the CFD's front share (more front than the
# weight's), and the deceleration it allows moves more weight forward. A
# bar set at the static ideal leaves the rear locking first from speed:
# the car turns round under hard braking. So the bar is set at the most
# front-heavy ideal over the speed range and the tires' load sensitivity
# (none to fs_dynamics.MU_SENS_SWEEP's most), BALANCE_MARGIN over it:
# with the nominal sensitivity the fronts lock first by more.
BALANCE_MARGIN = 0.015          # of the braking force, over the worst ideal
BALANCE_SPEEDS_M_S = (0.0, 10.0, 15.0, 20.0, 25.0, 30.0, 33.3)


def ideal_share_at(dyn_in, v, mu=None, sens=None):
    """The front's share of the braking force at which both axles reach
    their grip together at speed `v` (m/s), with the downforce (the CFD's
    ClA and front share, fs_dynamics' inputs) and each tire's friction
    falling with its load (fs_dynamics.MU_SENS). Quasi-static, rigid.
    Returns (share, deceleration in g, front load N, rear load N)."""
    import fs_dynamics as DY
    import fs_spec as S
    mu = dyn_in["mu"] if mu is None else mu
    sens = DY.MU_SENS if sens is None else sens
    m, h = dyn_in["m"], dyn_in["cg"][2]
    L = S.WHEELBASE_MM
    W = m * S.G
    df = 0.5 * DY.RHO * dyn_in["cla"] * v * v
    af = dyn_in["aero_front"]
    fz0 = {"front": W * dyn_in["front"] / 2.0,
           "rear": W * (1.0 - dyn_in["front"]) / 2.0}
    a_g = mu
    for _ in range(60):
        dW = m * a_g * S.G * h / L
        Nf = W * dyn_in["front"] + df * af + dW
        Nr = W * (1.0 - dyn_in["front"]) + df * (1.0 - af) - dW
        muf = mu * (1.0 - sens * (Nf / 2 - fz0["front"]) / fz0["front"])
        mur = mu * (1.0 - sens * (Nr / 2 - fz0["rear"]) / fz0["rear"])
        Ff, Fr = muf * Nf, mur * Nr
        a_new = (Ff + Fr) / W
        if abs(a_new - a_g) < 1e-9:
            break
        a_g = a_new
    return Ff / (Ff + Fr), a_g, Nf, Nr


def set_balance(dyn_in, pedals, brake):
    """The bar's setting and the front's share of the braking it gives:
    BALANCE_MARGIN over the most front-heavy ideal over the speeds, and at
    each speed by how much the front leads (its share less the ideal:
    positive, the fronts lock first) and the line pressures for that
    deceleration."""
    import fs_controls as CT
    import fs_dynamics as DY
    gains, _ = CT.circuit_gains(brake)
    areas = pedals["bore_areas_mm2"]
    vs = sorted(set(BALANCE_SPEEDS_M_S) | {round(dyn_in["v_top"], 1)})
    rows = []
    for v in vs:
        s, a_g, nf, nr = ideal_share_at(dyn_in, v)
        rows.append({"v_m_s": v, "ideal_front_share": round(s, 4),
                     "decel_g": round(a_g, 3), "front_load_n": round(nf),
                     "rear_load_n": round(nr)})
    # the most front-heavy ideal of any tire the dynamics sweep (and a
    # rigid one: no load sensitivity, where the downforce's front share
    # moves the ideal forward with speed)
    sens_all = (0.0,) + tuple(DY.MU_SENS_SWEEP)
    worst = max(ideal_share_at(dyn_in, v, sens=sv)[0]
                for v in vs for sv in sens_all)
    share = worst + BALANCE_MARGIN
    bar = CT.bar_for_share(share, gains, areas)
    b = CT.BIAS_RANGE
    in_range = 0.5 - b <= bar <= 0.5 + b
    for r in rows:
        r["front_leads_pct"] = round(100.0 * (share
                                              - r["ideal_front_share"]), 2)
        # at the lock: the braking force mu (Nf + Nr) split by the bar
        f_tot = r["decel_g"] * dyn_in["m"] * DY.G
        r["line_bar"] = {"front": round(share * f_tot / gains["front"]
                                        * 10.0, 1),
                         "rear": round((1 - share) * f_tot / gains["rear"]
                                       * 10.0, 1)}
    # the sensitivity: the fronts still first with the tire's load
    # sensitivity at the dynamics' sweep's ends
    sweep = {f"{sv:g}": round(100.0 * (share - max(
        ideal_share_at(dyn_in, v, sens=sv)[0] for v in vs)), 2)
        for sv in sens_all}
    return {"front_share": round(share, 4), "bar": round(bar, 3),
            "bar_in_range": in_range, "margin": BALANCE_MARGIN,
            "worst_ideal": round(worst, 4),
            "least_front_leads_pct": min(r["front_leads_pct"] for r in rows),
            "by_speed": rows, "least_lead_by_mu_sens_pct": sweep,
            "pass": in_range and min(r["front_leads_pct"]
                                     for r in rows) > 0.0
            and min(sweep.values()) > 0.0,
            "how": "the bar set BALANCE_MARGIN over the most front-heavy "
            "ideal balance from standstill to top speed, the downforce at "
            "the CFD's ClA and front share, the tires' friction falling "
            "with load (fs_dynamics.MU_SENS), quasi-static and rigid; "
            "the downforce's shift with pitch is not modelled (the CFD is "
            "at the static ride height; fs_brakes.set_balance)"}


def lock_line(lk):
    """IN 11.1.1 as a rules line (fs_rules.report's shape)."""
    import fs_rules as R
    return R.report("IN 11.1.1", lk["pass"], {
        "least_all_four_n": lk["least_all_four_n"],
        "at_front_share": lk["least_at_front_share"],
        **{f"front_share_{e['front_share']}": (
            f"front {e['front_lock_n']} N, rear {e['rear_lock_n']} N, "
            f"{e['first_to_lock']} first") for e in lk["ends"]},
        "ideal_front_share": lk["ideal_front_share"],
        "bar_brake_share": lk["bar_brake_share"],
        "bar_at_ideal": lk["bar_at_ideal"],
        "pedal_n_at_1_5g": lk["pedal_n_at_1_5g"],
        "negative_control_reports_front_n": lk["negative_control"][
            "reported_n"],
        "mu_tire": lk["inputs"]["mu_tire"]}, lk["how"], by="fs_brakes")
