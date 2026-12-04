# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 7 of the Formula Student EV (docs/plans/formula-student-ev.md):
controls and cockpit, built and checked in the app.

    tools/nix-run 'python3 generators/fs_ev/stage_controls.py --port <port>'

Builds (fs_controls.py designs): the steering wheel, quick release,
column, U-joints and pinion into the suspension's rack; the pedal box
(tray, brake and accelerator pedals, balance bar, two master cylinders and
their reservoirs as datasheet envelopes, the MC bracket); the seat round
Percy; the two-layer firewall; the head restraint. With them, the bodies
they are judged against: Percy and his helmet (fs_templates), the AIP, the
accumulator's box, the main hoop and its V legs, and the frame members
round the pedal box and the column (centreline pipes: a clearance to a
pipe is the clearance to the tube).

Asks the app: geometry and mass, clearances as requirements (T 3.20.1 with
a master cylinder moved 10 mm forward as the negative control), the
steering wheel's place (T 2.8.6/2.8.8) and the steering parts inside T
4.2's 50 mm band from the app's bounding boxes, and two static studies on
the GPU: the brake pedal at T 6.1.10's 2 kN and the head restraint at T
5.7.3's 890 N. Writes scratch/fs_ev/controls.json; studies cached in
scratch/fs_ev/cache/controls_studies.json (`--recompute` reruns them).
"""
import argparse
import hashlib
import json
import math

import numpy as np
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_studies as FSS          # noqa: E402
import fs_folders as FF  # noqa: E402
import fs_shapes as SH             # noqa: E402
import fs_spec as S                # noqa: E402
import fs_rules as R               # noqa: E402
import fs_frame as F               # noqa: E402
import fs_templates as T           # noqa: E402
import fs_controls as C            # noqa: E402
from fs_shapes import plane_face   # noqa: E402
from stage_frame import Receipt, _jsonable   # noqa: E402
from lobole.client import Client   # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")
CACHE = os.path.join(OUT, "cache", "controls_studies.json")
PEDAL_MESH = 2.0     # the pedal's 16 mm arm takes 8 quadratic tets across
HR_MESH = 3.0        # the 3 mm plate: one tet through it
FOOTWELL = ["Bulkhead bottom", "Bulkhead side L", "Bulkhead side R",
            "Bulkhead top", "Lower rail L", "Lower rail R",
            "Bulkhead diagonal", "Footwell floor diagonal 1",
            "Footwell floor cross 1", "Footwell post 1 L",
            "Footwell post 1 R", "Footwell diagonal 1 L",
            "Footwell diagonal 1 R", "FH brace L", "FH brace R",
            "Footwell top diagonal"]
COCKPIT = ["Front hoop", "FH base", "SIS upper L", "SIS upper R",
           "Seat cross", "MH plane cross", "Main hoop",
           "Shoulder harness bar", "MH plane V L", "MH plane V R",
           "MH plane diagonal L", "MH plane diagonal R",
           # the seat's sides run between these (the car's clash sweep
           # found the seat through them when they were not here)
           "SIS diagonal front L", "SIS diagonal front R",
           "SIS diagonal rear L", "SIS diagonal rear R"]


def ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def add(d, feat, what=None):
    return ok(d.call("add_feature", feature=feat), what or feat.get("name")
              )["id"]


def part(d, name):
    d.call("add_part", name=name)
    d.call("set_active_part", part=name)


def pt3(xz, y=0.0):
    return [float(xz[0]), float(y), float(xz[1])]


def revolve(d, name, origin_xz, u, profile, mode="new_body"):
    """An axisymmetric body about the axis through origin_xz along u (both
    in the centre plane y = 0): `profile` is [(s along the axis, r)],
    closed. Sketched on the side plane, revolved 360 deg."""
    n = (-u[1], u[0])
    pts = [(origin_xz[0] + s * u[0] + r * n[0],
            origin_xz[1] + s * u[1] + r * n[1]) for s, r in profile]
    sk = add(d, {"type": "Sketch", "name": name + " profile",
                 "plane": T._plane_xz(0.0), "entities": T._poly(pts)})
    return add(d, {"type": "Revolve", "name": name, "sketch_id": sk,
                   "axis": {"kind": "custom",
                            "origin": pt3(origin_xz),
                            "direction": [u[0], 0.0, u[1]]},
                   "angle_deg": 360.0, "mode": mode})


def shaft(d, name, a_xz, b_xz, od, wall=0.0, y=0.0):
    cv = add(d, {"type": "Curve3D", "name": name + " axis",
                 "kind": "bent_path", "radius": 10.0,
                 "points": [pt3(a_xz, y), pt3(b_xz, y)]})
    return add(d, {"type": "Pipe", "name": name, "path_id": cv,
                   "outer_diameter": float(od),
                   "wall_thickness": float(wall), "mode": "new_body"})


def box(d, name, b):
    return T.box(d, name, b)


def cyl_y(d, name, cx, cz, r, y0, y1):
    """A cylinder along y (a bore's boss, a bar)."""
    sk = add(d, {"type": "Sketch", "name": name + " circle",
                 "plane": T._plane_xz(y1),
                 "entities": [T._circle((cx, cz), r)]})
    return add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                   "distance": float(y1 - y0), "mode": "new_body",
                   "end_mode": "blind"})


def cyl_x(d, name, cy, cz, r, x0, x1):
    sk = add(d, {"type": "Sketch", "name": name + " circle",
                 "plane": T._plane_yz(x0),
                 "entities": [T._circle((cy, cz), r)]})
    return add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                   "distance": float(x1 - x0), "mode": "new_body",
                   "end_mode": "blind"})


def cyl_z(d, name, cx, cy, r, z0, z1):
    sk = add(d, {"type": "Sketch", "name": name + " circle",
                 "plane": T._plane_xy(z0),
                 "entities": [T._circle((cx, cy), r)]})
    return add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                   "distance": float(z1 - z0), "mode": "new_body",
                   "end_mode": "blind"})


# ---------------------------------------------------------------------------
UJ_KG = 0.385     # a bought steering U-joint (build_steering)


def build_wheel_shell(d, W, u1, t):
    """The wheel (fs_wheel): the CFRP plate cut to its D with the button,
    rotary, connector and paddle-bracket holes and the finger openings,
    and the two grips round its sides, in the active part."""
    import fs_shapes as SH
    import fs_wheel as FW
    o, ea, eb, es = FW.basis(W, u1)
    # the plate: sketched on its driver's face (s = -t/2), u = a, v = -b
    # (v = n x u with n = s), extruded t along s
    def ab(a, b):
        return (a, -b)
    poly = [ab(*p) for p, _ in FW.PLATE]
    ents = SH.rounded_entities(poly, [r for _, r in FW.PLATE])
    holes = [(FW.ROTARY["c"], FW.ROTARY["hole"])]
    holes += [(c, FW.BUTTON_HOLE) for _, c, _, _ in FW.BUTTONS]
    holes += [(FW.CONNECTOR["c"], FW.CONNECTOR["shell_d"] + 1.0)]
    pb = FW.PADDLE["bracket"]
    for _, sg, _ in FW.PADDLES:
        for bb in FW.PADDLE["screws_b"]:
            holes.append(((sg * sum(pb["a"]) / 2.0, bb), 4.5))
    ents += [T._circle(ab(*c), dd / 2.0) for c, dd in holes]
    fc, (fa, fb), fr = FW.FINGER["c"], FW.FINGER["size"], FW.FINGER["r"]
    for sg in (1.0, -1.0):
        ca = sg * fc[0]
        loop = [ab(ca - fa / 2, fc[1] - fb / 2), ab(ca + fa / 2,
                                                   fc[1] - fb / 2),
                ab(ca + fa / 2, fc[1] + fb / 2), ab(ca - fa / 2,
                                                   fc[1] + fb / 2)]
        ents += SH.rounded_entities(loop, [fr] * 4)
    pl = {"origin": [float(v) for v in o - es * (t / 2.0)],
          "normal": [float(v) for v in es], "uAxis": [0.0, 1.0, 0.0]}
    sk = add(d, {"type": "Sketch", "name": "Wheel plate outline",
                 "plane": pl, "entities": ents})
    add(d, {"type": "Extrude", "name": "Wheel plate", "sketch_id": sk,
            "distance": float(t), "mode": "new_body", "end_mode": "blind"})
    # the grips: an oval section in (a, s), extruded along b
    G = FW.GRIP
    for sg, tag in ((1.0, "L"), (-1.0, "R")):
        a0, a1 = sorted((sg * G["a"][0], sg * G["a"][1]))
        s0, s1 = G["s"]
        # sketch plane normal b: u = a (+y), v = b x y = s
        sec = [(a0, s0), (a1, s0), (a1, s1), (a0, s1)]
        pl = {"origin": [float(v) for v in o + eb * G["b"][0]],
              "normal": [float(v) for v in eb], "uAxis": [0.0, 1.0, 0.0]}
        sk = add(d, {"type": "Sketch", "name": f"Grip {tag} section",
                     "plane": pl, "entities": SH.rounded_entities(
                         sec, [G["r_sec"]] * 4)})
        fid = add(d, {"type": "Extrude", "name": f"Grip {tag}",
                      "sketch_id": sk,
                      "distance": float(G["b"][1] - G["b"][0]),
                      "mode": "new_body", "end_mode": "blind"})
        d.call("set_appearance", feature_id=fid, **SH.SUEDE)


def uj_bodies(nm, P, ua, ub):
    """A U-joint at P (x, z) between shafts along ua and ub (x, z unit
    vectors in the centre plane): yoke A's hub on shaft a and its two
    ears holding the cross's pin along y, yoke B's hub and ears holding
    its pin across shaft b in the plane, the cross."""
    import fs_shapes as SH
    P3 = np.array([P[0], 0.0, P[1]])
    a3 = np.array([ua[0], 0.0, ua[1]])
    b3 = np.array([ub[0], 0.0, ub[1]])
    y3 = np.array([0.0, 1.0, 0.0])
    na = np.cross(y3, a3)               # in the plane, square to shaft a
    nb = np.cross(y3, b3)
    out = []
    for tag, ax, lo, hi in (("A", -a3, 14.0, 32.0), ("B", b3, 14.0,
                                                      32.0)):
        out.append(SH.rev(f"{nm} yoke {tag} hub", P3 + ax * lo, ax,
                          [(0.0, 0.0), (12.0, 0.0, 1.0), (12.0, hi - lo),
                           (0.0, hi - lo)], look=SH.STEEL))
    for s_ in (1.0, -1.0):
        # yoke A's ears: normal y, at y +-(9..12.5), along shaft a from
        # -14 to +6, across it +-8
        # (each plate extrudes along u x v: -y for A's, -nb for B's, so it
        # is laid from its outer face)
        out.append(SH.rplate(f"{nm} yoke A ear {s_:+.0f}",
                             P3 + y3 * (12.5 if s_ > 0 else -9.0),
                             -a3, na, [(-6.0, -8.0), (14.0, -8.0),
                                       (14.0, 8.0), (-6.0, 8.0)], 3.5,
                             [6.0, 0.0, 0.0, 6.0], look=SH.STEEL))
        out.append(SH.rplate(f"{nm} yoke B ear {s_:+.0f}",
                             P3 + nb * (12.5 if s_ > 0 else -9.0),
                             b3, y3, [(-6.0, -8.0), (14.0, -8.0),
                                      (14.0, 8.0), (-6.0, 8.0)], 3.5,
                             [6.0, 0.0, 0.0, 6.0], look=SH.STEEL))
    out.append(SH.rev(f"{nm} cross pin a", P3 - y3 * 12.5, y3,
                      [(0.0, 0.0), (5.5, 0.0), (5.5, 25.0), (0.0, 25.0)],
                      look=SH.ZINC))
    out.append(SH.rev(f"{nm} cross pin b", P3 - nb * 12.5, nb,
                      [(0.0, 0.0), (5.5, 0.0), (5.5, 25.0), (0.0, 25.0)],
                      look=SH.ZINC))
    return out


def build_steering(d, st):
    """Wheel (its plate and grips, fs_wheel) and the column in two parts:
    'Steering wheel' (what T 2.8.6/2.8.8 measure) and 'Steering column'
    (column, bearing, joints, shafts, pinion housing)."""
    W, u1 = st["W"], st["u1"]
    t = C.WHEEL_PLATE_T
    part(d, "Steering wheel")
    build_wheel_shell(d, W, u1, t)
    J1, J2, E = st["J1"], st["J2"], st["pinion_end"]
    u2, u3 = st["u2"], st["u3"]
    # the quick release itself is bought (XAP ME0001) and built with the
    # car's systems (fs_systems.dash): the column starts behind it; the
    # wheel's centre plate takes its three M6 on 50.8 PCD
    pl = {"origin": pt3((W[0] - u1[0] * (t / 2 + 1.0),
                         W[1] - u1[1] * (t / 2 + 1.0))),
          "normal": [u1[0], 0.0, u1[1]], "uAxis": [0.0, 1.0, 0.0]}
    holes = [T._circle((C.QR_PCD / 2 * math.cos(a), C.QR_PCD / 2
                        * math.sin(a)), C.QR_BOLT_HOLE / 2)
             for a in C.QR_BOLT_ANGLES]
    sk = add(d, {"type": "Sketch", "name": "Quick release bolt holes",
                 "plane": pl, "entities": holes})
    add(d, {"type": "Extrude", "name": "Quick release bolt holes cut",
            "sketch_id": sk, "distance": t + 2.0, "mode": "cut",
            "end_mode": "blind"})
    part(d, "Steering column")
    a0 = t / 2 + C.QR_LEN

    def at(P, u, s):
        return (P[0] + s * u[0], P[1] + s * u[1])
    shaft(d, "Upper column", at(W, u1, a0), at(J1, u1, -C.UJ_LEN / 2.0),
          C.COLUMN[0], C.COLUMN[1])
    b = st["bearing_at"]
    # as built (they were solid steel envelopes): a 6061 housing round a
    # 61804-2RS1 (20 x 32 x 7, SKF) on the column's journal turned to 20
    hl, hr = C.BEARING_LEN / 2, C.BEARING_D / 2
    f_ = revolve(d, "Column bearing housing", b, u1,
                 [(-hl, 16.0), (hl, 16.0), (hl, hr), (-hl, hr)])
    d.call("set_material", feature_id=f_, material="aluminum_6061_t6")
    f_ = revolve(d, "Column bearing (61804-2RS1)", b, u1,
                 [(-3.5, C.COLUMN[0] / 2), (3.5, C.COLUMN[0] / 2),
                  (3.5, 16.0), (-3.5, 16.0)])
    d.call("set_material", feature_id=f_, material="steel")
    for nm, P, ua, ub in (("Upper U-joint", J1, u1, u2),
                          ("Lower U-joint", J2, u2, u3)):
        # a needle-bearing U-joint as its kind is drawn: two yokes (a hub
        # on each shaft and two ears), the cross between them; inside the
        # old envelope (dia 40 x 64 on the bisector). A bought steel 3/4
        # in joint weighs ~385 g (a Borgeson listed at 0.85 lb by a
        # retailer: an estimate), shared over its bodies by volume
        import fs_shapes as SH
        import stage_systems as SS
        bodies = uj_bodies(nm, P, ua, ub)
        fids = [SS.build_body(d, b) for b in bodies]
        for f, b in zip(fids, bodies):
            if b.get("look"):
                d.call("set_appearance", feature_id=f, **b["look"])
        vols = {b_["name"]: b_["volume_mm3"] for b_ in d.call(
            "mass_properties", part="Steering column")["bodies"]}
        vt = sum(vols.get(b["name"], 0.0) for b in bodies)
        for f, b in zip(fids, bodies):
            v = vols.get(b["name"], 0.0)
            if v > 0:
                d.call("set_mass_override", feature_id=f,
                       mass_g=1000.0 * UJ_KG * v / vt)
    shaft(d, "Intermediate shaft", at(J1, u2, C.UJ_LEN / 2.0 - 2.0),
          at(J2, u2, -C.UJ_LEN / 2.0 + 2.0), C.SHAFT[0], C.SHAFT[1])
    # the pinion's housing from the lower joint to the rack housing's top
    rk = st["rack"]
    s_end = math.hypot(rk[0] - J2[0], rk[1] - J2[1]) - 20.0
    # as built (it was a solid steel envelope): a 6061 housing, bored for
    # a 6003-2RS (17 x 35 x 10) at each end, the 17 mm pinion shaft through
    # them
    s0_ = C.UJ_LEN / 2.0
    rH = C.PINION_HOUSING_D / 2
    f_ = revolve(d, "Pinion housing", J2, u3,
                 [(s0_ + 4.0, 17.5), (s_end, 17.5), (s_end, rH),
                  (s0_ + 4.0, rH)])
    d.call("set_material", feature_id=f_, material="aluminum_6061_t6")
    for k_, (sa, sb) in enumerate(((s0_ + 4.0, s0_ + 14.0),
                                   (s_end - 10.0, s_end))):
        f_ = revolve(d, f"Pinion bearing {k_ + 1} (6003-2RS)", J2, u3,
                     [(sa, C.PINION_SHAFT_D / 2), (sb, C.PINION_SHAFT_D / 2),
                      (sb, 17.5), (sa, 17.5)])
        d.call("set_material", feature_id=f_, material="steel")
    f_ = revolve(d, "Pinion shaft", J2, u3,
                 [(s0_ - 2.0, 0.0), (s_end, 0.0),
                  (s_end, C.PINION_SHAFT_D / 2),
                  (s0_ - 2.0, C.PINION_SHAFT_D / 2)])
    d.call("set_material", feature_id=f_, material="steel")
    # the column's support: it hung from the middle of the front hoop's
    # top bar, a plate through where the dash now is (fs_cockpit: the
    # display sits behind the bar). Now a bearing carrier square to the
    # column round the bearing's housing, and a hanger beside the
    # display (y COLUMN_HANGER_Y, clear of it and of the cowl's lamps)
    # from the bar's underside down to the carrier's right end; 4 mm
    # steel, welded to the bar and to each other
    fh = (st["fh_x"], st["fh_top_cl"])
    hb = st["bearing_at"]
    z_weld = fh[1] - S.TUBE["hoop"][0] / 2.0 - 0.05
    t_ = C.COLUMN_SUPPORT_T
    yh = C.COLUMN_HANGER_Y
    # the carrier: a plate square to the column (normal u1) through the
    # bearing, from the hanger's outer face across to past the column
    p_ = (-u1[1], u1[0])                 # up the carrier, in the side plane
    if p_[1] < 0:
        p_ = (-p_[0], -p_[1])
    hh = 26.0                            # half its height along p_
    # (the sketch's v is u1 x y: DOWN the carrier, so its origin is the
    # carrier's top edge)
    car_o = [hb[0] + u1[0] * (-t_ / 2) + p_[0] * hh, yh - t_,
             hb[1] + u1[1] * (-t_ / 2) + p_[1] * hh]
    yr = C.STEER_BAND                    # to the band's left edge
    # outside T 4.2.1's 50 mm band the carrier stays 3 mm over the
    # template's top: its arm out to the hanger is cut back to there
    v_arm = min(2 * hh, (car_o[2] - st["xs_top"] - 3.0) / p_[1])
    u_n = -yh + t_ - C.STEER_BAND        # the band's right edge (Fig. 11)
    plane_c = {"origin": car_o, "normal": [u1[0], 0.0, u1[1]],
               "uAxis": [0.0, 1.0, 0.0]}
    ue = yr - yh + t_
    # the carrier round the bearing, inside the notch, its lower outboard
    # corner chamfered at 45 deg (inside the notch's circle)
    sk = add(d, {"type": "Sketch", "name": "Column bearing carrier outline",
                 "plane": plane_c,
                 "entities": SH.rounded_entities(
                     [(u_n, 0.0), (ue, 0.0), (ue, 2 * hh),
                      (u_n + 2 * hh - v_arm, 2 * hh), (u_n, v_arm)],
                     [0.0, 8.0, 8.0, 0.0, 0.0])
                 + [T._circle((-yh + t_, hh), C.BEARING_D / 2)]})
    add(d, {"type": "Extrude", "name": "Column bearing carrier",
            "sketch_id": sk, "distance": t_, "mode": "new_body",
            "end_mode": "blind"})
    # its arm out to the hanger, welded on, over the template's top
    sk = add(d, {"type": "Sketch", "name": "Column bearing carrier arm "
                 "outline", "plane": plane_c,
                 "entities": T._poly([(0.0, 0.0), (u_n, 0.0), (u_n, v_arm),
                                      (0.0, v_arm)])})
    add(d, {"type": "Extrude", "name": "Column bearing carrier arm",
            "sketch_id": sk, "distance": t_, "mode": "new_body",
            "end_mode": "blind"})
    # the hanger: in the plane y = yh .. yh - t_, from the bar's underside
    # (its top edge 28 mm along the bar's axis line) to the carrier's
    # front face over its height
    # the carrier's face toward the bar (u1 runs forward-down)
    cr = (hb[0] + u1[0] * t_ / 2, hb[1] + u1[1] * t_ / 2)
    lo_a = (cr[0] + p_[0] * (hh - v_arm), cr[1] + p_[1] * (hh - v_arm))
    lo_b = (cr[0] + p_[0] * hh, cr[1] + p_[1] * hh)
    top_a = (fh[0] - 14.0, z_weld)
    top_b = (fh[0] + 14.0, z_weld)
    sk = add(d, {"type": "Sketch", "name": "Column hanger outline",
                 "plane": T._plane_xz(yh),
                 "entities": T._poly([top_a, top_b, lo_b, lo_a])})
    add(d, {"type": "Extrude", "name": "Column support (hangs from the "
            "front hoop's top bar)", "sketch_id": sk, "distance": t_,
            "mode": "new_body", "end_mode": "blind"})


def build_pedals(d, pd, L):
    """The pedal box in two parts: 'Brake pedal' (the FEM's body: arm and
    pad, fused, with its pivot and bar bores) and 'Pedal box' (tray, MC
    bracket, throttle, pivot shaft, balance bar), plus 'Master cylinders'
    (the non-crushables: MC bodies and their reservoirs) on its own so the
    negative control can move it."""
    piv, face, bar = pd["pivot"], pd["face"], pd["bar"]
    part(d, "Brake pedal")
    y0, y1 = C.BRAKE_Y - C.PEDAL_W / 2, C.BRAKE_Y + C.PEDAL_W / 2
    outline = C.pedal_outline(piv, face)
    ents = T._poly(outline) + [T._circle(piv, C.PIVOT_BORE / 2),
                               T._circle(bar, C.BAR_BORE / 2)]
    sk = add(d, {"type": "Sketch", "name": "Brake arm profile",
                 "plane": T._plane_xz(y1), "entities": ents})
    arm = add(d, {"type": "Extrude", "name": "Brake arm", "sketch_id": sk,
                  "distance": float(y1 - y0), "mode": "new_body",
                  "end_mode": "blind"})
    pw, ph, pt = C.PAD
    pad = box(d, "Brake pad", {"x": (face[0] - pt, face[0]),
                               "y": (C.BRAKE_Y - pw / 2, C.BRAKE_Y + pw / 2),
                               "z": (face[1] - ph / 2, face[1] + ph / 2)})
    add(d, {"type": "Boolean", "name": "Pedal fused", "target_id": arm,
            "tool_id": pad, "op": "union"})

    part(d, "Pedal box")
    tr = pd["tray"]
    sk = add(d, {"type": "Sketch", "name": "Tray outline",
                 "plane": T._plane_xy(tr["z"][0]),
                 "entities": T._poly(tr["plan"])})
    add(d, {"type": "Extrude", "name": "Tray", "sketch_id": sk,
            "distance": float(tr["z"][1] - tr["z"][0]), "mode": "new_body",
            "end_mode": "blind"})
    # the holes the systems' parts bolt through (the APPS bracket, the
    # accelerator's stop, the BSE manifold: fs_systems' snapshot)
    import fs_snapshots
    th = fs_snapshots.systems_snapshot().get("tray_holes", [])
    if th:
        sk = add(d, {"type": "Sketch", "name": "Tray holes",
                     "plane": T._plane_xy(tr["z"][0] - 1.0),
                     "entities": [T._circle((x, y), dd / 2.0)
                                  for x, y, dd in th]})
        add(d, {"type": "Extrude", "name": "Tray holes cut",
                "sketch_id": sk, "distance": float(tr["z"][1] - tr["z"][0])
                + 2.0, "mode": "cut", "end_mode": "blind"})
    bx = pd["mc_bracket_x"]
    box(d, "MC bracket", {"x": bx, "y": (pd["mc_ys"][0] - 30.0,
                                        pd["mc_ys"][1] + 30.0),
                          "z": (tr["z"][1], 245.0)})
    # pivot clevises and shaft (both pedals on one shaft)
    for nm, yc in (("brake", C.BRAKE_Y), ("throttle", C.THROTTLE_Y)):
        for s in (-1, 1):
            yy = yc + s * (C.PEDAL_W / 2 + 2.0 + 3.0)
            box(d, f"Pivot clevis {nm} {'+' if s > 0 else '-'}",
                {"x": (piv[0] - 15.0, piv[0] + 15.0),
                 "y": (yy - 3.0, yy + 3.0),
                 "z": (tr["z"][1], piv[1] + 12.0)})
    cyl_y(d, "Pivot shaft", piv[0], piv[1], C.PIVOT_BORE / 2 - 0.5,
          C.THROTTLE_Y - 20.0, C.BRAKE_Y + 20.0)
    ym = pd["mc_ys"]
    rd, rh = C.RESERVOIR
    xr = bx[0] - rd / 2 - 2.0            # the reservoirs' axes
    # the reservoirs' shelf, welded to the MC bracket's front face (the
    # reservoirs stood on nothing until round 4), a hole for each feed hose
    zs0, zs1 = C.SHELF_Z
    sk = add(d, {"type": "Sketch", "name": "Reservoir shelf outline",
                 "plane": T._plane_xy(zs0),
                 "entities": T._poly([(bx[0] - rd - 6.0, ym[0] - 24.0),
                                      (bx[0], ym[0] - 24.0),
                                      (bx[0], ym[1] + 24.0),
                                      (bx[0] - rd - 6.0, ym[1] + 24.0)])
                 + [T._circle((xr, yc), C.RES_HOSE_OD / 2 + 1.5)
                    for yc in ym]})
    add(d, {"type": "Extrude", "name": "Reservoir shelf", "sketch_id": sk,
            "distance": float(zs1 - zs0), "mode": "new_body",
            "end_mode": "blind"})
    # the accelerator pedal, its APPS, return springs and stop are the
    # systems round's parts (fs_systems.accelerator), on this pivot shaft

    # one part per purchase (round 4; 'Master cylinders' held two
    # cylinders and two reservoirs): each built at the first cylinder
    # (y = ym[0]) and placed twice, MC_SPACING apart
    yc = ym[0]
    part(d, C.MC_PART)
    fl = C.MC["flange_mm"]
    bb = C.BALANCE_BAR
    clev = bb["clevis_mm"]
    x_clev = bar[0] - clev[0] / 2.0           # the clevis' front face
    # the cylinder as Tilton draws the 76-series: a cast body turned to
    # its bore's wall, a reinforcing band, the front boss with its end
    # port plugged, the two top ports (the -3AN outlet near the front,
    # the -4AN inlet near the flange) on bosses, the two-bolt flange (two
    # ears round the bolts and a boss round the body, turned 30 deg as
    # the bolts are: fs_car_mount), the pushrod with its jam nut and the
    # rubber boot behind the flange
    import fs_shapes as SH
    import stage_systems as SS
    x0, xf = pd["mc_front_x"], pd["mc_flange_x"]
    L = xf - x0
    r = C.MC["body_d_mm"] / 2
    ax_ = (1.0, 0.0, 0.0)
    mc_bodies = [
        SH.rev("end plug (-3AN port plugged)", (x0, yc, bar[1]), ax_,
               [(0.0, 0.0), (6.0, 0.0), (6.0, C.MC["plug_mm"]),
                (0.0, C.MC["plug_mm"])], look=SH.ANOD_BLUE),
        SH.rev("body", (x0, yc, bar[1]), ax_,
               [(0.0, C.MC["plug_mm"]), (r - 2.0, C.MC["plug_mm"]),
                (r - 2.0, C.MC["plug_mm"] + 6.0), (r, C.MC["plug_mm"] + 8.0),
                (r, 40.0), (r + 1.5, 41.5), (r + 1.5, 47.0), (r, 48.5),
                (r, L - 6.0), (r + 2.0, L - 4.0), (r + 2.0, L),
                (0.0, L)], look=SH.ALU)]
    # the -4AN inlet on a boss (its feed hose from the boss's top); the
    # -3AN outlet is a port in the body's top (the brake line's flare
    # nut on it: fs_brakes)
    mc_bodies.append(SH.rev("inlet boss (-4AN)",
                            (x0 + C.MC_INLET_BEHIND_FRONT, yc,
                             bar[1] + r - 3.0), (0.0, 0.0, 1.0),
                            [(0.0, 0.0), (8.0, 0.0), (8.0, 9.0, 1.0),
                             (0.0, 9.0)], look=SH.ALU))
    out_y = -1.0 if yc < C.BRAKE_Y else 1.0
    sp_ = C.MC["bolt_spacing_mm"] / 2.0
    a30 = math.radians(30.0)
    ears = [(-k * out_y * sp_ * math.sin(a30), k * sp_ * math.cos(a30))
            for k in (-1.0, 1.0)]
    pts_ = []
    for (cy_, cz_), rr in ((ears[0], 12.0), (ears[1], 12.0),
                           ((0.0, 0.0), r + 3.0)):
        for kk in range(36):
            t_ = 2 * math.pi * kk / 36
            pts_.append((cy_ + rr * math.cos(t_), cz_ + rr * math.sin(t_)))
    hull_ = SH.convex_hull(pts_)
    mc_bodies.append(SH.rplate("flange", (xf, yc, bar[1]), (0, 1, 0),
                               (0, 0, 1), hull_, fl[2], look=SH.ALU))
    mc_bodies.append(SH.rev("pushrod", (xf + fl[2], yc, bar[1]), ax_,
                            [(0.0, 0.0), (4.0, 0.0),
                             (4.0, x_clev - xf - fl[2]),
                             (0.0, x_clev - xf - fl[2])], look=SH.STEEL))
    bl = min(18.0, x_clev - xf - fl[2] - 1.0)   # clear of the clevis
    mc_bodies.append(SH.rev("boot", (xf + fl[2], yc, bar[1]), ax_,
                            [(4.2, 0.0), (11.0, 0.0), (11.0, bl / 6),
                             (6.5, bl / 2), (8.0, bl * 2 / 3), (5.0, bl),
                             (4.2, bl)], look=SH.BLACK))
    for b_ in mc_bodies:
        f_ = SS.build_body(d, b_)
        if b_.get("look"):
            d.call("set_appearance", feature_id=f_, **b_["look"])
    # the -3AN top outlet's frame, where the brake line's route starts
    # (fs_brakes; docs/assemblies/routing.md#route-points): on the body's
    # top, Z up out of the port, its bore the 3/16 in pipe's seat
    import fs_brakes as FB
    add(d, {"type": "Frame", "name": FB.MC_FRAME, "kind": "explicit",
            "origin": [float(x0 + C.MC["plug_mm"] + C.MC_OUTLET_BEHIND_FRONT),
                       float(yc), float(bar[1] + r)],
            "z_axis": [0.0, 0.0, 1.0], "x_axis": [1.0, 0.0, 0.0],
            "route": {"bore_mm": FB.LINE["port_bore"]}})
    part(d, C.RES_PART)
    cyl_z(d, "reservoir", xr, yc, rd / 2, zs1, zs1 + rh)
    part(d, C.RES_HOSE_PART)
    z_mc = bar[1] + C.MC["body_d_mm"] / 2 + 6.0     # the inlet boss's top
    cyl_z(d, "feed hose (-4AN)", xr, yc, C.RES_HOSE_OD / 2, z_mc, zs1)
    # the balance bar: its bearing sleeve in the pedal's bar bore, the
    # threaded bar through it, a clevis at each end on a pushrod
    part(d, C.BAR_PART)
    sl = bb["sleeve_od_mm"] / 2.0
    y0p, y1p = C.BRAKE_Y - C.PEDAL_W / 2, C.BRAKE_Y + C.PEDAL_W / 2
    sk = add(d, {"type": "Sketch", "name": "sleeve ring",
                 "plane": T._plane_xz(y1p),
                 "entities": [T._circle(bar, sl),
                              T._circle(bar, bb["shaft_d_mm"] / 2 + 0.05)]})
    add(d, {"type": "Extrude", "name": "bearing sleeve", "sketch_id": sk,
            "distance": float(y1p - y0p), "mode": "new_body",
            "end_mode": "blind"})
    cyl_y(d, "bar", bar[0], bar[1], bb["shaft_d_mm"] / 2,
          ym[0] + clev[1] / 2, ym[1] - clev[1] / 2)
    for k, y in enumerate(ym):
        box(d, f"clevis {k + 1}", {"x": (x_clev, x_clev + clev[0]),
                                   "y": (y - clev[1] / 2, y + clev[1] / 2),
                                   "z": (bar[1] - clev[2] / 2,
                                         bar[1] + clev[2] / 2)})


def build_seat(d, se):
    part(d, "Seat")
    w = se["half_width"]
    sk = add(d, {"type": "Sketch", "name": "Seat profile",
                 "plane": T._plane_xz(w),
                 "entities": T._poly(se["profile"])})
    add(d, {"type": "Extrude", "name": "Seat shell", "sketch_id": sk,
            "distance": 2 * w, "mode": "new_body", "end_mode": "blind"})
    for s in (1.0, -1.0):
        yf = s * w if s > 0 else -w + S.SEAT_SHELL_MM
        sk = add(d, {"type": "Sketch", "name": f"Seat side {s:+.0f}",
                     "plane": T._plane_xz(yf),
                     "entities": T._poly(se["side"])})
        add(d, {"type": "Extrude", "name": f"Seat side wall {s:+.0f}",
                "sketch_id": sk, "distance": S.SEAT_SHELL_MM,
                "mode": "new_body", "end_mode": "blind"})


def firewall_crossings(fw, g):
    """Every frame member that passes through the firewall's plane inside
    its outline (grown by the tube's radius): the harness struts and their
    V, and the rear bay's rails, diagonals and the rear top's V where they
    leave the main hoop. Each gets a hole, sealed by a grommet."""
    xa, xb = fw["x"], fw["x"] + C.FW_INSULATOR + C.FW_AL
    out = []
    for m in g.members:
        pts = m["points"]
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            if min(a[0], b[0]) > xb or max(a[0], b[0]) < xa \
                    or abs(b[0] - a[0]) < 1e-6:
                continue
            t = (0.5 * (xa + xb) - a[0]) / (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            z = a[2] + t * (b[2] - a[2])
            r = m["od"] / 2.0 + C.FW_GROMMET
            ys = [q[0] for q in fw["outline"]]
            zs = [q[1] for q in fw["outline"]]
            near = C._inside((y, z), fw["outline"]) or any(
                C._inside((y + dy, z + dz), fw["outline"])
                for dy, dz in ((r, 0), (-r, 0), (0, r), (0, -r)))
            if near and min(ys) - r <= y <= max(ys) + r \
                    and min(zs) - r <= z <= max(zs) + r:
                out.append({"member": m["name"], "segment": [a, b],
                            "at_yz": [round(y, 1), round(z, 1)]})
    return out


def firewall_notches(fw, g):
    """The accumulator's front mounts (fs_accumulator.mounts): their
    brackets stop behind the firewall, but each tab, welded on the MH base
    and reaching back to the bolt, crosses its plane. A notch at the
    firewall's foot round each tab: |y| the bolt's +- EDGE (the tab's
    width), up to the tab's top (the bracket's underside, Z_BR), the
    grommet's gap all round (it was sized to the old bracket and gussets:
    149 mm tall for a 10 mm tab)."""
    import fs_accumulator as A
    ms, _, _ = A.mounts(g)
    out = []
    for m in ms:
        if m["member"] != "MH base":
            continue
        yc = m["bolt_car_mm"][1]
        h = A.EDGE + C.FW_GROMMET
        out.append({"mount": m["name"], "y": (yc - h, yc + h),
                    "z": (g.lay["z_floor"] - A.S.TUBE["impact"][0],
                          A.Z_BR + C.FW_GROMMET)})
    return out


def build_firewall(d, fw, g):
    """Two parts, a layer each: the driver-side insulator and the TS-side
    aluminium (T 4.8.7); a hole wherever a frame member passes (sealed by
    a grommet) and a notch at the foot round each of the accumulator's
    front mounts."""
    x0 = fw["x"]
    holes = firewall_crossings(fw, g)
    notches = firewall_notches(fw, g)
    fw["holes"] = [h["member"] for h in holes]
    fw["notches"] = notches
    layers = (("Firewall insulator (FR4, driver side)", x0, C.FW_INSULATOR),
              ("Firewall aluminium (TS side)", x0 + C.FW_INSULATOR,
               C.FW_AL))
    for nm, xa, t in layers:
        part(d, nm)
        sk = add(d, {"type": "Sketch", "name": nm + " outline",
                     "plane": T._plane_yz(xa),
                     "entities": T._poly(fw["outline"])})
        add(d, {"type": "Extrude", "name": nm, "sketch_id": sk,
                "distance": float(t), "mode": "new_body",
                "end_mode": "blind"})
        od = {m["name"]: m["od"] for m in g.members}
        for h in holes:
            mn = h["member"]
            a, b = h["segment"]
            cv = add(d, {"type": "Curve3D", "name": mn + " hole axis",
                         "kind": "bent_path", "radius": 10.0,
                         "points": [list(a), list(b)]})
            add(d, {"type": "Pipe", "name": mn + " hole", "path_id": cv,
                    "outer_diameter": od[mn] + 2 * C.FW_GROMMET,
                    "wall_thickness": 0.0, "mode": "cut"})
        # the harness and the hoses through it (fs_systems' snapshot,
        # read by fs_bodywork): a grommeted hole each (T 4.8.5)
        import fs_snapshots
        sh = fs_snapshots.systems_snapshot().get("firewall_holes", [])
        if sh:
            sk = add(d, {"type": "Sketch", "name": nm + " harness holes",
                         "plane": T._plane_yz(xa - 1.0),
                         "entities": [T._circle((y, z), dd / 2.0)
                                      for y, z, dd, _ in sh]})
            add(d, {"type": "Extrude", "name": nm + " harness holes",
                    "sketch_id": sk, "distance": float(t) + 2.0,
                    "mode": "cut", "end_mode": "blind"})
        fw["harness_holes"] = [h[3] for h in sh]
        for n in notches:
            (y0, y1), (z0, z1) = n["y"], n["z"]
            sk = add(d, {"type": "Sketch", "name": n["mount"] + " notch",
                         "plane": T._plane_yz(xa - 1.0),
                         "entities": T._poly([(y0, z0), (y1, z0), (y1, z1),
                                              (y0, z1)])})
            add(d, {"type": "Extrude", "name": n["mount"] + " notch",
                    "sketch_id": sk, "distance": float(t) + 2.0,
                    "mode": "cut", "end_mode": "blind"})


def build_head_restraint(d, hr):
    part(d, "Head restraint pad")
    box(d, "Pad (40 mm, SFI 45.2 / FIA 8857 foam)", hr["pad"])
    part(d, "Head restraint support")
    pl = box(d, "Backing plate", hr["plate"])
    for i, b in enumerate(hr["brackets"]):
        bb = box(d, f"Stand-off {i + 1}", b)
        pl = add(d, {"type": "Boolean", "name": f"fuse stand-off {i + 1}",
                     "target_id": pl, "tool_id": bb, "op": "union"})


def build_rack_mount(d, rm):
    """The rack's two clamps and the strip under them, one part: each
    clamp a saddle from the strip to the housing's axis (its bore the
    housing's) and a strap round the housing's top half."""
    part(d, "Rack mount")
    box(d, "Rack strip (on the lower rails)", rm["strip"])
    x, z = rm["centre_xz"]
    for i, c in enumerate(rm["clamps"]):
        y0, y1 = c["y"]
        sad = box(d, f"Rack clamp {i + 1} saddle",
                  {"x": c["x"], "y": c["y"], "z": c["base_z"]})
        bore = cyl_y(d, f"Rack clamp {i + 1} bore", x, z, c["bore_r"], y0 - 1.0,
                     y1 + 1.0)
        add(d, {"type": "Boolean", "name": f"Rack clamp {i + 1} seat",
                "target_id": sad, "tool_id": bore, "op": "subtract"})
        # the strap: the top half of a ring round the housing (true arcs:
        # a polygon's chords would cut into the housing)
        r0, r1 = c["strap_r"]

        def arc(r):
            return {"type": "arc", "center": [float(x), float(z)],
                    "radius": float(r), "start_angle_deg": 0.0,
                    "end_angle_deg": 180.0}
        ents = [arc(r1), arc(r0),
                {"type": "line", "a": [x + r0, z], "b": [x + r1, z]},
                {"type": "line", "a": [x - r1, z], "b": [x - r0, z]}]
        sk = add(d, {"type": "Sketch", "name": f"Rack clamp {i + 1} strap",
                     "plane": T._plane_xz(y1), "entities": ents})
        add(d, {"type": "Extrude", "name": f"Rack clamp {i + 1} strap",
                "sketch_id": sk, "distance": float(y1 - y0),
                "mode": "new_body", "end_mode": "blind"})


def build_refs(d, g, pd, rec, rm=None):
    L = g.lay
    made = {}
    if rm is not None:
        part(d, "Rack housing (the suspension's)")
        x, z = rm["centre_xz"]
        cyl_y(d, "Rack housing", x, z, rm["housing_r"], -rm["housing_half"],
              rm["housing_half"])
        made["rack_housing"] = "Rack housing (the suspension's)"
    part(d, "AIP")
    r = F.R_TUBE
    box(d, "AIP 1.5 mm steel (on the bulkhead's front face)",
        {"x": (pd["aip_x"] - 1.5, pd["aip_x"]),
         "y": (-F.BULK_HALF - r, F.BULK_HALF + r),
         "z": (L["z_floor"] - r, F.BULK_TOP_Z + r)})
    made["aip"] = "AIP"
    part(d, "TSAC box (reserved)")
    box(d, "TSAC", S.ACCUMULATOR_BOX)
    made["tsac"] = "TSAC box (reserved)"
    pp = L["percy"]
    part(d, "Percy")
    for k in ("hip", "shoulder"):
        sk = add(d, {"type": "Sketch", "name": f"Percy {k}",
                     "plane": T._plane_xz(10.0),
                     "entities": [T._circle(pp[k], pp["r_small"])]})
        add(d, {"type": "Extrude", "name": f"Percy {k} disc",
                "sketch_id": sk, "distance": 20.0, "mode": "new_body",
                "end_mode": "blind"})
    made["percy"] = "Percy"
    part(d, "Percy helmet")
    sk = add(d, {"type": "Sketch", "name": "Helmet",
                 "plane": T._plane_xz(10.0),
                 "entities": [T._circle(pp["head"], pp["r_head"])]})
    add(d, {"type": "Extrude", "name": "Helmet disc", "sketch_id": sk,
            "distance": 20.0, "mode": "new_body", "end_mode": "blind"})
    made["helmet"] = "Percy helmet"
    by = {m["name"]: m for m in g.members}
    for key, names in (("footwell", FOOTWELL), ("cockpit", COCKPIT)):
        nm = f"Frame: {key} members (centrelines)"
        part(d, nm)
        for n in names:
            m = by[n]
            pts = m["points"]
            for i in range(len(pts) - 1):
                T.rod(d, f"{n} {i}", pts[i], pts[i + 1], m["od"] / 2.0)
        made[key] = nm
    rec.r["reference_parts"] = made
    return made


# ---------------------------------------------------------------------------
RUN_STUDIES = [False]      # set by main from --studies / --check


def run_static(d, name, partname, mesh, material, supports, loads, cache,
               recompute, key_extra):
    d.call("set_active_part", part=partname)
    setup = {"mesh": mesh, "material": material, "supports": supports,
             "loads": loads, "extra": key_extra}
    key = hashlib.sha1(json.dumps(setup, sort_keys=True,
                                  default=str).encode()).hexdigest()
    if not recompute and key in cache:
        print(f"   {name}: cached")
        return dict(cache[key], cached=True)
    if not RUN_STUDIES[0]:
        # studies off (fs_studies) and no cache that matches
        return {"state": FSS.UNCHECKED, "study": name, "cached": False,
                "factor_of_safety": None, "max_von_mises_mpa": None,
                "max_displacement_mm": None, "solver": None}
    st = d.call("add_study", type="static", name=name, subject=partname)
    sid = st.get("id", st.get("study"))
    ok(d.call("set_study", study=sid, mesh_size=mesh, material=material,
              converge="never"), "set_study")
    for s in supports:
        ok(d.call("add_load", study=sid, **s), "support")
    for ld in loads:
        ok(d.call("add_load", study=sid, **ld), "load")
    t = time.time()
    d.call("run_study", study=sid, **{"async": True})
    solver = None
    while True:
        s = d.call("study_status", study=sid)
        solver = s.get("solver") or solver
        if not s.get("running"):
            break
        if time.time() - t > 900.0:
            d.call("cancel_study", study=sid)
            raise SystemExit(f"{name}: ran past 15 min, cancelled")
        time.sleep(1.0)
    wall = time.time() - t
    if s.get("error") or not s.get("has_results"):
        raise SystemExit(f"{name}: did not solve: {s}")
    res = d.call("study_results", study=sid)

    def v(k):
        x = res.get(k)
        return x.get("value") if isinstance(x, dict) else x
    vm = v("max_von_mises_mpa")
    out = {"study": name, "solver": res.get("solver") or solver,
           "wall_s": round(wall, 1), "nodes": res.get("nodes"),
           "elements": res.get("elements"),
           "dof": (res.get("nodes") or 0) * 3, "mesh_mm": mesh,
           "material": material, "max_von_mises_mpa": vm,
           "max_displacement_mm": v("max_displacement_mm"),
           "factor_of_safety": round(material["yield_mpa"] / vm, 2)
           if vm else None,
           "applied_total": res.get("applied_total"),
           "reaction_total": res.get("reaction_total")}
    print(f"   {name}: {out['solver']}, {wall:.0f} s, {out['nodes']} nodes, "
          f"vm {vm} MPa, FoS {out['factor_of_safety']}")
    cache[key] = out
    os.makedirs(os.path.dirname(CACHE), exist_ok=True)
    with open(CACHE, "w") as fh:
        json.dump(cache, fh, indent=1, default=_jsonable)
    return out


def faces_of(d):
    b = d.call("list_elements")["bodies"]
    if len(b) != 1:
        raise SystemExit(f"expected one body, got {len(b)}")
    return b[0]["faces"]


def bore_face(faces, centre_xz, r):
    c = [f for f in faces if f.get("kind") == "cylinder"
         and (f.get("radius") is None or abs(f["radius"] - r) < 0.05)]
    if not c:
        raise SystemExit(f"no bore of r {r}")
    # a full bore's centroid lies on its axis
    return min(c, key=lambda f: math.hypot(f["centroid"][0] - centre_xz[0],
                                           f["centroid"][2] - centre_xz[1])
               )["name"]


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    FSS.add_args(ap)
    ap.add_argument("--save", default=os.path.join(OUT, "controls.lob"))
    args = ap.parse_args()
    rec = Receipt()
    rules = []
    extra = []
    cache = {}
    if os.path.exists(CACHE):
        try:
            cache = json.load(open(CACHE))
        except ValueError:
            cache = {}
    d = Client(port=args.port, timeout=900.0)

    with rec.step("design (steering, pedals, seat, firewall, restraint)"):
        g = F.design()
        F.place_templates(g)
        L = g.lay
        st, pd, se, fw, hr, rm = C.cockpit(g)
        rec.r["steering"] = {
            "wheel_centre_xz": st["W"], "upper_ujoint_xz": st["J1"],
            "lower_ujoint_xz": st["J2"], "rack_centre_xz": st["rack"],
            "joint_angle_deg": round(st["alpha_deg"], 2),
            "joint_limit_deg": C.UJ_MAX_DEG,
            "shaft_angles_below_horizontal_deg": [round(a, 2) for a in
                                                  st["theta_deg"]],
            "arrangement": "W: both joints in the centre plane at equal "
            "angles, yokes phased: the second joint cancels the first's "
            "speed fluctuation (constant velocity)",
            "intermediate_len_mm": round(st["inter_len"], 1),
            "pinion": st["pinion"],
            "rack_travel_lock_mm": round(st["rack_travel_lock_mm"], 2),
            "wheel_angle_at_lock_deg": round(st["wheel_lock_deg"], 1),
            "lock_to_lock_deg": round(st["lock_to_lock_deg"], 1),
            "road_wheel_lock_deg": st["road_wheel_lock_deg"],
            "ratio_to_mean_road_wheel": round(st["ratio"], 2),
            "hands_limit_deg": C.STEER_HANDS_MAX_DEG,
            "source": "rack centre and lock travel: fs_hardpoints.json "
            "(suspension phase); wheel: fs_templates.steering_wheel"}
        rec.r["pedals"] = {k: pd[k] for k in (
            "aip_x", "bulkhead_rear_x", "pivot", "face", "bar",
            "arm_driver_mm", "arm_mc_mm", "ratio", "line_bar_1_5g",
            "bar_wall_mm",
            "bore_rows", "bore_in", "bore_area_mm2", "pedal_n_1_5g",
            "line_bar_at_2kn", "mc_front_x", "noncrush_gap_mm")}
        rec.r["pedals"]["master_cylinder"] = C.MC
        rec.r["pedals"]["pedal_force_target_n"] = C.PEDAL_FORCE_TARGET
        rec.r["pedals"]["how"] = (
            "ratio = the foot force's lever about the pivot (the push from "
            "Percy's hip to the pad face) over the MC axis's (the bar 30 "
            "mm over the pivot, the least the bores leave); bore = the "
            "largest Tilton 76-series bore whose pedal force for 41.3 bar "
            "(corner.json, 1.5 g) in both circuits is within the target")
        rec.r["seat"] = {"profile": se["profile"], "lowest_z": se["lowest_z"],
                         "shell_mm": S.SEAT_SHELL_MM,
                         "layup": {"skin_mm": C.SEAT_SKIN,
                                   "foam_mm": C.SEAT_FOAM}}
        rec.r["firewall"] = fw
        rec.r["head_restraint"] = hr
        rec.r["rack_mount"] = rm
        rec.r["seat"]["top_z"] = round(se["top_z"], 1)
        rec.r["seat"]["shoulder_top_z"] = round(se["shoulder_top_z"], 1)
        rec.r["seat"]["half_width"] = se["half_width"]
        if st["wheel_lock_deg"] > C.STEER_HANDS_MAX_DEG:
            raise SystemExit(f"wheel at lock {st['wheel_lock_deg']:.0f} deg "
                             f"past {C.STEER_HANDS_MAX_DEG:.0f}")
        if st["alpha_deg"] > C.UJ_MAX_DEG:
            raise SystemExit(f"U-joint angle {st['alpha_deg']:.1f} deg over "
                             f"the {C.UJ_MAX_DEG} limit")

    d.call("new_project")
    d.call("rename_part", part=d.call("list_parts")["parts"][0]["name"],
           new_name="scratch")
    with rec.step("steering parts"):
        build_steering(d, st)
    with rec.step("pedal box, master cylinders"):
        build_pedals(d, pd, L)
    with rec.step("seat, firewall, head restraint"):
        build_seat(d, se)
        build_firewall(d, fw, g)
        build_head_restraint(d, hr)
        build_rack_mount(d, rm)
    with rec.step("reference bodies (Percy, AIP, TSAC, frame members)"):
        refs = build_refs(d, g, pd, rec, rm)

    mats = {"Steering wheel": "carbon_fibre", "Steering column": "steel",
            "Brake pedal": "aluminum_6082_t6", "Pedal box":
            "aluminum_6061_t6", C.MC_PART: "aluminum_6061_t6",
            C.RES_PART: "plastic_black", C.RES_HOSE_PART: "rubber",
            C.BAR_PART: "steel",
            "Seat": "carbon_fibre",
            "Firewall insulator (FR4, driver side)": "epoxy",
            "Firewall aluminium (TS side)": "aluminum_6061_t6",
            "Head restraint pad": "rubber",
            "Head restraint support": "aluminum_6061_t6",
            "Rack mount": "aluminum_6061_t6"}
    with rec.step("geometry, materials, mass"):
        geo = {}
        for pn, mat in mats.items():
            d.call("set_active_part", part=pn)
            bodies = d.call("get_state")["bodies"]
            for i in range(len(bodies)):
                d.call("set_material", body=i, material=mat)
            C.body_materials(d, pn)
            cg = d.call("check_geometry")
            mp = d.call("mass_properties")
            geo[pn] = {"valid": cg.get("ok"), "bodies": len(bodies),
                       "material": mat,
                       "mass_kg_app": round(mp["total"]["mass_g"] / 1000.0, 3)
                       if "total" in mp else round(sum(
                           b["mass_g"] for b in mp["bodies"]) / 1000.0, 3),
                       "volume_mm3": round(sum(b["volume_mm3"]
                                               for b in mp["bodies"])),
                       "bbox_mm": mp["bbox_mm"],
                       "bodies_bbox": {b.get("name", str(i)): [
                           b.get("bbox_min"), b.get("bbox_max")]
                           for i, b in enumerate(bodies)}}
        # the seat and the pad are not solid: the app's mass reads the
        # solid; the receipt corrects by the layup
        v = geo["Seat"]["volume_mm3"]
        area = v / S.SEAT_SHELL_MM
        geo["Seat"]["mass_kg_layup"] = round(
            area * (C.SEAT_SKIN * 1550.0 + C.SEAT_FOAM * C.SEAT_FOAM_KG_M3)
            * 1e-9, 3)
        geo["Seat"]["mass_note"] = ("app mass is the 10 mm shell as solid "
                                    "CFRP; mass_kg_layup = area x (2 mm "
                                    "CFRP + 8 mm foam at 40 kg/m^3)")
        v = geo["Head restraint pad"]["volume_mm3"]
        geo["Head restraint pad"]["mass_kg_foam"] = round(v * 80e-9, 3)
        geo["Head restraint pad"]["mass_note"] = "foam at 80 kg/m^3 " \
            "(the app's 'rubber' stands in for its look only)"
        for pn, gg in geo.items():
            print(f"   {pn}: {gg['mass_kg_app']} kg, valid {gg['valid']}")
        rec.r["parts"] = geo

    with rec.step("assembly and requirements"):
        d.call("add_assembly", name="Cockpit")
        d.call("set_active_part", part="Cockpit")
        occ = {}
        for key, pn in list(refs.items()) + [(k, k) for k in mats]:
            occ[key] = d.call("add_occurrence", part=pn, name=pn,
                              fixed=True)["id"]
        for pn in C.TWICE:
            occ[pn + " 2"] = d.call(
                "add_occurrence", part=pn, name=pn + " 2", fixed=True,
                transform=C.second_placement(pn))["id"]
        occ["mc_fwd"] = d.call(
            "add_occurrence", part=C.MC_PART,
            name="Master cylinder 10 mm forward (negative control)",
            fixed=True, transform={"position": [-10.0, 0.0, 0.0]})["id"]
        doc = [p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "Cockpit"][0]
        reqs = []

        def req(name, a, b, bound, rid, expect="pass", kind="clearance",
                mode="exact"):
            meas = {"kind": kind, "document": doc, "a": occ[a],
                    "b": occ[b]}
            if kind == "clearance":
                meas["mode"] = mode
            else:
                meas["expect"] = bound
            r = d.call("add_requirement", name=name, measure=meas,
                       bound=bound if kind == "clearance" else
                       {"kind": "pass"}, source=rid)
            if r.get("error"):
                raise SystemExit(f"{name}: {r}")
            reqs.append({"id": r.get("id"), "name": name, "rule": rid,
                         "expect": expect})
        least = lambda v: {"kind": "at_least", "value": v}   # noqa: E731
        req("T 3.20.1 master cylinders >= 25 mm behind the AIP",
            C.MC_PART, "aip", least(25.0), "T 3.20.1")
        req("T 3.20.1 reservoirs >= 25 mm behind the AIP",
            C.RES_PART, "aip", least(25.0), "T 3.20.1")
        req("T 3.20.1 pedals >= 25 mm behind the AIP", "Brake pedal",
            "aip", least(25.0), "T 3.20.1")
        req("T 3.20.1 pedal box >= 25 mm behind the AIP", "Pedal box",
            "aip", least(25.0), "T 3.20.1")
        req("T 3.20.1 master cylinders 10 mm forward (negative control)",
            "mc_fwd", "aip", least(25.0), "T 3.20.1", "fail")
        req("pedal box clear of the footwell members", "Brake pedal",
            "footwell", least(1.0), "fit")
        req("master cylinders clear of the footwell members",
            C.MC_PART, "footwell", least(1.0), "fit")
        req("pedal box tray on the lower rails (not into them)",
            "Pedal box", "footwell", "not_clashing", "fit", kind="contact")
        req("steering column clear of the cockpit members",
            "Steering column", "cockpit", "not_clashing", "fit (the "
            "support bracket sits on the front hoop's top bar)",
            kind="contact")
        req("steering column clear of the footwell members",
            "Steering column", "footwell", least(1.0), "fit")
        req("steering wheel clear of the cockpit members", "Steering wheel",
            "cockpit", least(1.0), "fit")
        req("T 4.3 Percy sits on the seat (touching, not into it)", "Seat",
            "percy", "not_clashing", "T 4.3.4", kind="contact")
        req("seat clear of the cockpit members", "Seat", "cockpit",
            "not_clashing", "fit (it sits on the seat cross)",
            kind="contact")
        req("T 5.7.2 helmet <= 25 mm from the head restraint",
            "Head restraint pad", "helmet", {"kind": "within", "min": 0.5,
                                             "max": C.HR_GAP_MAX + 0.5},
            "T 5.7.2 / T 4.3.4")
        req("head restraint support on the main hoop (not into it)",
            "Head restraint support", "cockpit", "not_clashing", "fit",
            kind="contact")
        req("firewall (insulator) clear of the main hoop", "Firewall "
            "insulator (FR4, driver side)", "cockpit", least(1.0), "fit")
        req("firewall (aluminium) clear of the TSAC", "Firewall aluminium "
            "(TS side)", "tsac", least(10.0), "T 4.8 / fit")
        req("Percy clear of the steering column", "Steering column",
            "percy", least(1.0), "T 4.3")
        req("seat clear of the firewall (its back trimmed at 50 deg)",
            "Seat", "Firewall insulator (FR4, driver side)", least(3.0),
            "fit")
        req("rack clamps on the rack's housing (touching, not into it)",
            "Rack mount", "rack_housing", "not_clashing", "fit",
            kind="contact")
        req("rack strip on the lower rails (touching, not into them)",
            "Rack mount", "footwell", "not_clashing", "fit", kind="contact")
        req("rack mount clear of Percy", "Rack mount", "percy", least(1.0),
            "T 4.3")
        res = d.request("check_requirements", {}, timeout=1800.0)
        rows = res.get("rows") or res.get("requirements") or []
        byid = {r.get("id"): r for r in rows}
        out = []
        for q in reqs:
            r = byid.get(q["id"], {})
            s = r.get("state")
            out.append({"name": q["name"], "rule": q["rule"], "state": s,
                        "value": r.get("value"), "expect": q["expect"],
                        "as_expected": s == q["expect"]})
            print(f"   {s!s:8s} {r.get('value')!s:>12.12s}  {q['name']}")
        rec.r["requirements"] = out

    def rq(sub):
        return [q for q in rec.r["requirements"] if sub in q["name"]]

    with rec.step("rules from the built parts (app bounding boxes)"):
        geo = rec.r["parts"]
        wb = geo["Steering wheel"]["bbox_mm"]
        fh_rear = L["x_fh"] + F.RH
        fh_top = L["z_fh_top"] + F.RH
        behind = wb["min"][0] - fh_rear
        rules.append(R.report("T 2.8.6", behind <= C.WHEEL_BEHIND_FH_MAX,
                              {"behind_mm": round(behind, 1)},
                              "the built wheel's forward-most surface "
                              "(app bbox; a round rim is the same at "
                              "every steering angle)", by="fs_controls"))
        rules.append(R.report("T 2.8.8", wb["max"][2] <= fh_top,
                              {"wheel_top_mm": round(wb["max"][2], 1),
                               "hoop_top_mm": round(fh_top, 1)},
                              "the built wheel's top (app bbox), round "
                              "rim: every angular position",
                              by="fs_controls"))
        nc = [q for q in rq("T 3.20.1") if q["expect"] == "pass"]
        rules.append(R.report("T 3.20.1", all(q["state"] == "pass"
                                              for q in nc) and
                              pd["mc_front_x"] >= pd["bulkhead_rear_x"],
                              {q["name"]: q["value"] for q in nc} |
                              {"mc_front_behind_bulkhead_rear_plane_mm":
                               round(pd["mc_front_x"]
                                     - pd["bulkhead_rear_x"], 1)},
                              "app clearances to the AIP body", by=
                              "fs_controls"))
        sb = geo["Seat"]["bbox_mm"]
        rules.append(R.report("T 4.6.1", sb["min"][2] >= L["lowest_inside"]
                              - 1e-6, {"seat_lowest_mm": round(sb["min"][2],
                                                               2),
                                       "lowest_sis_top_mm":
                                       L["lowest_inside"]},
                              "the built seat (app bbox)",
                              by="fs_controls"))
        band = {}
        for nm, bb in geo["Steering column"]["bodies_bbox"].items():
            if bb[0] and bb[1] and bb[1][0] > T.cross_section_x_end():
                if bb[0][2] >= st["xs_top"]:
                    continue        # over the template's top: not in it
                band[nm] = round(max(abs(bb[0][1]), abs(bb[1][1])), 2)
        worst = max(band.values())
        rules.append(R.report("T 4.2.1", worst <= C.STEER_BAND,
                              {"steering_half_width_mm": band},
                              "steering parts inside the template's 50 mm "
                              "band on the centreline (Fig. 11): the app's "
                              "bbox of each body", by="fs_controls"))
        extra.append({"id": "T 4.8.2", "summary": "the firewall covers "
                      "every line from the TS (TSAC) to the driver below "
                      "100 mm over the helmet's bottom (not in fs_rules)",
                      "result": "pass" if fw["rays"]["missed"] == 0
                      else "FAIL", "value": fw["rays"],
                      "how": "generator ray check (fs_controls."
                      "firewall_rays) against the outline the app builds; "
                      f"the driver spread +-{C.DRIVER_HALF_W:.0f} mm; "
                      "tube holes sealed by grommets"})
        extra.append({"id": "T 4.8.7", "summary": "TS firewall: 0.5 mm Al "
                      "on the TS side, an insulating fire-retardant non-"
                      "CFRP layer on the driver's (not in fs_rules)",
                      "result": "pass" if C.FW_AL >= C.FIREWALL_AL_MIN
                      else "FAIL",
                      "value": fw["layers"], "how": "as built; the 250 N "
                      "screwdriver test is a physical test"})
        hrd = rec.r["head_restraint"]
        pad = hrd["pad"]
        pad_ok = (pad["x"][1] - pad["x"][0] >= C.HR_PAD_MIN and
                  pad["y"][1] - pad["y"][0] >= C.HR_AREA_MIN and
                  pad["z"][1] - pad["z"][0] >= C.HR_AREA_MIN and
                  hrd["contact_edge_mm"] >= C.HR_EDGE_MIN)
        hq = rq("T 5.7.2")[0]
        extra.append({"id": "T 5.7.2", "summary": "head restraint: >= 40 "
                      "mm pad, >= 150 x 150, <= 25 mm from the helmet, "
                      "contact >= 50 mm from an edge (not in fs_rules)",
                      "result": "pass" if pad_ok and hq["state"] == "pass"
                      else "FAIL",
                      "value": {"pad_mm": [pad["x"][1] - pad["x"][0],
                                           pad["y"][1] - pad["y"][0],
                                           pad["z"][1] - pad["z"][0]],
                                "helmet_gap_mm_app": hq["value"],
                                "contact_edge_mm": hrd["contact_edge_mm"]},
                      "how": "app clearance helmet-pad; the rest as built"})
        rec.r["negative_controls"] = [{
            "control": "master cylinders 10 mm forward", "rule": "T 3.20.1",
            "value": rq("negative control")[0]["value"],
            "result": "FAIL (as it must)" if rq("negative control")[0][
                "state"] == "fail" else "DID NOT FAIL"}]

    RUN_STUDIES[0] = args.studies or args.check
    args.recompute = args.recompute and RUN_STUDIES[0]
    if True:
        with rec.step("T 6.1.10 brake pedal 2 kN, T 5.7.3 head restraint "
                      "890 N (static FEM)"):
            studies = []
            d.call("set_active_part", part="Brake pedal")
            fc = faces_of(d)
            fdir = pd["foot_dir"]
            pedal_sup = [{"type": "fixed",
                          "face": bore_face(fc, pd["pivot"],
                                            C.PIVOT_BORE / 2)},
                         {"type": "fixed",
                          "face": bore_face(fc, pd["bar"], C.BAR_BORE / 2)}]
            pad_face = plane_face(fc, [1.0, 0.0, 0.0],
                                    [pd["face"][0], C.BRAKE_Y,
                                     pd["face"][1]])
            pedal_load = [{"type": "force", "face": pad_face,
                           "magnitude": C.BRAKE_PEDAL_N,
                           "direction": [fdir[0], 0.0, fdir[1]]}]
            studies.append(dict(run_static(
                d, "T 6.1.10 brake pedal 2 kN", "Brake pedal", PEDAL_MESH,
                C.AL7075, pedal_sup, pedal_load, cache, args.recompute,
                [pd["pivot"], pd["face"], pd["bar"], C.PEDAL_W, C.PAD,
                 C.ARM_HALF]), rule="T 6.1.10",
                supports="pivot bore and balance-bar bore fixed (the MC "
                "pushrods react the bar; Pin supports would push the run "
                "to the CPU)", load="2 kN on the pad face along the "
                "driver's push (hip to pad)"))
            d.call("set_active_part", part="Head restraint support")
            fc = faces_of(d)
            hrp = hrd["plate"]
            front = plane_face(fc, [-1.0, 0.0, 0.0],
                                 [hrp["x"][0], 0.0, sum(hrp["z"]) / 2])
            hsup = []
            for b in hrd["brackets"]:
                hsup.append({"type": "fixed", "face": plane_face(
                    fc, [1.0, 0.0, 0.0], [b["x"][1], sum(b["y"]) / 2,
                                          sum(b["z"]) / 2])})
            hload = [{"type": "force", "face": front,
                      "magnitude": C.HEAD_RESTRAINT_N,
                      "direction": [1.0, 0.0, 0.0],
                      "region": {"center_mm": [hrp["x"][0], 0.0,
                                               hrd["pad"]["z"][1] - 10.0],
                                 "radius_mm": 40.0}}]
            studies.append(dict(run_static(
                d, "T 5.7.3 head restraint 890 N", "Head restraint support",
                HR_MESH, C.AL6061, hsup, hload, cache, args.recompute,
                [hrd["plate"], hrd["brackets"]]), rule="T 5.7.3",
                supports="the stand-offs' faces on the main hoop's V legs "
                "fixed", load="890 N rearward at the pad's top (the worst "
                "'any point': the most lever over the stand-offs)"))
            rec.r["studies"] = studies
        sp = rec.r["studies"][0]
        extra.append({"id": "T 6.1.10", "summary": "brake pedal and its "
                      "face carry 2 kN without failure (not in fs_rules)",
                      "result": FSS.UNCHECKED if sp.get("state") ==
                      FSS.UNCHECKED else "pass" if sp["factor_of_safety"]
                      and sp["factor_of_safety"] >= 1.0 else "FAIL",
                      "value": {"max_von_mises_mpa": sp["max_von_mises_mpa"],
                                "yield_mpa": C.AL7075["yield_mpa"],
                                "factor_of_safety": sp["factor_of_safety"],
                                "max_displacement_mm":
                                sp["max_displacement_mm"],
                                "solver": sp["solver"]},
                      "how": "app static study (7075-T6)"})
        sh = rec.r["studies"][1]
        r573 = R.report("T 5.7.3", sh["factor_of_safety"] is not None
                              and sh["factor_of_safety"] >= 1.0,
                              {"max_von_mises_mpa": sh["max_von_mises_mpa"],
                               "factor_of_safety": sh["factor_of_safety"],
                               "max_displacement_mm":
                               sh["max_displacement_mm"]},
                              "the restraint's plate and stand-offs (app "
                              "static study, 6061-T6); the hoop's side is "
                              "fs_frame_fem's", by="fs_controls")
        if sh.get("state") == FSS.UNCHECKED:
            r573["result"] = FSS.UNCHECKED
        rules.append(r573)
    extra.append({"id": "T 2.8.4", "summary": "steering free play <= 7 deg",
                  "result": "not checked", "note": "a property of the "
                  "built joints and rack, not of the model"})
    extra.append({"id": "T 6.1.13 / T 6.2 / T 11.8.4",
                  "summary": "regen-only first 90 % of pedal travel, BOTS, "
                  "two throttle return springs", "result": "not checked",
                  "note": "envelopes only (two spring envelopes and the "
                  "APPS sensors are modelled); the BOTS switch is not"})
    rec.r["rules"] = rules
    rec.r["extra_rules"] = extra
    rec.r["not_built"] = ["harness mounts: the frame phase models the "
                          "anchorages and their T 4.5.3 cases "
                          "(fs_frame_fem); no belt hardware here"]
    rec.r["friction"] = ["scratch/fs_ev/friction-controls-aero.md"]
    with rec.step("save"):
        rec.r["tab_folders"] = FF.file_tabs(d)
        d.call("save_project", path=args.save)
    rec.write(os.path.join(OUT, "controls.json"))


if __name__ == "__main__":
    main()
