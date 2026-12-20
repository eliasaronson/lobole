# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The suspension as assemblies in the app, and its kinematics read back.

One assembly per axle (`susp_front`, `susp_rear`): a fixed `chassis` part
standing in for the frame's pickups (fs_frame.py routes real nodes to the
same points), and per side the lower and upper wishbones, the upright (a
stand-in carrying the ball joints, the tie-rod/toe-link point and the
spindle; fs_corner.py builds the real one), the wheel and tire envelope,
the tie rod (front, to a rack on a slider) or toe link (rear, to the
chassis), the pushrod, the rocker, the damper as two bodies on a slider,
the ARB drop link and the ARB's arm. Every part is modelled at its static
place in the CAR frame (fs_spec) and placed at identity, so a sample's pose
maps a part's points straight to where they went.

Kinematic DOFs and how a study drives them:
  - heave: the left LCA's revolute, the right LCA following through a
    `linear` relation (mirror: ratio -1);
  - roll: the same driver, the right LCA through a second relation of
    ratio +1 (left up, right down);
  - steer (front): the rack's slider.
Configurations pick which relation is live (the other suppressed) and hold
the DOF a study does not drive: the rack at 0 for heave/roll, the LCA at
droop / static / bump for the three steer studies. The assembly's active
configuration is `corners free` (both relations suppressed, nothing held):
the base, with both live, asks lca_R = -lca_L and = +lca_L at once, so any
pose but rest settled between them with two relation errors. Free, each
corner moves on its own wishbone (a pose of the car, a display pose of
four travels); a study names the coupling it needs.

What the app returns per sample (`include_poses`) is turned into camber,
toe, roll centre, motion ratio, ARB twist and the anti numbers HERE
(fs_hardpoints' definitions, the same code path) and compared with the
python solution at the same wheel travel: the app is the check.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import fs_hardpoints as H
import fs_dynamics as DY  # noqa: E402
import fs_mount as M  # noqa: E402
import vendor_step as VS  # noqa: E402
import susp_hardware as HW  # noqa: E402
import fs_spec as S  # noqa: E402
import fs_skeleton as SK  # noqa: E402
from _lib import arc_through  # noqa: E402

# --- tubes and envelopes --------------------------------------------------
# The joints are bought parts (susp_hardware: ISO 12240 bearings and rod
# ends, ISO 4017 bolts); what is built here is what the team welds and
# machines round them.
# Tubes: 4130 chromoly, the FS norm for wishbones and pushrods.
WISHBONE_TUBE = (15.88, 0.89)     # 5/8" x 0.035" (tube stock tables)
UCA_TUBE = (12.7, 0.89)           # 1/2" x 0.035", the upper wishbones'
#                                   legs (they carry 0.5-1.4 kN; Euler at
#                                   300 mm 13 kN): at 5/8 the front upper
#                                   rear leg, swept back to its pivot on the
#                                   front hoop, came within 2 mm of the rim
#                                   in droop (the stage's 3 mm clearance)
PUSHROD_TUBE = (15.88, 1.24)      # 5/8" x 0.049": the pushrod buckles first
TIE_ROD_TUBE = (12.7, 1.24)       # 1/2" x 0.049"
DROP_LINK_TUBE = (10.0, 1.5)      # the M6 drop link: a 10 x 1.5 tube
# the bars: solid 4130 rounds, their diameter per axle fs_dynamics.SETUP's
# (a 5/8 x 0.065 tube was 4-9x what the balance needs)
ARB_JOURNAL_D = 15.0              # the bar's end, turned to the 61802's bore
ARB_ARM_D = 12.0
RACK_D = 20.0                     # the rack bar
RACK_HOUSING = (40.0, 5.0)        # a rack housing's OD / wall (envelope)
# Damper: Öhlins TTX25 MkII envelope (fs_hardpoints: 200 eye-to-eye
# extended, 57 stroke); body ~50 across with its piggy-back, shaft 12; its
# eyes carry a GE 8 E each (susp_hardware).
DAMPER_BODY_D = 50.0               # the envelope the layout was cleared on
DAMPER_BODY_L = 105.0
DAMPER_SHAFT_D = 12.0
DAMPER_EYE_LUG_D = 8.0
# The damper as drawn (Öhlins publishes 200 / 57 mm and 394 g without the
# spring; the diameters are ESTIMATES read off the product photographs,
# inside the 50 mm envelope the layout was cleared on): the head with the
# compression and rebound adjusters, the twin-tube body, the threaded
# spring collar; the shaft with its bump rubber and the lower spring
# seat. The spring: Hyperco 09.03.FS300 (300 lbf/in, the FSAE TTX25's,
# Essex Parts), its ID 36 and wire 5 mm ESTIMATED, 84 mm installed
# (6.5 turns: solid at 33, so the damper's travel never binds it).
DAMPER = {"head_d": 46.0, "head_l": 18.0, "body_d": 33.0, "collar_d": 46.0,
          "collar_l": 6.0, "seat_d": 46.0, "seat_t": 4.0, "seat_at": 45.0,
          "bump_d": 20.0, "bump_l": 10.0, "spring_id": 36.0,
          "spring_wire": 5.0, "spring_l": 84.0}
# The lower seat 45 mm from the rocker's eye: the pushrod passes 20 mm
# (rear) and 30 mm (front) from the damper's axis 25-38 mm from that eye,
# where only the 12 mm shaft fits (fs_hardpoints' rocker layout)
# The wheel is the bought one (corner_wheel: Hoosier on Keizer shells, our
# centre), one part placed at all four corners.

SIDES = ("L", "R")


def mir(p, side):
    p = np.asarray(p, float)
    return p if side == "L" else p * np.array([1, -1, 1.0])


def any_perp(z):
    z = H.unit(np.asarray(z, float))
    a = np.array([0, 0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0, 0])
    x = a - z * (a @ z)
    return H.unit(x)


def L(v):
    return [float(c) for c in v]


class Builder:
    """Parts from rods, extrusions and frames, through the raw client."""

    def __init__(self, d):
        self.d = d
        # the skeleton: {axle: points} (fs_skeleton), the anchors of each
        # part that stands on them, and the active part's
        self.skel = {}
        self.anchors = {}
        self.bind = None

    def _add(self, feature, what):
        if self.bind is not None:
            feature = self.bind.rewrite(feature)
        r = self.d.call("add_feature", feature=feature)
        failed = (r.get("regen") or {}).get("failed")
        if r.get("error") or failed:
            raise SystemExit(f"{what}: {failed or r}")
        return r

    def part(self, name, axle=None, anchors=None):
        """A new part, active. With `anchors` ([(point, side)]) its shape
        stands on the skeleton's variables (fs_skeleton.Anchors)."""
        self.d.call("add_part", name=name)
        self.bind = None
        if anchors:
            self.stand_on(name, axle, anchors)
        return name

    def stand_on(self, name, axle, anchors):
        """From here on the active part's features stand on `anchors`."""
        self.bind = self.anchors[name] = SK.Anchors(
            self.d, axle, self.skel[axle], anchors)

    def activate(self, name):
        self.d.call("set_active_part", part=name)
        self.bind = self.anchors.get(name)

    def frame(self, name, origin, z, x=None):
        z = H.unit(np.asarray(z, float))
        x = any_perp(z) if x is None else H.unit(np.asarray(x, float))
        return self._add({"type": "Frame", "name": name, "kind": "explicit",
                          "origin": L(origin), "z_axis": L(z),
                          "x_axis": L(x)}, "frame " + name)["id"]

    def rod(self, name, a, b, od, wall=0.0):
        a, b = np.asarray(a, float), np.asarray(b, float)
        p = self._add({"type": "Curve3D", "name": name + " CL",
                       "kind": "bent_path", "radius": 2.0 * od,
                       "points": [L(a), L(b)]}, name + " path")
        return self._add({"type": "Pipe", "name": name,
                          "path_id": p["id"], "outer_diameter": float(od),
                          "wall_thickness": float(wall)}, name)["id"]

    def extrude(self, name, origin, normal, u, ents, dist):
        sk = self._add({"type": "Sketch", "name": name + " sketch",
                        "plane": {"origin": L(origin), "normal": L(normal),
                                  "uAxis": L(u)},
                        "entities": ents}, name + " sketch")
        return self._add({"type": "Extrude", "name": name,
                          "sketch_id": sk["id"], "distance": float(dist),
                          "mode": "new_body"}, name)["id"]

    def ring(self, name, c, axis, od, idia, width):
        """An annulus centred on c along axis (analytic cylinders, so a
        bearing's ring sits on its bore exactly)."""
        axis = H.unit(np.asarray(axis, float))
        ents = [{"type": "circle", "center": [0.0, 0.0], "radius": od / 2}]
        if idia > 0:
            ents.append({"type": "circle", "center": [0.0, 0.0],
                         "radius": idia / 2})
        return self.extrude(name, np.asarray(c, float) - axis * width / 2,
                            axis, any_perp(axis), ents, width)

    def cyl(self, name, a, b, d, bore=0.0):
        """A solid (or bored) cylinder from a to b, analytic."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        ax = H.unit(b - a)
        ents = [{"type": "circle", "center": [0.0, 0.0], "radius": d / 2}]
        if bore > 0:
            ents.append({"type": "circle", "center": [0.0, 0.0],
                         "radius": bore / 2})
        return self.extrude(name, a, ax, any_perp(ax), ents,
                            float(np.linalg.norm(b - a)))

    def boolean(self, name, target, tool, op):
        return self._add({"type": "Boolean", "name": name, "target_id": target,
                          "tool_id": tool, "op": op}, name)["id"]

    def ear(self, name, c, axis, s0, t, r_eye, hole_d, toward, reach,
            sgn=None, end_half=None):
        """One ear of a clevis or tab: a plate square to `axis`, from s0
        (its face nearer the joint's centre plane, signed along axis) out
        by t; an eye of radius r_eye round c with the bolt's hole, and a
        neck of the eye's width `reach` mm toward `toward` (in its plane)."""
        axis = H.unit(np.asarray(axis, float))
        sg = sgn if sgn is not None else (1.0 if s0 >= 0 else -1.0)
        n = axis * sg
        w = HW.perp(toward, axis)
        o = np.asarray(c, float) + axis * s0
        # 2D: u along w, v = n x w; the neck at least the eye's radius
        # long, so the outline holds the bolt's hole whatever the tube
        r = r_eye
        reach = max(reach, r_eye)
        # the neck tapers to `end_half` at its end: an end wider than the
        # tube it is coped to left a horn of plate either side of it
        rh = r if end_half is None else min(r, end_half)
        P1, P2, P3, P4 = (0.0, r), (reach, rh), (reach, -rh), (0.0, -r)
        v = np.cross(n, w)
        # the arc's middle on the far side from the neck
        ents = [_line(P1, P2), _line(P2, P3), _line(P3, P4),
                arc_through(P4, (-r, 0.0), P1)]
        if hole_d > 0:
            ents.append({"type": "circle", "center": [0.0, 0.0],
                         "radius": hole_d / 2})
        del v
        return self.extrude(name, o, n, w, ents, t)

    def slab(self, name, o, axis, depth, w, u0, u1, half, half1=None):
        """A block from o along axis by depth: in its plane u along w from
        u0 to u1, v across +-half at u0 and +-half1 at u1 (a web across a
        clevis's gap, tapering as the ears' necks do)."""
        axis = H.unit(np.asarray(axis, float))
        w = HW.perp(w, axis)
        h1 = half if half1 is None else half1
        ents = [_line((u0, half), (u1, h1)), _line((u1, h1), (u1, -h1)),
                _line((u1, -h1), (u0, -half)),
                _line((u0, -half), (u0, half))]
        return self.extrude(name, o, axis, w, ents, depth)

    def keep_off(self, name, hollow, tube, wall):
        """`hollow` (a cutting tool) less the tube grown by `wall`: a
        hollow cut with it leaves at least `wall` of plate round the tube's
        cope (a box hollowed into the cope opened a sliver of a window
        into it). A tool the tube misses is returned as it was."""
        a, b, od = tube
        ext = H.unit(b - a) * 80.0
        k = self.rod(name, a - ext, b + ext, od + 2.0 * wall)
        try:
            return self.boolean(name + " off", hollow, k, "subtract")
        except SystemExit:
            self.d.call("delete_feature", feature_id=k)
            return hollow

    def blind_bore(self, name, body, c, axis, s0, s1, d):
        """A hole of diameter d along axis through c from s0 to s1 (signed
        along it), cut from body."""
        axis = H.unit(np.asarray(axis, float))
        c = np.asarray(c, float)
        t = self.cyl(name, c + axis * s0, c + axis * s1, d)
        return self.boolean(name + " cut", body, t, "subtract")

    def tap(self, name, c, axis, s0, s1, size):
        """A tapped Hole feature along axis from s0 to s1 in the active part."""
        axis = H.unit(np.asarray(axis, float))
        c = np.asarray(c, float)
        u = any_perp(axis)
        o = c + axis * s0
        sk = self._add({"type": "Sketch", "name": name + " sketch",
                        "plane": {"origin": L(o), "normal": L(-axis),
                                  "uAxis": L(u)},
                        "entities": [{"type": "circle", "center": [0.0, 0.0],
                                      "radius": 1.0}]}, name + " sketch")
        depth = float(s1 - s0)
        return self._add({"type": "Hole", "name": name, "hole_kind": "simple",
                          "sketch_id": sk["id"], "depth": depth,
                          "thread_depth": depth, "drill_point_deg": 180.0,
                          "fit": {"thread": size, "kind": "tapped"}}, name)["id"]

    def member_cut(self, name, tube, path=None):
        """The frame member a tab is welded to, as a cutting tool: its own
        polyline at its bend radius when known (the tube as the frame
        bends it), else its straight segment run on 80 mm each way."""
        a, b, od = tube
        if path is None or len(path[0]) < 2:
            ext = H.unit(b - a) * 80.0
            return self.rod(name, a - ext, b + ext, od)
        pts = [np.asarray(p, float) for p in path[0]]
        pts[0] = pts[0] - H.unit(pts[1] - pts[0]) * 20.0
        pts[-1] = pts[-1] + H.unit(pts[-1] - pts[-2]) * 20.0
        p = self._add({"type": "Curve3D", "name": name + " CL",
                       "kind": "bent_path", "radius": float(path[1]),
                       "points": [L(x) for x in pts]}, name + " path")
        return self._add({"type": "Pipe", "name": name,
                          "path_id": p["id"], "outer_diameter": float(od),
                          "wall_thickness": 0.0}, name)["id"]

    def short(self, a, b, cut):
        """b moved `cut` mm toward a: a rod that stops at a housing."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        return b - H.unit(b - a) * cut


def _line(a, b):
    return {"type": "line", "a": [float(a[0]), float(a[1])],
            "b": [float(b[0]), float(b[1])]}


def corner_geometry(axle):
    """The search's corner, with the hardpoints moved in the app and pulled
    back (fs_skeleton --pull) put over it."""
    sol = H.load()["solution"][axle]
    return SK.with_moves(axle, H.corner(axle, sol))


# --- the frame's tubes near the axle (the tabs are welded to them) ----------
_FRAME = []


def frame_graph():
    if not _FRAME:
        import contextlib
        import io
        import fs_frame as F
        with contextlib.redirect_stdout(io.StringIO()):
            _FRAME.append(F.design())
    return _FRAME[0]


def _seg_near(p, a, b):
    a, b, p = (np.asarray(x, float) for x in (a, b, p))
    ab = b - a
    t = float(np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0))
    q = a + t * ab
    return float(np.linalg.norm(p - q)), q, a, b


def nearest_tube(p):
    """The welded, structural member a tab at p is welded to (fs_frame's
    own choice, _reach: never a bolted member or a floor diagonal), and the
    straight segment of it nearest p: (member, point on axis, a, b)."""
    import fs_frame as F
    g = frame_graph()
    _, m = F._reach(g, [float(v) for v in p])
    pts = m["points"]
    best = min((_seg_near(p, pts[i], pts[i + 1]) for i in range(len(pts) - 1)),
               key=lambda r: r[0])
    return m, best[1], best[2], best[3]


FORK_REACH = 100.0      # mm: a bolted joint's node this near a tab's point


def fork_cut(B, key, j, bodies):
    """The tab cut round the forks of the frame's bolted joints near it
    (fs_lugs): welded on the frame beside them, as it is cut round the
    tubes. (The rear rocker's pivot tab stood 86 mm3 in the rear top
    cross's fork at the node they share.)"""
    import fs_lugs as LG
    near = [(jj, s_b) for jj, s_b in LG.laid()
            if np.linalg.norm(np.asarray(jj["p"]) - j["c"]) < FORK_REACH]
    if not near:
        return bodies
    out = []
    for i, body in enumerate(bodies):
        for jj, s_b in near:
            for t in LG.fork_tools(B.extrude, jj, s_b,
                                   f"{key} fork {jj['name']} {i}"):
                body = B.boolean(f"{key} fork cut {i}", body, t,
                                 "subtract")
        out.append(body)
    return out


def frame_members_near(points, reach=160.0, bolted=False):
    """Every welded member (and with `bolted` the bolted ones too) with a
    straight segment within `reach` of any of `points`: (name, a, b, od,
    wall) per segment."""
    import fs_frame as F
    g = frame_graph()
    out = []
    for m in g.members:
        if F.is_bolted(m) and not bolted:
            continue
        pts = m["points"]
        for i in range(len(pts) - 1):
            if any(_seg_near(p, pts[i], pts[i + 1])[0] < reach
                   for p in points):
                out.append((f"{m['name']} {i}", np.asarray(pts[i], float),
                            np.asarray(pts[i + 1], float), m["od"],
                            m.get("wall", 1.0)))
    return out


# --- the bought rows, read from the app's tables (never typed here) ---------
_ROWS = {}


def rows(d):
    if not _ROWS:
        for r in d.call("list_spherical_bearings")["bearings"]:
            _ROWS[r["designation"]] = dict(r, kind="spherical")
        for r in d.call("list_rod_ends")["rod_ends"]:
            _ROWS[r["designation"]] = dict(r, kind="rod_end")
        for r in d.call("list_bearings")["bearings"]:
            _ROWS[r["designation"]] = dict(r, kind="ball")
    return _ROWS


def bolt_size(row):
    return {6.0: "M6", 8.0: "M8", 12.0: "M12"}[float(row["d_mm"])]


R_EYE = {"M6": 8.5, "M8": 10.0, "M12": 12.5}
BOSS_D = {"M6": 9.0, "M8": 12.0, "M12": 14.4}


def near_cut(B, name, e, c, ax, tube, keep, r_eye, half_s=40.0):
    """Cut a tube that is NOT the tab's own out of tab body `e`, with its
    shadow: the tube's footprint over the tab's thickness and everything
    beyond it seen from the bolt, so no hook or point of plate is left
    standing behind a tube that clips a corner (a plain cylinder cut left
    one). Falls back to the plain cylinder where the shadow would reach the
    eye or cross the neck toward the tab's own tube (`keep`, a direction
    from the bolt)."""
    a, b, od = tube
    # 3 mm clear of a tube the tab is not welded to: at a node the
    # tubes' crevice otherwise kept an island of plate between them
    od = od + 6.0
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = any_perp(ax)
    v = np.cross(ax, u)
    du = H.unit(b - a)
    p1 = any_perp(du)
    p2 = np.cross(du, p1)
    pts = []
    n = max(2, int(np.linalg.norm(b - a) / 2.0))
    for t in np.linspace(0.0, 1.0, n):
        o = a + (b - a) * t
        for k in range(24):
            ph = 2 * math.pi * k / 24
            q = o + od / 2 * (math.cos(ph) * p1 + math.sin(ph) * p2) - c
            if abs(float(q @ ax)) <= half_s:
                pts.append(np.array([float(q @ u), float(q @ v)]))
    ok = bool(pts)
    if ok:
        P = np.array(pts)
        r = np.linalg.norm(P, axis=1)
        kd = np.array([float(keep @ u), float(keep @ v)])
        kd /= max(np.linalg.norm(kd), 1e-9)
        ang = np.degrees(np.arccos(np.clip(P @ kd / np.maximum(r, 1e-9),
                                           -1, 1)))
        # the neck's half-width seen from the bolt, at the footprint
        ok = r.min() > r_eye + 2.0 and ang.min() > math.degrees(
            math.atan2(r_eye + 2.0, max(r.min(), 1.0)))
    if not ok:
        t_ = B.rod(f"{name}", a, b, od)
        return B.boolean(f"{name} cut", e, t_, "subtract")
    far = [q + q / np.linalg.norm(q) * 80.0 for q in pts]
    hull = _hull2([tuple(q) for q in pts + far])
    ents = [_line(hull[i], hull[(i + 1) % len(hull)])
            for i in range(len(hull))]
    t_ = B.extrude(f"{name} shadow", c - ax * half_s, ax, u, ents,
                   2 * half_s)
    return B.boolean(f"{name} cut", e, t_, "subtract")


def clevis(B, name, jt, row, ear_t, toward, reach, tube=None, tubes=(),
           path=None, avoid=None):
    """The two ears of a clevis (or a frame tab) round joint `jt`, the
    bosses its ball bears on, and -- for a tab -- cut to the tube it is
    welded to (`tube` = (a, b, od), `path` = (the member's points, its bend
    radius)): each ear's neck runs to where that tube's axis crosses the
    ear's plane (`_to_tube`), and the tube and every tube near it are cut
    out of it, so the ear ends ON the tube's surface, coped to it.

    An ear whose plane misses the tube (the tube lies along the bolt, past
    one ear but short of the other) cannot reach it in its own plane: the
    two ears are then joined by a web across the gap on the tube's side, a
    4 mm plate saddled on the tube, and the far ear is welded to the web
    (a U-bracket of plate, as a shop bends or welds one)."""
    c, ax = jt["c"], jt["axis"]
    size = bolt_size(row)
    gap = jt["gap_mm"]
    ids = []
    targets = {}
    if tube is not None:
        for sg in (1.0, -1.0):
            targets[sg] = _to_tube(c, ax, sg * (gap / 2 + ear_t / 2), tube,
                                   path, avoid)
        if all(t is None for t in targets.values()):
            raise SystemExit(f"{name}: neither ear's plane meets its tube")
        reached = [t for t in targets.values() if t is not None]
    for sg in (1.0, -1.0):
        if tube is not None:
            toward, reach = targets[sg] or reached[0]
        rr, eh = (reach, None) if tube is None else \
            _neck_end(reach - 1.0, tube[2] / 2)
        e = B.ear(f"{name} ear {'+' if sg > 0 else '-'}", c, ax,
                  sg * gap / 2, ear_t, R_EYE[size], row["d_mm"], toward,
                  rr, end_half=eh)
        half_ball = row["B_mm"] / 2
        if gap / 2 - half_ball > 0.05:
            bo = B.cyl(f"{name} boss {'+' if sg > 0 else '-'}",
                       c + ax * sg * half_ball, c + ax * sg * (gap / 2 + 0.5),
                       BOSS_D[size], bore=row["d_mm"])
            e = B.boolean(f"{name} ear+boss {'+' if sg > 0 else '-'}", e, bo,
                          "union")
        ids.append(e)
    if tube is not None and len(reached) == 1:
        w, rch = reached[0]
        r_t = tube[2] / 2
        r_house = (row["D_mm"] + 2 * HW.HOUSING_WALL) / 2
        u0 = max(r_house + 3.0, rch - 1.0 - r_t - HW.TAB_T)
        if u0 > rch - 3.0:
            raise SystemExit(f"{name}: the tube is {rch - 1:.1f} mm from the "
                             f"bolt, inside the housing's swing; no web fits")
        # (its outline the ears' own: the eye's half-width tapering to the
        # neck's end at the tube; a web of the eye's width all the way left
        # steps and slivers of plate where the tube was cut out of it)
        rr_w, eh_w = _neck_end(rch - 1.0, r_t)
        if rr_w < u0 + 3.0:
            rr_w = rch
        r_e = R_EYE[size]

        def half_at(u):
            return r_e + (min(eh_w, r_e) - r_e) * min(u, rr_w) / max(rr_w,
                                                                     1.0)
        web = B.slab(f"{name} web", c - ax * (gap / 2 + ear_t), ax,
                     gap + 2 * ear_t, w, u0, rr_w, half_at(u0),
                     half_at(rr_w))
        e = B.boolean(f"{name} ear + web", ids[0], web, "union")
        e = B.boolean(f"{name} ears + web", e, ids[1], "union")
        ids = [e]
        jt["tab_web"] = True
    out = []
    for k, e in enumerate(ids):
        tag = f"{k}" if len(ids) > 1 else "w"
        if tube is not None:
            t_ = B.member_cut(f"{name} tube {tag}", tube, path)
            e = B.boolean(f"{name} cut 0 {tag}", e, t_, "subtract")
        for i, tb in enumerate(tubes, start=1):
            e = near_cut(B, f"{name} tube {i} {tag}", e, c, ax, tb,
                         H.unit(np.asarray(reached[0][0] if tube is not None
                                           else toward, float)),
                         R_EYE[size], gap / 2 + ear_t + 2.0)
        out.append(e)
    return out


BOX_NEAR_T = 13.0     # a box bracket's near ear: the bolt is tapped into it
#                       through its boss (at 10 the dampers' M8s held 7 mm
#                       of thread, under the 1 d a screw needs)


def rocker_mount(B, name, jt, row, a_q, q, tube, tubes, jb=None):
    """The rocker's pivot mount, on the tube's side of the rocker only: a
    block from 1 mm beside the rocker's plate out to the tube (the eye
    round the pin and a neck tapering to its cope, `_neck_end`), hollowed
    to a box beyond its 12 mm face and closed short of the tube, the
    spacer boss to the bearings' inner rings, every tube near it cut out
    of it. The pin is tapped through the boss into the face."""
    c, ax = jt["c"], jt["axis"]
    sg = 1.0 if a_q >= 0 else -1.0
    face = HW.MOUNT_FACE
    w = (q - c) - ((q - c) @ ax) * ax
    reach = float(np.linalg.norm(w))
    if reach < 1.0:
        w, reach = any_perp(ax), 0.0
    depth = max(abs(a_q) - face, 0.0) + tube[2] + 1.0
    rr, eh = _neck_end(reach, tube[2] / 2)
    e = B.ear(f"{name} block", c, ax, sg * face, depth, 14.5, 0.0,
              w, rr, sgn=sg, end_half=eh)
    # the pin's tapped hole: from the bearing's face through the spacer
    # boss into the face (12 mm, the hollow box beyond it), drawn back
    # wherever the tube passes nearer than the thread's crests and 1.5 mm
    # of wall; refused when that leaves under 1 d of thread
    size = bolt_size(row)
    dia = float(size[1:])
    face_t = 12.0
    ta, tb_ = np.asarray(tube[0], float), np.asarray(tube[1], float)
    tdir = H.unit(tb_ - ta)

    def off_tube(sv):
        p = c + ax * sg * sv
        w_ = (p - ta) - ((p - ta) @ tdir) * tdir
        return float(np.linalg.norm(w_)) - tube[2] / 2

    # (`row` the bearing pair: its inner rings' outer faces +- B/2)
    ring = row["B_mm"] / 2.0
    s_tap = face + face_t - 0.5
    while s_tap > ring and off_tube(s_tap) < dia / 2 + 1.5:
        s_tap -= 0.5
    if s_tap - ring < dia + 0.5:
        raise SystemExit(f"{name}: the pin's {size} thread meets its tube "
                         f"{s_tap - ring:.1f} mm from the bearing's face, "
                         f"under {dia:.0f} mm deep")
    jt["tap_end_mm"] = float(s_tap)
    inner_d = depth - face_t
    if inner_d > 2.0:
        hol = B.ear(f"{name} box", c, ax, sg * (face + face_t), inner_d,
                    14.5 - HW.TAB_T, 0.0, w, rr - 3.0, sgn=sg,
                    end_half=_inner_end(14.5, eh, 14.5 - HW.TAB_T, rr,
                                        rr - 3.0))
        hol = B.keep_off(f"{name} box keep", hol, tube, HW.TAB_T)
        e = B.boolean(f"{name} hollow", e, hol, "subtract")
    # the spacer boss from the near bearing's inner ring to the face, its
    # outside within the ring's abutment band (the supplier's d_a), the
    # pin's thread through it
    da = (row.get("d_a_min_mm"), row.get("d_a_max_mm"))
    if None in da:
        raise SystemExit(f"{name}: {row['designation']} has no abutment "
                         f"band to size the spacer's shoulder by")
    bo = B.cyl(f"{name} spacer", c + ax * sg * ring,
               c + ax * sg * (face + 0.5), (da[0] + da[1]) / 2.0, bore=0.0)
    e = B.boolean(f"{name} +spacer", e, bo, "union")
    a, b, od = tube
    ext = H.unit(b - a) * 80.0
    t_ = B.rod(f"{name} tube 0", a - ext, b + ext, od)
    e = B.boolean(f"{name} cut 0", e, t_, "subtract")
    for i, tb in enumerate(tubes, start=1):
        e = near_cut(B, f"{name} tube {i}", e, c, ax, tb, w, 14.5,
                     face + depth + 2.0)
    if jb is not None:
        # the drop link's joint beside the plates (its bosses, its bolt's
        # head or nut) turns with the rocker past the mount's face: its
        # room over +-25 deg of the rocker is cut out of the mount
        # (one cut, the convex hull of the joint's 12 mm circle over the
        # swing: a cylinder every 5 deg left a scalloped edge with points)
        u = any_perp(ax)
        v = np.cross(ax, u)
        pts = []
        for ang in np.arange(-25.0, 25.01, 1.0):
            pb = H.rot_axis(jb["c"], c, ax, math.radians(float(ang)))
            q = pb - c
            for k in range(24):
                ph = 2 * math.pi * k / 24
                pts.append((float(q @ u) + 12.0 * math.cos(ph),
                            float(q @ v) + 12.0 * math.sin(ph)))
        hull = _hull2(pts)
        ents = [_line(hull[i], hull[(i + 1) % len(hull)])
                for i in range(len(hull))]
        o = c + ax * sg * (face - 1.0) if sg > 0 else c - ax * (face + 9.0)
        t_ = B.extrude(f"{name} drop link room", o, ax, u, ents, 10.0)
        e = B.boolean(f"{name} room", e, t_, "subtract")
    # (round the bolted joints' forks before the pin's thread is tapped:
    # cut after it, the block lost its thread)
    e = fork_cut(B, name, jt, [e])[0]
    B.tap(f"{name} pin hole", c, ax * sg, ring - 0.5, s_tap, size)
    return e


LEG_OF = {"lca_f": "lbj", "lca_r": "lbj", "uca_f": "ubj", "uca_r": "ubj"}


def _hull2(pts):
    """The convex hull of 2D points (Andrew's monotone chain), CCW."""
    P = sorted(set((round(float(x), 3), round(float(y), 3)) for x, y in pts))
    if len(P) < 3:
        return P

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for q in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(P):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], q) <= 0:
            hi.pop()
        hi.append(q)
    return lo[:-1] + hi[:-1]


EYE_BOLT_CLEAR = 2.5


def eye_bolt_notch(B, key, g, s, bodies):
    """The damper's rocker-eye bolt where it passes the upper wishbone's
    front pivot tab, cut out of the tab's ears with EYE_BOLT_CLEAR all
    round at full droop, ride height and full bump (the bolt with its
    nut and washers, fs_hardpoints.damper_eye_bolt: the front rocker's
    outrigger stands beside that tab, and no rocker the search found kept
    the bolt's end off the ear's plate where it runs in to its post).
    Returns the tab's bodies."""
    out = list(bodies)
    for k, tz in enumerate(H.TRAVEL_POSES):
        gp = g if tz == 0.0 else H.posed(g, tz)
        eb = H.damper_eye_bolt(gp)
        if eb is None:
            return out
        _, a, b, r = eb
        # (the rocker's damper arm and the outrigger plate beside the eye
        # too: the rocker grazed the ear's edge)
        for i, e in enumerate(list(out)):
            a_, b_, r_ = H.damper_arm(gp)
            cut = B.cyl(f"{key} arm cut {k} {i}", mir(a_, s), mir(b_, s),
                        2.0 * (r_ + EYE_BOLT_CLEAR))
            out[i] = B.boolean(f"{key} arm notch {k} {i}", e, cut,
                               "subtract")
        ou = H.unit(gp["RKU"]) * H._outrigger_u(gp)
        oa = gp["RKA"] + 0.58 * (gp["RKD0"] - gp["RKA"]) + ou
        ob = gp["RKD0"] + ou
        # (on past the eye by the plate's round end)
        ob = ob + H.unit(ob - oa) * 14.0
        for i, e in enumerate(list(out)):
            cut = B.cyl(f"{key} outrigger cut {k} {i}", mir(oa, s),
                        mir(ob, s), 2.0 * (9.0 + EYE_BOLT_CLEAR))
            out[i] = B.boolean(f"{key} outrigger notch {k} {i}", e, cut,
                               "subtract")
        # (past the bolt's own ends by its nut and thread's length either
        # way: the bolt the hardware placed runs on past the model's)
        e_ = H.unit(np.asarray(b, float) - np.asarray(a, float))
        a, b = np.asarray(a, float) - e_ * 15.0, np.asarray(b, float) + \
            e_ * 15.0
        nxt = []
        for i, e in enumerate(out):
            cut = B.cyl(f"{key} eye bolt cut {k} {i}", mir(a, s),
                        mir(b, s), 2.0 * (r + EYE_BOLT_CLEAR))
            nxt.append(B.boolean(f"{key} eye bolt notch {k} {i}", e, cut,
                                 "subtract"))
        out = nxt
    return out


def damper_body_notch(B, key, g, s, bodies):
    """The damper's body (fs_hardpoints.DAMPER_ENV: r 19.6 from 48 to 126
    mm off its frame eye) cut out of its own frame tab with 2 mm round it
    at full droop, ride height and full bump: with the damper moved along
    its eye's bolt (the rear's DOFF, held off the motor's rear end), the
    body grazed the tab's neck."""
    E = H.DAMPER_ENV
    out = list(bodies)
    for k, tz in enumerate(H.TRAVEL_POSES):
        gp = g if tz == 0.0 else H.posed(g, tz)
        F = np.asarray(gp["DMF"], float)
        down = H.unit(np.asarray(gp["RKD"], float) - F)
        # (from its head's start: the head, r 25, is the body's too)
        a, b = F + down * E["head"][0], F + down * E["body"][1]
        nxt = []
        for i, e in enumerate(out):
            cut = B.cyl(f"{key} body cut {k} {i}", mir(a, s), mir(b, s),
                        2.0 * (E["head"][2] + 1.0))
            nxt.append(B.boolean(f"{key} body notch {k} {i}", e, cut,
                                 "subtract"))
        out = nxt
    return out


def leg_notches(B, key, j, jb, bodies):
    """The wishbone's leg where it passes the tab's ears, cut out of them
    with 2 mm all round over the leg's swing (a static leg grazed the ears
    of the wide tabs the oblique legs need). One cut per side of the
    clevis: the convex hull, in the ear's plane, of the leg's surface
    inside that side's slab over the whole +-8 deg, so each ear gets one
    clean notch (a cylinder cut every few degrees left an M-shaped bite
    with hooked points between the cuts)."""
    c, ax = j["c"], j["axis"]
    gap = j["gap_mm"]
    rho = WISHBONE_TUBE[0] / 2.0 + 2.0
    u = any_perp(ax)
    v = np.cross(ax, u)
    ring = [(math.cos(2 * math.pi * k / 32), math.sin(2 * math.pi * k / 32))
            for k in range(32)]
    r_slot = (j["row"]["D_mm"] + 2 * HW.HOUSING_WALL) / 2 + 1.0
    for sg in (1.0, -1.0, 0.0):
        # each ear's slab, and the gap between them, where a box bracket
        # or a web has its base (outside the housing's slot only: the
        # bosses on the bolt stay whole)
        # (the cuts meet at the ears' inner faces: each overlapping the
        # next by 0.5 mm left 0.5 mm steps of plate where their hulls
        # differ -- slivers of 0.1 mm2 at the web's joints)
        if sg:
            s_lo, s_hi = gap / 2.0, gap / 2.0 + BOX_NEAR_T + 2.0
        else:
            s_lo, s_hi = -gap / 2.0, gap / 2.0
        pts = []
        for ang in np.arange(-8.0, 8.01, 1.0):
            bj = H.rot_axis(jb["c"], c, ax, math.radians(float(ang)))
            dv = H.unit(bj - c)
            p1 = any_perp(dv)
            p2 = np.cross(dv, p1)
            for t in np.arange(11.0, 140.01, 1.0):
                o = c + dv * t
                for cx, cy in ring:
                    q = o + rho * (cx * p1 + cy * p2)
                    sq = float((q - c) @ ax) * (sg or 1.0)
                    if s_lo <= sq <= s_hi:
                        uq, vq = float((q - c) @ u), float((q - c) @ v)
                        if sg or math.hypot(uq, vq) > r_slot:
                            pts.append((uq, vq))
        hull = _hull2(pts)
        if len(hull) < 3:
            continue
        tag = "+" if sg > 0 else ("-" if sg < 0 else "0")
        o = c + ax * s_lo if sg >= 0 else c - ax * s_hi
        ents = [_line(hull[i], hull[(i + 1) % len(hull)])
                for i in range(len(hull))]
        cut = B.extrude(f"{key} leg room {tag}", o, ax, u, ents, s_hi - s_lo)
        for i, e in enumerate(bodies):
            # (a body the cut misses is left as it was: a failed boolean
            # of disjoint solids is refused, so only those it meets)
            try:
                tool = cut if i == len(bodies) - 1 else B.extrude(
                    f"{key} leg room {tag} {i}", o, ax, u, ents,
                    s_hi - s_lo)
                bodies[i] = B.boolean(f"{key} notch {tag} {i}", e, tool,
                                      "subtract")
            except SystemExit:
                raise


def u_bracket(B, name, jt, row, a_q, q, tube, tubes):
    """A tab whose tube lies beyond one ear along the bolt: one block from
    the far ear's outside to the tube's axis (the eye round the bolt and a
    neck toward the tube in the plane), the clevis's gap cut out of it round
    the housing (a cylinder 2 mm over the housing's radius), the bosses, and
    every nearby tube cut out of it."""
    c, ax = jt["c"], jt["axis"]
    size = bolt_size(row)
    gap = jt["gap_mm"]
    sg = 1.0 if a_q > 0 else -1.0
    w = (q - c) - ((q - c) @ ax) * ax
    reach = float(np.linalg.norm(w))
    if reach < 1.0:
        w, reach = any_perp(ax), 0.0
    s_far = -sg * (gap / 2 + HW.TAB_T)
    depth = gap / 2 + HW.TAB_T + abs(a_q)
    rr, eh = _neck_end(reach, tube[2] / 2)
    e = B.ear(f"{name} bracket", c, ax, s_far, depth, R_EYE[size] + 2.0,
              0.0, w, rr, sgn=sg, end_half=eh)
    # the bolt's hole through the far ear, the gap and the tapped near ear
    # only: drilled on through the block it came out 0.7 mm from the
    # tube's cope where the tube passes the bolt's line (the rear upper
    # wishbone's front pickup)
    # and only as deep as keeps 1.5 mm of steel between its thread and the
    # tube's cope (the rear upper wishbone's front pickup: its bolt's line
    # passes 6.7 mm off the rear bay's post, and the hole drilled to the
    # near ear's end broke into the cope)
    ta, tb_ = np.asarray(tube[0], float), np.asarray(tube[1], float)
    tdir = H.unit(tb_ - ta)

    def off_tube(sv):
        p = c + ax * sg * sv
        w_ = (p - ta) - ((p - ta) @ tdir) * tdir
        return float(np.linalg.norm(w_)) - tube[2] / 2 - row["d_mm"] / 2
    s_end = gap / 2 + BOX_NEAR_T
    while s_end > gap / 2 and off_tube(s_end) < 1.5:
        s_end -= 0.5
    # (the thread runs through the near boss as well, from the ball's
    # face: 21 mm of M12 at the rear upper wishbone's front pickup)
    jt["tapped_mm"] = round(s_end - gap / 2, 1)
    jt["thread_engagement_mm"] = round(s_end - row["B_mm"] / 2, 1)
    jt["tapped_edge_mm"] = round(off_tube(s_end), 1)
    # clearance hole in the far ear only; the near boss and ear carry a
    # tapped Hole feature so check_fasteners sees the thread
    e = B.blind_bore(f"{name} far hole", e, c, ax * sg,
                     -(gap / 2 + HW.TAB_T + 1.0), -gap / 2,
                     M.clearance_d(size))
    # hollow beyond the near ear: a box of 4 mm walls, closed 3 mm short
    # of its end on the tube (a solid block was ~0.3 kg a tab; a box open
    # into the cope left islands of plate where its walls met the tube)
    r_in = R_EYE[size] + 2.0 - HW.TAB_T
    r_t = tube[2] / 2
    depth_in = abs(a_q) + (r_t if r_t >= r_in else -r_t - 2.0) \
        - (gap / 2 + BOX_NEAR_T)
    if depth_in > 2.0:
        inner = B.ear(f"{name} bracket box", c, ax,
                      sg * (gap / 2 + BOX_NEAR_T), depth_in, r_in, 0.0, w,
                      rr - 3.0, sgn=sg, end_half=_inner_end(
                          R_EYE[size] + 2.0, eh, r_in, rr, rr - 3.0))
        inner = B.keep_off(f"{name} box keep", inner, tube, HW.TAB_T)
        e = B.boolean(f"{name} bracket hollow", e, inner, "subtract")
    r_slot = (row["D_mm"] + 2 * HW.HOUSING_WALL) / 2 + 2.0
    slot = B.cyl(f"{name} gap", c - ax * gap / 2, c + ax * gap / 2,
                 2 * r_slot)
    e = B.boolean(f"{name} clevis gap", e, slot, "subtract")
    half_ball = row["B_mm"] / 2
    if gap / 2 - half_ball > 0.05:
        for s2 in (1.0, -1.0):
            bore_d = 0.0 if s2 == sg else M.clearance_d(size)
            bo = B.cyl(f"{name} boss {'+' if s2 > 0 else '-'}",
                       c + ax * s2 * half_ball, c + ax * s2 * (gap / 2 + 0.5),
                       BOSS_D[size], bore=bore_d)
            e = B.boolean(f"{name} +boss {'+' if s2 > 0 else '-'}", e, bo,
                          "union")
    a, b, od = tube
    ext = H.unit(b - a) * 80.0
    t_ = B.rod(f"{name} tube 0", a - ext, b + ext, od)
    e = B.boolean(f"{name} cut 0", e, t_, "subtract")
    for i, tb in enumerate(tubes, start=1):
        e = near_cut(B, f"{name} tube {i}", e, c, ax, tb, w,
                     R_EYE[size] + 2.0, gap / 2 + HW.TAB_T + abs(a_q) + 2.0)
    jt["_tap"] = (f"{name} bolt hole", c, ax * sg, half_ball - 0.5, s_end, size)
    return e


LEG_CLEAR_MM = 2.0 + 12.5 + 8.0   # the leg room's 2 mm, an M12 eye, a leg


def _neck_end(dist_axis, r_t):
    """(reach, end half-width) of a neck coped to a tube whose axis lies
    `dist_axis` from the bolt: the end 0.6 of the tube's radius wide and
    only as deep into the tube as its chord there, so the cope takes the
    whole end corner to corner. An end run past the tube's axis met the
    node's other tubes and left hooks and loose flecks of plate; one wider
    than the tube left horns either side of it."""
    eh = 0.6 * r_t
    delta = r_t - math.sqrt(r_t * r_t - eh * eh)
    # (1 mm past the chord: at 0.5 an ear whose plane cuts a tube at an
    # angle -- the upper rear pivot's on the front hoop, its axis yawed and
    # sloped -- ended 0.3 mm short of it; the end's corners stay inside
    # the tube for every size here)
    return dist_axis - r_t + delta + 1.0, eh


def _inner_end(r_out, eh_out, r_in, l_out, l_in):
    """The end half-width of a box's hollow whose wall keeps TAB_T inside
    an outline tapering from r_out to eh_out over l_out, the hollow
    running l_in from r_in (both tapers linear from the eye)."""
    if eh_out >= r_out:
        return None
    # the outline's half-width where the hollow ends, less the wall
    at = r_out - (r_out - eh_out) * min(l_in, l_out) / max(l_out, 1.0)
    want = at - HW.TAB_T
    eh = r_in - (r_in - want) * l_in / max(l_in, 1.0)
    return max(eh, 1.0)


def _to_tube(c, ax, s_mid, tube, path=None, avoid=None):
    """(direction, reach) in an ear's plane (offset s_mid along ax from c)
    to where the tube's axis meets that plane: the ear's neck ends past the
    axis and the tube is then cut out of it.

    With the member's `path` ((points, bend radius): the frame's own
    polyline), the point is the nearest to the bolt, in the plane, of the
    points of the tube's axis whose offset from the ear's mid-plane is
    under 0.8 of the tube's radius -- where the plate's middle passes
    through the tube, so the cut leaves the ear's end on its surface.
    None when no such point lies within 150 mm: the ear's plane misses
    the tube. `avoid`: in-plane directions a wishbone's leg leaves along
    (it swings +-8 deg about the bolt): a point whose neck would cross the
    leg's room is passed over for the nearest one clear of it, so the leg
    does not sever the ear from its tube (it did, at the front LCA's rear
    pivot, leaving hooks of plate on the eye). (Without a path, the old rule on the straight segment: its
    crossing with the plane, or its nearest point when it runs nearly
    along the plane -- which put an ear beside an oblique tube, not on it.)"""
    a, b, od = tube
    o = c + ax * s_mid
    if path is not None:
        pts = np.asarray(path[0], float)
        samp = []
        for i in range(len(pts) - 1):
            n = max(2, int(np.linalg.norm(pts[i + 1] - pts[i])) + 1)
            samp.append(pts[i] + (pts[i + 1] - pts[i])
                        * np.linspace(0.0, 1.0, n)[:, None])
        samp = np.concatenate(samp)
        f = (samp - o) @ ax
        rad = (samp - c) - np.outer((samp - c) @ ax, ax)
        rn = np.linalg.norm(rad, axis=1)
        ok = (np.abs(f) <= 0.8 * od / 2) & (rn < 150.0)
        if not ok.any():
            return None
        if avoid:
            clear = np.ones(len(samp), bool)
            for dv in avoid:
                dv = H.unit(dv - (dv @ ax) * ax)
                cosang = np.clip((rad @ dv) / np.maximum(rn, 1e-9), -1, 1)
                ang = np.degrees(np.arccos(cosang))
                need = 8.0 + np.degrees(np.arcsin(
                    np.clip(LEG_CLEAR_MM / np.maximum(rn, 1e-9), 0, 1)))
                clear &= ang >= need
            if (ok & clear).any():
                ok = ok & clear
        k = int(np.argmin(np.where(ok, rn, np.inf)))
        w = rad[k]
        if np.linalg.norm(w) >= 2.0:
            return w, float(np.linalg.norm(w)) + 1.0
        q = _seg_near(c, a, b)[1]
        w = (q - c) - ((q - c) @ ax) * ax
        if np.linalg.norm(w) < 1e-6:
            w = any_perp(ax)
        return w, 2.0
    dvec = b - a
    den = float(dvec @ ax)
    if abs(den) > 0.35 * np.linalg.norm(dvec):
        p = a + dvec * float((o - a) @ ax) / den
    else:
        p = _seg_near(o, a - H.unit(dvec) * 80, b + H.unit(dvec) * 80)[1]
    w = (p - c) - ((p - c) @ ax) * ax
    if np.linalg.norm(w) < 2.0:
        # the tube's axis crosses the ear's plane at the bolt: the eye
        # itself sits on the tube; a short neck toward the tube's own
        # nearest point keeps the outline a plate
        q = _seg_near(c, a, b)[1]
        w = (q - c) - ((q - c) @ ax) * ax
        if np.linalg.norm(w) < 1e-6:
            w = any_perp(ax)
        return w, 2.0
    return w, float(np.linalg.norm(w)) + 1.0


def resolve_joints(d, axle, g):
    """The joints of both sides, each with its bought row and gap."""
    R = rows(d)
    out = {}
    for s in SIDES:
        for jt in HW.joints(axle, g):
            j = HW.mirror_joint(jt) if s == "R" else dict(jt)
            row = R[j["part"]]
            if row["kind"] == "spherical":
                gap = row["B_mm"] if j.get("gap") == "B" else \
                    j.get("gap", row["B_mm"] + 2.0)
            elif row["kind"] == "rod_end":
                gap = j.get("gap", row["B_mm"] + 3.0)
            else:
                gap = j.get("gap", 0.0)
            if OHLINS_BREP and j["key"] == "dmf":
                # Öhlins' eyes are 12.7 wide over the lug (their drawing
                # and STEP) round the 8 mm wide bearing: the clevis clears
                # the lug by 0.5 mm a side
                gap = max(gap, VS.OHLINS["eye_lug_w_mm"] + 1.0)
            j["gap_mm"] = float(gap)
            j["row"] = row
            j["side"] = s
            out[(j["key"], s)] = j
    for s in SIDES:
        # A wishbone's leg leaves its inboard housing at an angle to the
        # pivot axis, so it moves along the bolt as it leaves: the tab's
        # ears stand clear of where the leg is at the ear's radius (the
        # car's clash sweep found the legs in the ears), the bosses
        # spanning the difference as spacers.
        for key, bj in (("lca_f", "lbj"), ("lca_r", "lbj"),
                        ("uca_f", "ubj"), ("uca_r", "ubj")):
            j = out[(key, s)]
            dl = H.unit(out[(bj, s)]["c"] - j["c"])
            cos = abs(float(dl @ j["axis"]))
            sin = math.sqrt(max(1e-9, 1.0 - cos * cos))
            # (to the eye's edge plus the leg room's 2 mm and 1 mm more,
            # the leg with its room: a leg crossing an ear's plane at
            # the eye left the eye bitten, a hook of plate beside it)
            rho = R_EYE[bolt_size(j["row"])] + 4.0
            a = rho * cos / sin + (WISHBONE_TUBE[0] / 2 + 2.0) / sin
            j["gap_mm"] = max(j["gap_mm"], 2.0 * (a + 1.0))
            # (and as wide again as puts its bolt's thread past the nut
            # under a length step: HW.snug_grip)
            ears = 2 * HW.TAB_T
            j["gap_mm"] = HW.snug_grip(j["gap_mm"] + ears,
                                       bolt_size(j["row"])) - ears
        # the rocker's tab clear of the drop link's oblique bosses and the
        # heads on them
        jb, jr = out[("rkb", s)], out[("rka", s)]
        cosb = min(1.0, abs(float(jb["axis"] @ H.unit(jb["oblique"]))))
        half = (HW.ROCKER_GAP / 2 + HW.ROCKER_PLATE_T) / cosb + 1.0 \
            + 7.0 * math.tan(math.acos(cosb))
        jr["gap_mm"] = max(jr["gap_mm"], 2.0 * (half + 4.5 + 1.0))
        if not out[("dmf", s)].get("eye_from_search"):
            _twist_damper_eye(out[("dmf", s)], out[("rkd", s)])
    return out


def _damper_eye_reach(jd, du, axis, tube, path=None):
    """How far along the damper (from its frame eye toward the body) the
    eye's tab reaches: each ear's neck runs to the tube in its own plane."""
    worst = -1e9
    for sg in (1.0, -1.0):
        t = _to_tube(jd["c"], axis, sg * (jd["gap_mm"] / 2
                                          + HW.TAB_T / 2), tube, path)
        if t is None:
            return 1e9
        w, reach = t
        wn = H.unit(w)
        cs = float(wn @ du)
        sn = math.sqrt(max(0.0, 1.0 - cs * cs))
        worst = max(worst, reach * cs + R_EYE[bolt_size(jd["row"])] * sn)
    return worst


def _twist_damper_eye(jd, jk):
    """The damper's frame eye turns about the damper's own axis until its
    tab's necks leave the body's side (the body starts 13 mm from the eye,
    50 across: a neck toward it ran into it). The eye turns with the rocker
    only a few degrees, so its GE 8 E takes that swing as tilt instead."""
    du = H.unit(jk["c"] - jd["c"])
    m, q, a, b = nearest_tube(jd["c"])
    tube = (a, b, m["od"])
    path = (m["points"], m["former"])
    row = jd["row"]
    start = (row["D_mm"] + 2 * HW.HOUSING_WALL) / 2 + 2.0
    ax0 = jd["axis"]
    best = (_damper_eye_reach(jd, du, ax0, tube, path), 0)
    if best[0] <= start - 2.0:
        return
    for deg in sorted(range(-90, 91, 5), key=abs):
        axis = H.unit(H.rodrigues(du * math.radians(deg)) @ ax0)
        r_ = _damper_eye_reach(jd, du, axis, tube, path)
        if r_ <= start - 2.0:
            best = (r_, deg)
            break
        if r_ < best[0]:
            best = (r_, deg)
    jd["axis"] = H.unit(H.rodrigues(du * math.radians(best[1])) @ ax0)
    jd["eye_twist_deg"] = float(best[1])


# Öhlins' model of the damper (vendor_step): set by the suspension stage
# (stage_suspension.main) to the halves' BREP files, None to draw the
# damper from DAMPER above
OHLINS_BREP = None
DAMPER_PLACED = {}


def _ohlins_frame(toward, eye_axis, at, O, members=(), reservoir=None):
    """The rotation placing Öhlins' frame: its -y along `toward` (from this
    eye to the other), its x (the eyes' axis) on the joint's axis made
    square to it, and the reservoir (+z) toward `reservoir` (the rocker
    search's choice, fs_hardpoints.damper_frame) or, without one, on
    whichever side leaves it farther from the frame's tubes and the
    suspension's members (`members`: (a, b, radius) segments)."""
    yv = -H.unit(np.asarray(toward, float))
    ex = np.asarray(eye_axis, float)
    ex = H.unit(ex - yv * (ex @ yv))
    if reservoir is not None:
        sg = 1.0 if float(np.cross(ex, yv) @ np.asarray(reservoir, float)) \
            >= 0 else -1.0
        x = ex * sg
        return np.column_stack([x, yv, np.cross(x, yv)])
    best = None
    for sg in (1.0, -1.0):
        x = ex * sg
        z = np.cross(x, yv)
        R = np.column_stack([x, yv, z])
        # the reservoir's axis (y -55 to -105 at z 45) and the neck to it
        pts = [np.asarray(at, float) + R @ np.asarray(q) for q in
               O["reservoir_pts"]]
        near = frame_members_near(pts, reach=200.0)
        clear = min([_seg_near(rc, a, b)[0] - od / 2.0 for rc in pts
                     for _, a, b, od, _ in near] +
                    [_seg_near(rc, a, b)[0] - r for rc in pts
                     for a, b, r in members] + [1e9])
        if best is None or clear > best[0]:
            best = (clear, R)
    return best[1]


def _euler_xyz_deg(R):
    """import_step's rotate_deg: about the world X, then Y, then Z
    (R = Rz Ry Rx)."""
    ry = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    rx = math.atan2(R[2, 1], R[2, 2])
    rz = math.atan2(R[1, 0], R[0, 0])
    return [math.degrees(rx), math.degrees(ry), math.degrees(rz)]


def _import_placed(B, path, R, t, name):
    """Import a vendor file into the active part, turned by R and moved by
    t (its own origin kept)."""
    r = B.d.request("import_step", {
        "path": path, "keep_origin": True, "up_axis": "none",
        "placement": {"rotate_deg": _euler_xyz_deg(R),
                      "translate_mm": [float(v) for v in t]}}, timeout=600)
    if r.get("error") or (r.get("regen") or {}).get("failed"):
        raise SystemExit(f"{name}: import_step: {r}")
    return r


# a tab's point on the skeleton (the Frame it is placed on)
TAB_POINT = {"lca_f": "lca_f", "lca_r": "lca_r", "uca_f": "uca_f",
             "uca_r": "uca_r", "dmf": "dmf", "rka": "rka", "arbc": "arbc",
             "tri": "tri"}


def _note(B, part, axle, anchors=(), computed=(), why=""):
    """fs_skeleton.Record: what the part follows (its anchors and the
    points that turn them) and what Python computed of it."""
    fol = []
    for pt in anchors:
        fol += [pt] + [q for q in SK.ORIENT[pt] if q]
    B.record.note(part, axle, follows=fol, computed=computed,
                  pts=B.skel[axle], why=why)


def build_parts(B, axle, g, J):
    """Every part of one axle (both sides), in the car frame. Each part
    stands on the skeleton's points it joins (Builder.part's anchors), but
    the chassis' tubes and the tabs, which are placed on the skeleton's
    Frames by mates (build_assembly)."""
    ax = axle[0].upper()
    front = axle == "front"
    d = B.d
    names = {}
    # --- chassis: the frame's tubes near the axle, the mates' frames ------
    ch = B.part(f"chassis_{axle}")
    tabs = [j["c"] for j in J.values() if j["a"] == "tab"]
    # (the bolted members too: a tab is cut round every tube near it,
    # and the rear rocker's pivot tab stood 0.3 mm into the rear top's
    # bolted cross, which the dynamics round's frame brought beside it)
    stubs = frame_members_near(tabs, bolted=True)
    for nm, a, b, od, wall in stubs:
        B.rod(nm, a, b, od, wall)
    # the mates' frames (and the rack's housing) on the skeleton
    ch_anchors = [(p, s) for s in SIDES
                  for p in ("lca_f", "uca_f", "rka", "arbc")]
    if front:
        ch_anchors += [("tri", "L"), ("tri", "R")]
    B.stand_on(ch, axle, ch_anchors)
    # (its bodies are the tubes, which stand where the frame put them, and
    # the rack's housing on the tie rods' inner points; the mates' Frames
    # follow every anchor, but a Frame is no shape)
    _note(B, ch, axle, anchors=["tri"] if front else [],
          computed=sorted({TAB_POINT[k] for (k, _), j in J.items()
                           if j["a"] == "tab"}),
          why="the frame's tubes beside the tabs (the frame's area)")
    for s in SIDES:
        u_l = H.unit(g["LIR"] - g["LIF"])
        u_u = H.unit(g["UIR"] - g["UIF"])
        B.frame(f"lca_{s}", mir(g["LIF"], s), mir(u_l, s))
        B.frame(f"uca_{s}", mir(g["UIF"], s), mir(u_u, s))
        B.frame(f"rocker_{s}", mir(g["RKA"], s), mir(g["RKU"], s))
        B.frame(f"arb_{s}", mir(g["ARBC"], s), mir([0, 1.0, 0], s))
    if front:
        c = np.array([g["TRI"][0], 0.0, g["TRI"][2]])
        B.frame("rack_slide", c, [0, 1.0, 0])
        half = H.rack_housing_half(g["TRI"][1], H.load()["ACHIEVED"][
            "front"]["detail"]["rack_travel_lock_mm"])
        B.rod("rack housing", c - [0, half, 0], c + [0, half, 0],
              RACK_HOUSING[0], RACK_HOUSING[1])
    names["chassis"] = ch
    # --- the tabs, one part each (each must touch its tube) ---------------
    for (key, s), j in sorted(J.items()):
        if j["a"] != "tab":
            continue
        pn = B.part(f"tab_{key}_{ax}{s}")
        m, q, a, b = nearest_tube(j["c"])
        row = j["row"]
        reach = float((q - j["c"]) @ HW.perp(q - j["c"], j["axis"]))
        if row["kind"] == "ball" and j["key"] == "arbc":
            # a single plate IS the bearing's housing: as wide as the
            # bearing, its hole the bearing's outside
            # (as deep along the bar as it takes to reach the tube's axis
            # when the tube lies beyond the plate)
            a_q = float((q - j["c"]) @ j["axis"])
            sg = 1.0 if a_q >= 0 else -1.0
            depth = max(row["B_mm"], row["B_mm"] / 2 + abs(a_q))
            w, rch = _to_tube(j["c"], j["axis"], 0.0, (a, b, m["od"]))
            if abs(a_q) > row["B_mm"] / 2 + m["od"] / 4:
                w, rch = (q - j["c"]) - a_q * j["axis"], reach
            e = B.ear(f"{key} housing", j["c"], j["axis"],
                      -sg * row["B_mm"] / 2, depth, row["D_mm"] / 2 + 4.0,
                      row["D_mm"], w, rch, sgn=sg)
            near = [(sa, sb, od) for nm_, sa, sb, od, _ in stubs
                    if min(_seg_near(j["c"], sa, sb)[0],
                           _seg_near(q, sa, sb)[0]) < 45.0]
            for i, (ta, tb, tod) in enumerate(near):
                t_ = B.rod(f"{key} tube {i}", ta - H.unit(tb - ta) * 80,
                           tb + H.unit(tb - ta) * 80, tod)
                e = B.boolean(f"{key} housing cut {i}", e, t_, "subtract")
            j["tab_shape"] = "plate housing"
        else:
            prow = row if row["kind"] != "ball" else dict(
                row, B_mm=2 * row["B_mm"])          # the 6001 pair
            if row["kind"] == "ball":
                prow["d_mm"] = row["d_mm"]
            near = [(sa, sb, od) for nm_, sa, sb, od, _ in stubs
                    if min(_seg_near(j["c"], sa, sb)[0],
                           _seg_near(q, sa, sb)[0]) < 45.0
                    and not (np.allclose(sa, a) and np.allclose(sb, b))]
            a_q = float((q - j["c"]) @ j["axis"])
            if j.get("single"):
                bodies = [rocker_mount(B, key, j, prow, a_q, q,
                                       (a, b, m["od"]), near,
                                       J[("rkb", s)])]
                j["tab_shape"] = "single-shear pivot mount"
                j["mount_side"] = 1.0 if a_q >= 0 else -1.0
            elif abs(a_q) - m["od"] / 2 > j["gap_mm"] / 2 + 6.0:
                # the tube lies beyond one ear along the bolt (a pivot
                # whose axis runs at the tube): a U-bracket, its base
                # reaching along the bolt to the tube
                bodies = [u_bracket(B, key, j, prow, a_q, q,
                                    (a, b, m["od"]), near)]
                j["tab_shape"] = "box bracket"
                # the bolt goes in from the far ear, tapped into the near
                j["tapped_toward"] = 1.0 if a_q > 0 else -1.0
                j["tube_gap"] = abs(a_q) - m["od"] / 2   # c to the tube
            else:
                bodies = clevis(B, key, j, prow, HW.TAB_T, q - j["c"], reach,
                                tube=(a, b, m["od"]), tubes=near,
                                path=(m["points"], m["former"]),
                                avoid=([J[(LEG_OF[key], s)]["c"] - j["c"]]
                                       if key in LEG_OF else None))
                j["tab_shape"] = "two ears"
            if not j.get("single"):           # (rocker_mount's own)
                bodies = fork_cut(B, key, j, bodies)
            if key in LEG_OF:
                leg_notches(B, key, j, J[(LEG_OF[key], s)], bodies)
            if key == "uca_f" and g.get("DOFF"):
                bodies = eye_bolt_notch(B, key, g, s, bodies)
            if key == "dmf":
                bodies = damper_body_notch(B, key, g, s, bodies)
            if "_tap" in j:
                B.tap(*j.pop("_tap"))
        # where the skeleton's Frame of its point stands: the mate's
        # (build_assembly)
        pt = TAB_POINT[key]
        m_ = SK.pose(axle, pt, s, B.skel[axle])
        B.frame("skeleton", m_[:3, 3], m_[:3, 2], m_[:3, 0])
        B.record.note(pn, axle, computed=[pt, SK.ORIENT[pt][0]] + (
            [LEG_OF[key]] if key in LEG_OF else []), pts=B.skel[axle],
            why="placed on its point's Frame; its ears, notches and cope "
                "to its tube as computed")
        j["tab_part"] = pn
        j["tube"] = m["name"]
    # --- rack -------------------------------------------------------------
    if front:
        B.part("rack_front", axle, [("tri", "L"), ("tri", "R")])
        _note(B, "rack_front", axle, anchors=["tri"])
        c = np.array([g["TRI"][0], 0.0, g["TRI"][2]])
        B.frame("rack_slide", c, [0, 1.0, 0])
        end = g["TRI"][1] - 14.0
        B.rod("rack bar", c - [0, end, 0], c + [0, end, 0], RACK_D)
        for s in SIDES:
            j = J[("tri", s)]
            tip = mir(c + np.array([0, end - 6.0, 0]), s)
            clevis(B, f"rack end {s}", j, j["row"], 5.0, tip - j["c"],
                   float(np.linalg.norm(tip - j["c"])))
        names["rack"] = "rack_front"

    for s in SIDES:
        m = lambda k: mir(g[k], s)  # noqa: E731
        jt = lambda k: J[(k, s)]  # noqa: E731
        kp = mir(H.unit(g["UBJ"] - g["LBJ"]), s)
        # --- wishbones: legs welded to the GE 12 E housings ----------------
        for wb, pivots, bj in (("lca", ("lca_f", "lca_r"), "lbj"),
                               ("uca", ("uca_f", "uca_r"), "ubj")):
            anc = list(pivots) + [bj] + (["prl"] if wb == "lca" else [])
            B.part(f"{wb}_{ax}{s}", axle, [(k, s) for k in anc])
            _note(B, f"{wb}_{ax}{s}", axle, anchors=anc,
                  computed=anc if wb == "lca" else (),
                  why="the pushrod's clevis reaches the nearer leg as "
                  "computed" if wb == "lca" else "")
            pv = [jt(k) for k in pivots]
            jb = jt(bj)
            B.frame("axis", pv[0]["c"], H.unit(pv[1]["c"] - pv[0]["c"]))
            B.frame("bj", jb["c"], kp)
            row = jb["row"]
            if abs(float(row["D_mm"]) - H.GE12E_D_MM) > 1e-6:
                # (fs_hardpoints holds the housings off the tubes at this
                # size: a different ring would stand where it never looked)
                raise SystemExit(f"{row['designation']}: D {row['D_mm']} "
                                 f"mm, fs_hardpoints.GE12E_D_MM is "
                                 f"{H.GE12E_D_MM}")
            od = row["D_mm"] + 2 * HW.HOUSING_WALL
            for j in pv + [jb]:
                B.ring(f"housing {j['key']}", j["c"], j["axis"], od,
                       row["D_mm"], HW.INBOARD_HOUSING_W if j in pv
                       else row["C_mm"])
            for j in pv:
                # each leg from its pivot's housing to the ball joint's,
                # ending 1.5 mm into each housing's wall
                # (at the outboard housing, only the bearing's C wide, the
                # leg ends ON its outside: 1.5 mm in, the 15.88 leg's edge
                # stood into the upright's ears)
                a = j["c"] + H.unit(jb["c"] - j["c"]) * (od / 2 - 1.5)
                b = jb["c"] + H.unit(j["c"] - jb["c"]) * (od / 2 + BLADE_L)
                tube = UCA_TUBE if wb == "uca" else WISHBONE_TUBE
                leg = B.rod(f"leg {j['key']}", a, b, *tube)
                # coped where it meets the housing: a leg near the pivot's
                # line stood past the housing's end into the bolt
                room = B.cyl(f"leg {j['key']} bolt room",
                             j["c"] - j["axis"] * (j["gap_mm"] / 2 + 1.0),
                             j["c"] + j["axis"] * (j["gap_mm"] / 2 + 1.0),
                             BOSS_D[bolt_size(j["row"])] + 2.0)
                # (coped 1 mm clear of the tab's bosses, the spacers on
                # the bolt: the bolt's own room put the leg's root into
                # them once the ears stood wider)
                B.boolean(f"leg {j['key']} coped", leg, room, "subtract")
                leg_blade(B, f"leg {j['key']} end", jb, j["c"], od,
                          tube[0])
            if wb == "lca":
                # the pushrod's clevis, welded across the legs
                B.frame("prl", m("PRL"), [0, 0, 1])
                jp = jt("prl")
                # its neck to the nearer leg's axis
                dist, q = min((_seg_near(jp["c"], jt(k)["c"], jb["c"])[:2]
                               for k in pivots), key=lambda r: r[0])
                clevis(B, "pushrod clevis", jp, jp["row"], HW.CLEVIS_T,
                       q - jp["c"], dist + 2.0)
        # --- upright stand-in ----------------------------------------------
        B.part(f"upright_{ax}{s}", axle,
               [(k, s) for k in ("ubj", "lbj", "tro", "wc")])
        _note(B, f"upright_{ax}{s}", axle,
              anchors=("ubj", "lbj", "tro", "wc"))
        B.frame("ubj", m("UBJ"), kp)
        B.frame("lbj", m("LBJ"), kp)
        B.frame("tro", m("TRO"), [0, 0, 1])
        a = mir(g["axis"], s)
        names[f"spin_{s}"] = B.frame("spin", m("WC"), a)
        hub = m("WC") - a * 25.0
        cut = 14.0 + 1.0
        B.rod("arm upper", hub, B.short(hub, m("UBJ"), cut + 8), 24.0)
        B.rod("arm lower", hub, B.short(hub, m("LBJ"), cut + 8), 24.0)
        B.rod("steering arm", hub, B.short(hub, m("TRO"), 20.0), 18.0)
        B.rod("spindle", hub, m("WC") + a * 30.0, 40.0)
        # --- links: tube, threaded inserts, a rod end in each end ----------
        for link, ends, tube in (("tierod", ("tro", "tri"), TIE_ROD_TUBE),
                                 ("pushrod", ("prl", "rkp"), PUSHROD_TUBE),
                                 ("droplink", ("rkb", "arbe"),
                                  DROP_LINK_TUBE)):
            B.part(f"{link}_{ax}{s}", axle, [(k, s) for k in ends])
            _note(B, f"{link}_{ax}{s}", axle, anchors=ends)
            inner = []
            for k in ends:
                j = jt(k)
                row = j["row"]
                h, tl = row["h_mm"], row["thread_length_mm"]
                e = j["shank"]
                # the insert: from 2 mm of the shank's thread out to 5 mm
                # past its end; its bore the thread's major diameter (the
                # shank's thread drawn at it)
                x0, x1 = h - tl + 2.0, h + 6.0
                major = float(row["thread"][1:])
                B.cyl(f"insert {k}", j["c"] + e * x0, j["c"] + e * (h + 1.0),
                      tube[0], bore=major)
                B.cyl(f"insert {k} end", j["c"] + e * (h + 1.0),
                      j["c"] + e * x1, tube[0])
                inner.append(j["c"] + e * x1)
                j["insert"] = (x0, x1)
            B.rod("tube", inner[0], inner[1], *tube)
            # frames at the joints (the kinematics' reference points)
            for k in ends:
                B.frame(k, jt(k)["c"], [0, 0, 1])
        # --- rocker: two plates and the hub ---------------------------------
        rk = ("rka", "rkp", "rkd", "rkb")
        B.part(f"rocker_{ax}{s}", axle, [(k, s) for k in rk])
        _note(B, f"rocker_{ax}{s}", axle, anchors=rk,
              computed=rk + ("rkx",),
              why="its plates' outline, bosses and outrigger as computed, "
              "each rigid with the nearest point")
        u = mir(g["RKU"], s)
        B.frame("axis", m("RKA"), u)
        for k in ("RKP", "RKD", "RKB"):
            B.frame(k.lower(), m(k), [0, 0, 1])
        rocker_plates(B, m, u, J, s)
        oblique_bosses(B, J, s)
        outrigger(B, m, u, J, s)
        rb = rows(d)[HW.ROCKER_BEARING]
        B.ring("hub", m("RKA"), u, rb["D_mm"] + 6.0, rb["D_mm"], HW.ROCKER_GAP)
        # --- damper: body and shaft on a slider, a GE 8 E in each eye ----
        ed = H.unit(g["DMF"] - g["RKD"])
        for part, k, sg, len_ in (("damper_body", "dmf", -1.0, None),
                                  ("damper_shaft", "rkd", 1.0, None)):
            B.part(f"{part}_{ax}{s}", axle,
                   [(k, s), ("rkd" if k == "dmf" else "dmf", s)])
            _note(B, f"{part}_{ax}{s}", axle, anchors=("dmf", "rkd"),
                  computed=("dmf", "rkd"),
                  why="its lengths from the eye-to-eye length as computed")
            j = jt(k)
            row = j["row"]
            od = row["D_mm"] + 2 * HW.HOUSING_WALL
            names[f"{k}_eye_{s}"] = B.frame("eye", j["c"], [0, 0, 1])
            B.frame("slide", m("DMF"), mir(-ed, s))
            B.ring("eye", j["c"], j["axis"], od, row["D_mm"], row["B_mm"])
            dirn = mir(ed, s) * sg
            B.rod("eye lug", j["c"] + dirn * (od / 2 - 1.0),
                  j["c"] + dirn * (od / 2 + 3.0), DAMPER_EYE_LUG_D)
            s0 = od / 2 + 2.0
            Dm = DAMPER
            e2e = float(np.linalg.norm(jt("rkd")["c"] - jt("dmf")["c"]))
            if OHLINS_BREP:
                # Öhlins' own model (vendor_step): this half placed on its
                # eye, its eye's bore on the joint's axis
                O = VS.OHLINS
                seat_face = O["seat_face_from_shaft_eye_mm"]
                if part == "damper_body":
                    # the members that pass the damper: the wishbones'
                    # legs, the pushrod, the tie rod (10 mm round each)
                    segs = [(m(a_), m(b_), 10.0) for a_, b_ in (
                        ("UIF", "UBJ"), ("UIR", "UBJ"), ("LIF", "LBJ"),
                        ("LIR", "LBJ"), ("PRL", "RKP"), ("TRI", "TRO"))
                        if g.get(a_) is not None and g.get(b_) is not None]
                    R = _ohlins_frame(dirn, j["axis"], j["c"], O, segs,
                                      reservoir=mir(H.damper_frame(g)[1], s)
                                      if "RES_DEG" in g else None)
                    _import_placed(B, OHLINS_BREP["body"], R, j["c"],
                                   "Öhlins TTX25 body")
                    # the preload collar on the body's thread, drawn where
                    # the spring's installed length puts it
                    # the preload collar where SETUP puts it
                    # (fs_dynamics: the static load on the spring's rate)
                    c_at = DY.SETUP[axle]["collar_mm"]
                    lo, hi = O["thread_from_frame_eye_mm"]
                    if not lo <= c_at <= hi - O["collar_l"]:
                        raise SystemExit(
                            f"damper {ax}{s}: its collar at {c_at:.1f} mm "
                            f"from the frame eye is off the thread "
                            f"({lo}-{hi}): the spring does not fit")
                    sp_len = e2e - seat_face - c_at - O["collar_l"]
                    B.cyl("spring collar", j["c"] + dirn * c_at,
                          j["c"] + dirn * (c_at + O["collar_l"]),
                          O["collar_d"], Dm["body_d"])
                    spring_at = (j["c"] + dirn * (c_at + O["collar_l"]),
                                 dirn, sp_len)
                    DAMPER_PLACED[f"{ax}{s}"] = {
                        "e2e_mm": round(e2e, 2), "collar_at_mm":
                        round(c_at, 1), "spring_installed_mm":
                        round(sp_len, 1),
                        "spring": DY.SETUP[axle]["spring"],
                        "reservoir_toward": [
                            round(float(v), 3) for v in R[:, 2]]}
                else:
                    # the shaft's half: its eye on the rocker's, the file's
                    # shaft eye (y = -e2e) at the origin of the placement
                    R = _ohlins_frame(-dirn, j["axis"], j["c"], O)  # (no
                    # reservoir on the shaft: either side)
                    _import_placed(B, OHLINS_BREP["shaft"], R,
                                   j["c"] + dirn * O["e2e_file_mm"],
                                   "Öhlins TTX25 shaft")
                continue
            # drawn at Öhlins' dimensions (fs_hardpoints.DAMPER_ENV, their
            # STEP's shells measured; the layout was cleared on these)
            E_ = H.DAMPER_ENV
            if part == "damper_body":
                e_rk = jt("rkd")["c"]
                e2e = float(np.linalg.norm(e_rk - j["c"]))
                # the head with its adjusters, the body tube, the
                # reservoir on its neck (toward the rocker search's
                # choice), the preload collar where SETUP puts it
                B.cyl("head", j["c"] + dirn * s0,
                      j["c"] + dirn * E_["head"][1], 2 * E_["head"][2] - 4.0)
                for k_, a_ in enumerate((0.0, math.pi)):
                    q_ = any_perp(dirn)
                    c_ = j["c"] + dirn * (s0 + 12.0) + (
                        math.cos(a_) * q_) * (E_["head"][2] - 3.0)
                    B.cyl(f"adjuster {k_ + 1}", c_, c_ + math.cos(a_) * q_
                          * 5.0, 9.0)
                B.cyl("body", j["c"] + dirn * (E_["head"][1] - 1.0),
                      j["c"] + dirn * E_["body"][1], 33.9)
                nres = mir(H.damper_frame(g)[1], s)
                r0, r1 = E_["res_s"]
                B.cyl("reservoir neck", j["c"] + dirn * (s0 + 10.0)
                      + nres * 2.0, j["c"] + dirn * (s0 + 10.0) + nres
                      * (E_["res_off"] + 1.0), 22.0)
                B.cyl("reservoir", j["c"] + dirn * (s0 + 8.0) + nres
                      * E_["res_off"], j["c"] + dirn * r1 + nres
                      * E_["res_off"], 2 * E_["res_r"])
                c_at = DY.SETUP[axle]["collar_mm"]
                B.cyl("spring collar", j["c"] + dirn * c_at,
                      j["c"] + dirn * (c_at + 20.0), 51.0, 33.9)
                spring_at = (j["c"] + dirn * (c_at + 20.0), dirn,
                             e2e - E_["seat_from_shaft_eye"] - c_at - 20.0)
                DAMPER_PLACED[f"{ax}{s}"] = {
                    "e2e_mm": round(e2e, 2), "collar_at_mm": round(c_at, 1),
                    "spring_installed_mm": round(spring_at[2], 1),
                    "spring": DY.SETUP[axle]["spring"],
                    "reservoir_toward": [round(float(v), 3) for v in nres]}
            else:
                e2e = float(np.linalg.norm(jt("dmf")["c"] - j["c"]))
                seat = E_["seat_from_shaft_eye"]
                # the 8 mm shaft into the body (its end 126 from the frame
                # eye), the spring's seat (a ring the body enters), the
                # bump rubber on the shaft over a packer that ends the
                # stroke at JOUNCE_MM (its top where the body's end stands
                # at full bump)
                B.cyl("shaft", j["c"] + dirn * s0,
                      j["c"] + dirn * (e2e - E_["body"][1] + 15.0), 8.0)
                B.cyl("spring seat", j["c"] + dirn * (seat - E_["seat_t"]),
                      j["c"] + dirn * seat, 2 * E_["seat_r"], 36.0)
                top = H.DAMPER_CLOSED_MM - E_["body"][1]
                B.cyl("packer", j["c"] + dirn * s0,
                      j["c"] + dirn * (top - 10.0), 20.0, 8.0)
                B.cyl("bump rubber", j["c"] + dirn * (top - 10.0),
                      j["c"] + dirn * top, 20.0, 8.0)
        # the spring: the app's Spring between the collar (on the body) and
        # the seat (on the shaft), placed with the assembly (build_assembly:
        # its coil follows its two ends, so the seat does not run into a
        # rigid stand-in of it in bump). Where it stands: the collar's face,
        # along the damper, its installed length
        sp_o, sp_ax, sp_len = spring_at
        DAMPER_PLACED[f"{ax}{s}"]["spring_at"] = {
            "collar": [float(v) for v in sp_o],
            "seat": [float(v) for v in sp_o + sp_ax * sp_len],
            "installed_mm": float(sp_len)}
        # --- ARB: the arm, its clevis, the bar on its journal --------------
        B.part(f"arb_{ax}{s}", axle, [("arbc", s), ("arbe", s)])
        _note(B, f"arb_{ax}{s}", axle, anchors=("arbc", "arbe"))
        B.frame("axis", m("ARBC"), mir([0, 1.0, 0], s))
        B.frame("end", m("ARBE"), [0, 0, 1])
        je = jt("arbe")
        top = m("ARBE") - np.array([0, 0, je["row"]["d2_mm"] / 2 + 3.0])
        B.rod("arm", m("ARBC"), top, ARB_ARM_D)
        clevis(B, "arm end", je, je["row"], HW.CLEVIS_T, top - je["c"],
               float(np.linalg.norm(top - je["c"])) + 2.0)
        # the arm's two other holes (fs_dynamics.ARM_HOLES_MM: the drop
        # link's bolt moved to one shifts the balance, the bar's twist
        # going as the hole's radius): an eye of each ear 12 mm either side
        # of the middle one, drilled, without bosses (the rod end's head
        # in the middle hole stands between them)
        ua = H.unit(m("ARBE") - m("ARBC"))
        for hmm in DY.ARM_HOLES_MM:
            if abs(hmm - H.ARB_ARM) < 1e-6:
                continue
            if hmm < H.ARB_ARM - 12.5:
                # (the holes inboard of 48 are drilled through the arm's
                # rod itself, its 12 mm: no eye; an eye's ears there stood
                # against the front chassis by the bar's journal)
                continue
            jh = dict(je, c=m("ARBC") + ua * hmm)
            row_h = dict(je["row"], B_mm=je["gap_mm"])
            top_h = jh["c"] - ua * (je["row"]["d2_mm"] / 2 + 3.0)
            # (only the eye: its disc overlaps the middle hole's ears,
            # which joins it to them; a neck toward the bar crossed the
            # middle hole's bolt)
            clevis(B, f"arm hole {hmm:g}", jh, row_h, HW.CLEVIS_T,
                   top_h - jh["c"], 1.0)
        jc = jt("arbc")
        yin = mir([0, -1.0, 0], s)             # inboard
        jr = jc["c"] + yin * 6.0
        bar_d = DY.SETUP[axle]["bar_mm"]
        # the solid bar (fs_dynamics.SETUP) from the arm to the middle, a
        # sleeve over it in the 61802's bore (15 mm)
        B.rod("journal sleeve", m("ARBC") - yin * ARB_ARM_D / 2, jr,
              ARB_JOURNAL_D, (ARB_JOURNAL_D - bar_d) / 2.0)
        cbar = m("ARBC").copy()
        cbar[1] = 2.0 if s == "L" else -2.0   # the halves meet at y = 0
        B.rod("bar", m("ARBC") - yin * ARB_ARM_D / 2, cbar, bar_d)
    # a Frame at every joint in each part it joins: what its bought parts
    # are fastened to (place_hardware), so they follow the joint's point
    for (key, s), j in sorted(J.items()):
        for pn in _part_of(j, ax):
            B.activate(pn)
            B.frame(f"j {key} {s}", j["c"], j["axis"])
    B.bind = None
    return names


BLADE_L = 14.0   # the outboard end of a leg, flattened to the housing's C


def leg_blade(B, name, jb, pivot, od, leg_od=WISHBONE_TUBE[0]):
    """A leg's outboard end flattened to a blade as thick as the housing
    (the bearing's C) from the round tube to the housing's outside: the
    15.88 tube stood into the upright's clevis ears either side of a 7 mm
    housing."""
    c, kp = jb["c"], jb["axis"]
    C = jb["row"]["C_mm"]
    w = HW.perp(pivot - c, kp)
    r0, r1 = od / 2 - 1.5, od / 2 + BLADE_L + 1.0
    h = leg_od / 2
    ents = [_line((r0, h), (r1, h)), _line((r1, h), (r1, -h)),
            _line((r1, -h), (r0, -h)), _line((r0, -h), (r0, h))]
    return B.extrude(name, c - kp * C / 2, kp, w, ents, C)


def rocker_plates(B, m, u, J, s):
    """The rocker's two plates square to its axis, ROCKER_GAP apart: each
    a Y of three arms (the hub's circle to each eye's), unioned, a hole at
    each eye and the hub's at the pivot. Where the damper's arm stands
    outside them (`damper_outside`) each has the two other arms and
    `outrigger` makes the damper's."""
    c0 = m("RKA")
    w = HW.perp(m("RKP") - c0, u)
    v = np.cross(u, w)
    jb = J[("rkb", s)]
    tilt = math.acos(min(1.0, abs(float(jb["axis"] @ u))))
    # the drop link's bolt crosses the plates at `tilt`: their holes clear
    # it, and its bosses (oblique_bosses) carry it
    hb = jb["row"]["d_mm"] + 2 * ((HW.ROCKER_GAP / 2 + HW.ROCKER_PLATE_T)
                                  * math.tan(tilt) + 1.0)
    # the pushrod's screw countersunk in the inboard plate, the side its
    # head is on (susp_hardware)
    csk = J[("rkp", s)].get("std") == "iso10642"
    head = J[("rkp", s)].get("head_toward", 1.0)
    R_HUB, R_EYE_ARM = 15.0, 9.0
    arms = []
    # (the damper's arm in the plates' plane: its eye may stand beside
    # them, RKD0 is where its arm ends)
    ks = [("RKP", 8.0), ("RKD0", 8.0), ("RKB", hb)]
    if J[("rkd", s)].get("damper_outside"):
        ks.pop(1)
    for k, hd in ks:
        p = m(k) - c0
        x, y = float(p @ w), float(p @ v)
        pts = []
        r_end = max(R_EYE_ARM, hd / 2 + 2.5)
        if k == "RKP" and csk:
            # (round the pushrod screw's countersink, 2.5 mm of rim)
            r_end = max(r_end, HW.ROCKER_CSK_D / 2 + 2.5)
        for (cx, cy, r) in ((0.0, 0.0, R_HUB), (x, y, r_end)):
            for i in range(24):
                a = 2 * math.pi * i / 24
                pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        hull = _hull(pts)
        ents = [_line(hull[i], hull[(i + 1) % len(hull)])
                for i in range(len(hull))]
        ents.append({"type": "circle", "center": [0.0, 0.0],
                     "radius": 11.0})
        if not (k == "RKD0" and J[("rkd", s)].get("tap_into") == "plate"):
            ents.append({"type": "circle", "center": [x, y],
                         "radius": hd / 2})
        arms.append((k, ents))
    # both plates sketched on planes facing +u (a plane facing -u would
    # mirror the outline: v = normal x u), the minus one from its outside
    for sg in (1.0, -1.0):
        o = c0 + u * (HW.ROCKER_GAP / 2 if sg > 0
                      else -(HW.ROCKER_GAP / 2 + HW.ROCKER_PLATE_T))
        tag = "+" if sg > 0 else "-"
        ids = [B.extrude(f"plate {tag} arm {k}", o, u, w, ents,
                         HW.ROCKER_PLATE_T) for k, ents in arms]
        body = ids[0]
        for i in ids[1:]:
            body = B.boolean(f"plate {tag} union", body, i, "union")
        if csk and sg * head > 0:
            # the inboard plate's countersink for the pushrod's screw
            # (susp_hardware: its head flush, the frame's tube beside it)
            p_ = m("RKP")
            face = p_ - u * float((p_ - c0) @ u) + \
                u * sg * (HW.ROCKER_GAP / 2 + HW.ROCKER_PLATE_T)
            r0 = HW.ROCKER_CSK_D / 2.0
            cs = B._add({"type": "Sketch", "name": "rkp countersink sketch",
                         "plane": {"origin": L(face), "normal": L(-sg * u),
                                   "uAxis": L(any_perp(u))},
                         "entities": [{"type": "circle",
                                       "center": [0.0, 0.0],
                                       "radius": r0}]},
                        "rkp countersink sketch")
            cone = B._add({"type": "Extrude", "name": "rkp countersink",
                           "sketch_id": cs["id"],
                           "distance": float(HW.ROCKER_PLATE_T),
                           "taper_deg": 45.0, "mode": "new_body"},
                          "rkp countersink")["id"]
            B.boolean(f"plate {tag} countersunk", body, cone, "subtract")


def outrigger(B, m, u, J, s):
    """The damper eye's clevis beside the rocker: an outrigger plate along
    the damper's arm at twice the eye's offset less the side plate, a rib
    from the side plate to it along the arm (clear of the eye), the bosses
    the eye's ball bears on. With `damper_outside` (the rear) the inner ear
    is a plate of its own on the side plate's outside, from the hub's
    circle to the eye: the pushrod, between the rocker's plates, swings
    past it into bump (README "Mate ranges")."""
    j = J[("rkd", s)]
    d = j.get("outrigger")
    if d is None:
        return
    sg = 1.0 if d > 0 else -1.0
    t = HW.ROCKER_PLATE_T
    side = abs(d) - j["gap_mm"] / 2               # the inner ear's outside
    o_in = 2 * abs(d) - side                      # the outrigger's inside
    c0 = m("RKA")
    p_eye = m("RKD0")
    w = HW.perp(p_eye - c0, u)
    v = np.cross(u, w)
    e2 = lambda p: (float((p - c0) @ w), float((p - c0) @ v))  # noqa: E731
    x1, y1 = e2(p_eye)
    # (from past halfway out the arm: the pivot's mount reaches 40 mm round
    # the pivot, so the outrigger stays outside that circle)
    if j.get("damper_outside"):
        arm = [(r * math.cos(2 * math.pi * i / 24) + cx,
                r * math.sin(2 * math.pi * i / 24) + cy)
               for (cx, cy, r) in ((0.0, 0.0, 15.0), (x1, y1, 9.0))
               for i in range(24)]
        hull = _hull(arm)
        B.extrude("damper plate", c0 + u * (side - t if sg > 0 else -side),
                  u, w, [_line(hull[i], hull[(i + 1) % len(hull)])
                         for i in range(len(hull))]
                  + [{"type": "circle", "center": [0.0, 0.0],
                      "radius": 11.0}], t)
    xs, ys = 0.58 * x1, 0.58 * y1
    pts = []
    for (cx, cy, r) in ((xs, ys, 9.0), (x1, y1, H.OUTRIGGER_END_R)):
        for i in range(24):
            a = 2 * math.pi * i / 24
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    hull = _hull(pts)
    ents = [_line(hull[i], hull[(i + 1) % len(hull)])
            for i in range(len(hull))]
    if j.get("tap_into") != "outrigger":
        ents.append({"type": "circle", "center": [x1, y1],
                     "radius": j["row"]["d_mm"] / 2})
    z0 = o_in if sg > 0 else -(o_in + t)
    plate = B.extrude("outrigger plate", c0 + u * z0, u, w, ents, t)
    # the rib: along the arm from 0.56 to 0.78 of the way to the eye
    L_ = math.hypot(x1, y1)
    ex, ey = x1 / L_, y1 / L_
    nx, ny = -ey, ex
    a0, a1, hw = 0.56 * L_, 0.78 * L_, 7.0
    rib = [_line((a0 * ex + hw * nx, a0 * ey + hw * ny),
                 (a1 * ex + hw * nx, a1 * ey + hw * ny)),
           _line((a1 * ex + hw * nx, a1 * ey + hw * ny),
                 (a1 * ex - hw * nx, a1 * ey - hw * ny)),
           _line((a1 * ex - hw * nx, a1 * ey - hw * ny),
                 (a0 * ex - hw * nx, a0 * ey - hw * ny)),
           _line((a0 * ex - hw * nx, a0 * ey - hw * ny),
                 (a0 * ex + hw * nx, a0 * ey + hw * ny))]
    zr = side - 0.5 if sg > 0 else -(o_in + 0.5)
    rb = B.extrude("outrigger rib", c0 + u * zr, u, w, rib,
                   o_in - side + 1.0)
    body = B.boolean("outrigger", plate, rb, "union")
    del body
    # the bosses: side plate to the ball, outrigger to the ball
    c, ax, half = j["c"], j["axis"], j["row"]["B_mm"] / 2
    gap = j["gap_mm"]
    # (the outrigger's side along the bolt: the side its plate stands)
    so = 1.0 if float(np.dot(ax, u)) * sg > 0 else -1.0
    # (the side the eye's screw threads into: the outrigger's, or the
    # rocker's side plate's; susp_hardware.joints)
    ts = None if not j.get("tap_into") else \
        (so if j["tap_into"] == "outrigger" else -so)
    for s2 in (1.0, -1.0):
        B.cyl(f"rkd boss {'+' if s2 > 0 else '-'}", c + ax * s2 * half,
              c + ax * s2 * (gap / 2 + 0.5), 12.0,
              bore=0.0 if s2 == ts else j["row"]["d_mm"])
    if ts is not None:
        # the screw's thread: through the boss and that plate (both t
        # thick; place_hardware: its end 1 mm inside the plate's far face)
        B.tap("rkd tapped hole", c, ax * ts, half - 0.5, gap / 2 + t + 0.5,
              "M8")
        j["tapped_side"] = ts


def oblique_bosses(B, J, s):
    """A joint whose bolt crosses the rocker's plates at an angle (the
    drop link's): a boss along the bolt through each plate, bored for it,
    standing 2 mm proud of the plate so the head and the nut bear square;
    the plates' own holes clear it."""
    for (key, side), j in J.items():
        if side != s or j.get("oblique") is None:
            continue
        b, c, row = j["axis"], j["c"], j["row"]
        cos = min(1.0, abs(float(b @ H.unit(j["oblique"]))))
        # proud of the plate by more than the plate's slope across the
        # head's footprint (an M6 hex is 11 across its corners)
        half_out = (j["gap_mm"] / 2 + HW.ROCKER_PLATE_T) / cos + 1.0 \
            + 7.0 * math.tan(math.acos(cos))
        j["bolt_half"] = half_out
        # wider than the plates' clearing hole (rocker_plates), so it is
        # welded into it
        hole = row["d_mm"] + 2 * ((HW.ROCKER_GAP / 2 + HW.ROCKER_PLATE_T)
                                  * math.tan(math.acos(cos)) + 1.0)
        for sg in (1.0, -1.0):
            B.cyl(f"{key} boss {'+' if sg > 0 else '-'}",
                  c + b * sg * row["B_mm"] / 2, c + b * sg * half_out,
                  max(row["d_mm"] + 10.0, hole + 4.0), bore=row["d_mm"])


def _hull(pts):
    pts = sorted(set(pts))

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
    return lo[:-1] + hi[:-1]


def build_assembly(d, axle, g, J, wheel_parts=("rim", "wheelcentre")):
    """Place every part at identity (the wheels at their corners), mate
    the kinematics, relate the two sides; then the bought joints."""
    ax = axle[0].upper()
    front = axle == "front"
    name = f"susp_{axle}"
    asm_id = d.call("add_assembly", name=name)["id"]
    occ = {"_assembly": asm_id}

    def place(part, fixed=False, nm=None, transform=None):
        r = d.call("add_occurrence", part=part, name=nm or part, fixed=fixed,
                   transform=transform or {"position": [0, 0, 0],
                                           "orientation": [0, 0, 0, 1]})
        occ[nm or part] = r["id"]
        return r["id"]

    place(f"chassis_{axle}", fixed=True)
    # the skeleton, fixed at the identity: the tabs are placed on its Frames
    occ["Skeleton"] = SK.place(d, name)
    for (key, s), j in sorted(J.items()):
        if j.get("tab_part"):
            place(j["tab_part"])
    if front:
        place("rack_front")
    for s in SIDES:
        for p in ("lca", "uca", "upright", "tierod", "pushrod", "rocker",
                  "damper_body", "damper_shaft", "droplink", "arb"):
            place(f"{p}_{ax}{s}")
        a = mir(g["axis"], s)
        wc = mir(g["WC"], s)
        q = HW.quat_from_basis(any_perp(a), np.cross(a, any_perp(a)), a)
        tr = {"position": L(wc), "orientation": q}
        for wp in wheel_parts:
            place(wp, nm=f"{wp}_{ax}{s}", transform=tr)
        # the tire on the rim (its own purchase, mated on the bead seats)
        place("tire", nm=f"tire_{ax}{s}", transform=tr)
    mates = {}
    calls = []

    def mate(key, type_, a, b, **kw):
        calls.append((key, {"type": type_, "name": key,
                            "a": {"occurrence": occ[a[0]], "frame": a[1]},
                            "b": {"occurrence": occ[b[0]], "frame": b[1]},
                            "flipped": False, **kw}))

    ch = f"chassis_{axle}"
    for (key, s), j in sorted(J.items()):
        if j.get("tab_part"):
            mate(f"skeleton {key} {s}", "fastened",
                 ("Skeleton", SK.frame_name(axle, TAB_POINT[key], s)),
                 (j["tab_part"], "skeleton"))
    lim = math.degrees(math.radians(12.0))
    if front:
        lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
        # positive steering stops ON THE RACK (T 2.8.3): 1 mm past the lock
        mate("rack", "slider", (ch, "rack_slide"), ("rack_front", "rack_slide"),
             offset_range_mm=[-(lock + 1.0), lock + 1.0])
    for s in SIDES:
        o = lambda p: f"{p}_{ax}{s}"  # noqa: E731
        mate(f"lca_{s}", "revolute", (ch, f"lca_{s}"), (o("lca"), "axis"),
             rotation_range_deg=[-lim, lim])
        mate(f"uca_{s}", "revolute", (ch, f"uca_{s}"), (o("uca"), "axis"))
        for wp in wheel_parts:
            mate(f"{wp}_{s}", "fastened", (o("upright"), "spin"),
                 (o(wp), "spin"))
        mate(f"tire_{s}", "fastened", (o("rim"), "bead seats"),
             (o("tire"), "bead"))
        mate(f"rocker_{s}", "revolute", (ch, f"rocker_{s}"),
             (o("rocker"), "axis"))
        mate(f"damper_{s}", "slider", (o("damper_body"), "slide"),
             (o("damper_shaft"), "slide"))
        mate(f"arb_{s}", "revolute", (ch, f"arb_{s}"), (o("arb"), "axis"))
    r = d.request("batch", {"calls": [{"method": "add_mate", "params": p}
                                      for _, p in calls]}, timeout=600)
    if r.get("failed"):
        raise SystemExit(f"{name}: mates refused: {r['failed']}")
    for (key, _), res in zip(calls, r["results"]):
        mates[key] = res["id"]
    # each damper's spring (fs_dynamics.SETUP's Hyperco), the app's Spring
    # from the collar to the seat: its coil written at its length at every
    # solve, so it compresses with the damper (docs/assemblies/README.md#springs)
    for s in SIDES:
        sp_ = DAMPER_PLACED[f"{ax}{s}"]["spring_at"]
        spr = DY.SPRING[DY.SETUP[axle]["spring"]]
        w_ = spr["wire_mm"]
        r_ = d.request("add_spring", {
            "kind": "spring", "name": f"damper_spring_{ax}{s}",
            "a": {"occurrence": occ[f"damper_body_{ax}{s}"],
                  "point_mm": sp_["collar"]},
            "b": {"occurrence": occ[f"damper_shaft_{ax}{s}"],
                  "point_mm": sp_["seat"]},
            "free_length_mm": float(spr["free_mm"]),
            "rate_n_per_mm": float(spr["k_n_mm"]),
            "wire_d_mm": float(w_), "coil_d_mm": float(spr["id_mm"] + w_),
            # solid at its catalogue's solid height
            "coils": float(spr["solid_mm"] / w_),
            "material": "steel"})
        if r_.get("state") != "ok":
            raise SystemExit(f"damper spring {ax}{s}: {r_}")
        occ[f"damper_spring_{ax}{s}"] = r_["occurrence"]
    hw = place_hardware(d, axle, occ, J)
    rel = {}
    # The two LCAs coupled 1:1. `linear` couples only offsets, so this is a
    # `gear` relation of equal teeth: external (-1, the mirror's heave) and
    # internal (+1, roll: left up, right down). friction-suspension.md.
    for key, internal in (("heave", False), ("roll", True)):
        rr = d.call("add_relation", type="gear", name=key,
                    a=mates["lca_L"], b=mates["lca_R"], teeth_a=20,
                    teeth_b=20, internal=internal)
        rel[key] = rr["id"]
    return name, occ, mates, rel, hw


def _part_of(j, ax):
    s = j["side"]
    a = {"tab": j.get("tab_part"), "rack": "rack_front",
         "upright": f"upright_{ax}{s}"}.get(j["a"], f"{j['a']}_{ax}{s}")
    b = f"{j['b']}_{ax}{s}"
    return a, b


def place_hardware(d, axle, occ, J):
    """Every joint's bought parts: placed, mated, bolted, and the contact
    pairs that hold it (returned; stage_suspension makes them requirements).
    Upright-side bolts are fastened to the stand-in upright; their contact
    with the machined upright is the corner stage's."""
    ax = axle[0].upper()
    contacts = []
    placed = {}

    def fasten(name, a_occ, b_occ, frame=None):
        # on the joint's Frame in the part (build_parts), so a bought part
        # follows its joint's point when the part's shape moves it
        a = {"occurrence": a_occ, "origin": True} if frame is None else \
            {"occurrence": a_occ, "frame": frame}
        r = d.call("add_mate", type="fastened", name=name, a=a,
                   b={"occurrence": b_occ, "origin": True}, derive="pose")
        if r.get("error"):
            raise SystemExit(f"{name}: {r}")
        return r["id"]

    for (key, s), j in sorted(J.items()):
        row = j["row"]
        a_name, b_name = _part_of(j, ax)
        A, Bo = occ[a_name], occ[b_name]
        tag = f"{key} {ax}{s}"
        jf = f"j {key} {s}"
        rec = {"designation": j["part"], "a": a_name, "b": b_name}
        c, axis = j["c"], j["axis"]
        if row["kind"] in ("spherical", "rod_end"):
            if row["kind"] == "spherical":
                r = d.call("add_spherical_bearing", designation=j["part"],
                           position=L(c), orientation=HW.quat_z(axis))
                tilt = 0.0
            else:
                e = j["shank"]
                zb = HW.perp(axis, e)
                r = d.call("add_rod_end", designation=j["part"],
                           position=L(c),
                           orientation=HW.quat_from_basis(e, np.cross(zb, e),
                                                          zb))
                # the ball sits on the bolt, its bore along the bolt's axis:
                # the swivel's own rotation (b, the housing, relative to a,
                # the ball) says so, or the solve seats the ball back
                qh = HW.quat_from_basis(e, np.cross(zb, e), zb)
                qb = HW.quat_z(axis)
                d.call("set_mate", id=r["mate"],
                       ball_rotation=HW.qmul(HW.qinv(qb), qh))
                tilt = math.degrees(math.acos(min(1.0, abs(zb @ axis))))
            if r.get("error"):
                raise SystemExit(f"{tag}: {r}")
            rec.update(outer=r["occurrence"], ball=r["inner"],
                       swivel=r["mate"], static_tilt_deg=round(tilt, 2),
                       alpha_deg=row["alpha_deg"])
            fasten(f"{tag} outer", Bo, r["occurrence"], jf)
            fasten(f"{tag} ball", A, r["inner"], jf)
            contacts.append((f"{tag}: {j['part']} on {b_name}",
                             r["occurrence"], Bo))
            pin = r["inner"]
        else:
            # deep-groove bearings, fastened to the tab (the part turning in
            # them is on the revolute)
            n = j.get("bearing", 1)
            ids = []
            for i in range(n):
                z0 = (-row["B_mm"] * n / 2) + i * row["B_mm"]
                r = d.call("add_bearing", designation=j["part"],
                           position=L(c + axis * z0),
                           orientation=HW.quat_z(axis))
                if r.get("error"):
                    raise SystemExit(f"{tag}: {r}")
                fasten(f"{tag} bearing {i + 1}", A, r["occurrence"], jf)
                ids.append(r["occurrence"])
                contacts.append((f"{tag}: {j['part']} ({i + 1}) in {b_name}",
                                 r["occurrence"], Bo))
            rec.update(bearings=ids)
            pin = ids
        # the bolt (none at the ARB: its journal is the pin)
        if key == "arbc":
            contacts.append((f"{tag}: {j['part']} in its housing",
                             rec["bearings"][0], A))
            placed[tag] = rec
            continue
        size = {6.0: "M6", 8.0: "M8", 12.0: "M12", 15.0: None}[
            float(row["d_mm"])]
        std = "iso4017"
        if j["a"] == "upright":
            # in from outside, tapped into the inner ear (corner_upright)
            out = j.get("out_dir")
            if out is None:
                out = axis
            ear = 7.0 if key in ("lbj", "ubj") else j.get("ear_t", 10.0)
            if key in ("lbj", "ubj"):
                # into the upright's 21 mm thread insert (corner_upright
                # BJ_TAP_END), 3 mm short of the bore's end
                head = c + out * (j["gap_mm"] / 2 + ear)
                length = max(L_ for L_ in HW.ISO4017_L
                             if L_ <= j["gap_mm"] / 2 + ear + 27.0)
                nut = None
            else:
                head = c + axis * (j["gap_mm"] / 2 + ear)
                out = axis
                length, n_wash, _ = HW.bolt_stack(j["gap_mm"] + 2 * ear,
                                                  size)
                nut = c - axis * (j["gap_mm"] / 2 + ear)
        elif j.get("single"):
            # the pin: a 12.9 socket-head screw, its head on the far
            # bearing's inner ring, tapped into the mount's face
            sg = j["mount_side"]
            out = -axis * sg
            head = c + out * row["B_mm"]
            tap_end = j["tap_end_mm"]
            length = max(L_ for L_ in (25, 30, 35, 40)
                         if L_ <= row["B_mm"] + tap_end - 0.5)
            nut = None
            std = "iso4762"
        elif j.get("tapped_toward"):
            # in from the far ear, tapped into the near boss and ear, its
            # end 1.5 mm short of the tube's cope (a nut inside the box sat
            # in the tube)
            out = -axis * j["tapped_toward"]
            head = c + out * (j["gap_mm"] / 2 + HW.TAB_T)
            length = HW.bolt_length(j["gap_mm"] / 2 + HW.TAB_T
                                    + j["gap_mm"] / 2 + BOX_NEAR_T - 1.0,
                                    size, nut=False)
            # its end inside the near ear and short of the tube
            reach_ = min(HW.TAB_T + j["gap_mm"] + BOX_NEAR_T - 1.0,
                         HW.TAB_T + j["gap_mm"] / 2 + j["tube_gap"] - 2.0,
                         HW.TAB_T + j["gap_mm"] + j.get(
                             "tapped_mm", BOX_NEAR_T) - 0.5)
            length = max(L_ for L_ in HW.ISO4017_L if L_ <= reach_)
            nut = None
        elif j.get("tap_into"):
            # in from one side of the clevis, tapped into the other's boss
            # and plate (outrigger.tapped_side), its end 1 mm inside the
            # plate's far face
            so = j["tapped_side"]
            out = -axis * so
            head = c + out * (j["gap_mm"] / 2 + HW.ROCKER_PLATE_T)
            reach_ = j["gap_mm"] + 2 * HW.ROCKER_PLATE_T - 1.0
            length = max(L_ for L_ in HW.ISO4017_L if L_ <= reach_)
            if length - (j["gap_mm"] / 2 + HW.ROCKER_PLATE_T
                         + j["row"]["B_mm"] / 2) < 1.5 * 8.0:
                raise SystemExit(f"{tag}: {length} mm leaves under 1.5 d "
                                 "of thread in its boss")
            nut = None
        elif j.get("bolt_half"):
            out = axis
            head = c + axis * j["bolt_half"]
            length, n_wash, _ = HW.bolt_stack(2 * j["bolt_half"], size)
            nut = c - axis * j["bolt_half"]
        else:
            ear = HW.ROCKER_PLATE_T if j["a"] == "rocker" else (
                5.0 if j["a"] == "rack" else HW.TAB_T)
            # the head on +axis, or the side the joint names (head_toward)
            out = axis * j.get("head_toward", 1.0)
            std = j.get("std", std)
            head = c + out * (j["gap_mm"] / 2 + ear)
            grip = j["gap_mm"] + 2 * ear
            if grip + HW.NUT_M[size] + 2 * HW.PITCH[size] > \
                    HW.ISO4017_L[-1]:
                # (a long pin: partly threaded, ISO 4014)
                length, n_wash, _ = HW.long_bolt_stack(grip, size)
                std = "iso4014"
            else:
                length, n_wash, _ = HW.bolt_stack(grip, size)
            nut = c - out * (j["gap_mm"] / 2 + ear)
        b = d.call("add_fastener", **S.with_class({"standard": std}),
                   size=size, length=length, position=L(head),
                   orientation=HW.quat_z(-out))
        if b.get("error"):
            raise SystemExit(f"{tag} bolt: {b}")
        fasten(f"{tag} bolt", A, b["occurrence"], jf)
        rec["bolt"] = (b["occurrence"], b.get("part"))
        if nut is not None:
            # the washers under the nut (bolt_stack: 1-3 threads past it)
            for k in range(n_wash):
                wa = d.call("add_fastener", standard="iso7089", size=size,
                            position=L(nut), orientation=HW.quat_z(out))
                if wa.get("error"):
                    raise SystemExit(f"{tag} washer: {wa}")
                fasten(f"{tag} washer {k + 1}", A, wa["occurrence"], jf)
                nut = nut - out * HW.WASHER_T[size]
            rec["washers"] = n_wash
            rec["thread_past_nut_mm"] = round(
                length - float(np.linalg.norm(head - nut)) - HW.NUT_M[size],
                2)
            nu = d.call("add_fastener",
                        standard=HW.lock_nut(size, nut)[0], size=size,
                        position=L(nut), orientation=HW.quat_z(out))
            fasten(f"{tag} nut", A, nu["occurrence"], jf)
            rec["nut"] = nu["occurrence"]
        for p_ in (pin if isinstance(pin, list) else [pin]):
            contacts.append((f"{tag}: on its bolt", p_, b["occurrence"]))
        if j["a"] != "upright":
            contacts.append((f"{tag}: bolt through {a_name}", b["occurrence"],
                             A))
        placed[tag] = rec
    # each tab on its tube
    for (key, s), j in sorted(J.items()):
        if j.get("tab_part"):
            contacts.append((f"{j['tab_part']} welded to {j['tube']}",
                             occ[j["tab_part"]], occ[f"chassis_{axle}"]))
    return {"joints": placed, "contacts": contacts}
