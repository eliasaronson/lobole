# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame's bolted joints as parts: a lug joint at every end of a member
that unbolts (fs_frame.joint_ends): where it stands, its bodies and what it
carries.

A joint is a FORK welded to the node (two cheeks, two bars between them up
to the tongue) and a TONGUE slotted into the member's end and welded there,
with the bolts across both in double shear. The fork is open along the
member's way out, so a member between two fixed nodes comes off at all (a
spigot in a sleeve at both its ends does not): the harness struts and the
harness plane's V lift up, the rear bay's top (the cross and its two V's,
one weldment) after them, a main hoop brace goes outboard in the braces'
plane.

Each joint stands as close to its node as its tongue, its bolts with their
washers and nuts, and its member's end clear the other tubes and the other
joints there (`layout`): what stands in over the accumulator's footprint is
in its way out (EV 5.3.1, stage_frame.lift_check).

Frames: `p` the node, `u` from it along the member, `o` the way out (square
to u), `w` = u x o the bolts' axis. Lengths in mm.
"""
import math

import numpy as np

import fs_frame as F
import fs_spec as S

# tongue and cheek thickness; the plates' reach along o (inboard, outboard
# of the member's axis); the bolts' offsets along o; e: a bolt to the
# tongue's and the cheeks' ends along u; end_gap: the tongue to the bars
# (the rear top lifts straight up while its front V's run 3.4 deg downhill
# to it: 3.3 mm over the cheeks' height) and the cheeks to the tube; tail:
# what of the tongue is in the tube's slot (long, tall); washer: ISO 7093-1
KINDS = {
    # T 3.16.3: two M8 8.8, one over the other across the member. The
    # cheeks 1/8 in 4130 sheet: what the fork's section at the node holds
    # 30 kN with on the rear top's front V (30.7 kN; 3 mm carried 29.1);
    # the tongue stays 12 (its bending at the tube's end: 11.1 held 27.7)
    "two_m8": {"size": "M8", "tongue": 12.0, "cheek": 3.175,
               "o": (-25.0, 25.0), "bolts": (-12.5, 12.5), "e": 12.0,
               "end_gap": (4.0, 2.0), "tail": (24.0, 31.0),
               "washer": (24.0, 8.4, 2.0), "nut_h": 8.0},
    # ... and 4 mm cheeks where 1/8 in does not hold (CHEEK_4: the rear top
    # V's rear fork, its section at the node 29.8 kN at 1/8 in)
    "two_m8_4": {"size": "M8", "tongue": 12.0, "cheek": 4.0,
                 "o": (-25.0, 25.0), "bolts": (-12.5, 12.5), "e": 12.0,
                 "end_gap": (4.0, 2.0), "tail": (24.0, 31.0),
                 "washer": (24.0, 8.4, 2.0), "nut_h": 8.0},
    # T 3.16.3: two M8 8.8 IN LINE along the member (`along`: each bolt's
    # station past the first), for a node where something stands close
    # under the member (INLINE): the bolts on the tube's axis (off it, the
    # 30 kN would bend the tube at its end), the plates 13 mm under it and
    # 26 over, the bolts 20 mm apart (2.4 holes) under ISO 8738 washers
    # (15 mm across and 2 mm thick, T 3.16.3's backing: the 24 mm ISO
    # 7093-1 would overlap there, and ISO 7089's 16 mm is 1.6 thick). Along the bolts
    # the load's arm to the bars grows by half the pitch, and the bolts
    # carry the cheeks' couple over the cheeks' spacing: a 16 mm tongue and
    # 6 mm cheeks hold 31.1 kN (15 / 6: 29.7; 12 / 4 at 26 mm apart: 20.9).
    # The tongue steps down to 12 mm at the tube's end, so the tube's slots
    # are as wide as the other joints' (tail_t)
    "two_m8_inline": {"size": "M8", "tongue": 16.0, "tail_t": 12.0,
                      "cheek": 6.0, "o": (-13.0, 26.0),
                      "bolts": (0.0, 0.0), "along": (0.0, 20.0),
                      "e": 12.0, "end_gap": (4.0, 2.0),
                      "tail": (24.0, 31.0), "washer": (15.0, 8.0, 2.0),
                      "nut_h": 8.0},
    # T 3.16.4: one M10 8.8 on the tube's centreline (main hoop bracing)
    "one_m10": {"size": "M10", "tongue": 14.0, "cheek": 4.0,
                "o": (-16.0, 30.0), "bolts": (0.0,), "e": 15.0,
                "end_gap": (2.0, 2.0), "tail": (22.0, 31.0),
                "washer": (30.0, 10.5, 2.5), "nut_h": 10.0},
}
# The ends whose joints have their bolts in line ((member's name's start,
# which end)): at the harness strut's rear node its fork stood 25 mm under
# the tube, in the rear rocker's pivot tab (README "The bolted joints")
INLINE = (("Harness strut", "rear"),)
CHEEK_4 = (("Rear top V rear (bolted)", "rear"),)
# (Not the rear top V's at the rear top node, whose fork stands in the rear
# anti-roll bar (x 1679, z 308) that runs under that V: in line, its joint
# reaches too far along the short V (187 mm) for its tube's cut to stop
# short of its middle (MIDDLE) or its fork to stay out of the
# accumulator's way out (EV 5.3.1) where its tongue clears the main hoop
# brace's fork at the node; README "The bolted joints")

BAR = 6.0            # the bars between the cheeks, along o
GAP = 0.5            # tongue to each cheek (a lug joint's running fit)
CLEAR = 2.0          # a part that unbolts to any tube or joint beside it
FORK = ("cheek +", "cheek -", "bar +", "bar -")


def _unit(v):
    return np.asarray(v, float) / np.linalg.norm(v)


def bolt_uo(k):
    """Each bolt of a kind as (its station past the first, its offset
    along o)."""
    along = k.get("along") or (0.0,) * len(k["bolts"])
    return list(zip(along, k["bolts"]))


def span(k):
    """The first bolt to the last, along the member."""
    return float(max(k.get("along") or (0.0,)))


def ends(g):
    """[{member, end, node, u, o, w, kind, name}] of every bolted end."""
    out = []
    for m, idx in F.joint_ends(g):
        p = np.asarray(m["points"][idx], float)
        q = np.asarray(m["points"][1 if idx == 0 else -2], float)
        u = _unit(q - p)
        brace = m["name"].startswith("MH top stay")
        where = _where(g, m, idx)
        inline = any(m["name"].startswith(a) and where == b
                     for a, b in INLINE)
        thick = any(m["name"].startswith(a) and where == b
                    for a, b in CHEEK_4)

        # the way out: up for what lifts off the rear bay, outboard in the
        # plane of the two braces for a brace
        way = np.array([0.0, math.copysign(1.0, q[1] - p[1]) if idx == 0
                        else math.copysign(1.0, p[1] - q[1]), 0.0]) \
            if brace else np.array([0.0, 0.0, 1.0])
        o = _unit(way - (way @ u) * u)
        out.append({"member": m, "end": idx, "p": p, "u": u, "o": o,
                    "w": np.cross(u, o),
                    "length": float(np.linalg.norm(q - p)),
                    "kind": "one_m10" if brace else
                    "two_m8_inline" if inline else
                    "two_m8_4" if thick else "two_m8",
                    "head": brace and idx == 0,
                    "name": f"{m['name']}, {where}"})
    return out


def _where(g, m, idx):
    z = [m["points"][0][2], m["points"][-1][2]]
    if m["name"].startswith("Rear top cross"):
        return "right" if idx == 0 else "left"
    if m["name"].startswith("MH top stay"):
        return "top" if z[idx] == max(z) else "bottom"
    return "front" if idx == min(
        (0, -1), key=lambda i: m["points"][i][0]) else "rear"


def stations(j, s_b):
    """The joint's stations along u with its (first) bolts at s_b."""
    k = KINDS[j["kind"]]
    s0 = s_b - k["e"]                   # the tongue's end
    s2 = s_b + span(k) + k["e"]         # the cheeks' end
    s3 = s2 + k["end_gap"][1]           # the tube's end
    return {"bolt": s_b, "tongue": s0, "spacer": s0 - k["end_gap"][0],
            "cheek": s2, "tube": s3, "tail": s3 + k["tail"][0]}


def boxes(j, s_b):
    """The joint's plates as boxes in (u, o, w): {name: (lo, hi)}. The
    fork's start at the node's centre, and are cut back by its tubes."""
    k, s = KINDS[j["kind"]], stations(j, s_b)
    t2 = k["tongue"] / 2.0
    wi, wo = t2 + GAP, t2 + GAP + k["cheek"]
    o0, o1 = k["o"]
    out = {"cheek +": ((0.0, o0, wi), (s["cheek"], o1, wo)),
           "cheek -": ((0.0, o0, -wo), (s["cheek"], o1, -wi)),
           "bar +": ((0.0, o1 - BAR, -wi), (s["spacer"], o1, wi)),
           "bar -": ((0.0, o0, -wi), (s["spacer"], o0 + BAR, wi)),
           "tongue": ((s["tongue"], o0, -t2), (s["tube"], o1, t2)),
           "tail": ((s["tube"], -k["tail"][1] / 2.0, -tail_t(k) / 2.0),
                    (s["tail"], k["tail"][1] / 2.0, tail_t(k) / 2.0))}
    return out


def tail_t(k):
    """The tongue's tail in the tube's slots: as thick as the tongue, or
    stepped down to `tail_t` at the tube's end."""
    return k.get("tail_t", k["tongue"])


def grip(kind):
    """Head face to nut face, the two washers with it."""
    k = KINDS[kind]
    return k["tongue"] + 2 * GAP + 2 * k["cheek"] + 2 * k["washer"][2]


def _grid(lo, hi, step=3.0):
    ax = [np.linspace(a, b, max(2, int(math.ceil((b - a) / step)) + 1))
          for a, b in zip(lo, hi)]
    return np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)


def _world(j, pts):
    return j["p"] + pts @ np.stack([j["u"], j["o"], j["w"]])


def _local(j, pts):
    return (pts - j["p"]) @ np.stack([j["u"], j["o"], j["w"]]).T


def _bolt_points(j, s_b, step=20, n=8):
    """Points on each bolt's washers (the grip) and on its head and nut
    beyond them; `step` degrees round, `n` along the axis each."""
    k = KINDS[j["kind"]]
    half = grip(j["kind"]) / 2.0
    ro = k["washer"][0] / 2.0
    a = np.radians(np.arange(0, 360, step))
    out = []
    for du, oo in bolt_uo(k):
        for r, w0, w1 in ((ro, -half, half),
                          (0.62 * ro, -half - k["nut_h"], half + k["nut_h"] + 3.0)):
            for w in np.linspace(w0, w1, n):
                out.append(np.stack([s_b + du + r * np.cos(a),
                                     oo + r * np.sin(a),
                                     np.full_like(a, w)], -1))
    return np.concatenate(out)


def _tube_points(m, p, u, s_from, length=70.0):
    a = np.radians(np.arange(0, 360, 20))
    t = _unit(np.cross(u, [0.3, 0.5, 0.81]))
    v = np.cross(u, t)
    r = m["od"] / 2.0
    ss = np.arange(s_from, s_from + length, 3.0)
    ring = r * (np.cos(a)[:, None] * t + np.sin(a)[:, None] * v)
    return (p + ss[:, None, None] * u + ring[None]).reshape(-1, 3)


def _bolt_capsules(j, s_b):
    """Each bolt as two capsules (a, b, r): the washers' over the grip, the
    head's and the nut's beyond it."""
    k = KINDS[j["kind"]]
    half = grip(j["kind"]) / 2.0
    ro = k["washer"][0] / 2.0
    out = []
    for du, oo in bolt_uo(k):
        out.append((_axis(j, oo, s_b + du, -half),
                    _axis(j, oo, s_b + du, half), ro))
        out.append((_axis(j, oo, s_b + du, -half - k["nut_h"]),
                    _axis(j, oo, s_b + du, half + k["nut_h"] + 3.0),
                    0.62 * ro))
    return out


def _caps_dist(a0, a1, b0, b1):
    """Least distance between two segments (sampled finely)."""
    t = np.linspace(0.0, 1.0, 41)[:, None]
    P = a0 + t * (a1 - a0)
    return float(_seg_dist(P, b0, b1).min())


def _seg_dist(pts, a, b):
    ab = b - a
    t = np.clip(((pts - a) @ ab) / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(pts - a - t[:, None] * ab, axis=1)


def _seg_nearest(m, j):
    """From the joint's node to the end of m that lies on its member."""
    a, b = (np.asarray(q, float) for q in j["member"]["points"])
    e = min((np.asarray(m["points"][i], float) for i in (0, -1)),
            key=lambda q: _seg_dist(q[None], a, b)[0])
    return e - j["p"]


def _tube_gap(pts, m, trim=None):
    """Least distance of pts to a member's surface (trim: {end: station} a
    bolted one starts at)."""
    if not len(pts):
        return math.inf
    P = [np.asarray(q, float) for q in m["points"]]
    if trim:
        P = list(P)
        for idx, s in trim.items():
            q = P[1] if idx == 0 else P[-2]
            P[idx] = P[idx] + _unit(q - P[idx]) * s
    return min(float(_seg_dist(pts, a, b).min())
               for a, b in zip(P, P[1:])) - m["od"] / 2.0


def _in_box(pts, lo, hi, grow):
    return bool(np.all((pts > np.asarray(lo) - grow) &
                       (pts < np.asarray(hi) + grow), axis=1).any())


def _moving_points(j, s_b):
    """What of the joint comes off or stands on it: the tongue, the bolts,
    the member's end."""
    b = boxes(j, s_b)
    return {"tongue": _world(j, _grid(*b["tongue"])),
            "bolts": _world(j, _bolt_points(j, s_b)),
            "tube": _tube_points(j["member"], j["p"], j["u"],
                                 stations(j, s_b)["tube"],
                                 max(3.0, min(70.0, j["length"] - 60.0
                                              - stations(j, s_b)["tube"])))}


def near_members(j, g, reach=200.0):
    """The other members whose axis passes within `reach` of the node."""
    out = []
    for m in g.members:
        P = [np.asarray(q, float) for q in m["points"]]
        if m is not j["member"] and min(float(_seg_dist(
                j["p"][None], a, b)[0]) for a, b in zip(P, P[1:])) < reach:
            out.append(m)
    return out


_FIREWALL = {}


def firewall(g):
    """The firewall's slab (x0, x1) and its outline in (y, z)
    (fs_controls.firewall), found once."""
    if not _FIREWALL:
        import fs_controls as C
        fw = C.firewall(g.lay)
        _FIREWALL.update(x=(fw["x"], fw["x"] + C.FW_INSULATOR + C.FW_AL),
                         outline=fw["outline"], gap=C.FW_GROMMET)
    return _FIREWALL


def _in_firewall(pts, g, grow):
    """The points within `grow` of the firewall's slab, inside its outline
    grown by `grow` (as a box test round each point)."""
    import fs_controls as C
    fw = firewall(g)
    (x0, x1), ol = fw["x"], fw["outline"]
    pts = pts[(pts[:, 0] > x0 - grow) & (pts[:, 0] < x1 + grow)]
    return [p for p in pts[::3] if any(
        C._inside((p[1] + dy, p[2] + dz), ol)
        for dy, dz in ((0, 0), (grow, 0), (-grow, 0), (0, grow),
                       (0, -grow)))]


def joint_section(j, s_b, g, after=1.0):
    """Where the joint passes through the firewall: each of its pieces'
    points within the slab and `after` mm past it on the TS side (the
    grommet's lip), as {piece: [(y, z)]}; {} where it does not. The pieces
    are its fork's plates, the tongue and each bolt with its washers and
    nut. The firewall's hole and its grommet are round these; the grommet,
    split, comes out before the bolts, and the tongue leaves the slab going
    up its way out before it meets the hole's top. (Points past the
    grommet's own faces widen the outline it is cut round where the piece
    is not: lines of sight passed the slab there, T 4.8.2.)"""
    fw = firewall(g)
    (x0, x1) = fw["x"]
    bx = boxes(j, s_b)
    k = KINDS[j["kind"]]
    pieces = {b: _world(j, _grid(*bx[b], step=0.5))
              for b in FORK + ("tongue",)}
    bp = _world(j, _bolt_points(j, s_b, step=5, n=160))
    per = len(bp) // len(k["bolts"])
    for i in range(len(k["bolts"])):
        pieces[f"bolt {i + 1}"] = bp[i * per:(i + 1) * per]
    out = {}
    for b, pts in pieces.items():
        pts = pts[(pts[:, 0] >= x0) & (pts[:, 0] <= x1 + after)]
        if len(pts):
            out[b] = pts
    if not out or not _in_firewall(np.concatenate(list(out.values())), g,
                                   fw["gap"]):
        return {}
    return {b: [(float(p[1]), float(p[2])) for p in pts]
            for b, pts in out.items()}


LIFT_TILT_DEG = 4.0   # the accumulator's way out: a hoist's line, this far
#                       rearward of plumb (stage_frame.lift_check)
LIFT_CLEAR = 1.5      # mm a fork that stays keeps off its column


def in_lift(pts):
    """How far the deepest of `pts` stands inside the column the
    accumulator's box sweeps on its way out (EV 5.3.1, LIFT_TILT_DEG),
    LIFT_CLEAR included, across the car (mm, > 0 inside), or None."""
    box = S.ACCUMULATOR_BOX
    t = math.tan(math.radians(LIFT_TILT_DEG))
    pts = np.asarray(pts, float)
    dx = np.maximum(pts[:, 2] - box["z"][1], 0.0) * t
    hit = (pts[:, 2] > box["z"][0]) & (pts[:, 0] >= box["x"][0] + dx) & \
        (pts[:, 0] <= box["x"][1] + dx)
    dy = box["y"][1] + LIFT_CLEAR - np.abs(pts[hit, 1])
    dy = dy[dy > 0.0]
    return float(dy.max()) if len(dy) else None


def conflicts(j, s_b, g, placed):
    """Why the joint cannot stand with its bolts at s_b ([] where it can):
    its moving points against every other tube near (a bolted member from
    where its own joint starts it), and against the joints placed at the
    node before it, and theirs against its fork. (The firewall is cut round
    a joint that stands in it: `joint_section`. Behind it, the forks that
    stay stood in the accumulator's way up, EV 5.3.1.)"""
    mv = _moving_points(j, s_b)
    trims = {}
    for q, sq in placed:
        trims.setdefault(id(q["member"]), {})[q["end"]] = \
            stations(q, sq)["tube"]
    why = []
    # (the fork is welded to what is welded beside it; what comes off must
    # clear it too)
    bx = boxes(j, s_b)
    fork = np.concatenate([_world(j, _grid(*bx[b])) for b in FORK
                           if b in bx])
    allp = np.concatenate(list(mv.values()) + [fork])
    if j.get("host") is None:
        deep = in_lift(fork)
        if deep is not None:
            why.append(f"fork {deep:.1f} mm in the accumulator's way out")
    for m in j["near"]:
        trim = trims.get(id(m), {})
        if _tube_gap(allp, m, trim) >= CLEAR:
            continue
        if any(mm is m and i not in trim and np.linalg.norm(
                np.asarray(m["points"][i], float) - j["p"]) < 60.0
                for mm, i in F.joint_ends(g)):
            continue          # its joint is not placed yet: judged then
        rows = dict(mv)
        if F.is_bolted(m) and m is not j["host"]:
            rows["fork"] = fork
        if min(_seg_dist(np.asarray(m["points"][i], float)[None], *(
                np.asarray(q, float) for q in j["member"]["points"]))[0]
               for i in (0, -1)) < 1.0 and np.linalg.norm(_seg_nearest(
                   m, j)) > 60.0:
            rows.pop("tube")        # welded to this member, inboard of here
        for nm, pts in rows.items():
            d = _tube_gap(pts, m, trim)
            if d < CLEAR:
                why.append(f"{nm} {d:.1f} mm from {m['name']}")
    for q, sq in placed:
        if np.linalg.norm(q["p"] - j["p"]) > 160.0:
            continue
        # (bolt to bolt, as capsules: the points, 20 deg apart, missed the
        # two harness plane V's nuts meeting on the centreline)
        for a0, a1, ra in _bolt_capsules(j, s_b):
            for b0, b1, rb in _bolt_capsules(q, sq):
                d = _caps_dist(a0, a1, b0, b1) - ra - rb
                if d < CLEAR:
                    why.append(f"a bolt {d:.1f} mm from {q['name']}'s")
        mine, theirs = boxes(j, s_b), boxes(q, sq)
        head = j["head"] and q["head"]
        qm = _moving_points(q, sq)
        for nm, pts in mv.items():
            for b, (lo, hi) in theirs.items():
                if b in FORK and head:
                    continue      # one fork: its plates carry on
                if _in_box(_local(q, pts), lo, hi, 1.0):
                    why.append(f"{nm} in {q['name']}'s {b}")
            lo, hi = np.min(pts, 0), np.max(pts, 0)
            for qn, qp in qm.items():
                near = qp[np.all((qp > lo - 4) & (qp < hi + 4), axis=1)]
                if len(near) and min(
                        float(np.linalg.norm(pts - x, axis=1).min())
                        for x in near) < CLEAR:
                    why.append(f"{nm} at {q['name']}'s {qn}")
        for qn, pts in qm.items():
            if qn == "tube" and q["member"] is j["host"]:
                continue
            for b in FORK:
                if b in mine and not head and _in_box(
                        _local(j, pts), *mine[b], 1.0):
                    why.append(f"{b} in {q['name']}'s {qn}")
    return why


def host_of(j, near):
    """The bolted member the joint's fork is welded to (the harness plane's
    V stands on the rear top cross), or None: the node is a welded one."""
    for m in near:
        if F.is_bolted(m) and F.poly_dist(tuple(j["p"]),
                                          m["points"])[0] < 1.0 and \
                min(np.linalg.norm(np.asarray(m["points"][i], float)
                                   - j["p"]) for i in (0, -1)) > 5.0:
            return m
    return None


def mirrored(j, g):
    """The joint's mirror image: the right side's."""
    flip = np.array([1.0, -1.0, 1.0])
    name = {" L": " R", "left": "right"}
    m = j["member"]
    if m["name"].endswith(" L"):
        other, end = g.find(m["name"][:-2] + " R"), j["end"]
    else:
        other, end = m, 0 if j["end"] == -1 else -1
    out = dict(j, member=other, end=end, p=j["p"] * flip, u=j["u"] * flip,
               o=j["o"] * flip, w=j["w"] * flip)
    for a, b in name.items():
        out["name"] = out["name"].replace(a + ",", b + ",") if a == " L" \
            else out["name"].replace(a, b)
    out["near"] = near_members(out, g)
    out["host"] = host_of(out, out["near"])
    return out


def _laid():
    import fs_car as K
    return layout(K.stage_graph())


def laid():
    """The car's layout, found once for every stage that reads it."""
    return S.code_memo("fs_lugs.laid", _laid)


MIDDLE = 0.5      # of a member's length: where its tube's cut must stop


def layout(g, reach=120):
    """Every joint with its bolts as near its node as it can stand, the
    left side's and their mirror images: the ends at one node are placed
    together, the pair of stations with the least sum. Returns
    [(end, s_b)]; refuses an end with no place."""
    nodes = []
    for j in ends(g):
        if j["member"]["name"].endswith(" R") or (
                j["p"][1] < -1.0 and not j["member"]["name"].endswith(" L")):
            continue
        j["near"] = near_members(j, g)
        j["host"] = host_of(j, j["near"])
        for n in nodes:
            if np.linalg.norm(n[0]["p"] - j["p"]) < 60.0:
                n.append(j)
                break
        else:
            nodes.append([j])
    placed = []

    def with_mirror(j, s):
        return [(j, s), (mirrored(j, g), s)]

    def stands(j, s, beside=()):
        """The joint at s with what is placed and its own mirror image."""
        both = with_mirror(j, s)
        return not conflicts(j, s, g, placed + list(beside) + both[1:])

    for n in nodes:
        if len(n) > 2:
            raise ValueError(f"{len(n)} joints at one node: "
                             f"{[j['name'] for j in n]}")
        free = []
        for j in n:
            k = KINDS[j["kind"]]
            # (the fork's cut on its tube, then its bars)
            lo = math.ceil(j["member"]["od"] / 2.0 + k["e"]
                           + k["end_gap"][0])
            ss = []
            for s in range(lo, reach):
                # (the tube cut no further than its middle: the app knows
                # a member's body by its wall over the middle 30-70 % of
                # its path, `MemberBodies`, so a short member's joint
                # cannot take more; it beats the beam study's map)
                if stations(j, s)["tube"] >= MIDDLE * j["length"]:
                    break
                if stands(j, s):
                    ss.append(s)
                    if len(n) == 1 or len(ss) == 60:
                        break
            if not ss:
                raise ValueError(f"{j['name']}: no place for its joint: "
                                 f"{conflicts(j, reach, g, placed)}")
            free.append(ss)
        if len(n) == 1:
            placed += with_mirror(n[0], float(free[0][0]))
            continue
        a, b = n
        best = None
        for sa in free[0]:
            beside = with_mirror(a, sa)
            for sb in free[1]:
                if best is not None and sa + sb >= best[0]:
                    break
                if stands(b, sb, beside):
                    best = (sa + sb, sa, sb)
                    break
        if best is None:
            raise ValueError(f"{a['name']} and {b['name']}: no places for "
                             "both joints")
        placed += with_mirror(a, float(best[1])) + \
            with_mirror(b, float(best[2]))
    return placed


def root(j, s_b):
    """How far from the node the fork is still welded along a tube beside
    it: the last station where a cheek's outer face is inside a welded
    tube (the node's own at least)."""
    k = KINDS[j["kind"]]
    wo = k["tongue"] / 2.0 + GAP + k["cheek"]
    last = j["member"]["od"] / 2.0
    for s in np.arange(0.0, stations(j, s_b)["spacer"], 1.0):
        for side in (wo, -wo):
            pts = _world(j, np.array([[s, oo, side]
                                      for oo in np.arange(-12.0, 12.1, 4)]))
            if any((m is j["host"] or not F.is_bolted(m)) and _tube_gap(pts, m) < 0.0
                   for m in j["near"]):
                last = max(last, float(s))
    return last


# --- what a joint carries (T 3.16.1: 30 kN in any direction) ---------------
def _root_weld(j, s_b, g):
    """The line one cheek is welded along: where its faces meet the welded
    tubes (and the host), as ((u, o), along, normal) points a millimetre or
    less apart, the far side of each tube left out."""
    k, s = KINDS[j["kind"]], stations(j, s_b)
    wo = k["tongue"] / 2.0 + GAP + k["cheek"] / 2.0
    tubes = [m for m in j["near"] if m is j["host"] or not F.is_bolted(m)]
    step = 0.5
    uu = np.arange(0.0, s["cheek"] + step, step)
    oo = np.arange(k["o"][0], k["o"][1] + step / 2, step)
    worst = None
    for side in (wo, -wo):
        U_, O_ = np.meshgrid(uu, oo, indexing="ij")
        pts = _world(j, np.stack([U_.ravel(), O_.ravel(),
                                  np.full(U_.size, side)], -1))
        inside = np.zeros(U_.size, bool)
        for m in tubes:
            P = [np.asarray(q, float) for q in m["points"]]
            for a, b in zip(P, P[1:]):
                inside |= _seg_dist(pts, a, b) < m["od"] / 2.0
        ins = inside.reshape(U_.shape)
        # the metal the bolts hang on: flood from the cheek's end
        keep = np.zeros_like(ins)
        keep[-1] = ~ins[-1]
        while True:
            g_ = keep.copy()
            g_[1:] |= keep[:-1]
            g_[:-1] |= keep[1:]
            g_[:, 1:] |= keep[:, :-1]
            g_[:, :-1] |= keep[:, 1:]
            g_ &= ~ins
            if (g_ == keep).all():
                break
            keep = g_
        # cell faces between metal and tube, along u and along o: their
        # vector sum over a short run is the weld's length and normal
        rows = []
        a = keep[1:] & ins[:-1]
        for i, jj in zip(*np.nonzero(a)):
            rows.append((uu[i] + step / 2, oo[jj], step, 0.0))
        for shift in (1, -1):
            b = keep & np.roll(ins, shift, axis=1)
            b[:, 0 if shift == 1 else -1] = False
            for i, jj in zip(*np.nonzero(b)):
                rows.append((uu[i], oo[jj] - shift * step / 2, 0.0,
                             shift * step))
        rows = np.array(rows) if rows else np.zeros((0, 4))
        # smoothed over 4 mm: a staircase's faces add up to its chord
        out = []
        left = list(range(len(rows)))
        while left:
            c = rows[left[0], :2]
            near = [i for i in left if np.hypot(*(rows[i, :2] - c)) < 4.0]
            left = [i for i in left if i not in near]
            v = rows[near, 2:].sum(0)
            L = float(np.hypot(*v))
            if L > 0.1:
                out.append((rows[near, :2].mean(0), L, v / L))
        if worst is None or sum(x[1] for x in out) < sum(
                x[1] for x in worst):
            worst = out
    return worst


def capacity(j, s_b, g):
    """What the joint carries, N, by direction and mode: T 3.2.4's strengths
    for joints (365 / 300 MPa at a weld), bearing 2.5 Su d t, bolts 0.6 x
    800 MPa on the stress area; the load through the bolts' centre, the
    plates' bending by their plastic moments (what they carry without
    failing).

    The reading: the 30 kN acts at the attachment and goes through the node
    (the fork's weld takes it as a force), and bends the plates over their
    free lengths: the cheeks from the bars, the tongue to the tube, the fork
    to its last welded tube. What the weld would carry were the bolts'
    distance from the node a free cantilever (`weld_with_arm_n`) is said
    beside it: the member, held at its other end, carries that moment, and
    its own section is the beam study's."""
    import fs_joints as J
    k, s = KINDS[j["kind"]], stations(j, s_b)
    n, size = len(k["bolts"]), k["size"]
    d, d0 = J.D[size], J.D0[size]
    H, tt, tc = k["o"][1] - k["o"][0], k["tongue"], k["cheek"]
    su, suw, r3 = J.SU, J.SU_W, math.sqrt(3.0)
    od, wall = j["member"]["od"], j["member"]["wall"]
    h = tt + 2 * GAP + tc                   # between the cheeks' middles
    plane = J.bolt_shear(size, 1)
    eo = min(k["o"][1] - max(k["bolts"]), min(k["bolts"]) - k["o"][0])
    edge = min(k["e"], eo) - d0 / 2.0
    # bolts in line: each line's tear-out runs from its end to the first
    # hole and on between the holes; the most holes in one section; the
    # load put through the group's middle along the member
    rows = {}
    for du, oo in bolt_uo(k):
        rows.setdefault(oo, []).append(du)
    tear = sum(edge + sum(b - a - d0 for a, b in zip(sorted(v), sorted(v)[1:]))
               for v in rows.values())
    across = max(sum(1 for du2, _ in bolt_uo(k) if du2 == du)
                 for du, _ in bolt_uo(k))
    mid = s_b + span(k) / 2.0
    last = s_b + span(k)
    weld = _root_weld(j, s_b, g)
    at = np.array([w[0] for w in weld])
    L = np.array([w[1] for w in weld])
    nn = np.array([w[2] for w in weld])

    def line(direction):
        """One cheek's root weld (full penetration) pulled along a
        direction in its plane: von Mises along the line, plastic."""
        c = nn @ np.asarray(direction, float)
        return float((L * tc * suw / np.sqrt(c * c + 3.0 * (1.0 - c * c)))
                     .sum())
    cen = (at * L[:, None]).sum(0) / L.sum()
    arm = mid - cen[0]
    # in the cheeks' plane: the weld's shear and moment together
    rel = at - cen
    rho = np.hypot(*rel.T)
    tang = np.stack([-rel[:, 1], rel[:, 0]], -1) / np.maximum(rho, 1e-9)[
        :, None]
    c = (nn * tang).sum(1)
    m_p = 2 * float((L * tc * rho * suw
                     / np.sqrt(c * c + 3.0 * (1.0 - c * c))).sum())
    v_p = 2 * line((0.0, 1.0))
    tip = mid - s["spacer"]
    # the fork's box section (cheeks and bars), at the welded tubes' end
    z_box = H * tc * h + 2 * BAR * (tt + 2 * GAP) ** 2 / 4.0
    throat = min(0.7 * 3.0, wall)
    tail = k["tail"][0]
    tl = tail_t(k)
    lines = 4 * tail + 2 * tl               # along both slots, round the end
    a_net = (math.pi * (od - wall) - 2 * tl) * wall
    along = {
        "bolts in double shear": n * 2 * plane,
        "bolts bearing in the cheeks": n * 2 * 2.5 * su * d * tc,
        "bolts bearing in the tongue": n * 2.5 * su * d * tt,
        "tongue tear-out": 2 * tear * tt * su / r3,
        "cheeks' tear-out": 2 * 2 * tear * tc * su / r3,
        "tongue's net section": (H - across * d0) * tt * su,
        "cheeks' net section": (H - across * d0) * 2 * tc * su,
        "tongue's weld in the tube's slots": lines * throat * suw / r3,
        "tube's net section at the slots": a_net * suw
        / (1.0 - 2 * tl / lines),
        "fork's weld to the node": 2 * line((1.0, 0.0))}
    way_out = {
        "bolts in double shear": n * 2 * plane,
        "tongue tear-out": n * 2 * edge * tt * su / r3,
        "cheeks' tear-out": n * 2 * 2 * edge * tc * su / r3,
        "fork's weld to the node": v_p}
    bolt_axis = {
        "the cheeks' couple through the bolts": n * plane * h / tip,
        "the cheeks' shear": H * tc * su / r3,
        # (from the bolts nearest the tube: there the cheeks clamp it)
        "tongue's bending at the tube's end": H * tt * tt / 4.0 * suw
        / (s["tube"] - last),
        "fork's section at the node": z_box * suw
        / max(mid - root(j, s_b), 1.0),
        "fork's weld to the node": 2 * float(L.sum()) * tc * suw / r3}
    cases = {"along the member": along, "along the way out": way_out,
             "along the bolts": bolt_axis}
    least = min(((v, f"{m} ({a})") for a, ms in cases.items()
                 for m, v in ms.items()))
    return {"modes": {a: {m: round(v) for m, v in ms.items()}
                      for a, ms in cases.items()},
            "least_n": round(least[0]), "limited_by": least[1],
            "weld_with_arm_n": round(min(
                1.0 / math.hypot(1.0 / v_p, arm / m_p),
                line((1.0, 0.0)) * h / arm)), "arm_mm": round(arm, 1)}


# --- the bodies --------------------------------------------------------------
PARTS = {"forks": "Frame joint forks", "tongues": "Frame joint tongues",
         "washers": "Frame joint washers (ISO 7093-1, ISO 8738)"}
CUT = 0.08              # a cut plate short of its tube (fs_systems.WELD_GAP)
SLOT_GAP = 0.1          # the tongue's tail in the tube's slot, a side
LOOK = {"color": [0.30, 0.012, 0.010], "roughness": 0.35, "metallic": 0.2}


class _Batch:
    """Features of the active part as one `batch`, ids by $ref, so the part
    regenerates once."""

    def __init__(self, d):
        self.d, self.calls, self.what = d, [], []

    def add(self, feature):
        self.calls.append({"method": "add_feature",
                           "params": {"feature": feature}})
        self.what.append(feature["name"])
        return {"$ref": len(self.calls)}

    def run(self, what):
        import re
        from lobole.errors import raise_for_regen
        try:
            r = self.d.request("batch", {"calls": self.calls}, timeout=600.0)
        except Exception as e:
            got = re.search(r"batch call (\d+)", str(e))
            who = self.what[int(got.group(1)) - 1] if got else "?"
            raise SystemExit(f"{what}, {who}: {e}") from e
        raise_for_regen(r, what)
        return [row.get("id") for row in r["results"]]

    def prism(self, name, origin, normal, u_axis, entities, depth):
        sk = self.add({"type": "Sketch", "name": name + " profile",
                       "plane": {"origin": [float(v) for v in origin],
                                 "normal": [float(v) for v in normal],
                                 "uAxis": [float(v) for v in u_axis]},
                       "entities": entities})
        return self.add({"type": "Extrude", "name": name, "sketch_id": sk,
                         "distance": float(depth), "mode": "new_body"})

    def boolean(self, name, target, tool, op):
        return self.add({"type": "Boolean", "name": name,
                         "target_id": target, "tool_id": tool, "op": op})


def _rect(u0, u1, o0, o1):
    from fs_accumulator import _poly
    return _poly([(u0, o0), (u1, o0), (u1, o1), (u0, o1)])


def _plate(b, j, name, box):
    """A box of `boxes` as a body: a profile in (u, o), extruded along w."""
    (u0, o0, w0), (u1, o1, w1) = box
    if np.cross(j["w"], j["u"]) @ j["o"] < 0.0:
        o0, o1 = -o1, -o0       # a mirrored joint's frame is left-handed
    return b.prism(name, j["p"] + w0 * j["w"], j["w"], j["u"],
                   _rect(u0, u1, o0, o1), w1 - w0)


def fork_tools(prism, j, s_b, name):
    """The joint's fork (its cheeks and bars, uncut by the node's tubes)
    as solids, `prism(name, origin, normal, u_axis, entities, depth)`
    making each: what a part welded on the frame beside it is cut round
    (fs_suspension.fork_cut)."""
    out = []
    for p, ((u0, o0, w0), (u1, o1, w1)) in boxes(j, s_b).items():
        if p not in FORK:
            continue
        if np.cross(j["w"], j["u"]) @ j["o"] < 0.0:
            o0, o1 = -o1, -o0
        out.append(prism(f"{name} {p}", j["p"] + w0 * j["w"], j["w"],
                         j["u"], _rect(u0, u1, o0, o1), w1 - w0))
    return out


def _axis(j, oo, s_b, w):
    return j["p"] + s_b * j["u"] + oo * j["o"] + w * j["w"]


def _cylinder(b, name, p, axis, length, r):
    from fs_accumulator import circle
    ref = [0.3, 0.5, 0.81] if abs(axis @ _unit([0.3, 0.5, 0.81])) < 0.9 \
        else [1.0, 0.0, 0.0]
    return b.prism(name, p, axis, _unit(np.cross(axis, ref)),
                   [circle((0.0, 0.0), r)], length)


def _holes(b, j, s_b, body, name, half):
    """The joint's bolt holes through `body`."""
    import fs_joints as J
    k = KINDS[j["kind"]]
    for i, (du, oo) in enumerate(bolt_uo(k)):
        t = _cylinder(b, f"{name} drill {i + 1}",
                      _axis(j, oo, s_b + du, -half - 2.0), j["w"],
                      2 * half + 4.0, J.D0[k["size"]] / 2.0)
        body = b.boolean(name, body, t, "subtract")
    return body


def _finish(d, names, material):
    """Names and materials of the bodies the batch left."""
    bodies = d.call("get_state")["bodies"]
    if len(bodies) != len(names):
        raise SystemExit(f"{len(bodies)} bodies where {len(names)} joints "
                         f"were drawn: {[b['name'] for b in bodies]}")
    calls = [{"method": "set_material",
              "params": {"body": i, "material": material}}
             for i in range(len(bodies))]
    calls += [{"method": "set_appearance", "params": dict(LOOK, body=i)}
              for i in range(len(bodies))]
    d.request("batch", {"calls": calls}, timeout=300.0)


def build_forks(d, g, laid, part=None):
    """Every fork, cut back by the welded tubes (and its host) it stands
    on. The two brace heads' forks at the hoop are one."""
    part = part or PARTS["forks"]
    d.call("add_part", name=part)
    d.call("set_active_part", part=part)
    b = _Batch(d)
    heads, names = None, []
    for j, s_b in laid:
        nm = j["name"]
        bx = boxes(j, s_b)
        body = _plate(b, j, nm + ", cheek +", bx["cheek +"])
        for q in ("bar +", "bar -", "cheek -"):
            body = b.boolean(f"{nm}, {q} on", body,
                             _plate(b, j, f"{nm}, {q}", bx[q]), "union")
        k = KINDS[j["kind"]]
        wo = k["tongue"] / 2.0 + GAP + k["cheek"]
        body = _holes(b, j, s_b, body, nm, wo)
        if j["head"]:
            if heads is None:
                heads = (body, j)
                continue
            body = b.boolean("MH top stay heads, one fork", heads[0], body,
                             "union")
            nm = "MH top stay heads"
        names.append(nm)
        for i, (m, p, q) in enumerate(_tubes_at(j, s_b, g)):
            ax = _unit(q - p)
            t = _cylinder(b, f"{nm}, tube {i + 1}", p, ax,
                          float(np.linalg.norm(q - p)),
                          m["od"] / 2.0 + CUT)
            # (a body is called by its last feature)
            body = b.boolean(f"{nm}, fork", body, t, "subtract")
        # (beside its host's own joint: round that tongue's tail, which
        # stands proud of the tube; both are welded to it)
        for q, sq in laid:
            if q["member"] is j["host"] and q["p"][1] * j["p"][1] > 0.0:
                lo, hi = boxes(q, sq)["tail"]
                body = b.boolean(f"{nm}, fork", body, _plate(
                    b, q, f"{nm}, beside {q['name']}",
                    (np.subtract(lo, 2 * CUT), np.add(hi, 2 * CUT))),
                    "subtract")
    b.run(part)
    _finish(d, names, F.MATERIAL)
    return names


def _tubes_at(j, s_b, g):
    """The straights the fork is cut by: [(member, from, to)] along the
    tubes it is welded to, each reaching past it."""
    bx = boxes(j, s_b)
    fork = np.concatenate([_world(j, _grid(*bx[b], step=1.5)) for b in FORK])
    out = []
    for m in j["near"]:
        if F.is_bolted(m) and m is not j["host"]:
            continue
        P = [np.asarray(q, float) for q in m["points"]]
        for a, b in zip(P, P[1:]):
            if float(_seg_dist(fork, a, b).min()) - m["od"] / 2.0 > 0.0:
                continue
            ax, L = _unit(b - a), np.linalg.norm(b - a)
            # (a capped end is drawn past its node, flush with the others)
            over = [5.0 + (m["od"] / 2.0 if t else 0.0)
                    for t in m.get("through", (False, False))]
            lo = max(-over[0], float(((fork - a) @ ax).min()) - 30.0)
            hi = min(L + over[1], float(((fork - a) @ ax).max()) + 30.0)
            out.append((m, a + lo * ax, a + hi * ax))
    return out


def build_tongues(d, g, laid):
    part = PARTS["tongues"]
    d.call("add_part", name=part)
    d.call("set_active_part", part=part)
    b = _Batch(d)
    for j, s_b in laid:
        bx = boxes(j, s_b)
        body = _plate(b, j, j["name"] + ", tongue", bx["tongue"])
        body = b.boolean(j["name"] + ", tail on", body, _plate(
            b, j, j["name"] + ", tail", bx["tail"]), "union")
        _holes(b, j, s_b, body, j["name"] + ", tongue",
               KINDS[j["kind"]]["tongue"] / 2.0)
    b.run(part)
    _finish(d, [j["name"] for j, _ in laid], F.MATERIAL)


def build_washers(d, laid):
    """T 3.16.3's washers, one under each head and each nut: loose parts of
    the joint (ISO 7093-1, 24 mm across; ISO 8738, 15 mm, where the two
    are in line)."""
    from fs_accumulator import circle
    part = PARTS["washers"]
    d.call("add_part", name=part)
    d.call("set_active_part", part=part)
    b, names = _Batch(d), []
    for j, s_b in laid:
        k = KINDS[j["kind"]]
        od, bore, t = k["washer"]
        half = grip(j["kind"]) / 2.0
        for du, oo in bolt_uo(k):
            for w in (-half, half - t):
                nm = f"{j['name']}, washer {len(names) + 1}"
                b.prism(nm, _axis(j, oo, s_b + du, w), j["w"], j["u"],
                        [circle((0.0, 0.0), od / 2.0),
                         circle((0.0, 0.0), bore / 2.0)], t)
                names.append(nm)
    b.run(part)
    bodies = d.call("get_state")["bodies"]
    d.request("batch", {"calls": [
        {"method": "set_material", "params": {"body": i,
                                              "material": "steel"}}
        for i in range(len(bodies))]}, timeout=300.0)


# The joints' bolts and nuts as the car places them (fs_car_mount via
# fs_mount.bolt: fit_fastener, an ISO 4017 head and its lock nut): sharp
# hexes, a corner on the part's own +y, each turned onto its axis by the
# shortest rotation of its +z (the app's fastener placement). Across flats
# and the head's height, ISO 4017.
HEX = {"M8": {"s": 13.0, "k": 5.3}, "M10": {"s": 16.0, "k": 6.4}}


def align_z(to):
    """(x, y, z) of a fastener whose +z is turned onto `to` by the
    shortest rotation, as the app places one."""
    z, t = np.array([0.0, 0.0, 1.0]), _unit(to)
    c = float(z @ t)
    if c > 0.999999:
        return np.eye(3)
    if c < -0.999999:                   # 180 degrees about x
        return np.diag([1.0, -1.0, -1.0])
    ax = np.cross(z, t)
    s_ = float(np.linalg.norm(ax))
    ax = ax / s_
    K = np.array([[0.0, -ax[2], ax[1]], [ax[2], 0.0, -ax[0]],
                  [-ax[1], ax[0], 0.0]])
    return np.eye(3) + s_ * K + (1.0 - c) * K @ K     # columns: x, y, z


def _hex(b, name, face, R, s, z0, z1):
    """A hex prism in a fastener's frame R (columns x, y, z), its corners
    on y, from z0 to z1 along z off `face`."""
    from fs_accumulator import _poly
    rc = s / math.sqrt(3.0)
    pts = [(rc * math.cos(math.radians(a)), rc * math.sin(math.radians(a)))
           for a in range(30, 360, 60)]
    return b.prism(name, np.asarray(face, float) + z0 * R[:, 2], R[:, 2],
                   R[:, 0], _poly(pts), z1 - z0)


def hardware_tools(b, j, s_b, name):
    """The joint's bolts, nuts and washers as solids, as the car holds
    them (`bolts`, fs_car_mount), features of the active part added to the
    batch `b`: [refs]. What a seal round the joint is cut by (the
    firewall's grommet, stage_controls)."""
    import susp_hardware as HW
    import fs_joints as J
    k = KINDS[j["kind"]]
    size, hx = k["size"], HEX[k["size"]]
    g_ = grip(j["kind"])
    L = HW.bolt_length(g_, size)
    m = HW.lock_nut(size)[1]
    out = []
    for i, bo in enumerate(bolts([(j, s_b)])):
        head, o = np.asarray(bo["head"], float), _unit(bo["out"])
        Rh, Rn = align_z(-o), align_z(o)
        nut = head - o * g_
        out.append(_hex(b, f"{name} head {i + 1}", head, Rh, hx["s"],
                        -hx["k"], 0.0))
        out.append(_cylinder(b, f"{name} shank {i + 1}", head, -o, L,
                             J.D[size] / 2.0))
        out.append(_hex(b, f"{name} nut {i + 1}", nut, Rn, hx["s"], -m,
                        0.0))
    od, _, t = k["washer"]
    half = g_ / 2.0
    for i, (du, oo) in enumerate(bolt_uo(k)):
        for w in (-half, half - t):
            out.append(_cylinder(b, f"{name} washer {i + 1}",
                                 _axis(j, oo, s_b + du, w), j["w"], t,
                                 od / 2.0))
    return out


def trim_members(d, laid):
    """In the active `Frame` part: each bolted member's tube cut to its
    joints' length and slotted for the tongues. Its centreline still runs
    node to node (the beam studies' member)."""
    made = {x["name"]: x["created_by"] for x in d.call("get_state")["bodies"]}
    b = _Batch(d)
    body = {}
    for j, s_b in laid:
        nm = j["member"]["name"]
        s, k = stations(j, s_b), KINDS[j["kind"]]
        r = j["member"]["od"] / 2.0 + 3.0
        w = tail_t(k) / 2.0 + SLOT_GAP
        tool = _plate(b, j, j["name"] + ", cut off",
                      ((-40.0, -r, -r), (s["tube"], r, r)))
        tool = b.boolean(j["name"] + ", cut off and slot", tool, _plate(
            b, j, j["name"] + ", slot",
            ((s["tube"] - 1.0, -r, -w), (s["tail"] + SLOT_GAP, r, w))),
            "union")
        # (a body is called by its last feature: the member's own name)
        body[nm] = b.boolean(nm, body.get(nm, made[nm]), tool, "subtract")
    b.run("the bolted members' ends")


def obstacles(laid):
    """Every joint as panel obstacles (fs_bodywork.openings): (name, kind,
    segments, radius), its plates' edges and its bolts' axes, washers and
    nuts included."""
    out = []
    for j, s_b in laid:
        segs = []
        for lo, hi in boxes(j, s_b).values():
            c = _world(j, np.array([[(lo, hi)[i >> a & 1][a] for a in range(3)]
                                    for i in range(8)], float))
            segs += [(c[i], c[i | bit]) for i in range(8)
                     for bit in (1, 2, 4) if not i & bit]
        out.append((j["name"], "frame joint", segs, 1.0))
        k = KINDS[j["kind"]]
        half = grip(j["kind"]) / 2.0 + k["nut_h"] + 3.0
        for du, oo in bolt_uo(k):
            out.append((f"{j['name']} bolt", "frame joint",
                        [(_axis(j, oo, s_b + du, -half),
                          _axis(j, oo, s_b + du, half))],
                        k["washer"][0] / 2.0))
    return out


def bolts(laid):
    """[{name, head, out, size, grip}] of every joint's bolts, in the car's
    frame: the head on the side that is further outboard (or forward)."""
    out = []
    for j, s_b in laid:
        k = KINDS[j["kind"]]
        half = grip(j["kind"]) / 2.0
        side = 1.0 if j["w"] @ np.array(
            [0.3, math.copysign(1.0, j["p"][1] + 1e-6), 0.0]) > 0 else -1.0
        for i, (du, oo) in enumerate(bolt_uo(k)):
            out.append({"name": f"{j['name']}, {k['size']} {i + 1}",
                        "joint": j["name"], "size": k["size"],
                        "grip": grip(j["kind"]), "out": side * j["w"],
                        "head": _axis(j, oo, s_b + du, side * half)})
    return out
