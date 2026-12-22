# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The rules the app answers on the built car by lines of sight and convex
hulls (docs/inspect/README.md#line-of-sight,
docs/requirements/README.md#inside-a-volume): requirements of the systems
stage's copy of the car, each with its clause as `rule`.

- the rollover protection envelope (T 1.1.16) and the surface envelope (T
  1.1.18) as `ConvexHull`s of a Derived copy of the frame's primary tubes
  (and, for the surface, the tires' outer edges), each in a reference part
  of its own placed in the car, and a `contained_in` row per part a rule
  keeps inside one (EV 4.4.1, EV 4.7.1, EV 4.8.1, EV 4.10.7, T 11.7.2,
  T 2.8.9, T 6.1.9, T 11.12.3);
- EV 4.10.8: a `line_of_sight` from one group of eyes per degree round the
  TSAL to its lens's lit face;
- T 4.8.2 and T 7.2.3: a `line_of_sight` from each TS part (and the TSAC's
  front and top) or plain-water part to the driver under the rule's plane,
  `expect: blocked` by the firewalls (and the coolant covers);
- T 2.3.1: `ray_cast` from a grid inside the cockpit over the sphere
  against what closes the cockpit, its escapes sorted by where they left.

What stays the generator's is the rules' reading (the eye grid, the car's
plan, the 10 deg excuse, the driver's plane, which parts a rule names);
the geometry is the model's.
"""
import math
import time

import numpy as np

RPE_PART = "RPE (T 1.1.16)"
SURFACE_PART = "Surface envelope (T 1.1.18)"
FRAME_LEAF = "Frame (car)/Frame"


def _chain(lf):
    return "/".join(str(i) for i in lf["ids"])


def primary_members(g):
    """The frame's primary structure as T 1.1.16 builds the RPE on it:
    every member of the frame graph but the free ones (the bodies of the
    frame part carry the members' names)."""
    return [m["name"] for m in g.members if m.get("role") != "free"]


def tire_edges():
    """T 1.1.18's 'outer edge of the tires': each tire's outer rim as 16
    points, static, from the car's spec (the tire bought, the tracks, the
    wheelbase), {+1: [(x, z)], -1: [...]} by side with its y."""
    import fs_spec as S
    r = S.TIRE_OD_MM / 2.0
    out = {}
    for x, t in ((0.0, S.TRACK_F_MM), (S.WHEELBASE_MM, S.TRACK_R_MM)):
        yo = t / 2.0 + S.TIRE_WIDTH_MM / 2.0
        for a in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            for sy in (1, -1):
                out.setdefault(sy, {"y": sy * yo, "pts": []})["pts"].append(
                    (x + r * math.cos(a), r + r * math.sin(a)))
    return out


def build_envelopes(d, g, T, car="Car", which=None):
    """The RPE and the surface envelope as reference parts placed in `car`
    where the frame stands: a Derived copy of the frame part's primary
    tubes and a ConvexHull over it (the surface's also over the tires'
    outer edges, sketch points on each side's plane). Returns {part:
    {occurrence, hull volume and faces, seconds}}."""
    import fs_templates as TT
    lf = T[FRAME_LEAF]
    if not np.allclose(lf["R"], np.eye(3), atol=1e-9):
        raise SystemExit(f"{FRAME_LEAF} is turned in {car}: the envelopes "
                         "are placed at its position only")
    ids = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
    frame_id = ids[lf["part"]]
    prim = primary_members(g)
    out = {}
    for name in which or (RPE_PART, SURFACE_PART):
        t0 = time.time()
        d.call("add_part", name=name)
        d.call("set_active_part", part=name)
        dv = d.call("add_feature", feature={
            "type": "Derived", "name": "primary structure (frame)",
            "source_part": frame_id, "body_names": prim})
        src = [dv["id"]]
        if name == SURFACE_PART:
            for sy, side in sorted(tire_edges().items()):
                sk = d.call("add_feature", feature={
                    "type": "Sketch",
                    "name": f"tires' outer edges ({'left' if sy > 0 else 'right'})",
                    "plane": TT._plane_xz(side["y"]),
                    "entities": [{"type": "point", "p": [float(u), float(v)]}
                                 for u, v in side["pts"]]})
                src.append(sk["id"])
        hull = d.call("add_feature", feature={
            "type": "ConvexHull", "name": name, "sources": src})
        d.call("set_part_reference", part=name, reference=True)
        occ = d.call("set_active_part", part=car)
        occ = d.call("add_occurrence", part=name, name=name, fixed=True,
                     transform={"position": [float(v) for v in lf["p"]],
                                "orientation": [0.0, 0.0, 0.0, 1.0]})
        rep = hull.get("report") or {}
        out[name] = {"occurrence": occ["id"], "hull_feature": hull["id"],
                     "faces": rep.get("faces"),
                     "volume_mm3": rep.get("volume_mm3"),
                     "members": len(prim),
                     "s": round(time.time() - t0, 1)}
    return out


# --- inside an envelope --------------------------------------------------
# (rule, envelope, which leaves of the car, why): a leaf is named by its
# part's name prefix; `exclude` prefixes that the rule lets stand outside
EV_4_4_3 = ("Phase cables (LAPP", "Motor lead gland",
            "Phase cables front (motor lead)")


def _ts(part):
    import fs_hv as HV
    return HV.is_ts_part(part) or part.startswith("Phase cables front")


CONTAINED = [
    ("EV 4.4.1", RPE_PART, lambda p: _ts(p) and not p.startswith(
        EV_4_4_3 + ("LV battery",)),
     "every TS part outside the TSAC inside the RPE (the TSAC is EV "
     "5.5.1's row; the outboard wheel motors' wiring is EV 4.4.3's, the "
     "LV battery T 11.7.2's)"),
    ("EV 4.7.1", RPE_PART,
     lambda p: p.startswith(("TS measuring point socket",
                             "GND measuring point socket")),
     "the TSMPs and the GND socket inside the RPE"),
    ("EV 4.8.1", RPE_PART,
     lambda p: p.startswith(("HVD (", "HVD receptacle")),
     "the whole HVD (plug and receptacle) inside the RPE (EV 4.4.1: 'the "
     "complete HVD')"),
    ("EV 4.10.7", RPE_PART, lambda p: p.startswith("TSAL") and
     "detection" not in p, "the TSAL and its mounting inside the RPE"),
    ("T 11.7.2", RPE_PART, lambda p: p.startswith("LV battery"),
     "the LV battery (its case, cells, feet and tabs) inside the RPE"),
    ("T 2.8.9", RPE_PART, lambda p: p == "Rack mount",
     "the steering's stationary parts inside the RPE: the rack's strip "
     "and clamps (its housing is not a body of the model: the clamps' "
     "straps close round it)"),
    ("T 6.1.9", SURFACE_PART, lambda p: p.startswith((
        "Master cylinder", "Brake reservoir", "Brake line", "Brake hose",
        "Brake union", "Brake tee")),
     "every part of the brake system outside the rims (the master "
     "cylinders, reservoirs and their hoses, the lines, hoses, unions and "
     "the tee) inside the surface envelope"),
    ("T 11.12.3", SURFACE_PART, lambda p: p.startswith((
        "APPS sensor", "Brake pressure sensor", "BSPD current sensor",
        "Inertia switch", "BOTS", "AS camera", "AS status indicator",
        "RES ")),
     "every sensor, camera and component and its housing and mounting "
     "inside the surface envelope (the AS's camera, ASSIs and RES module "
     "with their brackets and tabs among them)"),
]


def containment(d, T, env, car="Car"):
    """A `contained_in` requirement per (rule, leaf) of CONTAINED, in
    `car`: the leaf (its id chain) inside its envelope's occurrence.
    Returns the rows (name, rule, leaf, envelope, id)."""
    car_id = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}[car]
    rows = []
    for rule, which, pick, why in CONTAINED:
        for key, lf in sorted(T.leaves.items()):
            if not pick(lf["part"]):
                continue
            name = f"{rule}: {key} inside the {which.split(' (')[0]}"
            r = d.call("add_requirement", name=name, measure={
                "kind": "contained_in", "document": car_id,
                "a": _chain(lf), "b": env[which]["occurrence"]},
                bound={"kind": "at_most", "value": 0.0}, source=why,
                rule=rule)
            rows.append({"name": name, "rule": rule, "leaf": key,
                         "envelope": which, "id": r.get("id")})
    return rows


# --- T 3.8.7 --------------------------------------------------------------
HOOP_MEMBERS = ("Main hoop", "MH brace L", "MH brace R", "MH top stay L",
                "MH top stay R")


def _joints(d, asm, kinds, T0=None, path=(), idpath=()):
    """Every mate under `asm`, its two sides as (id chain, the feature that
    made the face it is on, or None); and every leaf there, {id chain:
    (path, part, its box's corners in the car)}."""
    import fs_tree as TR
    R0, p0 = T0 if T0 else (np.eye(3), np.zeros(3))
    d.call("set_active_part", part=asm)
    mates = [tuple(
        (idpath + (s["occurrence"],) + tuple(s.get("inner_path") or []),
         ((s.get("anchor") or {}).get("face") or {}).get("feature_id"))
        for s in (m["a"], m["b"]))
        for m in d.call("list_mates")["mates"]]
    leaves = {}
    for o in d.call("list_occurrences", bounds=True)["occurrences"]:
        ids, nm = idpath + (o["id"],), kinds["by_id"][o["part_id"]]
        if kinds["type"].get(nm) == "assembly":
            tr = o["transform"]
            ms, ls = _joints(d, nm, kinds, (
                R0 @ TR.quat_R(tr["orientation"]),
                R0 @ np.array(tr["position"], float) + p0),
                path + (o["name"],), ids)
            mates += ms
            leaves.update(ls)
        elif o.get("visible", True) and o.get("bbox_min"):
            lo, hi = o["bbox_min"], o["bbox_max"]
            box = np.array([[(lo, hi)[k >> a & 1][a] for a in range(3)]
                            for k in range(8)], float)
            leaves[ids] = ("/".join(path + (o["name"],)), nm,
                           box @ R0.T + p0)
    return mates, leaves


def _on_centrelines(g):
    """Points on the primary members' centrelines: their ends and, at a
    bend, where the arc starts and ends (its corner is off the tube)."""
    import fs_frame as F
    prim, out = set(primary_members(g)), set()
    for m in g.members:
        if m["name"] not in prim:
            continue
        P = [np.asarray(q, float) for q in m["points"]]
        out |= {tuple(P[0]), tuple(P[-1])}
        for a, c, b in zip(P, P[1:], P[2:]):
            t, _ = F.bend_tangent(a, c, b, m.get("former") or 0.0)
            for q in (a, b):
                out.add(tuple(c + (q - c) * t / np.linalg.norm(q - c)))
    return sorted(out)


def _hull_planes(pts):
    """The half-spaces (n, h) of the convex hull of a few points, outward:
    every plane through three of them with the rest on one side."""
    import itertools
    P = np.asarray(pts, float)
    k = np.array(list(itertools.combinations(range(len(P)), 3)))
    n = np.cross(P[k[:, 1]] - P[k[:, 0]], P[k[:, 2]] - P[k[:, 0]])
    L = np.linalg.norm(n, axis=1)
    n, k = n[L > 1.0] / L[L > 1.0][:, None], k[L > 1.0]
    h = np.einsum("ij,ij->i", n, P[k[:, 0]])
    side = n @ P.T - h[:, None]
    out = (side <= 1e-6).all(axis=1)
    back = (side >= -1e-6).all(axis=1)
    return np.concatenate([n[out], -n[back]]), \
        np.concatenate([h[out], -h[back]])


def hoop_items(d, g, car="Car"):
    """T 3.8.7: what is attached to the main hoop or its braces, read from
    the car's joints, and for each that nothing else braces, where it
    stands against the RPE.

    An item is a part with a joint on one of those tubes. One that is
    joined to another member of the frame as well is braced by it: it
    cannot bend the hoop alone. (A weld-on part is one item: its tabs are
    tied together by what is bolted over all of them.) One that is not,
    and everything that hangs from it, joint by joint to the first part
    with a joint on the frame of its own, must lie inside the RPE: the
    app's check_containment against its hull. The frame's own bolted joints
    (fs_lugs) are primary structure, not items. The brake light, behind the rear plane, is the
    control: it stands outside, and must be seen to."""
    import fs_lugs
    import fs_mount as FM
    T = FM.Tree(d, car)
    env = build_envelopes(d, g, T, car=car, which=(RPE_PART,))
    rpe = env[RPE_PART]["occurrence"]
    parts = d.call("list_parts")["parts"]
    kinds = {"by_id": {p["id"]: p["name"] for p in parts},
             "type": {p["name"]: p["type"] for p in parts}}
    d.call("set_active_part", part="Frame")
    body = {b["created_by"]: b["name"]
            for b in d.call("get_state")["bodies"]}
    mates, leaf = _joints(d, car, kinds)
    frame = tuple(T[FRAME_LEAF]["ids"])
    own = {c for c, (_, p, _) in leaf.items() if p in fs_lugs.PARTS.values()}
    on, beside, unread = {}, {}, 0
    for a, b in mates:
        for (c, _), (q, fid) in ((a, b), (b, a)):
            if c in own or c == frame or c not in leaf:
                continue
            if q == frame:
                if fid not in body:
                    unread += 1
                on.setdefault(c, set()).add(body.get(fid, "?"))
            elif q not in own and q in leaf:
                beside.setdefault(c, set()).add(q)
    d.call("set_active_part", part=car)

    def name(c):
        return leaf[c][0]
    hoop = set(HOOP_MEMBERS)
    first = sorted((c for c, ms in on.items() if ms & hoop), key=name)
    braced = [{"item": name(c), "on": sorted(on[c] & hoop),
               "braced_by": sorted(on[c] - hoop)}
              for c in first if on[c] - hoop]
    root = {c: c for c in first if not on[c] - hoop}
    todo = list(root)
    while todo:
        c = todo.pop()
        for q in beside.get(c, ()):
            if q not in root and q not in on:
                root[q] = root[c]
                todo.append(q)

    # inside the hull of the members' centrelines is inside the RPE: only
    # what reaches past it is measured
    n, h = _hull_planes(_on_centrelines(g))

    def past(c):
        if (leaf[c][2] @ n.T <= h).all():
            return 0.0
        r = d.request("check_containment", {
            "a": "/".join(map(str, c)) if len(c) > 1 else c[0],
            "b": rpe}, timeout=600)
        return 0.0 if r["inside"] else round(float(r["protrusion_mm"]), 2)
    alone = [{"item": name(c), "hangs_from": name(r),
              "on": sorted(on[r] & hoop), "outside_mm": past(c)}
             for c, r in sorted(root.items(), key=lambda kv: name(kv[0]))]
    lamp = min((c for c, (_, p, _) in leaf.items()
                if p.startswith("Brake light (")), key=name)
    control = {"item": name(lamp), "outside_mm": past(lamp)}
    outside = [r for r in alone if r["outside_mm"] > 0.0]
    return {"braced": braced, "alone": alone, "outside": outside,
            "control": control, "joints_unread": unread,
            "pass": bool(first) and not outside and not unread and
            control["outside_mm"] > 0.0}


# --- EV 4.10.8 -----------------------------------------------------------
def tsal_groups(c, step_deg, eye_step, reach, eye_z, plan, hoop_deg,
                hoop_ignore):
    """One group of eyes per direction round the lamp's centre `c`: eyes
    `eye_z` over the ground every `eye_step` out to `reach`, those
    outside the car's `plan` (x0, x1, half width); within `hoop_deg` of
    the main hoop's plane the group ignores `hoop_ignore` (a direction
    only the main hoop blocks is excused)."""
    px0, px1, ph = plan
    out = []
    for k in range(int(round(360.0 / step_deg))):
        deg = k * step_deg
        az = math.radians(deg)
        eyes = []
        for dist in np.arange(eye_step, reach + 0.1, eye_step):
            e = [float(c[0] + dist * math.cos(az)),
                 float(c[1] + dist * math.sin(az)), float(eye_z)]
            if px0 <= e[0] <= px1 and abs(e[1]) <= ph:
                continue                         # inside the car's plan
            eyes.append(e)
        grp = {"name": f"{deg:g} deg", "points_mm": eyes}
        if min(abs(deg - 90.0), abs(deg - 270.0)) < hoop_deg:
            grp["ignore"] = hoop_ignore
        out.append(grp)
    return out


def lens_face(d, part, body="lens"):
    """The lens's lit face: the outer cylinder of its `body`."""
    d.call("set_active_part", part=part)
    feats = d.call("get_state")["features"]
    fid = next(f["id"] for f in feats if f.get("name") == body)
    r = d.call("list_elements", made_by=fid)
    faces = [f for b in r["bodies"] if b["name"] == body for f in b["faces"]
             if f.get("kind") == "cylinder"]
    f = max(faces, key=lambda f: f.get("radius") or 0.0)
    return {"feature_id": fid, "element": f["name"]}


def check(d, ids, timeout=3000):
    """Check the requirements `ids`; their rows as the app answers them."""
    t0 = time.time()
    d.request("check_requirements", {"ids": [i for i in ids if i]},
              timeout=timeout)
    lst = {x["id"]: x for x in d.call("list_requirements")["requirements"]}
    return {i: lst.get(i, {}) for i in ids if i}, round(time.time() - t0, 1)


def state_value(row):
    return row.get("state"), row.get("value")


# --- T 4.8.2 and T 7.2.3 -------------------------------------------------
def leaves_named(T, prefixes, exclude=()):
    """The leaves of `T` whose part's name starts with one of `prefixes`
    (and with none of `exclude`), by key."""
    return {k: lf for k, lf in sorted(T.leaves.items())
            if lf["part"].startswith(tuple(prefixes))
            and not lf["part"].startswith(tuple(exclude))}


def _seats(d, asm, kinds, idpath=()):
    """Every visible leaf under `asm` as (its id chain, the id chain of
    the leaf it rides or None): a fastener in its hole is `attached_to` an
    occurrence of the same assembly, `attach_seat.inner_path` the part
    inside that one."""
    d.call("set_active_part", part=asm)
    out = []
    for o in d.call("list_occurrences")["occurrences"]:
        if not o.get("visible", True):
            continue
        ids = idpath + (o["id"],)
        pn = kinds["by_id"][o["part_id"]]
        if kinds["type"].get(pn) == "assembly":
            out += _seats(d, pn, kinds, ids)
            continue
        seat = None
        if o.get("attached_to") is not None:
            inner = (o.get("attach_seat") or {}).get("inner_path") or []
            seat = idpath + (o["attached_to"],) + tuple(inner)
        out.append((ids, seat))
    return out


PASS_GAP_MM = 1.0   # a fastener this near the panel passes its hole
BESIDE_HOPS = 2     # bolted joints from a panel to what a fastener
#                     through it may be seated on (riding)


def _bolted(d, asm, kinds, idpath=()):
    """Every bolted mate under `asm` as a pair of id chains (each side's
    occurrence and the part inside it)."""
    d.call("set_active_part", part=asm)
    out = []
    for m in d.call("list_mates")["mates"]:
        if m.get("type") == "fastened" and m.get("bolted"):
            out.append(tuple(idpath + (s["occurrence"],) +
                             tuple(s.get("inner_path") or [])
                             for s in (m["a"], m["b"])))
    d.call("set_active_part", part=asm)
    for o in d.call("list_occurrences")["occurrences"]:
        pn = kinds["by_id"][o["part_id"]]
        if kinds["type"].get(pn) == "assembly":
            out += _bolted(d, pn, kinds, idpath + (o["id"],))
            d.call("set_active_part", part=asm)
    return out


def riding(d, asm, targets):
    """The id chains of every leaf of `asm` that rides one of `targets`
    (id chains of leaves: a fastener seated in a hole of it or of a part
    bolted to it, a nut or a washer on that fastener, and so on): a panel's
    own fasteners, picked by
    the occurrence each is seated on, never by the part's name (an ISO 7380
    M5 holds the firewall and the body panels alike)."""
    parts = d.call("list_parts")["parts"]
    kinds = {"by_id": {p["id"]: p["name"] for p in parts},
             "type": {p["name"]: p["type"] for p in parts}}
    allv = _seats(d, asm, kinds)
    bolts = _bolted(d, asm, kinds)
    d.call("set_active_part", part=asm)
    on = {tuple(int(i) for i in str(t).split("/")) for t in targets}
    # what hangs from one of them by bolts alone (a clip's stand-off, the
    # clip on it: bolted to the panel and to each other and to nothing
    # else) is a carrier, not itself counted; a fastener seated on a
    # carrier is the panel's where it passes through the panel's hole
    # (within PASS_GAP_MM of the panel it hangs from), as a clip's bolt
    # does, and a bolt holding a box to its carrier does not
    partners = {}
    for a, b in bolts:
        partners.setdefault(a, set()).add(b)
        partners.setdefault(b, set()).add(a)
    root = {t: t for t in on}
    grew = True
    while grew:
        grew = False
        for y, ps in partners.items():
            if y in root:
                continue
            hung = [p_ for p_ in ps if p_ in root]
            if hung and all(p_ in root or partners.get(p_) == {y}
                            for p_ in ps):
                root[y] = root[hung[0]]
                grew = True
    near = {}

    def passes(ids, panel):
        k = (ids, panel)
        if k not in near:
            r = d.request("interference", {
                "a": "/".join(str(i) for i in ids),
                "b": "/".join(str(i) for i in panel)}, timeout=600)
            near[k] = float(r.get("distance", 1e9)) <= PASS_GAP_MM
        return near[k]
    # a part bolted to a panel, or bolted to one that is, that does not
    # hang from it (the LV plate on its stand-offs on the TS bay's lid):
    # a fastener seated on it is the panel's where it passes the panel's
    # hole, as a carrier's is (BESIDE_HOPS bolted joints away)
    beside = {}
    for t in list(root):
        if root[t] != t:
            continue
        front = {t}
        for _ in range(BESIDE_HOPS):
            nxt = set()
            for f in front:
                for p_ in partners.get(f, ()):
                    if p_ == t or p_ in nxt:
                        continue
                    nxt.add(p_)
                    if p_ not in root and t not in beside.get(p_, ()):
                        beside.setdefault(p_, []).append(t)
            front = nxt
    out = set()
    grew = True
    while grew:
        grew = False
        for ids, seat in allv:
            if not seat or ids in on:
                continue
            seat = tuple(seat)
            if seat in on or (seat in root and passes(ids, root[seat])) \
                    or any(passes(ids, t) for t in beside.get(seat, ())):
                on.add(ids)
                out.add(ids)
                grew = True
    return sorted("/".join(str(i) for i in c) for c in out)


def firewall_members(d):
    """The frame members the firewall's layers are cut round: the bodies
    its `Pipe` holes are named for (stage_controls.build_firewall, '<member>
    hole'), read from the built parts."""
    out = set()
    for nm in FIREWALL_LAYERS:
        d.call("set_active_part", part=nm)
        for f in d.call("get_state")["features"]:
            if f.get("type") == "Pipe" and not f.get("suppressed") \
                    and (f.get("name") or "").endswith(" hole"):
                out.add(f["name"][:-len(" hole")])
    return sorted(out)


def firewall_joints(d, TW):
    """The frame's bolted joints the firewall's layers are cut round (its
    Extrudes '<member> joint hole', stage_controls.build_firewall): each
    joint part's bodies of those joints, by id chain, and the fasteners
    seated on the forks (every lug joint's: the ones far from the
    firewall stand out of every line it is asked about); and the tubes a
    joint's hole takes in (a rail's beside the fork), by name."""
    import fs_lugs
    members, tubes = set(), set()
    for nm in FIREWALL_LAYERS:
        d.call("set_active_part", part=nm)
        for f in d.call("get_state")["features"]:
            n_ = f.get("name") or ""
            if f.get("type") == "Extrude" and not f.get("suppressed") \
                    and " joint hole" in n_:
                mn, _, rest = n_.partition(" joint hole")
                members.add(mn)
                tubes.update(t for t in rest.split(" + ") if t)
    if not members:
        return [], []
    joints = tuple(f"{j['name']}," for j, _ in fs_lugs.laid()
                   if j["member"]["name"] in members)
    out = []
    for part in fs_lugs.PARTS.values():
        lf = TW.leaves.get(f"Car/Frame (car)/{part}")
        if lf is None:
            continue
        bodies = sorted(b for b in body_names(d, part)
                        if b.startswith(joints))
        if bodies:
            out.append({"occurrence": _chain(lf), "bodies": bodies})
    # the joints' own bolts, nuts and washers (fs_lugs.bolts: named for
    # their joint; seated in a fork's hole and the tongue's, they ride
    # neither alone)
    out += [{"occurrence": _chain(lf)} for p_, lf in sorted(TW.leaves.items())
            if ("/" + p_).endswith("/Frame (car)/" + p_.rsplit("/", 1)[-1])
            and p_.rsplit("/", 1)[-1].startswith(joints)]
    forks = TW.leaves.get(f"Car/Frame (car)/{fs_lugs.PARTS['forks']}")
    if forks is not None:
        out += [{"occurrence": c} for c in riding(d, WITH_DRIVER,
                                                  [_chain(forks)])]
    return out, sorted(tubes)


def blocked_rows(d, doc, sources, driver, z_cut, by, rule, what,
                 spacing_mm, why):
    """A `line_of_sight` requirement per source (name -> region): every
    line from it to the driver's matter under z_cut crosses one of `by`
    (occurrences, by id chain, or regions {occurrence, bodies}). Returns
    the rows (name, rule, source, id)."""
    to = {"occurrence": driver,
          "clip": {"origin_mm": [0.0, 0.0, float(z_cut)],
                   "normal": [0.0, 0.0, -1.0]}}
    by_ = [k if isinstance(k, dict) else {"occurrence": k} for k in by]
    rows = []
    for name, region in sources.items():
        nm = f"{rule}: {name} {what}"
        r = d.call("add_requirement", name=nm, measure={
            "kind": "line_of_sight", "document": doc, "from": region,
            "to": to, "expect": "blocked", "by": by_,
            "spacing_mm": float(spacing_mm)},
            source=why, rule=rule)
        rows.append({"name": nm, "rule": rule, "source": name,
                     "id": r.get("id")})
    return rows


# --- inside a body --------------------------------------------------------
def inside_solid(d, origins, up=(0.0, 0.0, 1.0), ignore=None):
    """Which origins stand inside a body of the active assembly (less
    `ignore`): a ray up from each crosses some body an odd number of
    times."""
    q = {"rays": [{"origin_mm": [float(v) for v in o], "direction": list(up),
                   "all": True} for o in origins]}
    if ignore:
        q["ignore"] = ignore
    r = d.request("ray_cast", q, timeout=600)
    out = []
    for ray in r["rays"]:
        n = {}
        for h in ray.get("hits") or []:
            k = (h.get("occurrence"), h.get("body"))
            n[k] = n.get(k, 0) + 1
        out.append(any(v % 2 for v in n.values()))
    return out


# --- the systems stage's rows, all of them --------------------------------
WITH_DRIVER = "Car with driver"
TSAL_LEAF = "Car/Systems (car)/Shutdown circuit and lights/TSAL"
DRIVER = "Driver"
# T 4.8.2's firewalls: two layers each (T 4.8.7), every one a leaf of the
# car; the TS parts' lines to the driver must cross one
FIREWALL_LAYERS = ("Firewall aluminium (TS side)",
                   "Firewall insulator (FR4, driver side)")
FIREWALLS = ("Firewall aluminium (TS side)", "Firewall insulator (FR4",
             "Firewall grommet",
             "TS bay front plate", "TS bay lid", "TS bay side skirt",
             "TS duct (", "TS duct footwell cover")
# the parts screwed through the TS bay lid from the cockpit side (with the
# fasteners seated in them): a firewall's own stack where it passes
THROUGH_LID = ("Spacer 10 x 5 (LV plate)",)
# T 7.2.3's covers for the plain water: the firewalls, the coolant shields
# over the radiators' hoses, the inverters' hose shrouds, the catch cans'
# guards and the side bodywork
WATER_COVERS = FIREWALLS + ("Coolant shield", "Coolant cover edge trims",
                            "Inverter hose shroud",
                            "Catch can guard", "Side panel front",
                            "Slant panel", "Side panel rear",
                            "Cockpit surround", "Sidepods")
WATER_COVER_EXCLUDE = ("Coolant shield tabs", "Coolant shield spacers")
COVER_MIN_C = 100.0     # T 7.2.3: "Permanently rated for at least 100 C"


def is_cover(part):
    """Whether `part` is one of T 7.2.3's covers by name (its rating is
    read from the part: rated_covers)."""
    return part.startswith(WATER_COVERS) and \
        not part.startswith(WATER_COVER_EXCLUDE)


def rated_covers(d, parts):
    """Each part's recorded `service_max_c` (fs_systems.set_service), None
    where it has none."""
    out = {}
    for pn in sorted(set(parts)):
        d.call("set_active_part", part=pn)
        v = None
        for x in d.call("list_variables").get("variables", []):
            if x.get("name") == "service_max_c" and \
                    x.get("scope", "part") == "part":
                v = x.get("value")
        out[pn] = v
    return out
# the plain water (T 7.2.3): the radiators, the pumps, the header tanks,
# the catch cans, the fittings in the hoses and the hoses; the wheel
# motors' hoses and fittings are the rule's exception
WATER_PARTS = ("Header tank", "Coolant pump", "Coolant catch can",
               "Coolant bulkhead union", "Coolant tee", "Coolant return Y")


CLAMP_SET = "Hose clamps (worm drive)"


def body_names(d, part):
    """The names of `part`'s bodies."""
    d.call("set_active_part", part=part)
    return [b["name"] for b in d.call("get_state").get("bodies") or []]


def is_water(part):
    low = part.lower()
    return (part == "Radiator" or part.startswith(WATER_PARTS)
            or (low.startswith(("hose", "header ")) and "motor" not in low))


# the TSAC: its container's front and top face the driver
TSAC_SOURCES = ("TSAC wall U", "TSAC lid")
SIGHT_SPACING_MM = 25.0
# T 7.2.3's sources at twice that: every row's verdict the same at 25 and
# 50 (2026-12-16, on the car as built: both rules' rows together checked in
# 219 s at 25, 67 s at 50; each failing row still failing). T 4.8.2's stay at 25:
# they pass, and a coarser sample is what could pass a gap a finer one
# sees (the LV battery's case read 33 failing lines at 25, 12 at 50)
WATER_SPACING_MM = 50.0


def _z_cut():
    """T 4.8.2's and T 7.2.3's plane: 100 mm over the tallest driver's
    helmet's bottom."""
    import fs_controls as C
    p = C.percy()
    return p["head"][1] - p["r_head"] + C.FIREWALL_ABOVE_HELMET


def systems_sight(d, g, D):
    """Every row this module adds to the systems stage's car, added and
    checked: the envelopes and what they contain, EV 4.10.8's eyes, T
    4.8.2's and T 7.2.3's lines to the driver. Returns the receipt's
    `sight` (each row's state, value and what blocked it; the seconds)."""
    import fs_mount as FM
    import stage_systems as SS
    t0 = time.time()
    out = {}
    T = FM.Tree(d, "Car")
    env = build_envelopes(d, g, T)
    out["envelopes"] = env
    T = FM.Tree(d, "Car")
    rows = containment(d, T, env)
    # EV 4.10.8: on the car with its driver (the helmet stands in the way)
    info = D["info"]
    c = info["safety"]["tsal"]["centre"]
    groups = tsal_groups(c, SS.TSAL_AZ_STEP_DEG, SS.TSAL_EYE_STEP_MM,
                         SS.TSAL_REACH_MM, SS.TSAL_EYE_Z_MM, SS.car_plan(),
                         SS.TSAL_HOOP_DEG,
                         None)
    TW = FM.Tree(d, WITH_DRIVER)
    hoop = [{"occurrence": _chain(TW[f"Car/{FRAME_LEAF}"]),
             "bodies": list(SS.TSAL_HOOP_MEMBERS)}]
    for gr in groups:
        if "ignore" in gr:
            gr["ignore"] = hoop
    lens = lens_face(d, TW[TSAL_LEAF]["part"])
    wd = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
    d.call("set_active_part", part=WITH_DRIVER)
    r = d.call("add_requirement", name="EV 4.10.8: the TSAL's lit face "
               "seen from 1.6 m within 3 m", measure={
                   "kind": "line_of_sight", "document": wd[WITH_DRIVER],
                   "from": {"groups": groups},
                   "to": {"occurrence": _chain(TW[TSAL_LEAF]),
                          "faces": [lens]},
                   "expect": "clear"},
               source="for every degree round the lamp, one eye 1.6 m over "
               "the ground every 50 mm out to 3 m (outside the car's "
               "plan) sees the lens's whole lit face; within 10 deg of "
               "the main hoop's plane the hoop itself is excused",
               rule="EV 4.10.8")
    rows.append({"name": "EV 4.10.8: the TSAL's lit face seen from 1.6 m "
                 "within 3 m", "rule": "EV 4.10.8", "id": r.get("id")})
    # T 4.8.2 and T 7.2.3: the driver under the plane
    z = _z_cut()
    fw = leaves_named(TW, FIREWALLS)
    ts = {k: lf for k, lf in TW.leaves.items()
          if (_ts(lf["part"]) and not lf["part"].startswith(EV_4_4_3))
          or lf["part"].startswith(TSAC_SOURCES)}
    # (by id chain: a leaf's name may repeat in its sub-assembly)
    src = {k: {"occurrence": _chain(lf)} for k, lf in sorted(ts.items())}
    fw = [_chain(lf) for lf in fw.values()]
    # T 4.8.2: the firewalls' own fasteners are the firewall (each seated
    # in its hole: picked by the occurrence it rides)
    fw_own = riding(d, WITH_DRIVER, fw)
    out["firewall_fasteners"] = len(fw_own)
    fw = fw + fw_own
    # and what is screwed through the TS bay lid from the other side: the
    # LV plate's spacers on it and their screws, up through the lid's
    # clearance holes into the enclosure's rib. A line through such a hole
    # misses the screw only by its clearance and meets the spacer and the
    # stack beside it (the reading trim_seals takes for the water covers);
    # AMK's kit, its top reaching the rib, saw up the front spacer's screw
    # through that clearance (1 and 3 lines of 12 million)
    through_lid = [_chain(lf) for lf in
                   leaves_named(TW, THROUGH_LID).values()]
    lid_stack = riding(d, WITH_DRIVER, through_lid)
    out["through_lid"] = len(through_lid) + len(lid_stack)
    fw = fw + through_lid + lid_stack
    # and the frame's tubes where they pass through it (T 4.8.8 lets the
    # chassis through the TS firewall; T 4.8.5 seals the pass-through):
    # each member the firewall's own holes are cut round, by body, so a
    # tube counts only because the firewall is cut for it
    # (and the TS bay lid's: the main hoop plane's low V legs through its
    # grommets, fs_systems.lid_grommets)
    joints, in_joints = firewall_joints(d, TW)
    through = sorted(set(firewall_members(d)) | set(in_joints)
                     | set(D.get("firewall_members") or []))
    out["firewall_members"] = through
    frame = _chain(TW[f"Car/{FRAME_LEAF}"])
    if through:
        fw = fw + [{"occurrence": frame, "bodies": through}]
    # and the frame's bolted joints the firewall is cut round, each in its
    # grommet (a joint, its bolts and its tongue, where a member bolted at
    # the main hoop passes)
    out["firewall_joints"] = len(joints)
    fw = fw + joints
    # the firewall's edge is sealed against the main hoop's legs up to its
    # top (fs_controls.firewall_outline: on the hoop's centreline): the
    # hoop below that, and the runs through the firewall inside its
    # thickness (each sealed in its grommet or gland: its own section
    # closes the hole), are the firewall too
    edge, runs = firewall_seals(TW, D)
    out["firewall_seals"] = {"main_hoop_below_mm": edge["clip"]["origin_mm"]
                             [2], "runs": sorted(runs)}
    seals = [edge] + list(runs.values())
    fw = fw + seals
    # the TS bay's skirt is sealed round the SIS diagonal it is cut for
    # (its band's grommet) and round the coolant hoses through its holes
    # (their split grommets): each, inside the skirt's two layers, is the
    # skirt (T 4.8.5's sealed pass-through, as the main firewall's runs)
    sk = skirt_seals(TW, D)
    out["skirt_seals"] = sorted(sk)
    fw = fw + list(sk.values())
    rows += blocked_rows(
        d, wd[WITH_DRIVER], src, DRIVER, z, fw, "T 4.8.2",
        "behind a firewall from the driver", SIGHT_SPACING_MM,
        "every straight line from the TS part (or the LV battery, or the "
        "TSAC) to the tallest driver below 100 mm over the helmet's bottom "
        "crosses a two-layer firewall; the outboard wheel motors' leads "
        "are outside the RPE (T 4.8.9)")
    wc = leaves_named(TW, WATER_COVERS, WATER_COVER_EXCLUDE)
    # only a cover permanently rated for 100 C (T 7.2.3), as recorded on
    # its part; the rest are named in the receipt and cover nothing
    rate = rated_covers(d, [lf["part"] for lf in wc.values()])
    out["cover_ratings_c"] = rate
    wc = [_chain(lf) for lf in wc.values()
          if (rate.get(lf["part"]) or 0.0) >= COVER_MIN_C]
    # and the covers' own (each seated in its hole)
    wc_own = riding(d, WITH_DRIVER, wc)
    out["cover_fasteners"] = len(wc_own)
    # the firewall is a cover: what is the firewall above (the tubes it
    # is cut round, the hoop it is sealed to, the runs in its holes)
    wc = wc + wc_own + ([{"occurrence": frame, "bodies": through}]
                        if through else []) + seals + joints
    ts_ = trim_seals(d, TW, D, WITH_DRIVER, wc_own)
    out["trim_seals"] = sorted(ts_)
    wc += list(ts_.values())
    # (a source's own body that stands in a cover's cut-out is a bracket's:
    # solid metal, it holds no water)
    dry = {}
    for nm_, x in ts_.items():
        for b in (x.get("bodies") or []) if "bracket" in nm_ else []:
            dry.setdefault(x["occurrence"], set()).add(b)
    wa = {k: lf for k, lf in sorted(TW.leaves.items())
          if is_water(lf["part"])}
    # (the clamps on the wheel motors' hoses are those hoses' own, which
    # the rule excepts: the set's other clamps are the sources)
    motor_clamps = set(D.get("motor_clamp_bodies") or [])

    def water_region(lf):
        r = {"occurrence": _chain(lf)}
        if lf["part"].startswith(CLAMP_SET) and motor_clamps:
            r["bodies"] = sorted(
                b for b in body_names(d, lf["part"]) if b not in motor_clamps)
        elif dry.get(r["occurrence"]):
            r["bodies"] = sorted(b for b in body_names(d, lf["part"])
                                 if b not in dry[r["occurrence"]])
        return r
    out["water_sources_less_motor_clamps"] = len(motor_clamps)
    rows += blocked_rows(
        d, wd[WITH_DRIVER], {k: water_region(lf)
                             for k, lf in wa.items()}, DRIVER,
        z, wc, "T 7.2.3",
        "covered from the driver",
        WATER_SPACING_MM,
        "every straight line from the plain-water part to the tallest "
        "driver below 100 mm over the helmet's bottom crosses a firewall "
        "or a cover")
    # the lamps, the numbers and the wheels seen from outside and from the
    # driver's seat (fs_seen), checked with the rest
    import fs_seen
    rows += fs_seen.add(d, g, D, TW, wd[WITH_DRIVER], WITH_DRIVER)
    out["added_s"] = round(time.time() - t0, 1)
    res, s = check(d, [x["id"] for x in rows])
    out["check_s"] = s
    out["rows"] = []
    for x in rows:
        a = res.get(x["id"], {})
        det = a.get("detail") or {}
        out["rows"].append(x | {
            "state": a.get("state"), "value": a.get("value"),
            "note": (a.get("note") or "")[:300],
            "blocked_by": det.get("blocked_by"),
            "failing": det.get("failing"), "lines": det.get("lines")})
    return out


def firewall_seals(TW, D):
    """The main hoop below the firewall's top (its edge sealed against the
    hoop's legs), and each run through the firewall clipped to its
    thickness: (the hoop's target, {leaf: target}). The runs: the app's
    routes through its grommets (stage_systems.FIREWALL_OPENING_ROUTES)
    and fs_systems' drawn runs that cross its plane (D["firewall"])."""
    import fs_controls as C
    import fs_spec as S
    import stage_systems as SS
    fw = S.read_stage_data("controls")["firewall"]
    x0 = float(fw["x"])
    x1 = x0 + C.FW_INSULATOR + C.FW_AL
    slab = [{"origin_mm": [x0, 0.0, 0.0], "normal": [1.0, 0.0, 0.0]},
            {"origin_mm": [x1, 0.0, 0.0], "normal": [-1.0, 0.0, 0.0]}]
    edge = {"occurrence": _chain(TW[f"Car/{FRAME_LEAF}"]),
            "bodies": ["Main hoop"],
            "clip": {"origin_mm": [0.0, 0.0, float(fw["z_top"])],
                     "normal": [0.0, 0.0, -1.0]}}
    import fs_brakes
    import fs_loom
    names = {f"Car/{n}" for n in SS.FIREWALL_OPENING_ROUTES}
    # the bulkhead fittings through it (the rear brake tee's leg, the LV
    # loom's connector): their bodies fill their holes
    fittings = (fs_brakes.TEE_PART, fs_loom.BH_PART)
    crossing = {h[4] for h in D.get("firewall") or []}
    parts = {r.get("part") for r in D["routes"]
             if r["name"] in crossing and r.get("part")}
    runs = {}
    for k, lf in TW.leaves.items():
        if k in names or (k.startswith("Car/Systems (car)/")
                          and (lf["part"] in parts
                               or lf["part"].startswith(fittings))):
            runs[k] = {"occurrence": _chain(lf), "clip": slab}
    return edge, runs


def trim_seals(d, TW, D, asm, named):
    """What the coolant covers' edge trims are cast round, clipped to its
    cover's thickness ({name: target}): a tab, a spacer or a bolt of solid
    metal closes the cut-out it stands in as the trim round it does (T
    7.2.3's cover is rated 100 C: aluminium and steel are), as the runs in
    the firewall's holes do. Nothing of it outside the sheet's 1 mm
    counts, but for a spacer and the bolt, washers and nut on it, which
    count whole: a line through the cut-out can miss them in the sheet only
    by the bolt's clearance in its hole, and meets the stack beside it. A
    frame tube does not count (the README's reading: frame tubes are no
    cover). `named`: leaves that are covers
    already. A body in two covers is one target, which takes one convex
    clip: it counts in both sheets and, where they meet, between them."""
    import fs_systems as SY
    import fs_tree as TR
    out, seen = {}, set(named)
    held = {}               # key -> (its name in out, its sheet's corners)
    bolts = [lf for lf in TR.leaves(d, asm, TW.by_id, TW.kinds)
             if lf["part"].startswith(("ISO ", "DIN ", "ASME "))]
    for sl in D.get("trim_seals") or []:
        for side in (1.0, -1.0):
            M = np.diag([1.0, side, 1.0])
            o, u, v = (M @ np.asarray(sl[k], float) for k in "ouv")
            # (the sheet from o to o + n t: n = u x v on the left, its
            # mirror on the right)
            n = side * np.cross(u, v)
            e = o + n * sl["t"]
            slab = [{"origin_mm": [float(x) for x in o],
                     "normal": [float(x) for x in n]},
                    {"origin_mm": [float(x) for x in e],
                     "normal": [float(-x) for x in n]}]
            tag = sl["name"] + (" (R)" if side < 0 else "")
            a0, a1, c0, c1 = sl["rect"]
            corners = [p_ + u * a + v * c for p_ in (o, e)
                       for a in (a0, a1) for c in (c0, c1)]
            here = []
            for part, body in sl["bodies"]:
                if part in ("Frame", "beside it") or is_cover(part):
                    continue        # a tube; the bolts, below; another cover
                lf = next((x for x in TW.leaves.values()
                           if x["part"] == part and
                           (np.linalg.det(x["R"]) * side) > 0), None)
                if lf is not None:
                    here.append((part, body, lf))
                    continue
                # (a part not mirrored holds the right's bodies beside the
                # left's: those that stand in the sheet there)
                lf = next((x for x in TW.leaves.values()
                           if x["part"] == part), None)
                for b in (D["parts"].get(part) or {}).get("bodies") or []:
                    P = SY._dense_samples(b) if lf is not None else []
                    if len(P) and np.any(
                            (np.abs((P - o) @ n - sl["t"] / 2) < 2.0)
                            & ((P - o) @ u > a0) & ((P - o) @ u < a1)
                            & ((P - o) @ v > c0) & ((P - o) @ v < c1)):
                        here.append((part, b["name"], lf))
            for part, body, lf in here:
                key = (_chain(lf), body)
                if key in held:
                    # in a second sheet: the half-spaces of either that
                    # hold the other's
                    nm_, cs0 = held[key]
                    t_ = out[nm_]
                    if "clip" in t_:
                        t_["clip"] = [
                            h for h, q_ in [(h, corners) for h in t_["clip"]]
                            + [(h, cs0) for h in slab]
                            if all((np.asarray(p_) - h["origin_mm"])
                                   @ np.asarray(h["normal"]) > -1e-6
                                   for p_ in q_)]
                        if not t_["clip"]:
                            t_["clip"] = slab
                    held[key] = (nm_, cs0 + corners)
                    continue
                if key in seen or key[0] in seen:
                    continue
                seen.add(key)
                tgt = {"occurrence": key[0], "bodies": [body]}
                nm_ = f"{tag}: {part} ({body})"
                out[nm_] = tgt if part.startswith("Spacer") \
                    else dict(tgt, clip=list(slab))
                held[key] = (nm_, corners)
            for lf in bolts:
                ax = lf["R"][:, 2]
                if _chain(lf) in seen:
                    continue
                if abs(float(ax @ n)) < 0.3:
                    # (one that lies in the sheet, the trim cast on it)
                    q = lf["p"] - o
                    if abs(float(q @ n)) < 5.0 and a0 <= float(q @ u) <= a1 \
                            and c0 <= float(q @ v) <= c1:
                        seen.add(_chain(lf))
                        out[f"{tag}: {lf['part']} {_chain(lf)}"] = {
                            "occurrence": _chain(lf)}
                    continue
                q = lf["p"] + ax * float((o - lf["p"]) @ n / (ax @ n))
                a, c = float((q - o) @ u), float((q - o) @ v)
                if a0 <= a <= a1 and c0 <= c <= c1 and \
                        np.linalg.norm(q - lf["p"]) < 60.0:
                    seen.add(_chain(lf))
                    out[f"{tag}: {lf['part']} {_chain(lf)}"] = {
                        "occurrence": _chain(lf)}
    return out


def skirt_seals(TW, D):
    """What passes through the TS bay's skirt clipped to its thickness
    ({name: target}): the frame's members it is cut round (its band's
    grommet seals on the SIS diagonal) and the hoses through its holes
    (fs_hv.bay_skirt: D["info"]["bay_skirt"])."""
    sk = (D.get("info") or {}).get("bay_skirt") or {}
    if not sk.get("slab_y"):
        return {}
    y0, y1 = (float(v) for v in sk["slab_y"])
    slab = [{"origin_mm": [0.0, y0, 0.0], "normal": [0.0, 1.0, 0.0]},
            {"origin_mm": [0.0, y1, 0.0], "normal": [0.0, -1.0, 0.0]}]
    out = {}
    if sk.get("seal_members"):
        out["frame: " + ", ".join(sk["seal_members"])] = {
            "occurrence": _chain(TW[f"Car/{FRAME_LEAF}"]),
            "bodies": list(sk["seal_members"]), "clip": slab}
    for rn in sk.get("grommeted") or []:
        lf = TW.leaves.get(f"Car/{rn}")
        if lf is not None:
            out[rn] = {"occurrence": _chain(lf), "clip": slab}
    return out


# the clauses whose every check is a row above: their data["rules"] line
# summarises the app's rows for the receipt and is not published again
RESTATED = ("EV 4.4.1", "T 11.7.2", "T 2.8.9", "T 6.1.9", "T 11.12.3",
            "T 4.8.2", "T 7.2.3", "EV 4.10.8", "T 6.3.2",
            "EV 5.8.12", "EV 6.3.8", "EV 4.10.10")


def summary_rows(sight):
    """The receipt's line per clause of RESTATED: pass when every one of
    its app rows passes (a row not answered is not a pass), the failing
    rows named with their value and what blocked them."""
    import fs_rules as R
    out = []
    for rule in RESTATED:
        rows = [x for x in sight["rows"] if x["rule"] == rule]
        if not rows:
            out.append(R.report(rule, None, None, "fs_sight added no row",
                                by="stage_systems (app)"))
            continue
        bad = [x for x in rows if x.get("state") != "pass"]
        val = {"rows": len(rows), "passing": len(rows) - len(bad)}
        if bad:
            val["not passing"] = {
                x["name"]: {k: x.get(k) for k in (
                    "state", "value", "failing", "blocked_by", "note")
                    if x.get(k) not in (None, "", [])}
                for x in bad}
        else:
            vals = [x["value"] for x in rows
                    if isinstance(x.get("value"), (int, float))]
            if vals:
                val["worst value"] = max(vals)
        out.append(R.report(rule, not bad, val,
                            "the app's own requirements of the car carrying "
                            "this rule (fs_sight): contained_in against a "
                            "ConvexHull envelope, or line_of_sight",
                            by="stage_systems (app)"))
    return out


# --- T 2.3.1 --------------------------------------------------------------
# T 2.3.1's rays: n directions over the sphere from every origin
COCKPIT_DIRECTIONS = 96
# what closes the cockpit (a ray that meets anything else, a pedal or the
# seat, still passes: an opening behind a part is an opening)
COCKPIT_CLOSES = ("Firewall aluminium", "Firewall insulator",
                  "Firewall grommet", "AIP ")
# the cockpit's side walls inside the sidepods: the coolant shields' 1 mm
# aluminium, from the sidepod's front to the main hoop (its own part, not
# its tabs or spacers); the radiators and the seat close nothing
COCKPIT_WALLS = ("Coolant shield", "Coolant shield (R)")
COCKPIT_BODYWORK = "Bodywork (car)/"


def _closes(key, part):
    """The frame, the bodywork's panels and skins (not its fasteners and
    tabs), the firewall, the AIP and the coolant shields' walls."""
    if part.startswith(("ISO ", "Bodywork tabs")):
        return False
    return key.startswith(COCKPIT_BODYWORK) or part == "Frame" or \
        part.startswith(COCKPIT_CLOSES) or part in COCKPIT_WALLS


def cockpit(d, g, car="Car"):
    """T 2.3.1 on the built car: from a grid inside the cockpit
    (fs_bodywork.cockpit_origins; an origin inside some body's material
    dropped) a ray in each of COCKPIT_DIRECTIONS directions over the
    sphere, cast by the app (`ray_cast`) against what closes the cockpit:
    the frame, the bodywork, the firewall and the AIP (every other leaf
    ignored). A ray that meets none left the car: up through the cockpit
    opening, through an opening the panels are cut with round the
    suspension and steering, or elsewhere, a LEAK
    (fs_bodywork.cockpit_escapes sorts them by where they left). Returns
    the receipt's row data."""
    import fs_bodywork as B
    import fs_mount as FM
    t0 = time.time()
    DB = B.design(g)
    org = B.cockpit_origins(g)
    T = FM.Tree(d, car)
    closes = sorted(k for k, lf in T.leaves.items()
                    if _closes(k, lf["part"]))
    # (by id chain: a leaf's name may repeat in its sub-assembly)
    ignore = sorted(_chain(lf) for k, lf in T.leaves.items()
                    if k not in set(closes))
    d.call("set_active_part", part=car)
    inside = inside_solid(d, org, ignore=ignore)
    O = [o for o, i in zip(org, inside) if not i]
    r = d.request("ray_cast", {
        "origins_mm": [[float(v) for v in o] for o in O],
        "directions": {"sphere": COCKPIT_DIRECTIONS}, "ignore": ignore},
        timeout=1800)
    out = {"origins": len(org), "inside_a_body": len(org) - len(O),
           "directions": COCKPIT_DIRECTIONS, "rays": len(r["rays"]),
           "closed_by": closes, "blocked": 0, "blocked_by": {},
           "cockpit_opening": 0, "allowed_openings": {}, "leaks": 0,
           "leak_at": {}, "leak_rays": []}
    esc = []
    for ray in r["rays"]:
        if ray.get("hit"):
            out["blocked"] += 1
            k = ray.get("occurrence") or "?"
            out["blocked_by"][k] = out["blocked_by"].get(k, 0) + 1
        else:
            esc.append(ray)
    kinds = B.cockpit_escapes(g, DB, [e["origin_mm"] for e in esc],
                              [e["direction"] for e in esc])
    for ray, (kind, where) in zip(esc, kinds):
        o, dv = ray["origin_mm"], ray["direction"]
        if kind == "opening":
            out["cockpit_opening"] += 1
        elif kind == "panel opening":
            out["allowed_openings"][where] = \
                out["allowed_openings"].get(where, 0) + 1
        else:
            out["leaks"] += 1
            out["leak_at"][where] = out["leak_at"].get(where, 0) + 1
            out["leak_rays"].append([[round(float(v), 1) for v in o],
                                     [round(float(v), 3) for v in dv]])
    out["leak_fraction"] = round(out["leaks"] / max(out["rays"], 1), 5)
    out["leak_at"] = dict(sorted(out["leak_at"].items(),
                                 key=lambda kv: -kv[1])[:20])
    out["blocked_by"] = dict(sorted(out["blocked_by"].items(),
                                    key=lambda kv: -kv[1])[:20])
    lr = out["leak_rays"]
    out["leak_rays"] = lr[::max(1, len(lr) // 12)][:12]
    out["pass"] = out["leak_fraction"] <= B.LEAK_MAX
    out["s"] = round(time.time() - t0, 1)
    return out


def cockpit_row(ck):
    import fs_bodywork as B
    import fs_rules as R
    return R.report(
        "T 2.3.1", ck["pass"],
        {k: ck[k] for k in ("rays", "blocked", "cockpit_opening", "leaks",
                            "leak_fraction")} | {
            "allowed_openings": ck["allowed_openings"],
            "leak_at": ck["leak_at"]},
        f"the app's ray_cast from {ck['origins'] - ck['inside_a_body']} "
        f"points inside the cockpit in {ck['directions']} directions "
        "against the frame, the bodywork, the firewall and the AIP; a ray "
        "that meets none and does not leave through the cockpit opening "
        "or a panel's opening round a suspension or steering part is a "
        f"leak (<= {B.LEAK_MAX:.2%}: the gaps T 2.3.2 reduces to a "
        "minimum)", by="stage_systems (app)")
