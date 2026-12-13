#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's skeleton: the design as project variables and the `Skeleton`
part's Frames on them (docs/plans/skeleton-modelling.md).

Python still searches (fs_hardpoints); its answer is written here as one
project variable per coordinate of each hardpoint, `hp_<axle>_<point>_<x|y|z>`
(the left side, car frame, mm; the right side is its mirror in y), and a
`through` Frame per point and side in the reference part `Skeleton`. The
parts read the variables live: a part takes its shape from them through
`Anchors` (a Frame of its own on a point's variables, and every placement
of the part rigid with the nearest one), and its place from a Skeleton
Frame through a mate.

What stays computed in Python (a tab's cope, a rocker plate's outline, the
damper's lengths) is recorded per part with the variables and values it
was built from (`Record`, saved in scratch/fs_ev/skeleton.json); `--stale`
lists the parts whose recorded values no longer match the project's
variables: the parts that did not follow.

    python3 generators/fs_ev/fs_skeleton.py --stale [PROJECT.lob]
    tools/nix-run 'python3 generators/fs_ev/fs_skeleton.py --stale --port P'
    tools/nix-run 'python3 generators/fs_ev/fs_skeleton.py --pull --port P'

`--pull` reads the hardpoints of the project open in the instance on P
(moved in the GUI or over RPC) into generators/fs_ev/skeleton_moves.json,
which fs_suspension.corner_geometry applies over the search's answer: the
generator's input the next time it runs, so the stages that read it rerun.
"""
import argparse
import json
import math
import os
import sys

try:
    import numpy as np
except ImportError:     # --stale reads a saved project's JSON without it
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
RECORD = os.path.join(ROOT, "scratch", "fs_ev", "skeleton.json")


def record_path():
    """skeleton.json in the stages' output directory (LOBOLE_SCRATCH)."""
    try:
        import fs_spec as S
        return os.path.join(S.out_dir(), "skeleton.json")
    except ImportError:
        return RECORD
MOVES = os.path.join(HERE, "skeleton_moves.json")
SKELETON = "Skeleton"
SIDES = ("L", "R")
AXIS_REACH_MM = 100.0   # an axis is a second point this far along it

# The suspension's points: the skeleton's name -> fs_hardpoints' key. `rkx`
# and `wcx` are the rocker's and the wheel's axes as a second point each
# (RKA + 100 RKU, WC + 100 axis), so an axis is moved like a point.
POINTS = {
    "lca_f": "LIF", "lca_r": "LIR", "uca_f": "UIF", "uca_r": "UIR",
    "lbj": "LBJ", "ubj": "UBJ", "tro": "TRO", "tri": "TRI", "prl": "PRL",
    "rkp": "RKP", "rka": "RKA", "rkx": None, "rkd": "RKD", "rkb": "RKB",
    "dmf": "DMF", "arbc": "ARBC", "arbe": "ARBE", "wc": "WC", "wcx": None,
}
# How each point's Frame is turned: Z toward the first point, X to the
# second's side (None: a fixed offset, so the frame turns only about the
# first). The skeleton's Frames and the parts' anchors use the same table,
# so a frame of a part and the Skeleton's at the same point coincide.
ORIENT = {
    "lca_f": ("lca_r", "lbj"), "lca_r": ("lca_f", "lbj"),
    "uca_f": ("uca_r", "ubj"), "uca_r": ("uca_f", "ubj"),
    "lbj": ("ubj", "wc"), "ubj": ("lbj", "wc"),
    "tro": ("tri", "wc"), "tri": ("tro", None),
    "prl": ("rkp", "lbj"), "rkp": ("prl", "rka"),
    "rka": ("rkx", "rkp"), "rkx": ("rka", "rkp"),
    "rkd": ("dmf", "rka"), "rkb": ("arbe", "rka"),
    "dmf": ("rkd", None), "arbc": ("arbe", None), "arbe": ("arbc", "rkb"),
    "wc": ("wcx", "lbj"), "wcx": ("wc", "lbj"),
}


def ax(axle):
    return axle[0].lower()


def var(axle, pt, i):
    return f"hp_{ax(axle)}_{pt}_{'xyz'[i]}"


def variables(axle=None):
    """Every skeleton variable (of one axle, or both)."""
    return [var(a, pt, i) for a in ((axle,) if axle else ("front", "rear"))
            for pt in POINTS for i in range(3)]


def frame_name(axle, pt, side):
    return f"{ax(axle)}_{pt}_{side}"


def mir(p, side):
    p = np.asarray(p, float)
    return p if side == "L" else p * np.array([1.0, -1.0, 1.0])


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def any_perp(z):
    z = unit(z)
    a = np.array([0, 0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0, 0])
    return unit(a - z * (a @ z))


def points_of(g):
    """The skeleton's points (left side) from a corner's geometry `g`."""
    out = {}
    for pt, k in POINTS.items():
        if k is not None:
            out[pt] = np.asarray(g[k], float)
    out["rkx"] = out["rka"] + AXIS_REACH_MM * unit(g["RKU"])
    out["wcx"] = out["wc"] + AXIS_REACH_MM * unit(g["axis"])
    return out


def rounded(pts):
    """The points as the variables hold them (6 decimals, nm)."""
    return {k: np.array([float(f"{c:.6f}") for c in v]) for k, v in
            pts.items()}


def apply(g, pts):
    """`g` with the skeleton's points put back: what the variables say, so
    the Python built beside the live parts reads the same numbers."""
    g = dict(g)
    for pt, k in POINTS.items():
        if k is not None and pt in pts:
            g[k] = np.asarray(pts[pt], float)
    if "rkx" in pts:
        g["RKU"] = unit(pts["rkx"] - pts["rka"])
    if "wcx" in pts:
        g["axis"] = unit(pts["wcx"] - pts["wc"])
    return g


def moves():
    """generators/fs_ev/skeleton_moves.json: hardpoints moved in the app and
    pulled back (--pull), {axle: {point: [x, y, z]}}."""
    if not os.path.exists(MOVES):
        return {}
    with open(MOVES) as fh:
        return json.load(fh).get("points", {})


def with_moves(axle, g):
    m = moves().get(axle)
    if not m:
        return g
    pts = points_of(g)
    pts.update({k: np.asarray(v, float) for k, v in m.items()})
    return apply(g, pts)


# --- expressions ------------------------------------------------------------
def expr(axle, pt, side):
    """The point's coordinates as expressions over its variables."""
    x, y, z = (var(axle, pt, i) for i in range(3))
    return [x, y if side == "L" else f"-{y}", z]


def expr_plus(axle, pt, side, delta):
    e = expr(axle, pt, side)
    return [f"{e[i]} + ({float(delta[i]):.9g})" for i in range(3)]


def through_spec(axle, pt, side, pts, name):
    """A Frame of kind `through` at pt's variables, Z toward ORIENT's first
    point, X to the second's side (or a fixed offset off the origin)."""
    o = mir(pts[pt], side)
    tw, bs = ORIENT[pt]
    t = mir(pts[tw], side)
    z = unit(t - o)
    spec = {"type": "Frame", "name": name, "kind": "through",
            "origin": [float(c) for c in o],
            "origin_expr": expr(axle, pt, side),
            "toward": [float(c) for c in t],
            "toward_expr": expr(axle, tw, side)}
    b = None if bs is None else mir(pts[bs], side)
    if b is not None:
        off = b - o
        if np.linalg.norm(off - z * (off @ z)) < 1e-3 * np.linalg.norm(off):
            b = None       # on the axis: no side to point to
    if b is None:
        d = any_perp(z) * AXIS_REACH_MM
        spec["beside"] = [float(c) for c in o + d]
        spec["beside_expr"] = expr_plus(axle, pt, side, d)
    else:
        spec["beside"] = [float(c) for c in b]
        spec["beside_expr"] = expr(axle, bs, side)
    return spec


def pose(axle, pt, side, pts):
    """The 4x4 the Skeleton's Frame of pt resolves to (frame::Build's
    through: Z at the first point, X the second's offset square to Z)."""
    s = through_spec(axle, pt, side, pts, "")
    return basis(s["origin"], np.subtract(s["toward"], s["origin"]),
                 np.subtract(s["beside"], s["origin"]))


def frame_matrix(f):
    """4x4 of a `frame` RPC answer."""
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = f["x"], f["y"], f["z"]
    m[:3, 3] = f["origin"]
    return m


def basis(origin, z, x):
    z = unit(z)
    x = np.asarray(x, float) - np.dot(x, z) * z
    x = unit(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, origin
    return m


def euler_xyz_deg(r):
    """Rx(a) Ry(b) Rz(c) = r, the order an Offset Frame applies."""
    sb = max(-1.0, min(1.0, r[0, 2]))
    b = math.asin(sb)
    if abs(sb) < 1.0 - 1e-12:
        a = math.atan2(-r[1, 2], r[2, 2])
        c = math.atan2(-r[0, 1], r[0, 0])
    else:                         # gimbal: c folded into a
        a = math.atan2(r[2, 1], r[1, 1])
        c = 0.0
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def offset_spec(name, parent_id, parent_m, m):
    rel = np.linalg.inv(parent_m) @ m
    return {"type": "Frame", "name": name, "kind": "offset",
            "parent_id": parent_id,
            "offset": [float(c) for c in rel[:3, 3]],
            "rotation_deg": euler_xyz_deg(rel[:3, :3])}


# --- the project: variables and the Skeleton part ----------------------------
def sync(d, axle, pts, comment="fs_hardpoints' search"):
    """Write the points as project variables (only those that differ or are
    missing, in one batch) and make sure the Skeleton part has a Frame per
    point and side: a missing one is added, an existing one is left as it
    is (its id is what mates name). Returns {frame name: id}."""
    have = {p["name"]: p for p in d.call("list_variables")["variables"]}
    calls = []
    for pt, p in sorted(pts.items()):
        for i in range(3):
            n = var(axle, pt, i)
            v = f"{float(p[i]):.6f}"
            if n in have and have[n].get("expression") == v:
                continue
            calls.append({"method": "set_variable", "params": {
                "name": n, "expression": v,
                "comment": f"{axle} {pt} ({POINTS.get(pt) or pt}), left "
                f"side, car frame mm: {comment} (fs_skeleton.py)"}})
    if calls:
        r = d.request("batch", {"calls": calls}, timeout=600)
        if r.get("failed"):
            raise SystemExit(f"skeleton variables: {r['failed']}")
    parts = {p["name"] for p in d.call("list_parts")["parts"]}
    if SKELETON not in parts:
        d.call("add_part", name=SKELETON)
        d.call("set_part_reference", part=SKELETON, reference=True)
    d.call("set_active_part", part=SKELETON)
    frames = {f["name"]: f["id"] for f in d.call("get_state")["features"]
              if f["type"] == "Frame"}
    for side in SIDES:
        for pt in POINTS:
            n = frame_name(axle, pt, side)
            if n in frames:
                continue
            r = d.call("add_feature",
                       feature=through_spec(axle, pt, side, pts, n))
            if (r.get("regen") or {}).get("failed"):
                raise SystemExit(f"skeleton frame {n}: {r['regen']}")
            frames[n] = r["id"]
    return frames


def read(d, axle):
    """The project's values of the axle's points: what the searches and the
    checks read back."""
    vals = {p["name"]: p.get("value") for p in
            d.call("list_variables")["variables"]}
    out = {}
    for pt in POINTS:
        c = [vals.get(var(axle, pt, i)) for i in range(3)]
        if None not in c:
            out[pt] = np.array(c, float)
    return out


def place(d, asm):
    """The Skeleton placed fixed at the identity in the active assembly
    `asm` (once): its occurrence id."""
    d.call("set_active_part", part=asm)
    for o in d.call("list_occurrences")["occurrences"]:
        if o.get("part_name", o.get("part")) == SKELETON or \
                o.get("name") == SKELETON:
            return o["id"]
    return d.call("add_occurrence", part=SKELETON, name=SKELETON,
                  fixed=True, transform={"position": [0, 0, 0],
                                         "orientation": [0, 0, 0, 1]})["id"]


# --- a part's shape on the variables ----------------------------------------
class Anchors:
    """A part's own Frames on the skeleton's points (the same `through`
    Frames the Skeleton has) and the rewriting of the part's features onto
    them: a Frame becomes an Offset of the nearest anchor, a Sketch stands
    on such a Frame, a path's points are Frames rigid with the anchor
    nearest each. With no variable moved every feature is where the
    literals put it; a moved point carries what is nearest it, turned as
    its neighbours turn its frame, and stretches a path between two."""

    def __init__(self, d, axle, pts, names):
        """`names`: the (point, side) pairs the part stands on."""
        self.d = d
        self.ids, self.m, self.o = {}, {}, {}
        self.n = 0
        for pt, side in names:
            spec = through_spec(axle, pt, side, pts, f"@{pt} {side}")
            r = d.call("add_feature", feature=spec)
            if (r.get("regen") or {}).get("failed"):
                raise SystemExit(f"anchor {pt} {side}: {r['regen']}")
            k = (pt, side)
            self.ids[k] = r["id"]
            self.m[k] = frame_matrix(d.call("frame", frame=r["id"]))
            self.o[k] = self.m[k][:3, 3]

    def nearest(self, p):
        p = np.asarray(p, float)
        return min(self.o, key=lambda k: float(np.linalg.norm(p - self.o[k])))

    def _frame(self, name, m):
        k = self.nearest(m[:3, 3])
        r = self.d.call("add_feature",
                        feature=offset_spec(name, self.ids[k], self.m[k], m))
        if (r.get("regen") or {}).get("failed"):
            raise SystemExit(f"{name}: {r['regen']}")
        return r["id"]

    def point(self, p, what):
        p = np.asarray(p, float)
        k = self.nearest(p)
        if np.linalg.norm(p - self.o[k]) < 1e-9:
            return {"frame": self.ids[k]}
        self.n += 1
        m = np.array(self.m[k])
        m[:3, 3] = p
        return {"frame": self._frame(f"{what} pt{self.n}", m)}

    def rewrite(self, feature):
        t = feature.get("type")
        if t == "Frame" and feature.get("kind", "explicit") == "explicit" \
                and not feature.get("origin_expr"):
            m = basis(feature["origin"], feature["z_axis"],
                      feature["x_axis"])
            k = self.nearest(m[:3, 3])
            return offset_spec(feature["name"], self.ids[k], self.m[k], m)
        if t == "Sketch" and "plane" in feature and \
                "plane_ref" not in feature:
            pl = feature["plane"]
            m = basis(pl["origin"], pl["normal"], pl["uAxis"])
            f = dict(feature)
            f["plane_ref"] = self._frame(feature["name"] + " plane", m)
            return f
        if t == "Curve3D" and feature.get("kind") == "bent_path" and \
                "points_expr" not in feature:
            f = dict(feature)
            f["points"] = [self.point(p, feature["name"])
                           for p in feature["points"]]
            return f
        return feature


# --- what did not follow ----------------------------------------------------
class Record:
    """Per part: the variables its shape follows live (`follows`) and the
    ones Python computed its baked rest from, with their values
    (`computed`)."""

    def __init__(self):
        self.parts = {}

    def note(self, part, axle, follows=(), computed=(), pts=None, why=""):
        r = self.parts.setdefault(part, {"follows": [], "computed": {},
                                         "why": []})
        for pt in follows:
            for i in range(3):
                n = var(axle, pt, i)
                if n not in r["follows"]:
                    r["follows"].append(n)
        for pt in computed:
            for i in range(3):
                r["computed"][var(axle, pt, i)] = round(
                    float(pts[pt][i]), 6)
        if why and why not in r["why"]:
            r["why"].append(why)

    def save(self, area, path=None):
        path = path or record_path()
        old = {}
        if os.path.exists(path):
            with open(path) as fh:
                old = json.load(fh)
        old.setdefault("areas", {})[area] = self.parts
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as fh:
            json.dump(old, fh, indent=1, sort_keys=True)
        return self.parts


def project_values(project=None, port=None):
    """{variable: value} of a saved project (its project.json; plain
    numbers) or of the project open in the instance on `port`."""
    if port is not None:
        sys.path.insert(0, os.path.join(ROOT, "python"))
        from lobole.client import Client
        d = Client(port, timeout=600)
        return {p["name"]: p.get("value") for p in
                d.call("list_variables")["variables"]}
    with open(os.path.join(project, "project.json")) as fh:
        env = json.load(fh)
    out = {}
    for p in env.get("parameters", []):
        try:
            out[p["name"]] = float(p.get("expression"))
        except (TypeError, ValueError):
            out[p["name"]] = None      # a formula: --port evaluates it
    return out


def stale(values, record=None, tol=1e-6):
    """The recorded parts whose computed variables moved: [(part, [(var,
    recorded, now)])]."""
    if record is None:
        with open(RECORD) as fh:
            record = json.load(fh)
    out = []
    for area, parts in sorted(record.get("areas", {}).items()):
        for part, r in sorted(parts.items()):
            moved = [(n, v, values.get(n)) for n, v in
                     sorted(r.get("computed", {}).items())
                     if values.get(n) is None or abs(values[n] - v) > tol]
            if moved:
                out.append((area, part, moved))
    return out


def pull(d):
    """The hardpoints the open project holds that differ from what the
    generator would write: into skeleton_moves.json."""
    import fs_hardpoints as H
    import fs_suspension as FS
    out = {}
    for axle in ("front", "rear"):
        g = H.corner(axle, H.load()["solution"][axle])
        base = rounded(points_of(g))
        now = read(d, axle)
        m = {k: [round(float(c), 6) for c in v] for k, v in now.items()
             if k in base and np.max(np.abs(v - base[k])) > 1e-6}
        if m:
            out[axle] = m
    del FS
    with open(MOVES, "w") as fh:
        json.dump({"_doc": "hardpoints moved in the app, pulled back by "
                   "fs_skeleton.py --pull (left side, car frame mm); "
                   "fs_suspension.corner_geometry applies them over "
                   "fs_hardpoints' search", "points": out}, fh, indent=1)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stale", action="store_true")
    ap.add_argument("--pull", action="store_true")
    ap.add_argument("--port", type=int)
    ap.add_argument("project", nargs="?",
                    default=os.path.join(ROOT, "scratch", "fs_ev",
                                         "car.lob"))
    a = ap.parse_args()
    if a.pull:
        sys.path.insert(0, os.path.join(ROOT, "python"))
        from lobole.client import Client
        print(json.dumps(pull(Client(a.port, timeout=600)), indent=1))
        return
    vals = project_values(None if a.port else a.project, a.port)
    rows = stale(vals)
    if not rows:
        print("every recorded part follows its variables")
    for area, part, moved in rows:
        print(f"{area}: {part}: " + ", ".join(
            f"{n} {v:g} -> {now if now is None else round(now, 6)}"
            for n, v, now in moved))
    sys.exit(1 if rows else 0)


if __name__ == "__main__":
    main()
