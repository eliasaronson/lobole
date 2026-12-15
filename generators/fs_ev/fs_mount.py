# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How the car is held together: the helpers the mounting round uses.

A mate PLACES a part; what HOLDS it is a weld, a bolt, a press fit, a
clamp (docs/assemblies/README.md#joints-and-attachment). The stages place
every part; this module adds what holds each to the frame, in the car's
project, after fs_car has assembled it (fs_car_mount.mount_car):

- `Tree`: the leaves of an assembly with their world placement and the id
  chain a joint names them by;
- `join`: a weld / bond / press / clamp / clip wherever the leaves of
  two sets touch (add_mate {joint, a: [...], b: [...]}: the app finds the
  faces, refused by it over 0.1 mm), in the lowest sub-assembly holding
  both sets; `join_touching` the same for two leaves that must touch;
- `bolt`: a screw and its nut (ISO 4017/4762/7380 + 4032) on an axis,
  through fit_fastener where the hole agrees (fs_fit);
- `drill`: a through hole in a part, in the part's own frame.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_tree as TR              # noqa: E402
import fs_fit as FIT              # noqa: E402
import susp_hardware as HW        # noqa: E402
import fs_spec as S               # noqa: E402

JOINT_TOUCH_MM = 0.1     # attach::kJointTouchMm: what add_joint accepts


def ok(r, what):
    if isinstance(r, dict) and r.get("error"):
        raise SystemExit(f"{what}: {r}")
    return r


class Tree:
    """Every leaf under assembly `asm` by its path of names ("Frame (car)/
    Frame"), with its part, world rotation R (a mirrored placement's
    reflection included), position p and id chain from `asm`."""

    def __init__(self, d, asm):
        self.d, self.asm = d, asm
        ids = d.call("list_parts")["parts"]
        self.by_id = {p["id"]: p["name"] for p in ids}
        self.kinds = {p["name"]: p["type"] for p in ids}
        self.leaves = {}
        for lf in TR.leaves(d, asm, self.by_id, self.kinds):
            key = "/".join(lf["path"] + (lf["occurrence"],))
            lf["key"] = key
            lf["top"] = asm         # the assembly `ids` start from
            # a repeated name (a bolt) keeps the first; nothing here
            # addresses fasteners by name
            self.leaves.setdefault(key, lf)
        d.call("set_active_part", part=asm)

    def __getitem__(self, path):
        if path not in self.leaves:
            near = [k for k in self.leaves if path.split("/")[-1] in k][:8]
            raise SystemExit(f"{self.asm}: no leaf '{path}' (near: {near})")
        return self.leaves[path]

    def under(self, prefix):
        return {k: v for k, v in self.leaves.items()
                if k == prefix or k.startswith(prefix + "/")}

    @staticmethod
    def local(lf, w):
        """A world point in the leaf's part frame (R is orthogonal, a
        mirror's reflection included, so its inverse is its transpose)."""
        return lf["R"].T @ (np.asarray(w, float) - lf["p"])

    @staticmethod
    def world(lf, q):
        return lf["R"] @ np.asarray(q, float) + lf["p"]

    @staticmethod
    def world_dir(lf, v):
        return lf["R"] @ np.asarray(v, float)


class _Docs:
    """The project's assemblies as `join` needs them: each assembly's
    occurrences by name (the parts they place) and how many times each
    assembly is placed. Read once per project and again when a path names
    an occurrence not yet seen. Loading leaves another assembly active:
    the caller (join) sets the one it needs."""

    def __init__(self):
        self.key = None
        self.named = {}
        self.kinds = {}
        self.placed = {}

    def load(self, d, parts=None):
        parts = parts or d.call("list_parts")["parts"]
        by_id = {p["id"]: p["name"] for p in parts}
        self.kinds = {p["name"]: p["type"] for p in parts}
        self.named, self.placed = {}, {}
        for n, k in self.kinds.items():
            if k != "assembly":
                continue
            d.call("set_active_part", part=n)
            named = {}
            for o in d.call("list_occurrences")["occurrences"]:
                pn = by_id[o["part_id"]]
                named.setdefault(o["name"], []).append(pn)
                if self.kinds.get(pn) == "assembly":
                    self.placed[pn] = self.placed.get(pn, 0) + 1
            self.named[n] = named
        self.key = self._key(d, parts)

    @staticmethod
    def _key(d, parts):
        return (id(d), tuple(sorted((p["id"], p["name"], p["type"])
                                    for p in parts)))

    def fresh(self, d):
        """Read again when the project's documents changed."""
        parts = d.call("list_parts")["parts"]
        if self._key(d, parts) != self.key:
            self.load(d, parts)


_DOCS = _Docs()


def path_home(d, top, paths):
    """Where a joint between leaves named by `paths` (paths of names from
    assembly `top`) belongs: the lowest sub-assembly every path passes
    through, placed once in the project (a sub-assembly placed twice
    would carry the joint into both placements). Returns (that assembly's name, names to drop)."""
    parts = [p.split("/") for p in paths]
    _DOCS.fresh(d)
    home, k = top, 0
    while all(len(p) > k + 1 for p in parts) and \
            len({p[k] for p in parts}) == 1:
        if parts[0][k] not in _DOCS.named.get(home, {}):
            _DOCS.load(d)               # placed since it was read
        pn = _DOCS.named.get(home, {}).get(parts[0][k], [])
        if len(pn) != 1 or _DOCS.kinds.get(pn[0]) != "assembly" or \
                _DOCS.placed.get(pn[0], 0) != 1:
            break
        home, k = pn[0], k + 1
    return home, k


def join(d, top, kind, name, a, b=None, all=True, per_body=False,
         dry_run=False):
    """A joint mate (weld, bond, press, clamp, clip) wherever a leaf under
    one of the paths `a` touches one under `b` (paths of names from
    assembly `top`; `b` None joins `a`'s leaves with each other): the
    app's joined sets (add_mate {joint, a: [...], b: [...]},
    docs/assemblies/README.md#joints-and-attachment) find the touching
    faces, one mate a face pair with `all`. Authored in the lowest
    sub-assembly holding every path (`path_home`). `per_body`: every body
    of each leaf of `a` must touch, else it is in `apart`; `dry_run`
    answers the plan and makes nothing. Returns the
    app's answer (`mates`, `apart`, ...: their paths from `home`) with
    `home` and `prefix`, the path from `top` to it; a refusal raises
    SystemExit."""
    home, k = path_home(d, top, list(a) + list(b or []))

    def rel(p):
        return "/".join(p.split("/")[k:])
    params = {"name": name, "joint": {"kind": kind},
              "a": [rel(p) for p in a]}
    if b is not None:
        params["b"] = [rel(p) for p in b]
    if all:
        params["all"] = True
    if per_body:
        params["per_body"] = True
    if dry_run:
        params["dry_run"] = True
    d.call("set_active_part", part=home)
    try:
        r = d.request("add_mate", params, timeout=600)
    except Exception as e:      # noqa: BLE001 - a refusal, as before
        raise SystemExit(f"joint {name}: {e}")
    finally:
        d.call("set_active_part", part=top)
    r["home"] = home
    r["prefix"] = "/".join(list(a)[0].split("/")[:k])
    return r


def full_path(r, p):
    """A path in a `join` answer as a path from the caller's `top`."""
    return f"{r['prefix']}/{p}" if r.get("prefix") else p


def join_touching(d, kind, name, la, lb):
    """A joint where two leaves (Tree leaves) touch, every face pair they
    touch on; refused when they are apart, naming the gap."""
    r = join(d, la["top"], kind, name, [la["key"]], [lb["key"]])
    if not r.get("mates"):
        gap = [x.get("gap_mm") for x in r.get("apart", [])]
        raise SystemExit(f"{name}: apart ({gap} mm)")
    return r


def bolt(d, head, out, size, grip, std="iso4017", nut=True, length=None,
         name=None):
    """A screw whose head bears at `head` (world, in the active assembly's
    frame: every sub-assembly is placed at the identity), its shank going
    along -out through `grip` mm of material, and its nut on the far face.
    `name` names the occurrences where they are placed (the BOM row stays
    the designation): the screw `name`, its nut "<name> nut".
    Through fit_fastener where the hole is there and agrees (fs_fit.bolt:
    the parts it clamps are then mated to each other); otherwise placed
    where it is stated, as add_fastener did.
    Returns (screw occurrence, nut occurrence or None, fitted)."""
    out = HW.unit(out)
    head = np.asarray(head, float)
    L = length or (HW.bolt_length(grip, size, nut) if std == "iso4017"
                   else screw_length(grip, size, nut))
    kw = {"name": name} if name else {}
    nstd = HW.lock_nut(size, head - out * grip)[0] if nut else None

    def placed():
        r = ok(d.call("add_fastener", **S.with_class({"standard": std}),
                      size=size, length=float(L),
                      position=[float(v) for v in head],
                      orientation=HW.quat_z(-out), **kw), f"{std} {size}")
        n = None
        if nut:
            kn = {"name": f"{name} nut"} if name else {}
            nr = ok(d.call("add_fastener", standard=nstd, size=size,
                           position=[float(v) for v in head - out * grip],
                           orientation=HW.quat_z(out), **kn), f"nut {size}")
            n = nr["occurrence"]
        return r["occurrence"], n, False

    # the receipt names an unnamed joint by the code that states it
    fr = sys._getframe(1)
    where = f"{os.path.basename(fr.f_code.co_filename)}:" \
        f"{fr.f_code.co_name}:{fr.f_lineno}"
    r = FIT.bolt(d, head, out, size, grip, std, nut_std=nstd, name=name,
                 fallback=placed, label=name or where)
    if isinstance(r, tuple):
        return r
    n = None
    for oid, part in zip(r.get("placed") or [], r.get("parts") or []):
        if oid != r["occurrence"] and not part.startswith("ISO 7089"):
            n = oid
    return r["occurrence"], n, True


ISO4762_L = (8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80)


def screw_length(grip, size, nut=True, tapped=None):
    """A stocked length for a cap screw: through `grip` and its nut, or
    `tapped` mm into a threaded part (no nut)."""
    if nut:
        nut_h = HW.NUT_M[size] if size in HW.NUT_M else 0.8 * float(size[1:])
        extra = nut_h + 2 * HW.PITCH.get(size, 1.0)
    else:
        extra = tapped or 0.0
    need = grip + extra
    for L in ISO4762_L:
        if L >= need:
            return L
    raise SystemExit(f"no {size} screw long enough for {need:.1f} mm")


def drill(d, part, holes, name):
    """Through holes in `part`, each (centre, axis, diameter, from_mm,
    to_mm) in the part's own frame: a cylinder along axis from centre +
    axis*from to centre + axis*to, cut from every body it meets."""
    d.call("set_active_part", part=part)
    for k, (c, ax, dia, a, b) in enumerate(holes):
        ax = HW.unit(ax)
        c = np.asarray(c, float)
        u = HW.any_x(ax)
        o = c + ax * a
        sk = ok(d.call("add_feature", feature={
            "type": "Sketch", "name": f"{name} {k + 1}",
            "plane": {"origin": [float(v) for v in o],
                      "normal": [float(v) for v in ax],
                      "uAxis": [float(v) for v in u]},
            "entities": [{"type": "circle", "center": [0.0, 0.0],
                          "radius": float(dia) / 2.0}]}), name)
        ok(d.call("add_feature", feature={
            "type": "Extrude", "name": f"{name} {k + 1}",
            "sketch_id": sk["id"], "distance": float(b - a),
            "mode": "cut"}), name)


def tap(d, part, holes, size, name):
    """Tapped holes in `part` (a Hole feature with a TAPPED fit: its tap
    drill, its thread recorded, so a screw in it engages and fit_fastener
    ends the joint at its thread), each (centre, axis, from_mm, to_mm) in
    the part's own frame: drilled from centre + axis*from along +axis to
    centre + axis*to, threaded the whole way (a thread through a flange,
    or to a blind hole's floor)."""
    d.call("set_active_part", part=part)
    for k, (c, ax, a, b) in enumerate(holes):
        ax = HW.unit(ax)
        c = np.asarray(c, float)
        u = HW.any_x(ax)
        o = c + ax * a
        # the hole drills along the sketch plane's -normal
        sk = ok(d.call("add_feature", feature={
            "type": "Sketch", "name": f"{name} {k + 1}",
            "plane": {"origin": [float(v) for v in o],
                      "normal": [float(v) for v in -ax],
                      "uAxis": [float(v) for v in u]},
            "entities": [{"type": "circle", "center": [0.0, 0.0],
                          "radius": 1.0}]}), name)
        ok(d.call("add_feature", feature={
            "type": "Hole", "name": f"{name} {k + 1}", "hole_kind": "simple",
            "sketch_id": sk["id"], "depth": float(b - a),
            "thread_depth": float(b - a), "drill_point_deg": 180.0,
            "fit": {"thread": size, "kind": "tapped"}}), name)


def clearance_d(size):
    """ISO 273 medium clearance hole (M12 its fine series' 13.0, as
    fs_systems.HOLE)."""
    return {"M4": 4.5, "M5": 5.5, "M6": 6.6, "M8": 9.0, "M10": 11.0,
            "M12": 13.0}[size]


WELD_GAP = 0.05          # a welded tab's face short of its tube (the root
#                          gap; fs_bodywork's tabs leave the same)


def tube_tab(d, part, name, a, b, r, at, lat, z_face, t, up, along=30.0,
             out=22.0):
    """A flat steel tab welded beside a (near) horizontal tube, its face
    flush with `z_face` so a part resting there bolts down onto it.

    The tube runs a -> b (its axis, radius r); the tab sits at the axis
    point nearest `at`, on the side `lat` (horizontal, square to the
    axis). `up` +1: the part is above, the tab's top at z_face; -1: the
    part is below, the tab's underside at z_face. Its edge stands
    WELD_GAP off the tube where the tube comes nearest the plate's
    thickness (a fillet weld along that line). Returns the bolt's (x, y)
    (the plate's middle) and the plate's z span."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = (b - a) / np.linalg.norm(b - a)
    lat = np.asarray(lat, float)
    lat = lat - (lat @ u) * u
    lat[2] = 0.0
    lat /= np.linalg.norm(lat)
    c = a + ((np.asarray(at, float) - a) @ u) * u
    z0, z1 = (z_face - t, z_face) if up > 0 else (z_face, z_face + t)
    dz = 0.0 if z0 <= c[2] <= z1 else min(abs(z0 - c[2]), abs(z1 - c[2]))
    if dz >= r:
        raise SystemExit(f"{name}: a tab at z {z0:.1f}-{z1:.1f} does not "
                         f"reach the tube (axis z {c[2]:.1f}, r {r})")
    e = math.sqrt(r * r - dz * dz) + WELD_GAP
    ua = np.array([u[0], u[1], 0.0])
    ua /= np.linalg.norm(ua)
    p0 = c + lat * e
    # the plate from the tube's axis out, the tube then cut out of it: its
    # inner edge is coped to the tube (a face on the tube's surface, the
    # weld's), not a straight edge 0.05 mm off it along one line, which
    # read as a plate floating beside the tube
    pc = c + lat * 0.0
    corners = [pc - ua * along / 2, pc + ua * along / 2,
               p0 + ua * along / 2 + lat * out, p0 - ua * along / 2 + lat * out]
    d.call("set_active_part", part=part)
    sk = ok(d.call("add_feature", feature={
        "type": "Sketch", "name": name, "plane": {
            "origin": [0.0, 0.0, float(z0)], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]},
        "entities": [{"type": "line",
                      "a": [float(corners[i][0]), float(corners[i][1])],
                      "b": [float(corners[(i + 1) % 4][0]),
                            float(corners[(i + 1) % 4][1])]}
                     for i in range(4)]}), name)
    plate = ok(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": float(t), "mode": "new_body"}), name)["id"]
    q0 = c - u * (along + 20.0)
    csk = ok(d.call("add_feature", feature={
        "type": "Sketch", "name": name + " cope", "plane": {
            "origin": [float(v) for v in q0],
            "normal": [float(v) for v in u],
            "uAxis": [float(v) for v in lat]},
        "entities": [{"type": "circle", "center": [0.0, 0.0],
                      "radius": float(r)}]}), name + " cope")
    tool = ok(d.call("add_feature", feature={
        "type": "Extrude", "name": name + " cope", "sketch_id": csk["id"],
        "distance": float(2 * along + 40.0), "mode": "new_body"}),
        name + " cope")["id"]
    ok(d.call("add_feature", feature={
        "type": "Boolean", "name": name + " coped", "target_id": plate,
        "tool_id": tool, "op": "subtract"}), name + " coped")
    bolt = p0 + lat * out / 2.0
    return (float(bolt[0]), float(bolt[1])), (z0, z1)
