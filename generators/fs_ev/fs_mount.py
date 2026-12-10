# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How the car is held together: the helpers the mounting round uses.

A mate PLACES a part; what HOLDS it is a weld, a bolt, a press fit, a
clamp (docs/assemblies/README.md#joints-and-attachment). The stages place
every part; this module adds what holds each to the frame, in the car's
project, after fs_car has assembled it (fs_car_mount.mount_car):

- `Tree`: the leaves of an assembly with their world placement and the id
  chain a joint names them by;
- `contact`: where two placed things are closest (the app's measure);
- `face_at`: the face of a placed part at a world point (query_geometry
  on the part, in the part's own frame);
- `joint`: a weld / bond / press / clamp / clip between two faces that
  touch, refused by the app over 0.1 mm;
- `add_joint`: the one place a joint is authored (every caller's
  add_joint goes through it), in the lowest sub-assembly holding both
  sides;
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

import fs_car_mass as KM          # noqa: E402
import fs_fit as FIT              # noqa: E402
import susp_hardware as HW        # noqa: E402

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
        for lf in KM.leaves(d, asm, self.by_id, self.kinds):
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


def contact(d, a, b):
    """The app's minimum distance between two measure sides ({occurrence:
    path} or {feature_id, part}); (distance, point on a, point on b)."""
    r = ok(d.call("measure", a=a, b=b), f"measure {a} {b}")
    return r["distance"], np.array(r["point_a"]), np.array(r["point_b"])


def touching(d, a, b):
    """`contact` for a caller that only joins what touches: (distance,
    point on a, point on b) when a and b may be within JOINT_TOUCH_MM, None
    when their meshes prove them further apart. The exact distance between
    two far sheets is the slow question (two parallel perforated walls
    116 mm apart: every face pair ties, 1-3 s), and asking it of every
    pair of a box's walls cost the car's mounting 20 s for joints it then
    did not make. The meshes' floor (distance less both deflections) is
    never above the exact distance, so nothing that touches is passed
    over. Both sides whole (an occurrence or a body). The meshes are asked
    only whether the two come within JOINT_TOUCH_MM (`within_mm`: the walk
    stops at the first pair that might, where the minimum visits every
    pair: docs/inspect/README.md#within-a-distance)."""
    r = ok(d.call("measure", a=a, b=b, mode="mesh",
                  within_mm=JOINT_TOUCH_MM), f"measure (mesh) {a} {b}")
    if not r["within"]:
        return None
    return contact(d, a, b)


def face_at(d, lf, w, toward=None, tol=0.05):
    """The face of leaf `lf` through world point `w`; where several meet
    there (an edge), the one whose outward normal points most along
    `toward` (world)."""
    q = Tree.local(lf, w)
    r = d.call("query_geometry", part=lf["part"], element_type="face",
               on_point=[float(v) for v in q], max_distance=tol)
    m = [x for x in r.get("matches", []) if x.get("element")]
    if not m:
        raise SystemExit(f"no named face of {lf['part']} at {np.round(q, 3)} "
                         f"(world {np.round(w, 2)}): {r}")
    if len(m) > 1 and toward is not None:
        t = lf["R"].T @ np.asarray(toward, float)

        def score(x):
            n = x.get("normal")
            if n is None or x.get("kind") != "plane":
                return 0.0
            return float(np.dot(n, t))
        m.sort(key=score, reverse=True)
    return {"feature_id": m[0]["created_by"], "element": m[0]["element"]}


def side(lf, face):
    ids = list(lf["ids"])
    s = {"occurrence": ids[0], "face": face}
    if len(ids) > 1:
        s["inner_path"] = ids[1:]
    return s


class _Docs:
    """The project's assemblies as add_joint needs them: each assembly's
    occurrences by id (the part each places and whether that part is an
    assembly) and how many times each assembly is placed. Read once per
    project and again when a chain names an occurrence not yet seen (a
    fastener added since). Loading leaves another assembly active: the
    caller (add_joint) sets the one it needs."""

    def __init__(self):
        self.key = None
        self.occ = {}
        self.kinds = {}
        self.placed = {}

    def load(self, d, parts=None):
        parts = parts or d.call("list_parts")["parts"]
        by_id = {p["id"]: p["name"] for p in parts}
        self.kinds = {p["name"]: p["type"] for p in parts}
        self.occ, self.placed = {}, {}
        for n, k in self.kinds.items():
            if k != "assembly":
                continue
            d.call("set_active_part", part=n)
            self.occ[n] = {o["id"]: by_id[o["part_id"]] for o in
                           d.call("list_occurrences")["occurrences"]}
        for occ in self.occ.values():
            for pn in occ.values():
                if self.kinds.get(pn) == "assembly":
                    self.placed[pn] = self.placed.get(pn, 0) + 1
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

    def part_of(self, d, asm, oid):
        if oid not in self.occ.get(asm, {}):
            self.load(d)
        return self.occ.get(asm, {}).get(oid)


_DOCS = _Docs()


def _chain(s):
    return [s["occurrence"]] + list(s.get("inner_path") or [])


def _rebased(s, k):
    """Side `s` with its id chain started k ids further in."""
    c = _chain(s)[k:]
    out = {kk: v for kk, v in s.items()
           if kk not in ("occurrence", "inner_path")}
    out["occurrence"] = c[0]
    if len(c) > 1:
        out["inner_path"] = c[1:]
    return out


def joint_home(d, top, a, b):
    """Where a joint between sides a and b (id chains from assembly `top`)
    belongs: the lowest sub-assembly both chains pass through, placed once
    in the project (a sub-assembly placed twice would carry the joint into
    both placements). Returns (that assembly's name, ids to drop)."""
    ca, cb = _chain(a), _chain(b)
    _DOCS.fresh(d)
    home, k = top, 0
    while k < min(len(ca), len(cb)) - 1 and ca[k] == cb[k]:
        if not isinstance(ca[k], int):
            break                       # a name, not an id: stay
        pn = _DOCS.part_of(d, home, ca[k])
        if pn is None or _DOCS.kinds.get(pn) != "assembly" or \
                _DOCS.placed.get(pn, 0) != 1:
            break
        home, k = pn, k + 1
    return home, k


def add_joint(d, top, kind, name, a, b, **extra):
    """The one place the car's joints are authored: a joint mate between
    sides a and b ({occurrence, inner_path?, face?}, ids from assembly
    `top`) in the lowest common sub-assembly's own document
    (`joint_home`), not in `top`, when both sides lie in one placement:
    a joint inside a rigid placement belongs to what is placed. Raises
    the app's refusal (lobole's error). Returns the app's answer with
    `home`, the assembly it went into. `extra` (all, weld) passes on."""
    home, k = joint_home(d, top, a, b)
    d.call("set_active_part", part=home)
    try:
        weld = extra.pop("weld", None)
        r = d.request("add_mate", dict(
            {"name": name, "a": _rebased(a, k), "b": _rebased(b, k),
             "joint": dict({"kind": kind},
                           **({"weld": weld} if weld else {}))}, **extra))
    finally:
        d.call("set_active_part", part=top)
    if isinstance(r, dict):
        r["home"] = home
    return r


def joint(d, kind, name, la, pa, lb, pb):
    """A joint between leaf la at world point pa and leaf lb at pb (the
    two points where they touch, from `contact`), authored where both
    leaves are placed (`add_joint`; their id chains start from the
    Tree's assembly)."""
    n = np.asarray(pb, float) - np.asarray(pa, float)
    fa = face_at(d, la, pa, toward=n if np.linalg.norm(n) > 1e-9 else None)
    fb = face_at(d, lb, pb, toward=-n if np.linalg.norm(n) > 1e-9 else None)
    try:
        return add_joint(d, la["top"], kind, name, side(la, fa),
                         side(lb, fb))
    except SystemExit:
        raise
    except Exception as e:      # noqa: BLE001 - a refusal, as before
        raise SystemExit(f"joint {name}: {e}")


def join_touching(d, kind, name, la, lb, a_body=None, b_body=None):
    """A joint where two leaves (or one body of each, {feature_id, part}:
    only for a leaf placed at the identity) touch; refused when they are
    apart, naming the gap."""
    A = a_body or {"occurrence": la["key"]}
    B = b_body or {"occurrence": lb["key"]}
    dist, pa, pb = contact(d, A, B)
    if dist > JOINT_TOUCH_MM:
        raise SystemExit(f"{name}: {dist:.3f} mm apart at {np.round(pa, 1)}")
    return joint(d, kind, name, la, pa, lb, pb)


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
        r = ok(d.call("add_fastener", standard=std, size=size,
                      length=float(L),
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
    need = grip + (HW.NUT_M.get(size, 0.8 * float(size[1:])) +
                   2 * HW.PITCH.get(size, 1.0) if nut else (tapped or 0.0))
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
    """ISO 273 medium clearance hole (M12 its fine series' 13.0, what the
    app's clearance table accepts: fs_systems.HOLE)."""
    return {"M4": 4.5, "M5": 5.5, "M6": 6.6, "M8": 9.0, "M10": 11.0,
            "M12": 13.0}[size]


def ring(n, pcd, phase=0.0):
    return [(pcd / 2 * math.cos(phase + 2 * math.pi * i / n),
             pcd / 2 * math.sin(phase + 2 * math.pi * i / n))
            for i in range(n)]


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
