#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Random designs, the checks they must pass, and the minimiser
(docs/modeling/README.md#random-designs). tools/fuzz.py is the command line.

A DESIGN is a seeded sequence of steps, each one or two RPC calls, chosen by
random.Random(seed) against the state the previous steps left: a base (a
Box, a sketched profile extruded, or a revolve), then up to eight of an
extrude add/cut/new_body on one of the body's own faces, a Box, Cylinder or
Sphere on a face, a Fillet or Chamfer, a Shell, a Hole, a Pattern of the
last feature, a Draft, a Boolean. Placements snap to a 2.5 mm grid and
sizes are fractions of the body's own extents, so coincident faces,
tangencies and seams come up as often as they do in real parts.

Every feature's id is PINNED from its step's index (100 + 10*k + j): a
replay from nothing, a save and reopen and a minimised design all name the
same features, and the element names built from them still resolve. A step
refers to an earlier one as {"$step": k} and to a face or an edge by where
it is ({"$face": {near, normal}}, {"$edge": {near}}), resolved at run time
against list_elements -- so the minimiser can drop a step without
renumbering the others.

After every step the call's own answer (regen, digest) and one
check_geometry must hold (see `check_step`); at the end, the incremental
part must equal the same calls replayed from nothing, a save and reopen,
and undo-to-the-start then redo-to-the-end. Three Boolean identities per
seed tie a union, an intersect and a subtract together:
V(A u B) + V(A n B) = V(A) + V(B) and V(A - B) = V(A) - V(A n B).
"""
import copy
import json
import math
import os
import random
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geometry_record  # noqa: E402

# Bumped whenever a change makes a seed build something else: a seed list
# (tests/fuzz_seeds_smoke.py) is only meaningful against one version.
GENERATOR_VERSION = 1

# `fuzz.py run --mesh-body`: every design gets a closed mesh body beside or
# across its base, as its second step, so a feature that reads a B-Rep meets
# one it must refuse by name (docs/interchange/README.md#mesh-bodies). The
# STL is written once per process.
MESH_BODY = False
_MESH_STL = {}


def mesh_body_stl(x):
    """A closed sphere of radius 10 centred at (x, 0, 5), written once."""
    if x not in _MESH_STL:
        import atexit
        import tempfile
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__))), "tests"))
        from smoke_shapes import mesh_sphere
        fd_, path = tempfile.mkstemp(prefix="lobole-fuzz-mesh-", suffix=".stl")
        os.close(fd_)
        mesh_sphere(path, center=(x, 0.0, 5.0), r=10.0, rings=24)
        atexit.register(lambda p=path: os.path.exists(p) and os.remove(p))
        _MESH_STL[x] = path
    return _MESH_STL[x]

# `fuzz.py run --metamorphic` (and `tests/fuzz_seeds_smoke.py`): seven
# metamorphic end checks, drawn from a second random.Random(seed) so no seed
# builds another design and GENERATOR_VERSION stays.
METAMORPHIC = False

GRID = 2.5
# The failure classes, and which of them are findings (docs: the outcome
# table). `limit` and `clean` are not; `generator` fails the smoke but is
# the generator's bug, not the kernel's.
METAMORPHIC_CLASSES = {"moved", "mirror", "order", "self", "split", "step",
                       "scan"}
FINDINGS = {"boolean_failed", "invalid", "wrong_way", "identity", "rebuild",
            "reopen", "undo", "message", "internal", "nonfinite", "crash",
            "hang", "leak"} | METAMORPHIC_CLASSES
LIMIT_TYPES = {"Fillet", "Chamfer", "Shell", "Draft", "Hole"}


class Failure(Exception):
    def __init__(self, cls, message, step=None):
        super().__init__(f"{cls}: {message}")
        self.cls = cls
        self.message = message
        self.step = step


def gist(cls, message):
    """A failure reduced for grouping: its class and the first 60
    characters of its message with the digits taken out."""
    text = re.sub(r"[0-9]+", "", str(message))
    text = re.sub(r"\s+", " ", text).strip()
    return f"{cls}: {text[:60]}"


def snap(x, grid=GRID):
    return round(x / grid) * grid


# --- the generator ------------------------------------------------------
def fid(k, j=0):
    """The pinned id of step k's j-th feature."""
    return 100 + 10 * k + j


TOP = {"origin": [0, 0, 0], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}
FRONT = {"origin": [0, 0, 0], "normal": [0, 1, 0], "uAxis": [1, 0, 0]}


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def _u_axis(n):
    """An in-plane U axis for a plane of normal n: world X unless n is
    along X, then world Y."""
    return [0, 1, 0] if abs(n[0]) > 0.9 else [1, 0, 0]


def _project(u, n):
    d = sum(a * b for a, b in zip(u, n))
    v = [a - d * b for a, b in zip(u, n)]
    m = math.sqrt(sum(a * a for a in v)) or 1.0
    return [a / m for a in v]


class Generator:
    """Chooses the next step from the state the design is in. Every choice
    goes through self.rng, and the state is read sorted, so one seed and one
    build make one design."""

    def __init__(self, seed):
        self.seed = seed
        self.rng = random.Random(seed)

    def size(self, lo, hi):
        return max(GRID, snap(self.rng.uniform(lo, hi)))

    def profile(self, w, h):
        """A closed profile on a sketch plane, centred on the origin: a
        rectangle, a regular polygon, or a rectangle closed by an arc,
        sometimes notched."""
        r = self.rng
        kind = r.choice(["rect", "polygon", "arc", "notch"])
        if kind == "notch" and min(w, h) < 3 * GRID:
            kind = "rect"  # a notch as deep as the profile cuts it in two
        x0, y0, x1, y1 = -w / 2, -h / 2, w / 2, h / 2
        if kind == "rect":
            return [{"type": "rect", "c1": [x0, y0], "c2": [x1, y1]}]
        if kind == "polygon":
            n = r.randint(5, 8)
            rad = min(w, h) / 2
            pts = [[snap(rad * math.cos(2 * math.pi * i / n), 0.5),
                    snap(rad * math.sin(2 * math.pi * i / n), 0.5)]
                   for i in range(n)]
            return [{"type": "line", "a": pts[i], "b": pts[(i + 1) % n]}
                    for i in range(n)]
        if kind == "arc":
            # three sides and a half circle over the top
            return [
                {"type": "line", "a": [x0, y0], "b": [x1, y0]},
                {"type": "line", "a": [x1, y0], "b": [x1, 0]},
                {"type": "arc", "center": [0, 0], "radius": w / 2,
                 "start_angle_deg": 0, "end_angle_deg": 180},
                {"type": "line", "a": [x0, 0], "b": [x0, y0]}]
        # a rectangle with a notch out of its top edge, on the grid
        nw = max(GRID, snap(w / 3))
        nd = max(GRID, snap(h / 3))
        pts = [[x0, y0], [x1, y0], [x1, y1], [nw / 2, y1], [nw / 2, y1 - nd],
               [-nw / 2, y1 - nd], [-nw / 2, y1], [x0, y1]]
        return [{"type": "line", "a": pts[i], "b": pts[(i + 1) % len(pts)]}
                for i in range(len(pts))]

    def base(self):
        r = self.rng
        kind = r.choice(["box", "profile", "revolve"])
        w, d, h = self.size(10, 60), self.size(10, 60), self.size(5, 40)
        if kind == "box":
            return {"op": "base box", "expect": "new_body", "deps": [],
                    "calls": [{"method": "add_feature", "params": {
                        "feature": {"type": "Box", "name": "Base",
                                    "on": "Top", "width": w, "depth": d,
                                    "height": h, "ids": [fid(0), fid(0, 1)]}}}]}
        if kind == "profile":
            return {"op": "base profile", "expect": "new_body", "deps": [],
                    "calls": [
                        {"method": "add_feature", "params": {"feature": {
                            "type": "Sketch", "name": "Base sketch",
                            "id": fid(0, 1), "plane": TOP,
                            "entities": self.profile(w, d)}}},
                        {"method": "add_feature", "params": {"feature": {
                            "type": "Extrude", "name": "Base",
                            "id": fid(0), "sketch_id": fid(0, 1),
                            "distance": h, "mode": "new_body"}}}]}
        # A section on Front (XZ: u = +X, v = -Z), revolved about world Z.
        r0 = r.choice([0.0, self.size(2.5, 15)])  # 0: touching the axis
        r1 = r0 + self.size(5, 25)
        angle = r.choice([90.0, 180.0, 270.0, 360.0])
        return {"op": "base revolve", "expect": "new_body", "deps": [],
                "calls": [
                    {"method": "add_feature", "params": {"feature": {
                        "type": "Sketch", "name": "Base section",
                        "id": fid(0, 1), "plane": FRONT,
                        "entities": [{"type": "rect", "c1": [r0, 0],
                                      "c2": [r1, -h]}]}}},
                    {"method": "add_feature", "params": {"feature": {
                        "type": "Revolve", "name": "Base", "id": fid(0),
                        "sketch_id": fid(0, 1),
                        "axis": {"kind": "custom", "origin": [0, 0, 0],
                                 "direction": [0, 0, 1]},
                        "angle_deg": angle, "mode": "new_body"}}}]}

    def mesh_body(self):
        """A closed mesh sphere of radius 10, imported as a mesh body at a
        place the base overlaps, touches or misses."""
        x = self.rng.choice([0.0, 20.0, 80.0])
        return {"op": "mesh body", "expect": "new_body", "deps": [],
                "calls": [{"method": "add_feature", "params": {"feature": {
                    "type": "Import", "name": "Scan", "id": fid(1),
                    "path": mesh_body_stl(x), "representation": "mesh",
                    "keep_origin": True}}}]}

    def next(self, k, state, last):
        """Step k from `state` (sorted bodies with faces and edges) and the
        last step taken (for a pattern of it)."""
        r = self.rng
        bodies = state["bodies"]
        planar = [(b, f) for b in bodies for f in b["faces"]
                  if f["kind"] == "plane" and f.get("area_mm2", 0) > 1.0]
        edges = [(b, e) for b in bodies for e in b["edges"]
                 if e["kind"] in ("line", "circle") and e.get("length_mm", 0)
                 > 0.5]
        choices = ["extrude", "primitive", "fillet", "chamfer", "shell",
                   "hole", "draft"]
        if last and last.get("patternable"):
            choices += ["pattern", "pattern"]
        if len(bodies) >= 2:
            choices += ["boolean"]
        if not planar:
            choices = [c for c in choices if c not in ("extrude", "primitive",
                                                       "hole", "shell")]
        if not edges:
            choices = [c for c in choices if c not in ("fillet", "chamfer")]
        if not choices:
            return None
        op = r.choice(choices)
        return getattr(self, "step_" + op)(k, bodies, planar, edges, last)

    # Each step_* returns {"op", "expect", "deps", "calls", ...}.
    def _face_frame(self, face):
        n = face["normal"]
        u = _project(_u_axis(n), n)
        v = _cross(n, u)
        return face["centroid"], n, u, v

    def _face_ref(self, face):
        return {"$face": {"near": face["centroid"], "normal": face["normal"]}}

    def _extent(self, body):
        lo, hi = body["bbox_min"], body["bbox_max"]
        return [h - l for h, l in zip(hi, lo)]

    def step_extrude(self, k, bodies, planar, edges, last):
        r = self.rng
        body, face = r.choice(planar)
        c, n, u, v = self._face_frame(face)
        ext = max(self._extent(body))
        side = math.sqrt(face["area_mm2"])
        mode = r.choice(["add", "cut", "new_body"])
        w = max(GRID, snap(side * r.uniform(0.2, 0.8)))
        h = max(GRID, snap(side * r.uniform(0.2, 0.8)))
        # The sketch plane through the face, its origin on the grid near
        # the face's centroid.
        origin = [snap(x) if abs(nn) < 0.5 else x for x, nn in zip(c, n)]
        ou, ov = (snap(r.uniform(-side / 4, side / 4)) for _ in range(2))
        ents = (self.profile(w, h) if r.random() < 0.6 else
                [{"type": "circle", "center": [0, 0],
                  "radius": max(GRID / 2, snap(min(w, h) / 2, 0.5))}])
        for e in ents:  # shift the profile within the plane
            for key in ("a", "b", "c1", "c2", "center"):
                if key in e:
                    e[key] = [e[key][0] + ou, e[key][1] + ov]
        dist = max(GRID, snap(ext * r.uniform(0.1, 0.6)))
        sketch = {"type": "Sketch", "name": f"S{k}", "id": fid(k, 1),
                  "plane": {"origin": origin, "normal": n, "uAxis": u},
                  "entities": ents}
        ex = {"type": "Extrude", "name": f"E{k}", "id": fid(k),
              "sketch_id": fid(k, 1), "distance": dist, "mode": mode}
        if mode == "cut":
            ex["reversed"] = True  # into the body: the face looks out
        elif mode == "new_body" and r.random() < 0.5:
            ex["reversed"] = True
        return {"op": f"extrude {mode}", "expect": mode, "deps": [],
                "patternable": True,
                "calls": [{"method": "add_feature",
                           "params": {"feature": sketch}},
                          {"method": "add_feature",
                           "params": {"feature": ex}}]}

    def step_primitive(self, k, bodies, planar, edges, last):
        r = self.rng
        body, face = r.choice(planar)
        side = math.sqrt(face["area_mm2"])
        ext = max(self._extent(body))
        kind = r.choice(["Box", "Cylinder", "Sphere"])
        mode = r.choice(["add", "cut", "new_body"])
        f = {"type": kind, "name": f"P{k}", "on": self._face_ref(face),
             "offset": [snap(r.uniform(-side / 3, side / 3)),
                        snap(r.uniform(-side / 3, side / 3))],
             "mode": mode, "ids": [fid(k), fid(k, 1)]}
        if kind == "Box":
            f.update(width=max(GRID, snap(side * r.uniform(0.2, 0.7))),
                     depth=max(GRID, snap(side * r.uniform(0.2, 0.7))),
                     height=max(GRID, snap(ext * r.uniform(0.1, 0.5))))
        elif kind == "Cylinder":
            f.update(diameter=max(GRID, snap(side * r.uniform(0.2, 0.7))),
                     height=max(GRID, snap(ext * r.uniform(0.1, 0.5))))
        else:
            f.update(diameter=max(GRID, snap(side * r.uniform(0.2, 0.8))))
        if mode == "cut" and kind != "Sphere":
            f["reversed"] = True
        return {"op": f"{kind.lower()} {mode}", "expect": mode, "deps": [],
                "patternable": True,
                "calls": [{"method": "add_feature",
                           "params": {"feature": f}}]}

    def _edges(self, edges):
        r = self.rng
        n = min(len(edges), r.randint(1, 3))
        picked = r.sample(edges, n)
        shortest = min(e["length_mm"] for _, e in picked)
        refs = [{"$edge": {"near": e["midpoint"]}} for _, e in picked]
        return refs, shortest

    def step_fillet(self, k, bodies, planar, edges, last, kind="Fillet"):
        refs, shortest = self._edges(edges)
        radius = round(shortest * self.rng.uniform(0.05, 0.4), 2) or 0.1
        return {"op": kind.lower(), "expect": "any", "deps": [],
                "calls": [{"method": "add_feature", "params": {"feature": {
                    "type": kind, "name": f"{kind[0]}{k}", "id": fid(k),
                    "edges": refs, "radius": radius}}}]}

    def step_chamfer(self, k, bodies, planar, edges, last):
        return self.step_fillet(k, bodies, planar, edges, last, "Chamfer")

    def _body_ref(self, body):
        return {"$body": {"near": [(a + b) / 2 for a, b in
                                   zip(body["bbox_min"], body["bbox_max"])],
                          "volume": body["volume"]}}

    def step_shell(self, k, bodies, planar, edges, last):
        r = self.rng
        body, face = r.choice(planar)
        t = round(min(self._extent(body)) * r.uniform(0.05, 0.2), 2) or 0.2
        return {"op": "shell", "expect": "cut", "deps": [],
                "calls": [{"method": "add_feature", "params": {"feature": {
                    "type": "Shell", "name": f"Sh{k}", "id": fid(k),
                    "body_id": self._body_ref(body), "thickness": t,
                    "open_faces": [self._face_ref(face)]}}}]}

    def step_hole(self, k, bodies, planar, edges, last):
        r = self.rng
        body, face = r.choice(planar)
        c, n, u, v = self._face_frame(face)
        side = math.sqrt(face["area_mm2"])
        dia = max(1.0, snap(side * r.uniform(0.05, 0.3), 0.5))
        pts = [{"type": "point",
                "p": [snap(r.uniform(-side / 3, side / 3)),
                      snap(r.uniform(-side / 3, side / 3))]}
               for _ in range(r.randint(1, 3))]
        style = r.choice(["simple", "blind", "drilled"])
        hole = {"type": "Hole", "name": f"H{k}", "id": fid(k),
                "hole_kind": "simple", "sketch_id": fid(k, 1),
                "diameter": dia,
                "depth": max(GRID, snap(max(self._extent(body)) *
                                        r.uniform(0.1, 0.8)))}
        if style == "simple":
            hole["through"] = True
        elif style == "drilled":
            hole["drill_point_deg"] = 118.0
        return {"op": f"hole {style}", "expect": "cut", "deps": [],
                "patternable": True,
                "calls": [
                    {"method": "add_feature", "params": {"feature": {
                        "type": "Sketch", "name": f"HS{k}", "id": fid(k, 1),
                        "plane": {"origin": c, "normal": n, "uAxis": u},
                        "entities": pts}}},
                    {"method": "add_feature", "params": {"feature": hole}}]}

    def step_pattern(self, k, bodies, planar, edges, last):
        r = self.rng
        src = last["k"]
        kind = r.choice(["linear", "circular", "mirror"])
        f = {"type": "Pattern", "name": f"Pat{k}", "id": fid(k),
             "kind": kind, "source_id": {"$step": src}}
        allb = [b for b in bodies]
        lo = [min(b["bbox_min"][i] for b in allb) for i in range(3)]
        hi = [max(b["bbox_max"][i] for b in allb) for i in range(3)]
        if kind == "linear":
            axis = r.choice(["x", "y", "z"])
            span = hi["xyz".index(axis)] - lo["xyz".index(axis)]
            f.update(axis={"kind": axis}, count=r.randint(2, 4),
                     spacing=max(GRID, snap(span * r.uniform(0.1, 0.5))))
        elif kind == "circular":
            centre = [snap((a + b) / 2) for a, b in zip(lo, hi)]
            n = r.randint(2, 6)
            # angle_deg is BETWEEN neighbours: a full ring of n.
            f.update(axis={"kind": "custom", "origin": centre,
                           "direction": [0, 0, 1]},
                     count=n, angle_deg=round(360.0 / n, 6))
        else:
            f["base_plane"] = r.choice(["xy", "xz", "yz"])
        expect = last["expect"]
        if kind == "mirror" or expect == "new_body":
            expect = "any"  # a mirror or a copy of a body: new bodies
        return {"op": f"pattern {kind}", "expect": expect, "deps": [src],
                "calls": [{"method": "add_feature",
                           "params": {"feature": f}}]}

    def step_draft(self, k, bodies, planar, edges, last):
        r = self.rng
        sides = [(b, f) for b, f in planar if abs(f["normal"][2]) < 0.1]
        if not sides:
            return self.step_fillet(k, bodies, planar, edges, last)
        body, face = r.choice(sides)
        return {"op": "draft", "expect": "any", "deps": [],
                "calls": [{"method": "add_feature", "params": {"feature": {
                    "type": "Draft", "name": f"D{k}", "id": fid(k),
                    "angle_deg": float(r.choice([2, 5, 8, 10])),
                    "neutral_plane": "xy", "body_id": self._body_ref(body),
                    "faces": [self._face_ref(face)]}}}]}

    def step_boolean(self, k, bodies, planar, edges, last):
        r = self.rng
        # A Boolean names its operands by created_by, which the pieces of
        # one split pattern share: only bodies it can tell apart.
        by = {}
        for body in bodies:
            by.setdefault(body["created_by"], body)
        if len(by) < 2:
            return (self.step_fillet(k, bodies, planar, edges, last)
                    if edges else None)
        a, b = r.sample(sorted(by.values(), key=lambda x: x["created_by"]),
                        2)
        op = r.choice(["union", "subtract", "intersect"])
        if op == "intersect" and any(
                a["bbox_max"][i] < b["bbox_min"][i] or
                b["bbox_max"][i] < a["bbox_min"][i] for i in range(3)):
            op = "union"  # disjoint: an intersect could only be empty
        return {"op": f"boolean {op}",
                "expect": "union" if op == "union" else "cut", "deps": [],
                "calls": [{"method": "add_feature", "params": {"feature": {
                    "type": "Boolean", "name": f"B{k}", "id": fid(k),
                    "target_id": self._body_ref(a),
                    "tool_id": self._body_ref(b), "op": op}}}]}

    def identity_pair(self):
        """Two primitives as new bodies on the same grid: overlapping,
        touching or sharing a face."""
        r = self.rng
        out = []
        for i in range(2):
            kind = r.choice(["Box", "Cylinder", "Sphere"])
            f = {"type": kind, "name": "AB"[i], "on": "Top",
                 "offset": [snap(r.uniform(-10, 10)), snap(r.uniform(-10, 10))],
                 "mode": "new_body", "ids": [fid(90 + i), fid(90 + i, 1)]}
            if kind == "Box":
                f.update(width=self.size(5, 25), depth=self.size(5, 25),
                         height=self.size(5, 25))
            elif kind == "Cylinder":
                f.update(diameter=self.size(5, 25), height=self.size(5, 25))
            else:
                f.update(diameter=self.size(5, 25))
            out.append(f)
        return out


# --- resolving a step's selectors ---------------------------------------
def _dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def resolve(value, elements):
    """A step's params with every selector replaced by what it names now.
    Raises Failure("unresolved") when nothing matches."""
    if isinstance(value, list):
        return [resolve(v, elements) for v in value]
    if not isinstance(value, dict):
        return value
    if "$step" in value:
        return fid(value["$step"])
    bodies = elements["bodies"]
    if "$face" in value:
        sel = value["$face"]
        best = None
        for b in bodies:
            for f in b["faces"]:
                if f["kind"] != "plane":
                    continue
                if sum(x * y for x, y in zip(f["normal"],
                                             sel["normal"])) < 0.999:
                    continue
                d = _dist(f["centroid"], sel["near"])
                if best is None or d < best[0]:
                    best = (d, b, f)
        if best is None or best[0] > 1e-3 + 0.5 * math.sqrt(
                best[2].get("area_mm2", 1.0)):
            raise Failure("unresolved", f"no planar face near {sel}")
        return {"feature_id": best[1]["created_by"],
                "element": best[2]["name"]}
    if "$edge" in value:
        sel = value["$edge"]
        best = None
        for b in bodies:
            for e in b["edges"]:
                d = _dist(e["midpoint"], sel["near"])
                if best is None or d < best[0]:
                    best = (d, b, e)
        if best is None or best[0] > 1e-3:
            raise Failure("unresolved", f"no edge at {sel['near']}")
        return {"feature_id": best[1]["created_by"],
                "element": best[2]["name"]}
    if "$body" in value:
        sel = value["$body"]
        best = None
        for b in bodies:
            c = [(x + y) / 2 for x, y in zip(b["bbox_min"], b["bbox_max"])]
            # By its centre, and among bodies centred alike by its volume:
            # two bodies about one centre are not one body.
            d = _dist(c, sel["near"]) + abs(b.get("volume_mm3", 0.0) -
                                             sel.get("volume", 0.0)) * 1e-6
            if best is None or d < best[0]:
                best = (d, b)
        if best is None or best[0] > 1e-3:
            raise Failure("unresolved", f"no body centred at {sel['near']}")
        return best[1]["created_by"]
    return {k: resolve(v, elements) for k, v in value.items()}


def needs_elements(value):
    s = json.dumps(value)
    return '"$face"' in s or '"$edge"' in s or '"$body"' in s


def summarise(elements, digest_bodies=None):
    """The state a generator reads: bodies sorted by name, each with its
    faces and edges sorted by name, and the digest's bbox and volume."""
    by = {b["created_by"]: b for b in (digest_bodies or [])}
    bodies = []
    for b in sorted(elements["bodies"], key=lambda b: (b.get("name", ""),
                                                       b["created_by"])):
        d = by.get(b["created_by"], {})
        bodies.append({
            "created_by": b["created_by"], "name": b.get("name", ""),
            "volume": d.get("volume_mm3", 0.0),
            "bbox_min": d.get("bbox_min", [0, 0, 0]),
            "bbox_max": d.get("bbox_max", [0, 0, 0]),
            "faces": sorted(b["faces"], key=lambda f: f["name"]),
            "edges": sorted(b["edges"], key=lambda e: e["name"])})
    return {"bodies": bodies}


# --- the checks ---------------------------------------------------------
def measured(message):
    """A failure message that states a condition, not just a verdict: not
    empty, not "(see log)", not a prefix with nothing after its colon
    ("shell failed:")."""
    m = str(message or "").strip()
    return len(m) >= 12 and "(see log)" not in m and not m.endswith(":")


def check_answer(answer):
    """Section 1's two: `internal` and `nonfinite` (the runner raises on
    both before this; kept for the fake source)."""
    if isinstance(answer, dict) and "nonfinite" in answer:
        raise Failure("nonfinite", f"non-finite numbers at "
                      f"{answer['nonfinite'][:5]}")


def check_step(step, before, answer, geometry, part_volume, boxes=None):
    """The checks after one step, from its own answer and one
    check_geometry. `before` is the digest bodies before the step; `boxes`,
    when given, the measured (lo, hi) of every body before and after, which
    a cut is judged by instead of the digest's bounds."""
    check_answer(answer)
    regen = answer.get("regen", {})
    digest = answer.get("digest", {})
    for f in regen.get("failed", []):
        msg = f.get("error") or f.get("message") or ""
        if not measured(msg):
            raise Failure("message", f"{f.get('name')}: {msg!r}")
    after = digest.get("bodies", before)
    for b in after:
        v = b.get("volume_mm3")
        if v is None or not math.isfinite(v) or v <= 0:
            raise Failure("invalid", f"body {b.get('name')} has volume {v}")
        # A mesh body has triangles, not solids: closed is its whole
        # (docs/interchange/README.md#mesh-bodies).
        if "mesh" in b:
            if not b["mesh"].get("closed"):
                raise Failure("invalid", f"mesh body {b.get('name')} opened")
        elif b.get("solids", 1) < 1:
            raise Failure("invalid", f"body {b.get('name')} has no solid")
    if geometry is not None and not geometry.get("valid", True):
        bad = [(b.get("name"), b.get("reasons")) for b in
               geometry.get("bodies", []) if not b.get("valid", True)]
        raise Failure("invalid", f"check_geometry: {bad}")
    tol = 1e-6 * max(part_volume, 1.0)
    delta = digest.get("delta", {}).get("volume_mm3", 0.0)
    expect = step["expect"]
    if expect == "cut" and delta > tol:
        raise Failure("wrong_way", f"a {step['op']} added {delta:.6g} mm3")
    if expect == "add" and delta < -tol:
        raise Failure("wrong_way", f"an {step['op']} removed {-delta:.6g} "
                      f"mm3")
    if expect == "new_body":
        old = {b["created_by"]: b for b in before}
        new = {b["created_by"]: b for b in after}
        added = [c for c in new if c not in old]
        if len(added) != 1:
            raise Failure("wrong_way", f"a {step['op']} added "
                          f"{len(added)} bodies, not one")
        for c, b in old.items():
            if c not in new or abs(new[c]["volume_mm3"] - b["volume_mm3"]) > tol:
                raise Failure("wrong_way", f"a {step['op']} changed body "
                              f"{b.get('name')}")
    if expect == "cut" and before and after:
        if boxes and boxes[0] and boxes[1]:
            (lo0, hi0), (lo1, hi1) = boxes
        else:
            lo0 = [min(b["bbox_min"][i] for b in before) for i in range(3)]
            hi0 = [max(b["bbox_max"][i] for b in before) for i in range(3)]
            lo1 = [min(b["bbox_min"][i] for b in after) for i in range(3)]
            hi1 = [max(b["bbox_max"][i] for b in after) for i in range(3)]
        slack = 1e-4
        if any(lo1[i] < lo0[i] - slack or hi1[i] > hi0[i] + slack
               for i in range(3)):
            raise Failure("wrong_way", f"a {step['op']} grew the bbox from "
                          f"{lo0}..{hi0} to {lo1}..{hi1}")


def same_bodies(a, b, rel=1e-9, what="rebuild"):
    """Two digests' bodies agree: the same set, volume, bbox and solids.
    Bodies that carry `slack_mm3` (_with_slack: two builds of one solid
    that took different paths) agree in volume within it (CONFUSION_MM);
    the rest to `rel`."""
    ka = {x["created_by"]: x for x in a}
    kb = {x["created_by"]: x for x in b}
    if set(ka) != set(kb):
        raise Failure(what, f"bodies {sorted(ka)} vs {sorted(kb)}")
    for c in ka:
        x, y = ka[c], kb[c]
        scale = max(abs(x["volume_mm3"]), 1.0)
        if "slack_mm3" in x and "slack_mm3" in y:
            agree = _same_volume(x["volume_mm3"], x["slack_mm3"],
                                 y["volume_mm3"], y["slack_mm3"])
        else:
            agree = abs(x["volume_mm3"] - y["volume_mm3"]) <= rel * scale
        if not agree:
            raise Failure(what, f"body {x.get('name')} volume "
                          f"{x['volume_mm3']!r} vs {y['volume_mm3']!r}")
        size = max(max(abs(v) for v in x["bbox_max"] + x["bbox_min"]), 1.0)
        for k in ("bbox_min", "bbox_max"):
            if any(abs(p - q) > max(rel * size, 1e-7) for p, q in
                   zip(x[k], y[k])):
                raise Failure(what, f"body {x.get('name')} {k} {x[k]} vs "
                              f"{y[k]}")
        if x.get("solids") != y.get("solids"):
            raise Failure(what, f"body {x.get('name')} solids "
                          f"{x.get('solids')} vs {y.get('solids')}")


def check_identity(va, vb, vu, vi, vd):
    """V(A u B) + V(A n B) = V(A) + V(B) and V(A - B) = V(A) - V(A n B),
    to 0.2 % of V(A) + V(B)."""
    tol = 0.002 * (va + vb)
    if abs(vu + vi - (va + vb)) > tol:
        raise Failure("identity", f"V(AuB) + V(AnB) = {vu + vi:.6g} but "
                      f"V(A) + V(B) = {va + vb:.6g}")
    if abs(vd - (va - vi)) > tol:
        raise Failure("identity", f"V(A-B) = {vd:.6g} but V(A) - V(AnB) = "
                      f"{va - vi:.6g}")


# --- the runner ---------------------------------------------------------
class Runner:
    """Runs a design against an answer source `d` (a lobole.client.Client, or
    the self-test's fake): `d.request(method, params)` returns the result
    or raises an exception whose `.diagnostic` says `internal`."""

    def __init__(self, d, log=None):
        self.d = d
        self.log = log if log is not None else []

    def call(self, method, params, step=None):
        try:
            answer = self.d.request(method, params)
        except Exception as e:  # noqa: BLE001 -- classified below
            diag = getattr(e, "diagnostic", None) or {}
            if "nonfinite" in type(e).__name__.lower() or hasattr(
                    e, "pointers"):
                raise Failure("nonfinite", str(e), step)
            if isinstance(e, (ConnectionError, OSError, TimeoutError)):
                raise Failure("crash" if not isinstance(e, TimeoutError)
                              else "hang", f"{method}: {e}", step)
            if diag.get("code") == "internal" or _deep_internal(diag):
                raise Failure("internal", f"{method}: {e}", step)
            raise Failure("generator", f"{method} refused: {e}", step)
        self.log.append({"method": method, "params": params})
        return answer

    def elements(self):
        """list_elements, each body with its digest fields (bbox, volume)
        from get_state beside its faces and edges."""
        els = self.call("list_elements", {})
        by = {b["created_by"]: b for b in self.bodies()}
        for b in els.get("bodies", []):
            for k, v in by.get(b["created_by"], {}).items():
                b.setdefault(k, v)
        return els

    def tight_box(self):
        """The union of every body's measured box (mass_properties)."""
        if not self.bodies():
            return None
        bodies = self.call("mass_properties", {}).get("bodies", [])
        boxes = [(b["bbox_min"], b["bbox_max"]) for b in bodies
                 if "bbox_min" in b]
        if not boxes:
            return None
        return ([min(b[0][i] for b in boxes) for i in range(3)],
                [max(b[1][i] for b in boxes) for i in range(3)])

    def bodies(self):
        st = self.call("get_state", {})
        return [{k: b.get(k) for k in ("created_by", "name", "volume_mm3",
                                       "bbox_min", "bbox_max", "solids")}
                for b in st.get("bodies", [])]

    def run_step(self, k, step, before):
        """Execute one step; returns (accepted calls as sent, the digest
        bodies after, a limit message or None)."""
        sent = []
        answer = {}
        elements = None
        # A cut is judged against MEASURED boxes (mass_properties', which
        # get_state's and the digest's now are too).
        tight_before = self.tight_box() if step["expect"] == "cut" else None
        for c in step["calls"]:
            params = c["params"]
            if needs_elements(params):
                elements = elements or self.elements()
                try:
                    params = resolve(params, elements)
                except Failure as f:
                    raise Failure("generator", f.message, k)
            else:
                params = resolve(params, {"bodies": []})
            try:
                answer = self.call(c["method"], params, k)
            except Failure as f:
                # A fillet, chamfer, shell, draft or hole the bodies refuse
                # before it is committed (Feature::WhyRefusedOn) is the
                # limit its failed build used to be, said earlier: undo what
                # this step sent and go on, as below.
                kind = (params.get("feature") or {}).get("type") \
                    if c["method"] == "add_feature" else None
                if (f.cls == "generator" and kind in LIMIT_TYPES
                        and measured(f.message)):
                    for _ in sent:
                        self.call("undo", {}, k)
                    return [], before, f.message
                raise
            sent.append({"method": c["method"], "params": params})
        regen = answer.get("regen", {}) if isinstance(answer, dict) else {}
        failed = regen.get("failed", [])
        part_volume = sum(b["volume_mm3"] for b in before) or 1.0
        mine = failed
        if mine:
            names = {c["params"].get("feature", {}).get("type")
                     for c in sent}
            msg = "; ".join(str(f.get("error") or f.get("message") or "")
                            for f in mine)
            for f in mine:
                if not measured(f.get("error") or f.get("message")):
                    raise Failure("message", f"{f.get('name')}: "
                                  f"{f.get('error')!r}", k)
            # An intersect or a subtract whose result is empty is a refusal
            # with a measured reason, not the kernel failing to cope.
            empty = (names == {"Boolean"} and "empty" in msg.lower()
                     and step["op"] != "boolean union")
            # A profile whose loops overlap is the sketch's fault, and the
            # extrude says so.
            bad_profile = "profile sweeps to an invalid solid" in msg
            # A mesh body refused by name is the refusal it should be
            # (docs/interchange/README.md#mesh-bodies).
            mesh_refused = "needs a B-Rep, and body" in msg
            if names & LIMIT_TYPES or empty or bad_profile or mesh_refused:
                # A fillet, chamfer, shell, draft or hole that cannot build
                # says why; undo it and go on.
                for _ in sent:
                    self.call("undo", {}, k)
                return [], before, msg
            raise Failure("boolean_failed", f"{step['op']}: {msg}", k)
        geometry = self.call("check_geometry", {}, k)
        check = dict(answer)
        if "digest" not in check:
            check["digest"] = {"bodies": self.bodies(),
                               "delta": {"volume_mm3": 0.0}}
        try:
            check_step(step, before, check, geometry, part_volume,
                       boxes=(tight_before, self.tight_box())
                       if tight_before else None)
        except Failure as f:
            f.step = k
            raise
        return sent, check["digest"]["bodies"], None


def _deep_internal(diag):
    if isinstance(diag, dict):
        if diag.get("code") == "internal":
            return True
        return any(_deep_internal(v) for v in diag.values())
    if isinstance(diag, list):
        return any(_deep_internal(v) for v in diag)
    return False


def _solids(b):
    """A body's solid count. A body without one is the harness's own fault
    and raises: read as 1, it once failed every self-union of a body of two
    solids, and agreed with any one-solid body."""
    s = b.get("solids")
    if s is None:
        raise RuntimeError(f"body {b.get('name')!r} carries no solid count")
    return s


# How far two volumes of the SAME solid, built two ways, may honestly
# differ. The metamorphic checks build a body twice -- turned 37 degrees and
# moved a metre, written to STEP and read back, cut into pieces, mirrored, or
# fused with itself -- and compare the volumes. They are not two roundings
# of one number:
#
# - each build is a B-Rep that OpenCASCADE holds to its TOLERANCE, not
#   exactly: an intersection or a blend's surface is approximated, and the
#   edges and vertices are known only to within their tolerance (never less
#   than Precision::Confusion, 1e-7 mm). Two valid B-Reps of one solid can
#   therefore enclose volumes that differ by up to the surface area times
#   that tolerance, on each side: A * t. A box's planes intersect exactly,
#   so its t stays at 1e-7 mm; a fillet's or a sphere cut's edges carry
#   1e-6..1e-4 mm, which on a few thousand mm^2 is 1e-3..1e-1 mm^3;
# - each volume is integrated face by face with an uncertainty the
#   integrator reports (cad::Integrate, volume_uncertainty_mm3), near zero
#   where its fixed rule is exact;
# - the rest is far below both: doubles at a metre round at 2e-13 mm, and
#   STEP's reals are written to 12 significant digits (6.28318530718), 5e-10
#   mm at a metre, under Confusion; a relative 1e-12 covers the sums.
#
# So a pair agrees when |Va - Vb| <= slack(a) + slack(b), each body's
# slack = A * max(t, 1e-7) + U, read off the body as built (_volume_slack).
# A fixed 1e-9 relative held a sphere cut or a fillet to less than its own
# B-Rep defines; a wrong answer (a lost cut, a missing piece) still misses
# by orders of magnitude more, and a face count or a refusal that differs is
# held exactly, whatever the volume.
CONFUSION_MM = 1e-7


def _volume_slack(run):
    """Per body, in get_state's order: area * max(tolerance, 1e-7 mm) +
    the integrator's volume uncertainty, mm^3 (see CONFUSION_MM)."""
    tol = {}
    for row in run.call("check_geometry", {}).get("bodies", []):
        tol[row.get("body", -1)] = row.get("max_tolerance_mm") or 0.0
    out = {}
    for row in run.call("mass_properties", {}).get("bodies", []):
        i = row.get("body", -1)
        t = max(tol.get(i, 0.0), CONFUSION_MM)
        out[i] = (row.get("surface_area_mm2", 0.0) * t +
                  (row.get("volume_uncertainty_mm3") or 0.0))
    return [out.get(i, 0.0) for i in range(max(out, default=-1) + 1)]


def _with_slack(run, bodies):
    """`bodies` (run.bodies()) each with its `slack_mm3`."""
    slack = _volume_slack(run)
    return [dict(b, slack_mm3=slack[i] if i < len(slack) else 0.0)
            for i, b in enumerate(bodies)]


def _same_volume(va, sa, vb, sb):
    """Two volumes of one solid agree within their slacks (CONFUSION_MM)."""
    return abs(va - vb) <= sa + sb + 1e-12 * max(abs(va), abs(vb), 1.0)


def _body_metrics(bodies, els, slack=None):
    """Per creating-feature sorted list of (volume_mm3, solids, face_count,
    slack_mm3); slack per body as _volume_slack gives it (0 without)."""
    out = {}
    for i, (b, eb) in enumerate(zip(bodies, els.get("bodies", []))):
        nfaces = len(eb.get("faces", [])) + eb.get("unnamed_faces", 0)
        sl = slack[i] if slack is not None and i < len(slack) else 0.0
        out.setdefault(b["created_by"], []).append(
            (b["volume_mm3"], _solids(b), nfaces, sl))
    for rows in out.values():
        rows.sort()
    return out


# --- metamorphic checks -------------------------------------------------
MOVE_T = [1000.0, -700.0, 300.0]
MOVE_ANGLE_RAD = math.radians(37.0)
_MOVE_AXIS_RAW = [1.0, 2.0, 3.0]
_MOVE_AXIS_LEN = math.sqrt(sum(x * x for x in _MOVE_AXIS_RAW))
MOVE_K = [x / _MOVE_AXIS_LEN for x in _MOVE_AXIS_RAW]


def _rot_dir(v):
    """Rotate vector v by 37 degrees about (1, 2, 3)."""
    c = math.cos(MOVE_ANGLE_RAD)
    s = math.sin(MOVE_ANGLE_RAD)
    kd = sum(a * b for a, b in zip(MOVE_K, v))
    cr = _cross(MOVE_K, v)
    return [v[i] * c + cr[i] * s + MOVE_K[i] * kd * (1.0 - c)
            for i in range(3)]


def _move_pt(p):
    r = _rot_dir(p)
    return [r[i] + MOVE_T[i] for i in range(3)]


def _face_plane_uv(n):
    """In-plane (u, v) basis matching CADShape::FacePlaneComputed."""
    m = math.sqrt(sum(a * a for a in n)) or 1.0
    nn = [a / m for a in n]
    w = [0.0, 1.0, 0.0] if abs(nn[1]) < 0.9 else [1.0, 0.0, 0.0]
    u = _project(w, nn)
    return u, _cross(nn, u)


def _world_plane_frame(name):
    """(origin, u, v) for world planes Top/xy, Front/xz, Right/yz."""
    key = name.lower()
    if key in ("top", "xy"):
        return [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]
    if key in ("front", "xz"):
        return [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]
    if key in ("right", "yz"):
        return [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]
    raise ValueError(f"unknown world plane {name!r}")


def _moved_datum_points(origin, u, v, scale=10.0):
    return [
        _move_pt(origin),
        _move_pt([origin[i] + scale * u[i] for i in range(3)]),
        _move_pt([origin[i] + scale * v[i] for i in range(3)]),
    ]


def check_moved_step(orig_info, moved_limit, moved_metrics, step_k=None):
    """Compare one step's outcome and bodies under rigid motion."""
    orig_limit = orig_info["limit"]
    if (moved_limit is not None) != (orig_limit is not None):
        raise Failure(
            "moved",
            f"step {step_k}: refusal mismatch (orig={orig_limit!r}, "
            f"moved={moved_limit!r})", step_k)
    if orig_limit is not None:
        return
    orig_metrics = orig_info["bodies"]
    if set(orig_metrics) != set(moved_metrics):
        raise Failure(
            "moved",
            f"step {step_k}: bodies {sorted(orig_metrics)} vs "
            f"{sorted(moved_metrics)}", step_k)
    for cid, o_rows in orig_metrics.items():
        m_rows = moved_metrics[cid]
        if len(o_rows) != len(m_rows):
            raise Failure(
                "moved",
                f"step {step_k}: body count for {cid}: {len(o_rows)} vs "
                f"{len(m_rows)}", step_k)
        for o_row, m_row in zip(o_rows, m_rows):
            vo, so, fo, lo = (tuple(o_row) + (0.0,))[:4]
            vm, sm, fm, lm = (tuple(m_row) + (0.0,))[:4]
            if not _same_volume(vo, lo, vm, lm):
                raise Failure(
                    "moved",
                    f"step {step_k}: volume {vo!r} vs {vm!r} (slack "
                    f"{lo + lm:.3g} mm3)", step_k)
            if so != sm:
                raise Failure(
                    "moved",
                    f"step {step_k}: solids {so} vs {sm}", step_k)
            if fo != fm:
                raise Failure(
                    "moved",
                    f"step {step_k}: face count {fo} vs {fm}", step_k)


def _transform_selectors(val):
    if isinstance(val, list):
        return [_transform_selectors(v) for v in val]
    if not isinstance(val, dict):
        return val
    if "$face" in val:
        sel = val["$face"]
        return {"$face": {"near": _move_pt(sel["near"]),
                          "normal": _rot_dir(sel["normal"])}}
    if "$edge" in val:
        sel = val["$edge"]
        return {"$edge": {"near": _move_pt(sel["near"])}}
    if "$body" in val:
        sel = val["$body"]
        return {"$body": {"near": _move_pt(sel["near"]),
                          "volume": sel["volume"]}}
    return {k: _transform_selectors(v) for k, v in val.items()}


def _resolve_moved_bodies(val, moved_els, orig_els=None):
    """Resolve $body selectors in `moved` by volume (and nearest moved AABB
    centre on a tie), since a body's AABB centre shifts under a 37 deg turn."""
    if isinstance(val, list):
        return [_resolve_moved_bodies(v, moved_els, orig_els) for v in val]
    if not isinstance(val, dict):
        return val
    if "$body" in val:
        sel = val["$body"]
        moved_near = sel["near"]
        best = None
        for b in moved_els.get("bodies", []):
            c = [(x + y) / 2.0
                 for x, y in zip(b["bbox_min"], b["bbox_max"])]
            dv = abs(b.get("volume_mm3", 0.0) - sel.get("volume", 0.0))
            scale = max(abs(sel.get("volume", 0.0)), 1.0)
            if dv > 1e-6 * scale:
                continue
            d = dv * 1e6 + _dist(c, moved_near)
            if best is None or d < best[0]:
                best = (d, b["created_by"])
        if best is None:
            raise Failure("moved", f"no body of volume {sel.get('volume')} "
                          f"near {moved_near}")
        return best[1]
    return {k: _resolve_moved_bodies(v, moved_els, orig_els)
            for k, v in val.items()}


def check_moved(run, d, design, step_records):
    """Replay the design with every world literal carried through M
    (translate (1000, -700, 300), rotate 37 deg about (1, 2, 3)). World
    planes take a DatumPlane instead. Draft has no DatumPlane neutral plane
    in the schema yet, so check stops before an accepted Draft (and skips
    undone Draft limits)."""
    rec_by_k = {r["k"]: r for r in step_records}
    d.request("new_project", {})
    before = []
    dp_id = 10
    axes = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0]}
    for step in design:
        k = step["k"]
        orig_info = rec_by_k.get(k)
        if orig_info is None:
            continue
        if step["op"] == "draft":
            if orig_info["limit"] is None:
                break
            continue
        moved_step = copy.deepcopy(step)
        pre_datums = []
        moved_els = None
        for c in moved_step["calls"]:
            params = _transform_selectors(c["params"])
            if c["method"] == "add_feature":
                feat = params["feature"]
                ftype = feat.get("type")
                if ftype == "Sketch" and "plane" in feat:
                    pl = feat["plane"]
                    feat["plane"] = {
                        "origin": _move_pt(pl["origin"]),
                        "normal": _rot_dir(pl["normal"]),
                        "uAxis": _rot_dir(pl["uAxis"])}
                elif ftype == "Revolve" and feat.get("axis", {}).get("kind") == "custom":
                    ax = feat["axis"]
                    ax["origin"] = _move_pt(ax["origin"])
                    ax["direction"] = _rot_dir(ax["direction"])
                elif ftype in ("Box", "Cylinder", "Sphere"):
                    on = feat.get("on")
                    if isinstance(on, str):
                        o, u, v = _world_plane_frame(on)
                        pre_datums.append({
                            "type": "DatumPlane", "name": f"MP{dp_id}",
                            "id": dp_id, "kind": "through_points",
                            "points": _moved_datum_points(o, u, v)})
                        feat["on"] = {"feature_id": dp_id}
                        dp_id += 1
                    elif isinstance(on, dict) and "$face" in on:
                        orig_on = c["params"]["feature"]["on"]["$face"]
                        n_orig = orig_on["normal"]
                        uo, vo = _face_plane_uv(n_orig)
                        moved_els = moved_els or run.elements()
                        try:
                            ref = resolve(on, moved_els)
                        except Failure as f:
                            raise Failure("moved", f"step {k}: {f.message}", k)
                        # The face's frame is its centroid (FacePlaneComputed),
                        # and the offset is from it: the selector's `near`
                        # only finds the face, and can lie off it -- a datum
                        # through it put the primitive somewhere else.
                        # The centroid is the moved build's own; the axes the
                        # original normal's, carried through M.
                        at = next(f["centroid"] for b in moved_els["bodies"]
                                 if b["created_by"] == ref["feature_id"]
                                 for f in b["faces"]
                                 if f["name"] == ref["element"])
                        pre_datums.append({
                            "type": "DatumPlane", "name": f"MP{dp_id}",
                            "id": dp_id, "kind": "through_points",
                            "points": [
                                at,
                                [at[i] + 10.0 * x
                                 for i, x in enumerate(_rot_dir(uo))],
                                [at[i] + 10.0 * x
                                 for i, x in enumerate(_rot_dir(vo))]]})
                        feat["on"] = {"feature_id": dp_id}
                        dp_id += 1
                elif ftype == "Pattern":
                    if feat.get("kind") in ("linear", "circular"):
                        ax = feat.get("axis", {})
                        if ax.get("kind") in axes:
                            feat["axis"] = {
                                "kind": "custom",
                                "origin": _move_pt([0.0, 0.0, 0.0]),
                                "direction": _rot_dir(axes[ax["kind"]])}
                        elif ax.get("kind") == "custom":
                            ax["origin"] = _move_pt(ax["origin"])
                            ax["direction"] = _rot_dir(ax["direction"])
                    elif feat.get("kind") == "mirror" and "base_plane" in feat:
                        o, u, v = _world_plane_frame(feat.pop("base_plane"))
                        pre_datums.append({
                            "type": "DatumPlane", "name": f"MP{dp_id}",
                            "id": dp_id, "kind": "through_points",
                            "points": _moved_datum_points(o, u, v)})
                        feat["parent_id"] = dp_id
                        dp_id += 1
            if '"$body"' in json.dumps(params):
                moved_els = moved_els or run.elements()
                params = _resolve_moved_bodies(params, moved_els)
            c["params"] = params
        for dp in pre_datums:
            try:
                run.call("add_feature", {"feature": dp}, k)
            except Failure as f:
                if f.cls in ("crash", "hang", "internal", "nonfinite"):
                    raise
                raise Failure("moved", f"step {k}: datum {f.message}", k)
        try:
            _, after, moved_limit = run.run_step(k, moved_step, before)
        except Failure as f:
            if f.cls in ("crash", "hang", "internal", "nonfinite"):
                raise
            raise Failure("moved", f"step {k}: {f.cls}: {f.message}", k)
        if moved_limit is not None:
            for _ in pre_datums:
                run.call("undo", {}, k)
            check_moved_step(orig_info, moved_limit, None, k)
            continue
        moved_metrics = _body_metrics(run.bodies(), run.elements(),
                                      _volume_slack(run))
        check_moved_step(orig_info, None, moved_metrics, k)
        before = after


def check_mirror_result(orig_vol, orig_kinds, mirror_bodies, mirror_els,
                        pat_id, ax, offset, orig_slack=0.0, mirror_slack=None,
                        src_id=None):
    """Verify mirrored copy has identical volume and face counts by kind.
    Volumes agree within each side's slack (CONFUSION_MM): `orig_slack`
    the source's, `mirror_slack` per body of `mirror_bodies`. A mirror keeps
    its seed (docs/modeling/README.md#mirror): the pair is the seed's bodies
    (`src_id`'s) and the copies (`pat_id`'s)."""
    from collections import Counter
    slack = list(mirror_slack or [])
    owners = {pat_id} if src_id is None else {pat_id, src_id}
    paired = [(b, eb, slack[i] if i < len(slack) else 0.0)
              for i, (b, eb) in enumerate(zip(mirror_bodies,
                                              mirror_els.get("bodies", [])))
              if b["created_by"] in owners]
    if len(paired) < 2:
        raise Failure("mirror", f"mirror produced {len(paired)} bodies, "
                      f"expected >= 2")
    total_vol = sum(b["volume_mm3"] for b, _, _ in paired)
    total_slack = sum(sl for _, _, sl in paired)
    if not _same_volume(total_vol, total_slack, 2.0 * orig_vol,
                        2.0 * orig_slack):
        raise Failure("mirror", f"mirrored pair volume {total_vol!r} vs "
                      f"2 * {orig_vol!r}")
    mirrored = [(b, eb, sl) for b, eb, sl in paired
                if b["bbox_min"][ax] >= offset - 1e-4]
    if not mirrored:
        raise Failure("mirror", f"no mirrored copy past plane at {offset}")
    mir_vol = sum(b["volume_mm3"] for b, _, _ in mirrored)
    if not _same_volume(mir_vol, sum(sl for _, _, sl in mirrored), orig_vol,
                        orig_slack):
        raise Failure("mirror", f"mirrored copy volume {mir_vol!r} vs "
                      f"{orig_vol!r}")
    mir_kinds = Counter(f["kind"] for _, eb, _ in mirrored
                        for f in eb["faces"])
    if mir_kinds != orig_kinds:
        raise Failure("mirror", f"face kinds {dict(mir_kinds)} vs "
                      f"{dict(orig_kinds)}")
    all_kinds = Counter(f["kind"] for _, eb, _ in paired
                        for f in eb["faces"])
    want_all = {k: 2 * v for k, v in orig_kinds.items()}
    if dict(all_kinds) != want_all:
        raise Failure("mirror", f"pair face kinds {dict(all_kinds)} vs "
                      f"{want_all}")


def check_mirror(run, mrng, final, orig_els):
    """Mirror Pattern of a final body across a plane clear of the part."""
    from collections import Counter
    if not final:
        return
    src_ids = sorted({b["created_by"] for b in final})
    src_id = mrng.choice(src_ids)
    orig_vol = sum(b["volume_mm3"] for b in final if b["created_by"] == src_id)
    final_slack = _volume_slack(run)
    orig_slack = sum(final_slack[i] for i, b in enumerate(final)
                     if b["created_by"] == src_id and i < len(final_slack))
    orig_kinds = Counter(
        f["kind"] for b in orig_els.get("bodies", [])
        if b["created_by"] == src_id for f in b.get("faces", []))
    ax = mrng.choice([0, 1, 2])
    lo = min(b["bbox_min"][ax] for b in final)
    hi = max(b["bbox_max"][ax] for b in final)
    offset = hi + max(10.0, 0.5 * (hi - lo))
    base_plane = ("yz", "xz", "xy")[ax]
    dp_id, pat_id = 50, 51
    added = 0
    try:
        run.call("add_feature", {"feature": {
            "type": "DatumPlane", "name": "MetaMirrorPlane", "id": dp_id,
            "kind": "offset", "base_plane": base_plane, "offset": offset}})
        added += 1
        ans = run.call("add_feature", {"feature": {
            "type": "Pattern", "name": "MetaMirror", "id": pat_id,
            "kind": "mirror", "source_id": src_id, "parent_id": dp_id}})
        added += 1
        failed = ans.get("regen", {}).get("failed", [])
        if failed:
            raise Failure("mirror", f"mirror failed: {failed[0].get('error')}")
        geom = run.call("check_geometry", {})
        if not geom.get("valid", True):
            raise Failure("mirror", f"mirror invalid: {geom.get('bodies')}")
        check_mirror_result(orig_vol, orig_kinds, run.bodies(), run.elements(),
                            pat_id, ax, offset, orig_slack, _volume_slack(run),
                            src_id)
    except Failure as f:
        if f.cls in ("crash", "hang", "internal", "nonfinite", "mirror"):
            raise
        raise Failure("mirror", f"{f.cls}: {f.message}")
    finally:
        for _ in range(added):
            try:
                run.call("undo", {})
            except Failure:
                break


def _element_name_map(els):
    out = {}
    for b in els.get("bodies", []):
        out.setdefault(b["created_by"], []).append((
            sorted(f["name"] for f in b.get("faces", [])),
            sorted(e["name"] for e in b.get("edges", []))))
    for rows in out.values():
        rows.sort()
    return out


def check_order_pair(orig_limit, rev_limit, orig_bodies, rev_bodies,
                     orig_names, rev_names, step_k=None):
    """Compare a multi-edge Fillet/Chamfer built in forward vs reversed order."""
    if (orig_limit is not None) != (rev_limit is not None):
        raise Failure(
            "order",
            f"step {step_k}: outcome mismatch (orig={orig_limit!r}, "
            f"reversed={rev_limit!r})", step_k)
    if orig_limit is not None:
        return
    same_bodies(orig_bodies, rev_bodies, 1e-9, "order")
    if orig_names != rev_names:
        raise Failure(
            "order",
            f"step {step_k}: element names differ when edges reversed", step_k)


def check_order(run, d, design):
    """Rebuild each multi-edge Fillet/Chamfer with its edges reversed."""
    def is_multi_blend(s):
        if s["op"] not in ("fillet", "chamfer"):
            return False
        feat = s["calls"][0]["params"]["feature"]
        return len(feat.get("edges", [])) >= 2

    if not any(is_multi_blend(s) for s in design):
        return
    d.request("new_project", {})
    before = []
    for step in design:
        k = step["k"]
        if not is_multi_blend(step):
            if "limit" in step:
                continue
            _, before, _ = run.run_step(k, step, before)
            continue
        els = run.elements()
        resolved_params = resolve(step["calls"][0]["params"], els)
        rev_step = copy.deepcopy(step)
        rev_feat = copy.deepcopy(resolved_params["feature"])
        rev_feat["edges"] = list(reversed(rev_feat["edges"]))
        rev_step["calls"] = [{"method": "add_feature",
                              "params": {"feature": rev_feat}}]
        try:
            rev_sent, rev_after, rev_limit = run.run_step(k, rev_step, before)
        except Failure as f:
            if f.cls in ("crash", "hang", "internal", "nonfinite"):
                raise
            raise Failure("order", f"step {k} reversed: {f.cls}: {f.message}", k)
        rev_bodies = rev_names = None
        if rev_limit is None:
            rev_bodies = _with_slack(run, run.bodies())
            rev_names = _element_name_map(run.elements())
            for _ in rev_sent:
                run.call("undo", {}, k)
        orig_step = copy.deepcopy(step)
        orig_step["calls"] = [{"method": "add_feature",
                               "params": resolved_params}]
        _, after, orig_limit = run.run_step(k, orig_step, before)
        orig_bodies = orig_names = None
        if orig_limit is None:
            orig_bodies = _with_slack(run, run.bodies())
            orig_names = _element_name_map(run.elements())
        check_order_pair(orig_limit, rev_limit, orig_bodies, rev_bodies,
                         orig_names, rev_names, k)
        before = after


_ELEM_PREFIX_RE = re.compile(r"(^|[;|\[,])(\d+)(?=/)")
_ELEM_STEP_RE = re.compile(r";([MG])(\d+)")


def _shift_element_name(name, offset):
    s = _ELEM_PREFIX_RE.sub(lambda m: f"{m.group(1)}{int(m.group(2)) + offset}",
                            name)
    return _ELEM_STEP_RE.sub(lambda m: f";{m.group(1)}{int(m.group(2)) + offset}",
                             s)


def _shift_ids(obj, offset):
    if isinstance(obj, list):
        return [_shift_ids(x, offset) for x in obj]
    if not isinstance(obj, dict):
        return obj
    id_keys = {"id", "sketch_id", "source_id", "body_id", "target_id",
               "tool_id", "parent_id", "datum_id", "feature_id"}
    out = {}
    for k, v in obj.items():
        if k in id_keys and isinstance(v, int) and v > 0:
            out[k] = v + offset
        elif k == "ids" and isinstance(v, list):
            out[k] = [x + offset if isinstance(x, int) and x > 0 else x
                      for x in v]
        elif k == "element" and isinstance(v, str):
            out[k] = _shift_element_name(v, offset)
        else:
            out[k] = _shift_ids(v, offset)
    return out


def check_self_results(va, area_a, a_solids, sub_ans, union_bodies, union_geom,
                       inter_bodies, inter_geom, nudged_bodies, nudged_geom,
                       slack_a=0.0):
    """Check A - A' empty, A u A' == V(A), A n A' == V(A), and A u A'' bounds.
    A result's volume agrees with V(A) within A's slack (CONFUSION_MM) on
    each side: it is a third B-Rep of the same solid."""
    sub_failed = sub_ans.get("regen", {}).get("failed", [])
    if not sub_failed or "empty" not in (
            sub_failed[0].get("error") or "").lower():
        raise Failure("self", f"A - A' was not refused as empty: {sub_ans}")
    tol = 2.0 * slack_a + 1e-12 * max(abs(va), 1.0)
    for label, bodies, geom in (("A u A'", union_bodies, union_geom),
                                ("A n A'", inter_bodies, inter_geom)):
        if not geom.get("valid", True):
            raise Failure("self", f"{label} invalid: {geom.get('bodies')}")
        if len(bodies) != 1:
            raise Failure("self", f"{label} left {len(bodies)} bodies")
        if _solids(bodies[0]) != a_solids:
            raise Failure("self", f"{label} solids {_solids(bodies[0])} "
                          f"vs {a_solids}")
        if abs(bodies[0]["volume_mm3"] - va) > tol:
            raise Failure("self", f"{label} volume {bodies[0]['volume_mm3']!r} "
                          f"vs {va!r}")
    if not nudged_geom.get("valid", True):
        raise Failure("self", f"A u A'' invalid: {nudged_geom.get('bodies')}")
    if len(nudged_bodies) != 1:
        raise Failure("self", f"A u A'' left {len(nudged_bodies)} bodies")
    if _solids(nudged_bodies[0]) != a_solids:
        raise Failure("self", f"A u A'' solids {_solids(nudged_bodies[0])} "
                      f"vs {a_solids}")
    # A'' lies within 1e-6 mm of A, and a boolean's fuzzy retry takes faces
    # that close for one face and keeps either copy's, so the union is up to
    # that far inside A too.
    vn = nudged_bodies[0]["volume_mm3"]
    lo, hi = va - area_a * 1e-6, va + area_a * 1e-6
    if vn < lo - tol or vn > hi + tol:
        raise Failure("self", f"A u A'' volume {vn!r} outside "
                      f"[{lo!r}, {hi!r}]")


def check_self(run, d, mrng, sent_all, final, area_map, slack_map=None):
    """Self-boolean checks: A - A' empty, A u A' and A n A' equal A,
    and A u A'' (moved 1e-6 mm) in V(A) -+ area * 1e-6."""
    if not final or not sent_all:
        return
    counts = {}
    for b in final:
        counts[b["created_by"]] = counts.get(b["created_by"], 0) + 1
    unique = [b for b in final if counts[b["created_by"]] == 1]
    if not unique:
        return
    target = max(unique, key=lambda b: b["volume_mm3"])
    a_id = target["created_by"]
    va = target["volume_mm3"]
    a_solids = _solids(target)
    area_a = area_map.get(a_id, 0.0)
    slack_a = (slack_map or {}).get(a_id, 0.0)
    offset = 10000
    a_prime_id = a_id + offset

    d.request("new_project", {})
    # Build A (range 1) and A' (range 2) in one part. If A's earlier cuts/adds
    # touched A during construction in the same part, build A' cleanly in a
    # second part under range 2 and place it into PartA via Derived.
    run.call("batch", {"calls": sent_all})
    others = [b["created_by"] for b in run.bodies() if b["created_by"] != a_id]
    b2_err = False
    try:
        b2_ans = run.call("batch", {"calls": _shift_ids(sent_all, offset)})
        b2_err = bool(b2_ans.get("regen", {}).get("failed"))
    except Failure as exc:
        if exc.cls != "generator":
            raise
        b2_err = True
    now_a = [b for b in run.bodies() if b["created_by"] == a_id]
    now_ap = [b for b in run.bodies() if b["created_by"] == a_prime_id]
    # Both must be A: an add or a pattern of the second run lands in the last
    # body its box meets, which may be the first A, and the A' it then misses
    # is a solid short. A - A' is that solid, rightly.
    use_derived_ap = (
        b2_err
        or len(now_a) != 1 or len(now_ap) != 1 or bool(others)
        or any(abs(b["volume_mm3"] - va) > 1e-9 * max(va, 1.0)
               or _solids(b) != a_solids for b in (now_a[0], now_ap[0])))
    if use_derived_ap:
        d.request("new_project", {})
        run.call("batch", {"calls": sent_all})
        run.call("add_part", {"name": "SelfB"})
        run.call("set_active_part", {"part": "SelfB"})
        b2_clean = run.call("batch", {"calls": _shift_ids(sent_all, offset)})
        if b2_clean.get("regen", {}).get("failed"):
            raise Failure("self", f"A' failed under shifted ids: "
                          f"{b2_clean['regen']['failed'][0].get('error')}")
        parts = {p["name"]: p["id"] for p in run.call("list_parts", {})["parts"]}
        run.call("add_part", {"name": "SelfTest"})
        run.call("set_active_part", {"part": "SelfTest"})
        part1 = next(n for n in parts if n != "SelfB")
        a_id = 20001
        a_prime_id = 20002
        run.call("add_feature", {"feature": {
            "type": "Derived", "name": "A", "id": a_id,
            "source_part": parts[part1], "bodies": [target["created_by"]],
            "reference": False}})
        run.call("add_feature", {"feature": {
            "type": "Derived", "name": "Ap", "id": a_prime_id,
            "source_part": parts["SelfB"],
            "bodies": [target["created_by"] + offset], "reference": False}})

    try:
        sub_ans = run.call("add_feature", {"feature": {
            "type": "Boolean", "name": "SelfSub", "id": 30001,
            "op": "subtract", "target_id": a_id, "tool_id": a_prime_id}})
        run.call("undo", {})

        u_ans = run.call("add_feature", {"feature": {
            "type": "Boolean", "name": "SelfUnion", "id": 30002,
            "op": "union", "target_id": a_id, "tool_id": a_prime_id}})
        if u_ans.get("regen", {}).get("failed"):
            raise Failure("self", f"A u A' failed: {u_ans['regen']['failed'][0].get('error')}")
        union_geom = run.call("check_geometry", {})
        union_bodies = run.bodies()
        run.call("undo", {})

        i_ans = run.call("add_feature", {"feature": {
            "type": "Boolean", "name": "SelfInter", "id": 30003,
            "op": "intersect", "target_id": a_id, "tool_id": a_prime_id}})
        if i_ans.get("regen", {}).get("failed"):
            raise Failure("self", f"A n A' failed: {i_ans['regen']['failed'][0].get('error')}")
        inter_geom = run.call("check_geometry", {})
        inter_bodies = run.bodies()
        run.call("undo", {})

        # A'' moved 1e-6 mm in a seeded direction, in a fresh part holding A
        # and Derived(A'', 1e-6).
        uvec = [mrng.gauss(0.0, 1.0) for _ in range(3)]
        ulen = math.sqrt(sum(x * x for x in uvec)) or 1.0
        nudge = [x / ulen * 1e-6 for x in uvec]
        d.request("new_project", {})
        run.call("batch", {"calls": sent_all})
        parts2 = {p["name"]: p["id"] for p in run.call("list_parts", {})["parts"]}
        src_part = next(iter(parts2.values()))
        run.call("add_part", {"name": "SelfNudge"})
        run.call("set_active_part", {"part": "SelfNudge"})
        run.call("add_feature", {"feature": {
            "type": "Derived", "name": "A", "id": 30010,
            "source_part": src_part, "bodies": [target["created_by"]],
            "reference": False}})
        run.call("add_feature", {"feature": {
            "type": "Derived", "name": "App", "id": 30011,
            "source_part": src_part, "bodies": [target["created_by"]],
            "reference": False,
            "placement": {"position": nudge, "orientation": [0, 0, 0, 1]}}})
        n_ans = run.call("add_feature", {"feature": {
            "type": "Boolean", "name": "SelfNudgeUnion", "id": 30012,
            "op": "union", "target_id": 30010, "tool_id": 30011}})
        if n_ans.get("regen", {}).get("failed"):
            raise Failure("self", f"A u A'' failed: {n_ans['regen']['failed'][0].get('error')}")
        nudged_geom = run.call("check_geometry", {})
        nudged_bodies = run.bodies()
    except Failure as f:
        if f.cls in ("crash", "hang", "internal", "nonfinite", "self"):
            raise
        raise Failure("self", f"{f.cls}: {f.message}")

    check_self_results(va, area_a, a_solids, sub_ans, union_bodies, union_geom,
                       inter_bodies, inter_geom, nudged_bodies, nudged_geom,
                       slack_a)


def check_split_result(orig_vol, pieces, geom, orig_slack=0.0,
                       pieces_slack=0.0):
    """Verify split pieces are valid, >= 2, and sum to original volume
    within the body's and the pieces' slacks (CONFUSION_MM): each piece is
    a new B-Rep, its cut faces exact but its old ones re-trimmed."""
    if not geom.get("valid", True):
        raise Failure("split", f"split invalid: {geom.get('bodies')}")
    if len(pieces) < 2:
        raise Failure("split", f"split produced {len(pieces)} piece(s)")
    for p in pieces:
        if p.get("volume_mm3", 0.0) <= 0.0 or _solids(p) < 1:
            raise Failure("split", f"bad split piece: {p}")
    tot = sum(p["volume_mm3"] for p in pieces)
    if not _same_volume(tot, pieces_slack, orig_vol, orig_slack):
        raise Failure("split", f"pieces sum to {tot!r}, expected {orig_vol!r}")


def check_split(run, final):
    """Split a final body at the mid-plane of its largest extent."""
    if not final:
        return
    counts = {}
    for b in final:
        counts[b["created_by"]] = counts.get(b["created_by"], 0) + 1
    single_solid = [b for b in final if _solids(b) == 1
                    and counts[b["created_by"]] == 1]
    cands = single_solid or [b for b in final if counts[b["created_by"]] == 1]
    if not cands:
        cands = final
    target = max(cands, key=lambda b: b["volume_mm3"])
    ax = max(range(3),
             key=lambda i: target["bbox_max"][i] - target["bbox_min"][i])
    base_plane = ("yz", "xz", "xy")[ax]
    offset = 0.5 * (target["bbox_min"][ax] + target["bbox_max"][ax])
    split_id = 60
    added = 0
    final_slack = _volume_slack(run)
    orig_slack = next((final_slack[i] for i, b in enumerate(final)
                       if b is target and i < len(final_slack)), 0.0)
    try:
        ans = run.call("add_feature", {"feature": {
            "type": "Split", "name": "MetaSplit", "id": split_id,
            "body_id": target["created_by"], "knife": "plane",
            "base_plane": base_plane, "offset": offset}})
        added = 1
        failed = ans.get("regen", {}).get("failed", [])
        if failed:
            msg = failed[0].get("error") or ""
            if _solids(target) > 1 and "misses the body" in msg:
                return
            raise Failure("split", f"split failed: {msg}")
        geom = run.call("check_geometry", {})
        now = run.bodies()
        now_slack = _volume_slack(run)
        pieces = [b for b in now if b["created_by"] == split_id]
        pieces_slack = sum(now_slack[i] for i, b in enumerate(now)
                           if b["created_by"] == split_id
                           and i < len(now_slack))
        check_split_result(target["volume_mm3"], pieces, geom, orig_slack,
                           pieces_slack)
    except Failure as f:
        if f.cls in ("crash", "hang", "internal", "nonfinite", "split"):
            raise
        raise Failure("split", f"{f.cls}: {f.message}")
    finally:
        if added:
            try:
                run.call("undo", {})
            except Failure:
                pass


def check_step_roundtrip_pair(orig_info, reimp_info, geom, faces_split=0):
    """Compare exported vs keep_origin re-imported bodies. `faces_split` is
    the export's own count of faces it wrote as two halves (a face along its
    seam line, docs/interchange/README.md#step-round-trip): the bodies read
    back with exactly that many faces more, none fewer."""
    if not geom.get("valid", True):
        raise Failure("step", f"re-imported STEP invalid: {geom.get('bodies')}")
    if len(orig_info) != len(reimp_info):
        raise Failure("step", f"body count {len(orig_info)} vs "
                      f"{len(reimp_info)}")
    for o_row, r_row in zip(orig_info, reimp_info):
        vo, so, fo, lo = (tuple(o_row) + (0.0,))[:4]
        vr, sr, fr, lr = (tuple(r_row) + (0.0,))[:4]
        if not _same_volume(vo, lo, vr, lr):
            raise Failure("step", f"volume {vo!r} vs re-imported {vr!r}")
        if so != sr:
            raise Failure("step", f"solids {so} vs re-imported {sr}")
        if fr < fo or (fr > fo and not faces_split):
            raise Failure("step", f"face count {fo} vs re-imported {fr}")
    extra = (sum(tuple(r)[2] for r in reimp_info) -
             sum(tuple(o)[2] for o in orig_info))
    if extra != faces_split:
        raise Failure("step", f"{extra} faces more re-imported, the export "
                      f"split {faces_split}")


def check_step_blend_pair(orig_limit, reimp_limit, orig_vol, reimp_vol, geom,
                          orig_slack=0.0, reimp_slack=0.0):
    """Compare last Fillet/Chamfer on built body vs re-imported STEP body,
    the volumes within their slacks (CONFUSION_MM)."""
    if (orig_limit is not None) != (reimp_limit is not None):
        raise Failure(
            "step",
            f"last blend outcome mismatch (built={orig_limit!r}, "
            f"step={reimp_limit!r})")
    if orig_limit is not None:
        return
    if geom is not None and not geom.get("valid", True):
        raise Failure("step", f"blend on STEP invalid: {geom.get('bodies')}")
    if not _same_volume(orig_vol, orig_slack, reimp_vol, reimp_slack):
        raise Failure("step", f"blend volume built={orig_vol!r} vs "
                      f"step={reimp_vol!r}")


def _sorted_step_info(bodies, els, slack=None):
    rows = []
    for i, (b, eb) in enumerate(zip(bodies, els.get("bodies", []))):
        nfaces = len(eb.get("faces", [])) + eb.get("unnamed_faces", 0)
        sl = slack[i] if slack is not None and i < len(slack) else 0.0
        rows.append((b["volume_mm3"], _solids(b), nfaces, sl))
    rows.sort()
    return rows


def check_step_metamorphic(run, d, design, final, orig_els, step_records):
    """export_step + import_step(keep_origin), plus last Fillet/Chamfer on
    built vs re-imported pre-blend body."""
    import tempfile
    if not final:
        return
    fd_, step_path = tempfile.mkstemp(prefix="lobole-fuzz-", suffix=".step")
    os.close(fd_)
    fd2_, pre_path = tempfile.mkstemp(prefix="lobole-fuzz-pre-", suffix=".step")
    os.close(fd2_)
    try:
        orig_info = _sorted_step_info(final, orig_els, _volume_slack(run))
        exported = run.call("export_step", {"path": step_path})
        run.call("add_part", {"name": "StepFinal"})
        run.call("set_active_part", {"part": "StepFinal"})
        imported = run.call("import_step", {"path": step_path,
                                            "keep_origin": True})
        geom = run.call("check_geometry", {})
        # The import's own digest: the bodies as the call that made them
        # answered, as the built ones' are.
        reimp_info = _sorted_step_info(
            imported.get("digest", {}).get("bodies") or run.bodies(),
            run.elements(), _volume_slack(run))
        check_step_roundtrip_pair(orig_info, reimp_info, geom,
                                  (exported or {}).get("faces_split", 0))

        blends = [s for s in design if s["op"] in ("fillet", "chamfer")]
        if not blends:
            return
        blend_step = blends[-1]
        rec_by_k = {r["k"]: r for r in step_records}
        blend_rec = rec_by_k.get(blend_step["k"])
        if blend_rec is None:
            return
        sent_before = [
            c for r in step_records
            if r["k"] < blend_step["k"] and r["limit"] is None
            for c in r["sent"]]
        if not sent_before:
            return
        run.call("add_part", {"name": "StepPre"})
        run.call("set_active_part", {"part": "StepPre"})
        run.call("batch", {"calls": sent_before})
        pre_bodies = run.bodies()
        run.call("export_step", {"path": pre_path})
        run.call("add_part", {"name": "StepPreReimp"})
        run.call("set_active_part", {"part": "StepPreReimp"})
        run.call("import_step", {"path": pre_path, "keep_origin": True})
        els = run.elements()
        try:
            params = resolve(blend_step["calls"][0]["params"], els)
        except Failure as f:
            raise Failure("step", f"last blend edge missing on STEP: "
                          f"{f.message}", blend_step["k"])
        reimp_step = copy.deepcopy(blend_step)
        reimp_step["calls"] = [{"method": "add_feature", "params": params}]
        try:
            _, after, reimp_limit = run.run_step(blend_step["k"], reimp_step,
                                                 pre_bodies)
        except Failure as f:
            if f.cls in ("crash", "hang", "internal", "nonfinite"):
                raise
            raise Failure("step", f"last blend on STEP: {f.cls}: {f.message}",
                          blend_step["k"])
        orig_limit = blend_rec["limit"]
        orig_vol = (0.0 if orig_limit is not None else
                    sum(m[0] for ms in blend_rec["bodies"].values() for m in ms))
        reimp_vol = (0.0 if reimp_limit is not None else
                     sum(b["volume_mm3"] for b in after))
        b_geom = None if reimp_limit is not None else run.call("check_geometry", {})
        orig_slack = (0.0 if orig_limit is not None else
                      sum((tuple(m) + (0.0,))[3]
                          for ms in blend_rec["bodies"].values() for m in ms))
        reimp_slack = (0.0 if reimp_limit is not None else
                       sum(_volume_slack(run)))
        check_step_blend_pair(orig_limit, reimp_limit, orig_vol, reimp_vol,
                              b_geom, orig_slack, reimp_slack)
    except Failure as f:
        if f.cls in ("crash", "hang", "internal", "nonfinite", "step"):
            raise
        raise Failure("step", f"{f.cls}: {f.message}")
    finally:
        for p in (step_path, pre_path):
            if os.path.exists(p):
                os.remove(p)


def _profile_area(entities):
    """Exact cross-sectional area of a Generator.profile sketch."""
    if len(entities) == 1 and entities[0]["type"] == "rect":
        c1, c2 = entities[0]["c1"], entities[0]["c2"]
        return abs((c2[0] - c1[0]) * (c2[1] - c1[1]))
    if len(entities) == 4 and any(e["type"] == "arc" for e in entities):
        arc = next(e for e in entities if e["type"] == "arc")
        r = arc["radius"]
        bottom = min(p[1] for e in entities if e["type"] == "line"
                     for p in (e["a"], e["b"]))
        rect_h = abs(arc["center"][1] - bottom)
        return 2.0 * r * rect_h + 0.5 * math.pi * r * r
    pts = [e["a"] for e in entities if e["type"] == "line"]
    n = len(pts)
    return 0.5 * abs(sum(pts[i][0] * pts[(i + 1) % n][1] -
                         pts[(i + 1) % n][0] * pts[i][1] for i in range(n)))


def check_scan_base_step(measured_vol, expected_vol, h):
    if abs(measured_vol - expected_vol) > 1e-9 * max(abs(expected_vol), 1.0):
        raise Failure("scan", f"base at h={h}: volume {measured_vol!r} vs "
                      f"closed form {expected_vol!r}")


def check_scan_sequence(op_name, results):
    """Verify no refusal sits between two values that build, and no volume
    jump occurs over the 0.01 mm scan."""
    ok_idx = [i for i, (built, _) in enumerate(results) if built]
    if not ok_idx:
        return
    for i in range(ok_idx[0], ok_idx[-1] + 1):
        if not results[i][0]:
            raise Failure("scan", f"{op_name} refused at index {i} between "
                          f"two sizes that built")
    vols = [results[i][1] for i in range(ok_idx[0], ok_idx[-1] + 1)]
    if len(vols) < 3:
        return
    dvs = [abs(vols[i + 1] - vols[i]) for i in range(len(vols) - 1)]
    floor = max(1e-5 * max(max(vols), 1.0), 0.05)
    for i, dv in enumerate(dvs):
        neigh = max(dvs[i - 1] if i > 0 else dvs[i + 1],
                    dvs[i + 1] if i + 1 < len(dvs) else dvs[i - 1])
        if dv > max(5.0 * neigh, floor):
            raise Failure("scan", f"{op_name} volume jumped by {dv:.6g} mm3 "
                          f"(neighbour slope {neigh:.6g}) at step {i}")


def _scan_size_spec(step):
    feat = step["calls"][-1]["params"]["feature"]
    t = feat.get("type")
    if t == "Extrude":
        return "distance", feat["distance"]
    if t in ("Box", "Cylinder"):
        return "height", feat["height"]
    if t == "Sphere":
        return "diameter", feat["diameter"]
    if t in ("Fillet", "Chamfer"):
        return "radius", feat["radius"]
    if t == "Shell":
        return "thickness", feat["thickness"]
    if t == "Hole":
        return "diameter", feat["diameter"]
    if t == "Draft":
        return "angle_deg", feat["angle_deg"]
    if t == "Pattern":
        if feat.get("kind") == "linear":
            return "spacing", feat["spacing"]
        if feat.get("kind") == "circular":
            return "angle_deg", feat["angle_deg"]
    return None, None


def check_scan(run, d, design):
    """Step base height and first later step's size over 50 values 0.01 mm
    apart."""
    if not design or not design[0]["op"].startswith("base "):
        return
    base = design[0]
    b_op = base["op"]
    if b_op == "base box":
        bf = base["calls"][0]["params"]["feature"]
        area = bf["width"] * bf["depth"]
        h0 = bf["height"]
        extrude_spec = {"type": "Extrude", "name": "Base",
                        "sketch_id": fid(0, 1), "mode": "new_body"}
    elif b_op == "base profile":
        sk = base["calls"][0]["params"]["feature"]
        ex = base["calls"][1]["params"]["feature"]
        area = _profile_area(sk["entities"])
        h0 = ex["distance"]
        extrude_spec = {"type": "Extrude", "name": "Base",
                        "sketch_id": fid(0, 1), "mode": "new_body"}
    else:
        sk = base["calls"][0]["params"]["feature"]
        rv = base["calls"][1]["params"]["feature"]
        c1, c2 = sk["entities"][0]["c1"], sk["entities"][0]["c2"]
        r0, r1 = min(c1[0], c2[0]), max(c1[0], c2[0])
        h0 = abs(c2[1] - c1[1])
        area = (rv["angle_deg"] / 360.0) * math.pi * (r1 * r1 - r0 * r0)

    d.request("new_project", {})
    _, before, _ = run.run_step(0, base, [])
    h_start = max(1.0, round(h0 - 0.25, 2))
    try:
        for i in range(50):
            hi = round(h_start + i * 0.01, 4)
            if b_op in ("base box", "base profile"):
                ans = run.call("modify_feature", {
                    "feature_id": fid(0),
                    "feature": dict(extrude_spec, distance=hi)})
            else:
                ans = run.call("modify_feature", {
                    "feature_id": fid(0, 1),
                    "feature": {
                        "type": "Sketch", "name": "Base section",
                        "plane": FRONT,
                        "entities": [{"type": "rect", "c1": [r0, 0.0],
                                      "c2": [r1, -hi]}]}})
            if ans.get("regen", {}).get("failed"):
                raise Failure("scan", f"base failed at h={hi}: "
                              f"{ans['regen']['failed'][0].get('error')}")
            bodies = run.bodies()
            if len(bodies) != 1:
                raise Failure("scan", f"base left {len(bodies)} bodies at h={hi}")
            check_scan_base_step(bodies[0]["volume_mm3"], area * hi, hi)
    except Failure as f:
        if f.cls in ("crash", "hang", "internal", "nonfinite", "scan"):
            raise
        raise Failure("scan", f"{f.cls}: {f.message}")

    # Sweep 2: first later step with a size.
    later = None
    for s in design[1:]:
        if s["op"] == "mesh body":
            continue
        key, val = _scan_size_spec(s)
        if key is not None:
            later = (s, key, val)
            break
    if later is None:
        return
    step1, key, s0 = later
    d.request("new_project", {})
    before = []
    for s in design:
        if s["k"] == step1["k"]:
            break
        if "limit" in s:
            continue
        _, before, _ = run.run_step(s["k"], s, before)
    els = run.elements()
    resolved_calls = [dict(c, params=resolve(c["params"], els))
                      for c in step1["calls"]]
    s_start = max(0.05, round(s0 - 0.25, 2))
    results = []
    try:
        for i in range(50):
            si = round(s_start + i * 0.01, 4)
            cand = copy.deepcopy(step1)
            cand["calls"] = copy.deepcopy(resolved_calls)
            cand["calls"][-1]["params"]["feature"][key] = si
            sent, after, limit = run.run_step(step1["k"], cand, before)
            if limit is not None:
                results.append((False, None))
                continue
            results.append((True, sum(b["volume_mm3"] for b in after)))
            for _ in sent:
                run.call("undo", {}, step1["k"])
    except Failure as f:
        if f.cls in ("crash", "hang", "internal", "nonfinite", "scan"):
            raise
        raise Failure("scan", f"{step1['op']} at scan: {f.cls}: {f.message}",
                      step1["k"])
    check_scan_sequence(step1["op"], results)


def metamorphic_checks(run, d, seed, design, sent_all, final, step_records):
    """Run all 7 metamorphic end checks using a second RNG seeded by `seed`."""
    mrng = random.Random(seed)
    if not final or not sent_all:
        return
    orig_els = run.elements()
    mp = run.call("mass_properties", {}).get("bodies", [])
    area_map = {}
    for row in mp:
        idx = row.get("body", -1)
        if 0 <= idx < len(final) and "surface_area_mm2" in row:
            area_map[final[idx]["created_by"]] = row["surface_area_mm2"]
    # Read now: the checks below rebuild the project before check_self.
    slack = _volume_slack(run)
    slack_map = {b["created_by"]: slack[i] for i, b in enumerate(final)
                 if i < len(slack)}

    check_mirror(run, mrng, final, orig_els)
    check_split(run, final)
    check_step_metamorphic(run, d, design, final, orig_els, step_records)
    check_moved(run, d, design, step_records)
    check_order(run, d, design)
    check_self(run, d, mrng, sent_all, final, area_map, slack_map)
    check_scan(run, d, design)


def generate_and_run(d, seed, max_steps=8, log=None, metamorphic=None):
    """One seed: a design generated as it runs. Returns (outcome dict, the
    design as run). Outcome: {class, message, gist, step, limits[]}."""
    use_meta = METAMORPHIC if metamorphic is None else metamorphic
    gen = Generator(seed)
    run = Runner(d, log)
    design = []
    limits = []
    sent_all = []
    step_records = []
    d.request("new_project", {})
    before = []
    prev_els = None
    geometry = None
    try:
        step = gen.base()
        n_steps = gen.rng.randint(1, max_steps)
        last = None
        for k in range(n_steps + 1):
            if k == 1 and MESH_BODY:
                step = gen.mesh_body()
            elif k > 0:
                els = prev_els if prev_els is not None else run.elements()
                state = summarise(els, before)
                step = gen.next(k, state, last)
                if step is None:
                    break
            step["k"] = k
            design.append(step)
            sent, after, limit = run.run_step(k, step, before)
            if limit is not None:
                limits.append(gist("limit", limit))
                step["limit"] = limit
                prev_els = None
                if use_meta:
                    step_records.append({"k": k, "limit": limit, "bodies": None,
                                         "sent": []})
                continue
            sent_all.extend(sent)
            before = after
            last = step
            if use_meta:
                prev_els = run.elements()
                step_records.append({
                    "k": k, "limit": None, "sent": sent,
                    "bodies": _body_metrics(run.bodies(), prev_els,
                                            _volume_slack(run))})
            else:
                prev_els = None
        geometry = finished_record(d, sent_all)
        end_checks(run, d, sent_all, before)
        if use_meta:
            metamorphic_checks(run, d, seed, design, sent_all, before,
                               step_records)
        pairs = [gen.identity_pair() for _ in range(3)]
        for pair in pairs:
            identity(run, d, pair)
    except Failure as f:
        return (with_record({"class": f.cls, "message": f.message,
                             "gist": gist(f.cls, f.message), "step": f.step,
                             "limits": limits}, geometry), design)
    return (with_record({"class": "clean", "message": "", "gist": "",
                         "step": None, "limits": limits}, geometry), design)


def run_design(d, design, log=None, metamorphic=None, seed=0):
    """Replay a stored design (minimiser, corpus). Same checks; the limits
    are undone as they were."""
    use_meta = METAMORPHIC if metamorphic is None else metamorphic
    run = Runner(d, log)
    sent_all = []
    before = []
    step_records = []
    geometry = None
    d.request("new_project", {})
    try:
        for step in design:
            k = step["k"]
            sent, after, limit = run.run_step(k, step, before)
            if limit is not None:
                if use_meta:
                    step_records.append({"k": k, "limit": limit, "bodies": None,
                                         "sent": []})
                continue
            sent_all.extend(sent)
            before = after
            if use_meta:
                step_records.append({
                    "k": k, "limit": None, "sent": sent,
                    "bodies": _body_metrics(run.bodies(), run.elements(),
                                            _volume_slack(run))})
        geometry = finished_record(d, sent_all)
        end_checks(run, d, sent_all, before)
        if use_meta:
            metamorphic_checks(run, d, seed, design, sent_all, before,
                               step_records)
    except Failure as f:
        return with_record({"class": f.cls, "message": f.message,
                            "gist": gist(f.cls, f.message), "step": f.step},
                           geometry)
    return with_record({"class": "clean", "message": "", "gist": "",
                        "step": None}, geometry)


def finished_record(d, sent):
    """The finished design's bodies, before the end checks rebuild, undo
    and reopen them: `check_geometry {deep: true}`'s tolerance watch and
    deep verdict, recorded beside the outcome, which they do not change
    (docs/inspect/README.md#the-record-of-real-parts). None for a design
    that built nothing."""
    if not sent:
        return None
    try:
        return geometry_record.record(getattr(d, "record_request",
                                              d.request))
    except TimeoutError as e:
        raise Failure("hang", f"check_geometry deep: {e}")
    except (ConnectionError, OSError) as e:
        raise Failure("crash", f"check_geometry deep: {e}")


def with_record(outcome, geometry):
    if geometry is not None:
        outcome["geometry"] = geometry
    return outcome


def end_checks(run, d, sent, final):
    """Incremental equals from scratch; undo to nothing and redo back; save
    and reopen."""
    if not sent:
        return
    incremental = run.bodies()
    # From nothing: the same calls, one batch, in a new part tab.
    tab = run.call("list_parts", {})
    here = tab["parts"][tab["active"]]["name"]
    run.call("add_part", {"name": "Rebuild"})
    run.call("set_active_part", {"part": "Rebuild"})
    try:
        answer = run.call("batch", {"calls": sent})
    except Failure as f:
        raise Failure("rebuild", f"the replay from nothing failed: "
                      f"{f.message}", f.step)
    failed = answer.get("regen", {}).get("failed", [])
    if failed:
        run.call("set_active_part", {"part": here})
        raise Failure("rebuild", "the replay from nothing failed where the "
                      "steps one at a time built: " + "; ".join(
                          f"{f.get('name')}: {f.get('error')}"
                          for f in failed))
    try:
        same_bodies(incremental, run.bodies(), 1e-9, "rebuild")
    finally:
        run.call("set_active_part", {"part": here})
    # Undo to the start, redo to the end.
    for _ in range(len(sent)):
        run.call("undo", {})
    left = run.bodies()
    if left:
        raise Failure("undo", f"undo to the start left {len(left)} bodies")
    for _ in range(len(sent)):
        run.call("redo", {})
    same_bodies(incremental, run.bodies(), 1e-9, "undo")
    # Save and reopen.
    path = getattr(d, "scratch_path", None)
    if path:
        run.call("save_project", {"path": path})
        run.call("open_project", {"path": path})
        run.call("set_active_part", {"part": here})
        same_bodies(incremental, run.bodies(), 1e-9, "reopen")


def identity(run, d, pair):
    d.request("new_project", {})
    for f in pair:
        run.call("add_feature", {"feature": f})
    bodies = {b["created_by"]: b["volume_mm3"] for b in run.bodies()}
    a, b = fid(90), fid(91)
    if a not in bodies or b not in bodies:
        raise Failure("identity", f"the pair did not make two bodies: "
                      f"{bodies}")
    va, vb = bodies[a], bodies[b]
    out = {}
    for op in ("union", "intersect", "subtract"):
        ans = run.call("add_feature", {"feature": {
            "type": "Boolean", "name": op, "id": fid(95), "op": op,
            "target_id": a, "tool_id": b}})
        failed = ans.get("regen", {}).get("failed", [])
        if failed:
            msg = failed[0].get("error", "")
            # Empty is an answer: A and B do not meet (intersect), or B
            # swallows A (subtract).
            if op in ("intersect", "subtract") and "empty" in msg.lower():
                out[op] = 0.0
            else:
                raise Failure("boolean_failed", f"{op}: {msg}")
        else:
            out[op] = sum(x["volume_mm3"] for x in run.bodies())
            if op != "union":
                # the tool body is consumed; what is left is A's result
                out[op] = sum(x["volume_mm3"] for x in run.bodies()
                              if x["created_by"] != b)
        run.call("undo", {})
    check_identity(va, vb, out["union"], out["intersect"], out["subtract"])


# --- the minimiser ------------------------------------------------------
def dependents(design, k):
    """Step k and every step that refers to it through $step."""
    out = {k}
    changed = True
    while changed:
        changed = False
        for s in design:
            if s["k"] not in out and any(dep in out for dep in s["deps"]):
                out.add(s["k"])
                changed = True
    return out


def minimise(design, failure, reproduces):
    """Cut `design` down to the steps `failure` needs. `reproduces(design)`
    replays a candidate and says whether it fails with the same class and
    gist. Drop steps (with their dependents) until none can go, then round
    the numbers to coarser grids."""
    current = list(design)
    progress = True
    while progress:
        progress = False
        for s in list(current):
            if s["k"] == 0 and len(current) > 1:
                pass  # the base can go too, if the failure does not need it
            drop = dependents(current, s["k"])
            cand = [x for x in current if x["k"] not in drop]
            if cand and len(cand) < len(current) and reproduces(cand):
                current = cand
                progress = True
                break
    for grid in (10.0, 5.0, 1.0):
        for i in range(len(current)):
            cand = copy.deepcopy(current)
            if _round_step(cand[i], grid) and reproduces(cand):
                current = cand
    return current


def _round_step(step, grid):
    """Round the plain numbers of a step's feature to `grid`; True when
    anything changed. Ids, counts and angles stay."""
    changed = [False]
    keep = {"id", "ids", "count", "sketch_id", "source_id", "angle_deg",
            "start_angle_deg", "end_angle_deg", "drill_point_deg"}

    def walk(v, key=None):
        if isinstance(v, dict):
            if any(k.startswith("$") for k in v):
                return v
            return {k: walk(x, k) for k, x in v.items()}
        if isinstance(v, list):
            return [walk(x, key) for x in v]
        if isinstance(v, float) and key not in keep and v != 0:
            r = round(v / grid) * grid
            if r == 0:
                r = grid if v > 0 else -grid
            if r != v:
                changed[0] = True
            return r
        return v

    for c in step["calls"]:
        c["params"] = walk(c["params"])
    return changed[0]


# --- the self-test ------------------------------------------------------
def self_test():
    """The checks and the minimiser against made-up answers: each planted
    failure must come out as its class."""
    problems = []

    def expect_class(cls, fn):
        try:
            fn()
        except Failure as f:
            if f.cls != cls:
                problems.append(f"expected {cls}, got {f.cls}: {f.message}")
            return
        problems.append(f"expected {cls}, nothing was raised")

    box = {"created_by": 100, "name": "Base", "volume_mm3": 1000.0,
           "bbox_min": [0, 0, 0], "bbox_max": [10, 10, 10], "solids": 1}
    grown = dict(box, volume_mm3=1010.0)
    cut = {"op": "extrude cut", "expect": "cut"}
    expect_class("wrong_way", lambda: check_step(
        cut, [box], {"regen": {"ok": True, "failed": []},
                     "digest": {"bodies": [grown],
                                "delta": {"volume_mm3": 10.0}}},
        {"valid": True}, 1000.0))
    expect_class("wrong_way", lambda: check_step(
        cut, [box], {"regen": {"ok": True, "failed": []},
                     "digest": {"bodies": [dict(box, bbox_max=[10, 10, 11],
                                                volume_mm3=990.0)],
                                "delta": {"volume_mm3": -10.0}}},
        {"valid": True}, 1000.0))
    expect_class("invalid", lambda: check_step(
        {"op": "fillet", "expect": "any"}, [box],
        {"regen": {"ok": True, "failed": []},
         "digest": {"bodies": [dict(box, volume_mm3=0.0)],
                    "delta": {"volume_mm3": -1000.0}}},
        {"valid": True}, 1000.0))
    expect_class("nonfinite", lambda: check_step(
        cut, [box], {"nonfinite": ["/digest/bodies/0/volume_mm3"]}, None, 1.0))
    expect_class("message", lambda: check_step(
        cut, [box], {"regen": {"failed": [{"name": "E1", "error":
                                           "failed"}]}}, None, 1.0))
    expect_class("identity", lambda: check_identity(1000, 500, 1400, 0, 1000))
    expect_class("identity", lambda: check_identity(1000, 500, 1400, 100,
                                                    800))
    check_identity(1000, 500, 1400, 100, 900)  # holds: must not raise
    expect_class("reopen", lambda: same_bodies(
        [box], [dict(box, volume_mm3=1000.001)], 1e-9, "reopen"))
    same_bodies([box], [dict(box)], 1e-9, "reopen")

    # Metamorphic self-tests: plant one failure per class and verify pass paths.
    from collections import Counter
    # 1. moved
    m_orig = {"limit": None, "bodies": {100: [(1000.0, 1, 6)]}}
    check_moved_step(m_orig, None, {100: [(1000.0, 1, 6)]}, 0)
    expect_class("moved", lambda: check_moved_step(
        m_orig, None, {100: [(1000.001, 1, 6)]}, 0))
    expect_class("moved", lambda: check_moved_step(
        m_orig, None, {100: [(1000.0, 1, 7)]}, 0))
    expect_class("moved", lambda: check_moved_step(
        m_orig, "fillet refused", None, 1))
    # Within the two bodies' slacks it holds; past their sum it does not.
    s_orig = {"limit": None, "bodies": {100: [(1000.0, 1, 6, 1e-3)]}}
    check_moved_step(s_orig, None, {100: [(1000.0015, 1, 6, 1e-3)]}, 0)
    expect_class("moved", lambda: check_moved_step(
        s_orig, None, {100: [(1000.0025, 1, 6, 1e-3)]}, 0))
    # 2. mirror
    m_seed = dict(box, created_by=51, bbox_min=[0, 0, 0], bbox_max=[10, 10, 10])
    # The seed kept as its own feature's, the copy the mirror's.
    check_mirror_result(1000.0, Counter({"plane": 6}),
                        [dict(m_seed, created_by=100),
                         dict(box, created_by=51, bbox_min=[30, 0, 0],
                              bbox_max=[40, 10, 10])],
                        {"bodies": [
                            {"created_by": 100,
                             "faces": [{"kind": "plane"}] * 6},
                            {"created_by": 51,
                             "faces": [{"kind": "plane"}] * 6}]},
                        51, 0, 20.0, src_id=100)
    m_copy = dict(box, created_by=51, bbox_min=[30, 0, 0], bbox_max=[40, 10, 10])
    m_els = {"bodies": [
        {"created_by": 51, "faces": [{"kind": "plane"}] * 6},
        {"created_by": 51, "faces": [{"kind": "plane"}] * 6}]}
    check_mirror_result(1000.0, Counter({"plane": 6}), [m_seed, m_copy],
                        m_els, 51, 0, 20.0)
    expect_class("mirror", lambda: check_mirror_result(
        1000.0, Counter({"plane": 6}), [m_seed, dict(m_copy, volume_mm3=999.0)],
        m_els, 51, 0, 20.0))
    expect_class("mirror", lambda: check_mirror_result(
        1000.0, Counter({"plane": 6}), [m_seed, m_copy],
        {"bodies": [{"created_by": 51, "faces": [{"kind": "plane"}] * 6},
                    {"created_by": 51, "faces": [{"kind": "plane"}] * 5 +
                                                [{"kind": "cylinder"}]}]},
        51, 0, 20.0))
    # 3. order
    o_names = {100: (["100/g1", "100/g2"], ["100/e1"])}
    check_order_pair(None, None, [box], [dict(box)], o_names, o_names, 1)
    expect_class("order", lambda: check_order_pair(
        None, "edge refused", [box], None, o_names, None, 1))
    expect_class("order", lambda: check_order_pair(
        None, None, [box], [dict(box)], o_names,
        {100: (["100/g1", "100/g2;U1"], ["100/e1"])}, 1))
    # 4. self
    valid_g = {"valid": True}
    empty_sub = {"regen": {"failed": [{"error": "operation produced an empty solid"}]}}
    nudged = dict(box, volume_mm3=1000.0003)
    check_self_results(1000.0, 600.0, 1, empty_sub, [box], valid_g,
                       [box], valid_g, [nudged], valid_g)
    expect_class("self", lambda: check_self_results(
        1000.0, 600.0, 1, {"regen": {"failed": []}}, [box], valid_g,
        [box], valid_g, [nudged], valid_g))
    expect_class("self", lambda: check_self_results(
        1000.0, 600.0, 1, empty_sub, [box], valid_g,
        [box], valid_g, [dict(box, volume_mm3=1000.01)], valid_g))
    expect_class("self", lambda: check_self_results(
        1000.0, 600.0, 1, empty_sub, [box], valid_g,
        [box], valid_g, [dict(box, volume_mm3=999.99)], valid_g))
    # A body of two solids: its union with itself has two, and one is wrong.
    two = dict(box, solids=2)
    check_self_results(1000.0, 600.0, 2, empty_sub, [two], valid_g,
                       [two], valid_g, [dict(two)], valid_g)
    expect_class("self", lambda: check_self_results(
        1000.0, 600.0, 2, empty_sub, [box], valid_g,
        [two], valid_g, [two], valid_g))
    try:
        _solids({"name": "Base", "volume_mm3": 1000.0})
        problems.append("a body without a solid count read as one solid")
    except RuntimeError:
        pass
    # 5. split
    p1 = dict(box, volume_mm3=500.0)
    p2 = dict(box, volume_mm3=500.0)
    check_split_result(1000.0, [p1, p2], valid_g)
    expect_class("split", lambda: check_split_result(
        1000.0, [p1, dict(p2, volume_mm3=499.0)], valid_g))
    # 6. step
    check_step_roundtrip_pair([(1000.0, 1, 6)], [(1000.0, 1, 6)], valid_g)
    expect_class("step", lambda: check_step_roundtrip_pair(
        [(1000.0, 1, 6)], [(1000.0, 1, 7)], valid_g))
    # A face the export says it wrote as two halves is one face more, and
    # only that: a missing one, or one more than it said, still fails.
    check_step_roundtrip_pair([(1000.0, 1, 6)], [(1000.0, 1, 7)], valid_g, 1)
    expect_class("step", lambda: check_step_roundtrip_pair(
        [(1000.0, 1, 6)], [(1000.0, 1, 8)], valid_g, 1))
    expect_class("step", lambda: check_step_roundtrip_pair(
        [(1000.0, 1, 6), (10.0, 1, 6)], [(1000.0, 1, 7), (10.0, 1, 5)],
        valid_g, 1))
    check_step_blend_pair(None, None, 995.0, 995.0, valid_g)
    expect_class("step", lambda: check_step_blend_pair(
        None, "refused", 995.0, 0.0, None))
    # 7. scan
    check_scan_base_step(1000.0, 1000.0, 10.0)
    expect_class("scan", lambda: check_scan_base_step(1001.0, 1000.0, 10.0))
    smooth_scan = [(True, 1000.0 - 1.0 * i) for i in range(10)]
    check_scan_sequence("fillet", smooth_scan)
    gap_scan = list(smooth_scan)
    gap_scan[5] = (False, None)
    expect_class("scan", lambda: check_scan_sequence("fillet", gap_scan))
    jump_scan = [(True, 1000.0 - 1.0 * i - (10.0 if i >= 5 else 0.0))
                 for i in range(10)]
    expect_class("scan", lambda: check_scan_sequence("fillet", jump_scan))
    shifted_name = _shift_element_name("100/g3;U1,100/g5;U1;L", 10000)
    if shifted_name != "10100/g3;U1,10100/g5;U1;L":
        raise AssertionError(f"_shift_element_name gave {shifted_name!r}")
    # The minimiser: a failure planted at step 5 of 8 that needs steps 2
    # and 5, and nothing else, comes out as exactly those two.
    design = [{"k": k, "deps": [], "op": f"s{k}", "calls": []}
              for k in range(8)]
    calls = [0]

    def reproduces(cand):
        calls[0] += 1
        ks = {s["k"] for s in cand}
        return {2, 5} <= ks
    small = minimise(design, None, reproduces)
    if [s["k"] for s in small] != [2, 5]:
        problems.append(f"minimise kept {[s['k'] for s in small]}, not "
                        f"[2, 5]")
    # ...and a step that needs another through $step goes with it.
    design[6]["deps"] = [2]
    if dependents(design, 2) != {2, 6}:
        problems.append(f"dependents(2) = {dependents(design, 2)}")
    if problems:
        for p in problems:
            print("  - " + p)
        return 1
    print(f"fuzz_design self-test: every planted failure came out as its "
          f"class; minimise kept [2, 5] of 8 in {calls[0]} replays")
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(self_test())
