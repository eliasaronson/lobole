# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame's torsional stiffness on the generator's own 3D beam model:
the CROSS-CHECK of the app's beam study (fs_frame_beam.py), which is the
frame's analysis.

A linear 3D frame (Euler-Bernoulli, 12 DOF an element, rigid welded joints,
tabs as 1000x-stiff beams) built from fs_frame's node graph, in numpy, the
twist read as sum(uz y) / sum(y^2) over the front pickups. Every number
from it is labelled "beam model (generator)". Its rule cases, its sizing
and the fused sub-frame it was checked against moved to the app's beam
study, where the frame's analysis now is (stage_frame.py).

Units inside: mm, N, MPa (N/mm^2). Steel per T 3.2.4 (fs_spec.STEEL).
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "chassis"))

import fs_spec as S    # noqa: E402

E = S.STEEL["young_gpa"] * 1000.0          # MPa
NU = S.STEEL["poisson"]
G = E / (2.0 * (1.0 + NU))
SY = S.STEEL["yield_mpa"]                  # T 3.2.4 parent metal
SY_WELD = S.STEEL["yield_welded_mpa"]      # T 3.2.4 at the welds
LABEL = "beam model (generator), not the app"


def _arc_polyline(points, radius, per_corner=6):
    """The centreline as the metal runs it, bends sampled (chassis_frame's
    own routine, so the beam model and the built tube agree)."""
    from chassis_frame import Frame
    return Frame._arc_polyline(points, radius, per_corner)


def _closest(p, pts):
    """(distance, segment index, t) of p's closest point on a polyline."""
    best = None
    for i in range(len(pts) - 1):
        a, b = np.asarray(pts[i]), np.asarray(pts[i + 1])
        ab = b - a
        ll = float(ab @ ab)
        t = 0.0 if ll < 1e-12 else float(np.clip((p - a) @ ab / ll, 0, 1))
        d = float(np.linalg.norm(p - (a + t * ab)))
        if best is None or d < best[0]:
            best = (d, i, t)
    return best


class Model:
    """Nodes, elements, and the solve."""

    def __init__(self):
        self.xyz = []
        self.elems = []     # (i, j, A, I, J, member name)

    def node(self, p, tol=0.5):
        p = np.asarray(p, float)
        for k, q in enumerate(self.xyz):
            if np.linalg.norm(q - p) < tol:
                return k
        self.xyz.append(p)
        return len(self.xyz) - 1

    @staticmethod
    def section(od, wall):
        di = od - 2.0 * wall
        A = math.pi / 4.0 * (od ** 2 - di ** 2)
        I = math.pi / 64.0 * (od ** 4 - di ** 4)
        return A, I, 2.0 * I

    def add_member(self, pts, od, wall, name, keys=()):
        """A member along polyline `pts`, split at every key point on it."""
        A, I, J = self.section(od, wall)
        pts = [np.asarray(q, float) for q in pts]
        cuts = {i: [] for i in range(len(pts) - 1)}
        for k in keys:
            d, i, t = _closest(np.asarray(k, float), pts)
            if d < 1.0 and 1e-6 < t < 1 - 1e-6:
                cuts[i].append(t)
        chain = []
        for i in range(len(pts) - 1):
            chain.append(pts[i])
            for t in sorted(cuts[i]):
                chain.append(pts[i] + t * (pts[i + 1] - pts[i]))
        chain.append(pts[-1])
        ids = [self.node(q) for q in chain]
        for a, b in zip(ids, ids[1:]):
            if a != b:
                self.elems.append((a, b, A, I, J, name, od / 2.0))
        return ids

    def link(self, p, q, name="link"):
        """A rigid link (a tab): a beam 1000x stiffer than a 25.4 tube."""
        A, I, J = self.section(25.4, 12.7)
        a, b = self.node(p), self.node(q)
        self.elems.append((a, b, A * 1e3, I * 1e3, J * 1e3, name, 12.7))
        return a, b

    # -- the stiffness ----------------------------------------------------
    @staticmethod
    def _local(xi, xj, A, I, J):
        L = float(np.linalg.norm(xj - xi))
        ex = (xj - xi) / L
        ref = np.array([0.0, 0.0, 1.0]) if abs(ex[2]) < 0.9 else \
            np.array([0.0, 1.0, 0.0])
        ey = np.cross(ref, ex)
        ey /= np.linalg.norm(ey)
        ez = np.cross(ex, ey)
        lam = np.vstack([ex, ey, ez])
        Tm = np.zeros((12, 12))
        for k in range(4):
            Tm[3 * k:3 * k + 3, 3 * k:3 * k + 3] = lam
        k = np.zeros((12, 12))
        EA, GJ = E * A / L, G * J / L
        k[0, 0] = k[6, 6] = EA
        k[0, 6] = k[6, 0] = -EA
        k[3, 3] = k[9, 9] = GJ
        k[3, 9] = k[9, 3] = -GJ
        for (v, th, s) in ((1, 5, 1.0), (2, 4, -1.0)):
            a = 12 * E * I / L ** 3
            b = 6 * E * I / L ** 2
            c = 4 * E * I / L
            dd = 2 * E * I / L
            vi, ti, vj, tj = v, th, v + 6, th + 6
            k[vi, vi] = k[vj, vj] = a
            k[vi, vj] = k[vj, vi] = -a
            k[vi, ti] = k[ti, vi] = s * b
            k[vi, tj] = k[tj, vi] = s * b
            k[vj, ti] = k[ti, vj] = -s * b
            k[vj, tj] = k[tj, vj] = -s * b
            k[ti, ti] = k[tj, tj] = c
            k[ti, tj] = k[tj, ti] = dd
        return k, Tm, L

    def solve(self, fixed, loads):
        """fixed: {node: dof indices (0-5)}; loads: {node: 6-vector}.
        Returns displacements (n, 6)."""
        n = len(self.xyz)
        K = np.zeros((6 * n, 6 * n))
        X = np.asarray(self.xyz)
        for (a, b, A, I, J, _, _) in self.elems:
            k, Tm, _ = self._local(X[a], X[b], A, I, J)
            kg = Tm.T @ k @ Tm
            idx = np.r_[6 * a:6 * a + 6, 6 * b:6 * b + 6]
            K[np.ix_(idx, idx)] += kg
        F = np.zeros(6 * n)
        for nd, f in loads.items():
            F[6 * nd:6 * nd + 6] += np.asarray(f, float)
        fix = sorted({6 * nd + k for nd, ks in fixed.items() for k in ks})
        free = np.setdiff1d(np.arange(6 * n), fix)
        u = np.zeros(6 * n)
        u[free] = np.linalg.solve(K[np.ix_(free, free)], F[free])
        self.K, self.F = K, F
        return u.reshape(n, 6)

    def stresses(self, U):
        """Per element: the largest von Mises at either end (axial + bending
        + torsion; transverse shear left out, it is small in a slender
        tube), MPa."""
        X = np.asarray(self.xyz)
        out = []
        for (a, b, A, I, J, name, c) in self.elems:
            if name == "link":
                continue
            k, Tm, L = self._local(X[a], X[b], A, I, J)
            ue = np.r_[U[a], U[b]]
            f = k @ (Tm @ ue)
            worst = 0.0
            self.axial = getattr(self, "axial", {})
            self.axial[name] = max(self.axial.get(name, 0.0), abs(f[0]))
            for e in (0, 6):
                N = f[e]
                Tq = f[e + 3]
                M = math.hypot(f[e + 4], f[e + 5])
                s = abs(N) / A + M * c / I
                t = abs(Tq) * c / J
                worst = max(worst, math.sqrt(s * s + 3 * t * t))
            out.append((worst, name, a, b))
        out.sort(reverse=True)
        return out


# ---------------------------------------------------------------------------
def frame_model(members, extra_keys=()):
    """A Model of fs_frame members (dicts with points, od, wall, former,
    role): hoops follow their bends, everything splits where another member
    lands."""
    paths = []
    for m in members:
        pts = m["points"]
        if len(pts) > 2:
            pts = _arc_polyline(pts, m["former"])
        paths.append((m, pts))
    keys = list(extra_keys)
    for m, pts in paths:
        keys += [pts[0], pts[-1]]
    mod = Model()
    for m, pts in paths:
        mod.add_member(pts, m["od"], m["wall"], m["name"], keys)
    return mod


def attach(mod, members, p):
    """The node for point p: on a member if it is on one (within 1 mm), else
    a rigid tab from p to the nearest point of the nearest member (that
    point is then a key the model must contain; frame_model was given it)."""
    p = np.asarray(p, float)
    best = None
    for k, q in enumerate(mod.xyz):
        d = float(np.linalg.norm(q - p))
        if best is None or d < best[0]:
            best = (d, k)
    return best[1]


def nearest_on_members(members, p):
    """The nearest point on any member's centreline to p."""
    p = np.asarray(p, float)
    best = None
    for m in members:
        pts = m["points"]
        if len(pts) > 2:
            pts = _arc_polyline(pts, m["former"])
        d, i, t = _closest(p, pts)
        q = np.asarray(pts[i]) + t * (np.asarray(pts[i + 1]) -
                                      np.asarray(pts[i]))
        if best is None or d < best[0]:
            best = (d, tuple(q))
    return best


def with_tabs(members, points):
    """A model with every point in `points` joined to the frame: a point on
    a member is a node; one off it is a rigid tab to the nearest member.
    Returns (model, {point index: node})."""
    feet = [nearest_on_members(members, p)[1] for p in points]
    mod = frame_model(members, extra_keys=feet)
    at = {}
    for k, (p, f) in enumerate(zip(points, feet)):
        if math.dist(p, f) < 1.0:
            at[k] = mod.node(f)
        else:
            a, b = mod.link(p, f, "link")
            at[k] = a
    return mod, at


# ---------------------------------------------------------------------------
def torsion(g, torque_nm=1000.0):
    """Torsional stiffness: the rear suspension's inboard pickups held (three
    translations each), the front axle twisted through the front pickups
    (each side's pickups share a vertical force, left up, right down), the
    twist read as the least-squares rotation of the front pickups about x.
    Locked suspension, rigid tabs; the frame alone (no engine, no panels)."""
    members = g.members
    front = [p for p in g.pickups["front"].values()]
    rear = [p for p in g.pickups["rear"].values()]
    pts = []
    for p in front + rear:
        pts += [p, (p[0], -p[1], p[2])]
    mod, at = with_tabs(members, pts)
    nf = len(front)
    fixed = {at[k]: (0, 1, 2) for k in range(2 * nf, len(pts))}
    # torque T about x from vertical forces: sum(f_i * y_i) = T
    ys = np.array([pts[k][1] for k in range(2 * nf)])
    f = torque_nm * 1000.0 / float(np.sum(np.abs(ys)))
    loads = {}
    for k in range(2 * nf):
        loads[at[k]] = loads.get(at[k], np.zeros(6)) + \
            np.array([0, 0, f * np.sign(ys[k]), 0, 0, 0])
    U = mod.solve(fixed, loads)
    uz = np.array([U[at[k]][2] for k in range(2 * nf)])
    theta = float(np.sum(uz * ys) / np.sum(ys * ys))   # rad
    k = torque_nm / math.degrees(theta)
    mass = frame_mass(members)
    return {"source": LABEL, "torque_nm": torque_nm,
            "twist_deg": math.degrees(theta),
            "stiffness_nm_per_deg": k, "frame_mass_kg": mass,
            "per_kg": k / mass, "nodes": len(mod.xyz),
            "elements": len(mod.elems),
            "held": "rear inboard pickups (translations)",
            "twisted": "front inboard pickups, vertical couple",
            "pickups": g.pickup_source}


def frame_mass(members):
    tot = 0.0
    for m in members:
        A, _, _ = Model.section(m["od"], m["wall"])
        pts = m["points"]
        if len(pts) > 2:
            pts = _arc_polyline(pts, m["former"])
        L = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        tot += A * L * S.STEEL["density_kg_m3"] * 1e-9
    return tot


if __name__ == "__main__":
    import fs_frame as F
    g = F.design()
    F.place_templates(g)
    t = torsion(g)
    print(f"torsion: {t['stiffness_nm_per_deg']:.0f} N.m/deg "
          f"({t['nodes']} nodes, {t['elements']} elements), frame "
          f"{t['frame_mass_kg']:.1f} kg, {t['per_kg']:.0f} N.m/deg/kg  "
          f"[{LABEL}]")

