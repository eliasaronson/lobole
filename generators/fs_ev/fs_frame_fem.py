# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame's stiffness and its rule load cases, on a 3D BEAM model.

The app has no beam elements, and a coped multi-body frame is solved body by
body, so the frame's torsional stiffness is not an app answer. This module
is the generator's own: a linear 3D frame (Euler-Bernoulli, 12 DOF an
element, rigid welded joints) built from fs_frame's node graph, in numpy.
EVERY number from it is labelled "beam model (generator)", never the app's.

It is cross-checked against the app on a sub-frame the app CAN solve: the
main hoop with its braces and the shoulder harness bar, fused into one body
(stage_frame.py builds it and runs the study on the GPU); `subframe()` here
is the same members in the beam model, with the same supports and loads.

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
import fs_rules as R   # noqa: E402

E = S.STEEL["young_gpa"] * 1000.0          # MPa
NU = S.STEEL["poisson"]
G = E / (2.0 * (1.0 + NU))
SY = S.STEEL["yield_mpa"]                  # T 3.2.4 parent metal
SY_WELD = S.STEEL["yield_welded_mpa"]      # T 3.2.4 at the welds
SU_WELD = 300.0                            # T 3.2.4 welded ultimate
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


# ---------------------------------------------------------------------------
# the rules' load cases on the whole frame, held at all four corners'
# inboard pickups (the car on its wheels)
def _whole(g, load_points):
    """The frame held at its corners' lowest nodes (the hoops' feet and the
    rear bay's lower corners, translations): the harness and head restraint
    cases ask about the attachment structure, so the frame is held where it
    is stiff, not at the suspension tabs."""
    members = g.members
    hold = []
    for nm in ("FH foot", "MH foot", "rear low"):
        q = g.nodes[nm + " L"]
        hold += [q, mirror3(q)]
    mod, at = with_tabs(members, list(load_points) + hold)
    n = len(load_points)
    fixed = {at[k]: (0, 1, 2) for k in range(n, n + len(hold))}
    return mod, at, fixed


def _local(g, names, hold, load_points):
    """Only the attachment structure (`names`), clamped where it is welded
    to the rest of the primary structure (`hold`, node names): the SES's
    way of checking a harness attachment, the hoops and rails being proved
    by their own cases."""
    members = [g.find(n) for n in names]
    pts = [g.nodes[h] for h in hold]
    mod, at = with_tabs(members, list(load_points) + pts)
    n = len(load_points)
    fixed = {at[k]: range(6) for k in range(n, n + len(pts))}
    return mod, at, fixed


def _case(g, name, rid, points, forces, allow=SY_WELD, local=None):
    mod, at, fixed = (_whole(g, points) if local is None
                      else _local(g, local[0], local[1], points))
    loads = {}
    for k, f in enumerate(forces):
        loads[at[k]] = loads.get(at[k], np.zeros(6)) + \
            np.r_[np.asarray(f, float), 0, 0, 0]
    U = mod.solve(fixed, loads)
    st = mod.stresses(U)
    vm, member, _, _ = st[0]
    dmax = float(np.max(np.linalg.norm(U[:, :3], axis=1)))
    return {"case": name, "rule": rid, "source": LABEL,
            "held": ("the hoops' feet and the rear bay's lower corners"
                     if local is None else
                     "attachment structure alone, clamped at " +
                     ", ".join(local[1])),
            "max_von_mises_mpa": round(vm, 1), "at_member": member,
            "allowable_mpa": allow,
            "allowable_basis": ("T 3.2.4 welded ultimate: the rule asks the "
                                "anchorage to SUPPORT the load (no failure)"
                                if allow == SU_WELD else
                                "T 3.2.4 welded yield"),
            "factor_of_safety": round(allow / vm, 2) if vm > 0 else None,
            "max_displacement_mm": round(dmax, 2),
            "load_n": [list(map(float, f)) for f in forces],
            "points": [list(map(float, p)) for p in points]}


def mirror3(p):
    return (p[0], -p[1], p[2])


def unit3(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


HARNESS_LOCAL = (
    ["Shoulder harness bar", "Harness strut L", "Harness strut R",
     "MH plane diagonal L", "MH plane diagonal R"],
    ["MH harness L", "MH harness R", "MH SIS L", "MH SIS R",
     "harness strut rear L", "harness strut rear R"])


def rule_cases(g):
    """The rules' load cases a frame model can answer (digest section 5):
    T 4.5.3 shoulder, lap (13 kN each attachment) and anti-sub (6.5 kN),
    T 5.5.2 the harness bar at 7 kN per attachment over its angle range,
    T 5.7.3 the head restraint at 890 N rearward. The peaks are at the
    joints, so against T 3.2.4's WELDED values: the anchorage loads (T 4.5.3
    "must support", i.e. not fail) against the welded ultimate, 300 MPa;
    T 5.5.2 (its own method says "less than as welded yield") and the head
    restraint against the welded yield, 180 MPa. Linear elastic peaks, so
    conservative where they pass the ultimate."""
    L = g.lay
    p = L["percy"]
    out = []
    sh = np.array([p["shoulder"][0], 0.0, p["shoulder"][1] + p["r_small"]])
    # shoulder belts: both anchors, along the belt toward the shoulder, at
    # the worst angle of T 5.5.5's range (+10 up .. -20 down): both
    # extremes are run
    anchors = [np.array([g.shoulder[0], s * g.shoulder[1], g.shoulder[2]])
               for s in (1, -1)]
    for ang in (10.0, -20.0):
        # the belt runs from the shoulder to the anchor at `ang` (anchor
        # above the shoulder positive); it pulls the anchor TOWARD the
        # shoulder
        a = math.radians(ang)
        d = np.array([-math.cos(a), 0.0, -math.sin(a)])
        out.append(_case(g, f"shoulder belts 2 x 13 kN at {ang:+.0f} deg",
                         "T 4.5.3", anchors, [13000.0 * d] * 2,
                         allow=SU_WELD, local=HARNESS_LOCAL))
        out.append(_case(g, f"harness bar 2 x 7 kN at {ang:+.0f} deg",
                         "T 5.5.2", anchors, [7000.0 * d] * 2,
                         local=HARNESS_LOCAL))
        out.append(_case(g, f"shoulder belts 2 x 13 kN at {ang:+.0f} deg, "
                         "whole frame (information)", "T 4.5.3", anchors,
                         [13000.0 * d] * 2, allow=SU_WELD))
    # lap and anti-sub belts at one anchorage (T 5.6.1's second setup):
    # T 4.5.4's 19.5 kN a side, 13 kN along the lap belt toward the hip and
    # 6.5 kN up toward the groin
    hip = np.array([p["hip"][0], 0.0, p["hip"][1]])
    laps = [np.array([g.lap[0], s * g.lap[1], g.lap[2]]) for s in (1, -1)]
    dl = unit3(hip - np.array([g.lap[0], 0.0, g.lap[2]]))
    groin = np.array([p["hip"][0] - 120.0, 0.0, p["seat_bottom_z"]])
    da = unit3(groin - np.array([g.lap[0], 0.0, g.lap[2]]))
    out.append(_case(g, "lap + anti-sub 2 x (13 + 6.5) kN", "T 4.5.4", laps,
                     [13000.0 * dl + 6500.0 * da] * 2, allow=SU_WELD))
    # head restraint: 890 N rearward, carried by its bracket on both main
    # hoop legs at the helmet's height
    mh = g.find("Main hoop")
    z = p["head"][1]
    legs = []
    for s in (1, -1):
        pts = [q for q in mh["points"] if q[1] * s > 0]
        pts.sort(key=lambda q: q[2])
        for a, b in zip(pts, pts[1:]):
            if a[2] <= z <= b[2]:
                t = (z - a[2]) / (b[2] - a[2])
                legs.append(np.asarray(a) + t * (np.asarray(b) -
                                                 np.asarray(a)))
    out.append(_case(g, "head restraint 890 N rearward", "T 5.7.3", legs,
                     [np.array([445.0, 0, 0])] * 2))
    # The SES spreadsheet's main hoop case on the whole frame (information:
    # the SES's load, not the rules text's, digest section 5 #21 [AMBIG])
    mh_top = (L["x_mh"], 0.0, L["z_mh_top"])
    c = _case(g, "SES main hoop reference 5/6/-9 kN at the top, whole "
              "frame (information)", "SES", [mh_top],
              [np.asarray(MH_TOP_LOAD)], allow=SY)
    out.append(c)
    return out


# ---------------------------------------------------------------------------
# the sub-frame the app cross-checks: main hoop, its braces, harness bar
def subframe(g):
    """The members of the cross-check sub-frame and where it is held: the
    main hoop, its braces, the shoulder harness bar, the harness struts and
    the main hoop plane diagonals. The braces and struts stop at their rear
    ends, the hoop at its feet; all six ends are clamped (in the app on
    their end faces, here on all six DOF)."""
    names = ["Main hoop", "MH brace L", "MH brace R",
             "Shoulder harness bar", "Harness strut L", "Harness strut R",
             "MH plane diagonal L", "MH plane diagonal R"]
    mem = [g.find(n) for n in names]
    mh = mem[0]
    top = (mh["points"][2][0], 0.0, max(q[2] for q in mh["points"]))
    held = [mh["points"][0], mh["points"][-1], mem[1]["points"][-1],
            mem[2]["points"][-1], mem[4]["points"][-1],
            mem[5]["points"][-1]]
    # The fused body's branches are a little under the hoop's OD, each its
    # own: two equal tubes meeting at their axes are TANGENT at the joint's
    # sides, which a boolean union cannot fuse into a valid solid. Both
    # models use these diameters (0.1-0.5 mm under nominal, walls as built).
    mem = [dict(m) for m in mem]
    for k, m in enumerate(mem):
        m["od"] = m["od"] if k == 0 else round(m["od"] - 0.1 - 0.06 * k, 2)
    return {"members": mem, "held": held, "top": top}


subframe_ext = subframe


# A main hoop load to compare the two models with: the SES spreadsheet's
# main hoop case (6 kN lateral, 5 kN longitudinal, 9 kN down at the top).
# It is the SES's [AMBIG: not in the rules text, digest section 5 #21], used
# here as a reference load for the comparison, not as a rule check.
MH_TOP_LOAD = (5000.0, 6000.0, -9000.0)


def subframe_beam(g, load=MH_TOP_LOAD, at_bar=None):
    """The sub-frame in the beam model under `load` at the hoop's top centre
    (or, with `at_bar`, at the harness bar's anchors). Returns the top's
    displacement and the peak stress."""
    sf = subframe(g)
    members = sf["members"]
    pts = [sf["top"]] if at_bar is None else list(at_bar)
    mod = frame_model(members, extra_keys=pts)
    fixed = {mod.node(p): range(6) for p in sf["held"]}
    loads = {}
    if at_bar is None:
        loads[mod.node(sf["top"])] = np.r_[np.asarray(load, float), 0, 0, 0]
    else:
        for p in pts:
            loads[mod.node(p)] = np.r_[np.asarray(load, float), 0, 0, 0]
    U = mod.solve(fixed, loads)
    probe = mod.node(sf["top"] if at_bar is None else pts[0])
    st = mod.stresses(U)
    return {"source": LABEL, "load_n": list(load),
            "probe": list(map(float, mod.xyz[probe])),
            "probe_displacement_mm": list(map(float, U[probe][:3])),
            "probe_displacement_norm_mm":
                float(np.linalg.norm(U[probe][:3])),
            "max_von_mises_mpa": float(st[0][0]), "at_member": st[0][1],
            "max_displacement_mm":
                float(np.max(np.linalg.norm(U[:, :3], axis=1)))}


if __name__ == "__main__":
    import fs_frame as F
    g = F.design()
    F.place_templates(g)
    t = torsion(g)
    print(f"torsion: {t['stiffness_nm_per_deg']:.0f} N.m/deg "
          f"({t['nodes']} nodes, {t['elements']} elements), frame "
          f"{t['frame_mass_kg']:.1f} kg, {t['per_kg']:.0f} N.m/deg/kg  "
          f"[{LABEL}]")
    for c in rule_cases(g):
        print(f"  {c['case']:38s} {c['max_von_mises_mpa']:7.1f} MPa in "
              f"{c['at_member']:28s} FoS {c['factor_of_safety']}")
    print(subframe_beam(g))
