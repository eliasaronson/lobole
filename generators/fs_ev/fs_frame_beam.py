# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame's analysis: the app's beam study (docs/simulation/README.md
#beam-studies) of the frame's tubes, every number the app's.

Three studies, because a beam study's supports hold for all its cases:

- **Rear pickups** (the part's own 4130, yield 435 MPa): the torsion case
  (a 1000 N.m couple through the front pickups, vertical, the rear pickups
  pinned) and the front corners' suspension loads (braking 1.5 g,
  cornering 1.6 g, bump 3 g; `corner_loads`).
- **Front pickups** (4130): the rear corners' loads (traction 1.0 g,
  cornering 1.6 g, bump 3 g).
- **Rule cases** (T 3.2.4's welded steel: E 200 GPa, yield 180 MPa), on
  the STRUCTURAL members only: T 3.2.5 says a tube under 1.2 mm wall or
  6695 mm^4 is ignored for every structural rule, so a model with the
  light bracing in it would credit what the rules do not. The frame held
  at the hoops' feet and the rear bay's lower corners (translations); the
  shoulder belts (T 4.5.3, 13 kN an anchor, at both ends of T 5.5.5's
  angle range), the harness bar's 7 kN (T 5.5.2), lap + anti-sub 19.5 kN
  (T 4.5.4), the head restraint's 890 N (T 5.7.3), the SES main hoop case
  (6 kN across, 5 kN back, 9 kN down at the top: the SES's numbers, not
  the rules text's) and the accumulator's mounts at 40 / 40 / 20 g
  (EV 5.5.8 / T 3.3.1).

Which strength where: the rules judge every rule case at T 3.2.4's WELDED
yield, 180 MPa (the beam's peaks are at its end nodes, which are welds),
and T 3.2.4 takes the lower of its values and the material's, so 4130's
435 MPa never raises a rule allowable. The suspension cases are design
cases (no rule): judged at 4130 normalized's own yield, 435 MPa, with a
factor of 1.5 (fatigue, a quasi-static stand-in for a dynamic load, the
heat-affected zone) -- 290 MPa. 4130 is an alloyed steel by T 3.2.2
(Cr 0.8-1.1 %), so the SES must carry T 3.4.3's material and weld tests.

A compression member is also held to Euler's load, pinned-pinned over its
modelled length (the beam study does not buckle): `buckling_ratio`.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_spec as S            # noqa: E402
import fs_frame as F           # noqa: E402

WELDED = {"young_gpa": S.STEEL["young_gpa"], "poisson": S.STEEL["poisson"],
          "density_kg_m3": S.STEEL["density_kg_m3"],
          "yield_mpa": S.STEEL["yield_welded_mpa"]}     # T 3.2.4
YIELD_4130 = 435.0       # the app's steel_4130_normalized (MatWeb/ASM)
E_4130 = 205.0
DESIGN_FOS = 1.5         # the suspension cases, against YIELD_4130
RULE_FOS = 1.0           # the rule cases, against the welded 180 MPa
BUCKLING_MIN = {"rule": 1.0, "design": DESIGN_FOS}
TORQUE_NM = 1000.0
SES_MH_LOAD = (5000.0, 6000.0, -9000.0)   # x back, y across, z down (SES)
SES_MH_MAX_MM = 25.0


# ---------------------------------------------------------------------------
# suspension loads: the tire's force resolved through the links
def _u(a, b):
    v = np.asarray(b, float) - np.asarray(a, float)
    return v / np.linalg.norm(v)


def corner_loads(axle, tire_force, side=1, body=None):
    """The forces (and the rocker's moment) a corner puts on the FRAME when
    the tire carries `tire_force` (N, car frame, on the tire at the contact
    patch), left corner (side=1) or its mirror (side=-1).

    `body` = (kg, effective gravity m/s^2, as the left corner sees it): the
    corner's own mass at its wheel centre under the case's gravity and
    inertia. The tire carries the corner's inertia as well as the sprung
    car's, and the corner's share does not pass through the links: without
    it every link and the frame carried the whole car's 280 kg on the
    sprung 214.5 (the sprung car's balance then read 1.96 g braking, 2.09
    g cornering and 3.91 g bump: each case 1.31 times its name).

    The upright with its wheel is one rigid body (the brake caliper and the
    motor's ring gear are on it, so their torques are internal): the UCA's
    legs, the tie rod / toe link and the pushrod are two-force links; the
    LCA is a rigid arm (the pushrod lands on it), its pivot axis free, so
    the upright's equilibrium (6) and the LCA's moment about its axis (1)
    give the 7 unknowns (UCA legs 2, the lower ball joint's force 3, the
    tie rod 1, the pushrod 1). The LCA's pivot reactions split its axial
    force evenly. The rocker turns on its axis: the damper's force from its
    moment about the axis (the ARB's drop link carries nothing, so its share
    is the damper's: the damper eye's load is an upper bound in roll), the
    pivot taking the rest as a force and the moment square to the axis.
    Returns [(point, force, moment)] on the frame, N and N.mm."""
    import fs_hardpoints as H
    pk = {k: np.asarray(v, float) for k, v in H.PICKUPS[axle]["left"].items()}
    ob = {k: np.asarray(v, float) for k, v in H.OUTBOARD[axle]["left"].items()}
    tie = pk.get("tie_rod_inner", pk.get("toe_link_inner"))
    cp = ob["contact_patch"]
    Fz = np.asarray(tire_force, float)
    ubj, lbj, tro = ob["ubj"], ob["lbj"], ob["tie_rod_outer"]
    pl, rp = ob["pushrod_lower"], ob["rocker_pushrod"]
    # unknowns: t_uf, t_ur (UCA legs, tension along ubj->pivot), Lx Ly Lz
    # (force ON the upright at lbj), t_tie, t_push (tension along the link,
    # ON the upright / the LCA pointing to the frame end)
    u_uf, u_ur = _u(ubj, pk["uca_front"]), _u(ubj, pk["uca_rear"])
    u_tie = _u(tro, tie)
    u_p = _u(pl, rp)
    o = ob["wheel_centre"]
    A = np.zeros((7, 7))
    b = np.zeros(7)
    cols = [(ubj, u_uf), (ubj, u_ur), (lbj, np.array([1.0, 0, 0])),
            (lbj, np.array([0, 1.0, 0])), (lbj, np.array([0, 0, 1.0])),
            (tro, u_tie)]
    for j, (p, d) in enumerate(cols):
        A[0:3, j] = d
        A[3:6, j] = np.cross(p - o, d)
    fbody = np.zeros(3) if body is None else \
        float(body[0]) * np.asarray(body[1], float)
    b[0:3] = -Fz - fbody
    b[3:6] = -np.cross(cp - o, Fz)   # the body force acts at o
    # the LCA's moment about its pivot axis: the upright pushes the LCA at
    # lbj with -L, the pushrod pulls it at pl with -t_push u_p (the push
    # rod's tension pulls its lower end toward the rocker: +t u_p on the
    # LCA... sign: a tension t pulls the LCA end toward rp, force +t u_p)
    ax = _u(pk["lca_front"], pk["lca_rear"])
    a0 = pk["lca_front"]
    for j, d in ((2, [1.0, 0, 0]), (3, [0, 1.0, 0]), (4, [0, 0, 1.0])):
        A[6, j] = -np.dot(np.cross(lbj - a0, np.asarray(d)), ax)
    A[6, 6] = np.dot(np.cross(pl - a0, u_p), ax)
    # the pushrod does not act on the upright (it is on the LCA): column 6
    # of the upright's rows stays zero
    x = np.linalg.solve(A, b)
    t_uf, t_ur, L, t_tie, t_p = x[0], x[1], x[2:5], x[5], x[6]
    out = []
    # a link in tension t pulls the frame's pickup toward the upright
    out.append((pk["uca_front"], -t_uf * u_uf, None))
    out.append((pk["uca_rear"], -t_ur * u_ur, None))
    out.append((tie, -t_tie * u_tie, None))
    # the LCA: forces on it are -L at lbj and +t_p u_p at pl; the pivots
    # carry the opposite, split so the moment square to the axis balances
    f_arm = -L + t_p * u_p
    m_arm = np.cross(lbj - a0, -L) + np.cross(pl - a0, t_p * u_p)
    a1 = pk["lca_rear"]
    # R0 at a0, R1 at a1: R0 + R1 = -f_arm; (a1 - a0) x R1 = -m_arm (its
    # part square to the axis; the axial moment is zero by construction)
    lev = a1 - a0
    M = np.zeros((6, 6))
    M[0:3, 0:3] = np.eye(3)
    M[0:3, 3:6] = np.eye(3)
    cx = np.array([[0, -lev[2], lev[1]], [lev[2], 0, -lev[0]],
                   [-lev[1], lev[0], 0]])
    M[3:6, 3:6] = cx
    rhs = np.r_[-f_arm, -m_arm]
    # the axial split is free: add R0.ax = R1.ax
    M = np.vstack([M, np.r_[ax, -ax]])
    rhs = np.r_[rhs, 0.0]
    R = np.linalg.lstsq(M, rhs, rcond=None)[0]
    # R are forces ON the LCA from the frame; the frame gets -R
    out.append((pk["lca_front"], -R[0:3], None))
    out.append((pk["lca_rear"], -R[3:6], None))
    # the rocker: the pushrod pulls it toward pl with t_p (-t_p u_p)
    axis = np.asarray(H.AXES[axle]["rocker_axis_left"], float)
    axis /= np.linalg.norm(axis)
    piv = pk["rocker_pivot"]
    rd, df = ob["rocker_damper"], pk["damper_frame"]
    u_d = _u(rd, df)
    f_p = -t_p * u_p
    m_p = np.cross(rp - piv, f_p)
    # damper tension t_d pulls the rocker toward the damper's frame eye
    md = np.dot(np.cross(rd - piv, u_d), axis)
    t_d = -np.dot(m_p, axis) / md
    f_d = t_d * u_d
    m_tot = m_p + np.cross(rd - piv, f_d)
    out.append((df, -f_d, None))
    m_perp = m_tot - np.dot(m_tot, axis) * axis
    # the frame holds the rocker with -(f_p + f_d) and -m_perp: the rocker
    # pushes back with their opposites
    out.append((piv, f_p + f_d, m_perp))
    if side < 0:
        flip = np.array([1.0, -1.0, 1.0])
        # a mirror: points and forces flip y; a moment (axial vector)
        # flips its x and z
        out = [(p * flip, f * flip,
                None if m is None else m * np.array([-1.0, 1.0, -1.0]))
               for p, f, m in out]
    # the check: the frame's loads balance the tire's force (forces)
    tot = sum(f for _, f, _ in out)
    want = (np.asarray(tire_force, float) + fbody) * \
        (np.array([1, side, 1.0]))
    assert np.allclose(tot, want, atol=1e-6 * np.linalg.norm(want)), \
        (tot, want)
    return [(tuple(map(float, p)), tuple(map(float, f)),
             None if m is None else tuple(map(float, m)))
            for p, f, m in out]


def car_cases():
    """The whole car's design cases, every corner loaded at once
    (fs_corner's tire forces; the right corners the mirror, cornering's
    inner wheels at static less the transfer and the outer's friction
    ratio): [(name, accel_g (x, y, z) of the sprung mass, [(point, force,
    moment)])]. Braking 1.5 g: the front tires' forces as fs_corner gives
    them, the rear the rest of 1.5 m g on the rear's dynamic load.
    Cornering 1.6 g to the right (the left corners outer). Bump 3 g on all
    four wheels (a landing)."""
    import fs_corner as C
    import fs_hardpoints as H
    m, g0 = H.CAR_KG, S.G
    h, wb = H.COG_H / 1000.0, S.WHEELBASE_MM / 1000.0
    ff = H.FRONT_FRAC
    fr, rr = C.load_cases_front(), C.load_cases_rear()
    m_c = UNSPRUNG_KG / 4.0
    flip = np.array([1.0, -1.0, 1.0])

    def case(tires):
        """tires: [(axle, the force its LEFT image carries, side)]: each
        corner with its own mass under the whole car's effective gravity
        (the tires' total over the car's mass, the right corners' forces
        mirrored back)."""
        tot = sum(np.asarray(f, float) * (flip if s < 0 else 1.0)
                  for _, f, s in tires)
        a = -tot / m
        out_ = []
        for axle, f, s in tires:
            out_ += corner_loads(axle, f, s,
                                 body=(m_c, a * (flip if s < 0 else 1.0)))
        return out_
    out = []
    # braking
    fb = np.asarray(fr["braking"]["F"], float)
    fz_r = m * g0 * ((1.0 - ff) - h / wb * 1.5) / 2.0
    fx_r = (1.5 * m * g0 - 2.0 * fb[0]) / 2.0
    rb = np.array([fx_r, 0.0, fz_r])
    out.append(("braking 1.5 g", case([("front", fb, 1), ("front", fb, -1),
                                       ("rear", rb, 1), ("rear", rb, -1)])))
    # cornering: the left corners outer, Fy toward -y
    tires = []
    for axle, c, fz0 in (("front", fr["cornering"], C.FZ_STATIC_F),
                         ("rear", rr["cornering"], C.FZ_STATIC_R)):
        fo = np.asarray(c["F"], float)
        fz_in = max(0.0, 2.0 * fz0 - fo[2])
        fi = np.array([0.0, fo[1] / fo[2] * fz_in, fz_in])
        # corner_loads takes the force its LEFT mirror image would carry
        tires += [(axle, fo, 1), (axle, fi * flip, -1)]
    out.append(("cornering 1.6 g", case(tires)))
    tires = []
    for axle, c in (("front", fr["bump"]), ("rear", rr["bump"])):
        f3 = np.asarray(c["F"], float)
        tires += [(axle, f3, 1), (axle, f3, -1)]
    out.append(("bump 3 g", case(tires)))
    return out


# The sprung masses that balance a design case (inertia relief): the
# driver, the accumulator and the rest of the sprung car spread over the
# frame's tubes as a body force (gravity's line load, scaled); the corners
# and half the suspension are unsprung and their inertia is taken off the
# tire forces in their resolution (corner_loads' `body`), so the sprung car
# balances the case at its own g; the small rest (the hardpoints' rounding)
# is held by three supports (3-2-1) at the lower wishbones' front pivots.
DRIVER_SHARE = {"lap": 0.6, "shoulder": 0.4}   # through the seat to the
#                                                floor at the lap nodes, the
#                                                torso through the belts


def bolt_group(points, force, at):
    """A rigid body's force `force` acting at `at`, shared by bolts at
    `points` (forces only, the least-squares share): sum f = force, sum
    (p - at) x f = 0."""
    n = len(points)
    A = np.zeros((6, 3 * n))
    for i, p in enumerate(points):
        r = np.asarray(p, float) - np.asarray(at, float)
        A[0:3, 3 * i:3 * i + 3] = np.eye(3)
        A[3:6, 3 * i:3 * i + 3] = np.array([[0, -r[2], r[1]],
                                            [r[2], 0, -r[0]],
                                            [-r[1], r[0], 0]])
    b = np.r_[np.asarray(force, float), np.zeros(3)]
    x = np.linalg.lstsq(A, b, rcond=None)[0]
    return [tuple(x[3 * i:3 * i + 3]) for i in range(n)]


def tsac_tab_loads(g, accel_ms2):
    """The accumulator's inertia (TSAC_KG at its centre of mass) at its
    mounts (fs_frame.tsac_mount_nodes: the floor is triangulated for them),
    shared as a rigid bolt group among the bolts where fs_accumulator.mounts
    puts them (behind the MH base, ahead of the rear floor cross, on the
    tabs' tops): each bolt's force at its node, with the moment of the
    bolt's offset from the node. Returns [(point, force, moment)]."""
    import fs_accumulator as A
    cog = tsac_cog()
    ms, _, _ = A.mounts(g)
    nodes = [np.asarray(m["node"], float) for m in ms]
    bolts = [np.asarray(m["bolt_car_mm"], float) for m in ms]
    f = TSAC_KG * np.asarray(accel_ms2, float)
    shares = bolt_group(bolts, f, cog)
    return [(tuple(q), tuple(fs), tuple(np.cross(bp - q, fs)))
            for q, bp, fs in zip(nodes, bolts,
                                 (np.asarray(x) for x in shares))]


def driver_loads(g, accel_ms2):
    f = S.DRIVER_KG * np.asarray(accel_ms2, float)
    out = []
    for key, pts in (("lap", [g.lap, F.mirror(g.lap)]),
                     ("shoulder", [g.shoulder, F.mirror(g.shoulder)])):
        for q in pts:
            out.append((tuple(q), tuple(f * DRIVER_SHARE[key] / 2.0), None))
    return out


# ---------------------------------------------------------------------------
# the rule cases
def _hold_points(g):
    hold = []
    for nm in ("FH foot", "MH foot", "rear low"):
        q = g.nodes[nm + " L"]
        hold += [q, F.mirror(q)]
    return hold


def rule_cases(g):
    """[(name, rule id, [(point, force, moment)])] on the structural
    model."""
    L = g.lay
    p = L["percy"]
    out = []
    anchors = [(g.shoulder[0], s * g.shoulder[1], g.shoulder[2])
               for s in (1, -1)]
    for ang in (10.0, -20.0):
        a = math.radians(ang)
        d = np.array([-math.cos(a), 0.0, -math.sin(a)])
        out.append((f"T 4.5.3 shoulder belts 2 x 13 kN at {ang:+.0f} deg",
                    "T 4.5.3", [(q, tuple(13000.0 * d), None) for q in anchors]))
        out.append((f"T 5.5.2 harness bar 2 x 7 kN at {ang:+.0f} deg",
                    "T 5.5.2", [(q, tuple(7000.0 * d), None) for q in anchors]))
    hip = np.array([p["hip"][0], 0.0, p["hip"][1]])
    lap = np.array([g.lap[0], 0.0, g.lap[2]])
    dl = (hip - lap) / np.linalg.norm(hip - lap)
    groin = np.array([p["hip"][0] - 120.0, 0.0, p["seat_bottom_z"]])
    da = (groin - lap) / np.linalg.norm(groin - lap)
    f = tuple(13000.0 * dl + 6500.0 * da)
    out.append(("T 4.5.4 lap + anti-sub 2 x 19.5 kN", "T 4.5.4",
                [((g.lap[0], s * g.lap[1], g.lap[2]), f, None)
                 for s in (1, -1)]))
    out.append(("T 5.7.3 head restraint 890 N rearward", "T 5.7.3",
                [(q, (445.0, 0.0, 0.0), None)
                 for q in head_restraint_mounts(g)]))
    out.append(("SES main hoop 5 / 6 / -9 kN at the top", "SES MH",
                [(ses_point(g), SES_MH_LOAD, None)]))
    for name, rid, rows in tsac_cases(g):
        out.append((name, rid, rows))
    return out


def ses_point(g):
    return (g.lay["x_mh"], 0.0, g.lay["z_mh_top"])


def head_restraint_mounts(g):
    """The head restraint's two stand-offs land on the main hoop plane V's
    legs at the helmet's height (fs_controls), or on the hoop's legs."""
    z = g.lay["percy"]["head"][1]
    out = []
    for m in g.members:
        if not m["name"].startswith("MH plane V "):
            continue
        a, b = m["points"][0], m["points"][-1]
        if min(a[2], b[2]) <= z <= max(a[2], b[2]):
            out.append(F.at_z(a, b, z))
    if len(out) == 2:
        return out
    mh = g.find("Main hoop")
    for s in (1, -1):
        pts = sorted([q for q in mh["points"] if q[1] * s > 0],
                     key=lambda q: q[2])
        for a, b in zip(pts, pts[1:]):
            if a[2] <= z <= b[2]:
                out.append(F.at_z(a, b, z))
    return out


def tsac_cases(g):
    """EV 5.5.8 / T 3.3.1 on the accumulator's frame tabs: the pack's mass
    at 40 g along x and y and 20 g down (each with gravity), at its centre
    of mass, shared by its bolts as a rigid bolt group (tsac_tab_loads)."""
    rows = []
    for name, acc in (("40 g longitudinal", (40.0, 0.0, -1.0)),
                      ("40 g lateral", (0.0, 40.0, -1.0)),
                      ("20 g vertical", (0.0, 0.0, -21.0))):
        rows.append((f"EV 5.5.8 accumulator mounts {name}", "EV 5.5.8",
                     tsac_tab_loads(g, [a * S.G for a in acc])))
    return rows


TSAC_KG = 51.0   # the accumulator stage's corrected pack, 49.9 kg (its
#                  receipt's mass.accumulator_kg, 2026-12-02), rounded up
#                  for what the round-4 structure adds; stage_accumulator
#                  fails its check if the pack outgrows it
TSAC_COG_OVER_FLOOR = 83.6   # the same receipt's cog_over_box_floor_mm


# ---------------------------------------------------------------------------
# the analysis parts and the studies
def structural(m):
    """T 3.2.5: a tube counts for the structural rules at >= 1.2 mm wall
    and >= 6695 mm^4."""
    import fs_rules as R
    _, i = R.section_props(m["od"], m["wall"])
    return m["wall"] >= 1.2 - 1e-9 and i >= 6695.0 - 1e-6


def build_analysis_part(d, g, members, name):
    """The members built as the frame is (fs_frame.build: paths, pipes,
    copes, one batch) in a part of their own. The Copes are what tell the
    beam study which members meet: bare pipes join an end only to the
    NEAREST path, and at a node of five ends two ends joined each other and
    missed the hoop through it (half the torsional stiffness). Returns
    {member name: {pipe, path}}."""
    import copy
    sub = copy.copy(g)
    sub.members = [copy.deepcopy(m) for m in members]
    d.call("add_part", name=name)
    d.call("set_active_part", part=name)
    d.call("set_tube_rules", material=F.MATERIAL, former_radii_mm=F.FORMERS)
    f, _ = F.build(d, sub)
    out = {m["name"]: {"pipe": m["pipe_id"], "path": m["path_id"]}
           for m in f.members}
    n = len(d.call("get_state")["bodies"])
    d.request("batch", {"calls": [
        {"method": "set_material",
         "params": {"body": i, "material": F.MATERIAL}} for i in range(n)]},
        timeout=600.0)
    return out


def resize(d, part, ids, members):
    """Set each member's Pipe to its (od, wall): one batch."""
    d.call("set_active_part", part=part)
    calls = []
    for m in members:
        if m["name"] not in ids:
            continue
        calls.append({"method": "modify_feature", "params": {
            "feature_id": ids[m["name"]]["pipe"], "feature": {
                "type": "Pipe", "name": m["name"],
                "path_id": ids[m["name"]]["path"],
                "outer_diameter": m["od"], "wall_thickness": m["wall"]}}})
    if not calls:
        return
    d.request("batch", {"calls": calls}, timeout=1800.0)
    # a Pipe rebuilt by modify_feature comes back on the Default material
    names = {m["name"] for m in members}
    bodies = d.call("get_state")["bodies"]
    d.request("batch", {"calls": [
        {"method": "set_material",
         "params": {"body": i, "material": F.MATERIAL}}
        for i, b in enumerate(bodies) if b["name"] in names]},
        timeout=600.0)


def _v(p):
    return [float(c) for c in p]


def pickups_both(g, axle):
    out = []
    for q in g.pickups[axle].values():
        out += [_v(q), _v(F.mirror(q))]
    return out


def _add_loads(d, sid, loads, case=None):
    kw = {"case": case} if case else {}
    for p, f, mom in _merge(loads):
        d.call("add_load", study=sid, type="force", point_mm=_v(p),
               link=True, force_n=_v(f), **kw)
        if mom is not None and np.linalg.norm(mom) > 1e-6:
            d.call("add_load", study=sid, type="moment", point_mm=_v(p),
                   link=True, moment_nmm=_v(mom), **kw)


def on_tabs(g, loads):
    """Each pickup's load moved onto the tube its tab is welded to
    (fs_frame._reach: the nearest welded member that is not a floor
    diagonal), at the nearest point of that tube's centreline, with the
    moment of the offset: a rigid tab, exact. A study's own `link` would
    tie the pickup to the nearest PATH, which near a node can be a light
    floor member the tab is not on."""
    out = []
    for p, f, m in loads:
        q = np.asarray(p, float)
        _, mem = F._reach(g, tuple(q))
        best = None
        pts = [np.asarray(x, float) for x in mem["points"]]
        for a, b in zip(pts, pts[1:]):
            ab = b - a
            t = float(np.clip((q - a) @ ab / (ab @ ab), 0.0, 1.0))
            c = a + t * ab
            dd = float(np.linalg.norm(q - c))
            if best is None or dd < best[0]:
                best = (dd, c)
        foot = best[1]
        mom = np.cross(q - foot, np.asarray(f, float))
        if m is not None:
            mom = mom + np.asarray(m, float)
        out.append((tuple(foot), f, tuple(mom)))
    return out


def three_two_one(g):
    """A statically determinate hold for a balanced case: the rear left
    LCA front pivot in x, y, z, the rear right's in x, z, the front left's
    in z."""
    rl = g.pickups["rear"]["lca_front"]
    fl = g.pickups["front"]["lca_front"]
    return [(_v(rl), ["x", "y", "z"]), (_v(F.mirror(rl)), ["x", "z"]),
            (_v(fl), ["z"])]


def frame_kg(g, members=None):
    import fs_rules as R
    tot = 0.0
    for m in members or g.members:
        a, _ = R.section_props(m["od"], m["wall"])
        pts = m["points"]
        length = sum(math.dist(pts[i], pts[i + 1])
                     for i in range(len(pts) - 1))
        tot += a * length * S.STEEL["density_kg_m3"] * 1e-9
    return tot


# the sprung car the design cases' inertia is spread over: the car with its
# driver (fs_hardpoints.CAR_KG, the target 205 + 75) less the unsprung
# corners and half the suspension (car.json: 61.5 + 4.0 kg)
UNSPRUNG_KG = 65.5
REST_NODES = ("bulkhead low", "bulkhead top", "FH foot", "FH SIS",
              "FH brace", "lap", "MH foot", "MH SIS", "MH harness",
              "rear low", "rear top")


def frame_centroid(g):
    import fs_rules as R
    tot, mom = 0.0, np.zeros(3)
    for m in g.members:
        a, _ = R.section_props(m["od"], m["wall"])
        pts = [np.asarray(q, float) for q in m["points"]]
        for p, q in zip(pts, pts[1:]):
            w = a * np.linalg.norm(q - p)
            tot += w
            mom += w * (p + q) / 2.0
    return mom / tot


def rest_masses(g, sprung_cog):
    """The sprung car's mass that is neither the frame's tubes, the driver
    nor the accumulator (controls, wings, bodywork, the not-modelled
    allowance) as point masses at frame nodes (REST_NODES, both sides),
    weighted so the whole sprung car's centre of mass is `sprung_cog`: the
    centre the tire forces' load transfer assumes, so a design case is in
    balance and its three supports carry next to nothing. Returns
    [(point, kg)]."""
    import fs_hardpoints as H
    sprung = H.CAR_KG - UNSPRUNG_KG
    m_f = frame_kg(g)
    c_f = frame_centroid(g)
    known = [(m_f, c_f)]
    for q in (g.lap, F.mirror(g.lap)):
        known.append((S.DRIVER_KG * DRIVER_SHARE["lap"] / 2.0, np.asarray(q)))
    for q in (g.shoulder, F.mirror(g.shoulder)):
        known.append((S.DRIVER_KG * DRIVER_SHARE["shoulder"] / 2.0,
                      np.asarray(q)))
    known.append((TSAC_KG, tsac_cog()))
    m_rest = sprung - sum(k for k, _ in known)
    need = sprung * np.asarray(sprung_cog, float) - sum(
        k * p for k, p in known)
    nodes = [np.asarray(g.nodes[n + " L"], float) for n in REST_NODES]
    # a pair per node: mass, x moment and z moment (y is symmetric)
    A = np.array([[1.0] * len(nodes), [p[0] for p in nodes],
                  [p[2] for p in nodes]])
    b = np.array([m_rest, need[0], need[2]])
    active = list(range(len(nodes)))
    for _ in range(len(nodes)):
        w = np.zeros(len(nodes))
        w[active] = np.linalg.lstsq(A[:, active], b, rcond=None)[0]
        if (w >= -1e-9).all():
            break
        active = [i for i in active if w[i] > 0.0]
    w = np.clip(w, 0.0, None)
    out = []
    for p, k in zip(nodes, w):
        if k > 1e-6:
            out += [(tuple(p), k / 2.0), (F.mirror(tuple(p)), k / 2.0)]
    return out


def sprung_cog():
    """The sprung car's centre of mass: the whole car's the tire forces
    assume (fs_hardpoints: the front share and the CoG height of the car
    with its driver) less the four corners' (UNSPRUNG_KG, a quarter at each
    wheel centre; corner_loads carries their inertia)."""
    import fs_hardpoints as H
    car = np.array([(1.0 - H.FRONT_FRAC) * S.WHEELBASE_MM, 0.0, H.COG_H])
    wc = [np.asarray(H.OUTBOARD[a]["left"]["wheel_centre"], float)
          for a in ("front", "rear")]
    corners = sum(wc) / 2.0 * np.array([1.0, 0.0, 1.0])
    sprung = H.CAR_KG - UNSPRUNG_KG
    return (H.CAR_KG * car - UNSPRUNG_KG * corners) / sprung


def tsac_cog():
    box = S.ACCUMULATOR_BOX
    return np.array([(box["x"][0] + box["x"][1]) / 2.0, 0.0,
                     box["z"][0] + TSAC_COG_OVER_FLOOR])


def add_studies(d, g, part, rule_part=None):
    """The design studies on `part` (the whole frame, its own 4130) and the
    rule study on `rule_part` (the structural members, T 3.2.4's welded
    values). Returns ({key: study id, "rotation": the torsion probe},
    {key: [case names]})."""
    import fs_hardpoints as H
    out, cases = {}, {}
    d.call("set_active_part", part=part)
    front = pickups_both(g, "front")
    rear = pickups_both(g, "rear")
    rot = {"points_mm": front, "axis_origin_mm": [0.0, 0.0, 0.0],
           "axis_dir": [1.0, 0.0, 0.0]}
    sid = d.call("add_study", name="Torsion (beam, 4130)", model="beam")["id"]
    for q in rear:
        d.call("add_load", study=sid, type="pinned", point_mm=q, link=True)
    d.call("add_load", study=sid, type="couple", points_mm=front, link=True,
           torque_nmm=TORQUE_NM * 1000.0, axis_origin_mm=[0.0, 0.0, 0.0],
           axis_dir=[1.0, 0.0, 0.0], direction=[0.0, 0.0, 1.0])
    out["torsion"], cases["torsion"] = sid, ["torsion 1000 N.m"]
    out["rotation"] = rot
    sprung = H.CAR_KG - UNSPRUNG_KG
    for name, loads in car_cases():
        tot = sum(np.asarray(f) for _, f, _ in loads)
        mom = sum(np.cross(np.asarray(p), np.asarray(f)) +
                  (np.asarray(m) if m is not None else 0.0)
                  for p, f, m in loads)
        # the sprung masses' effective gravity (their weight and their
        # inertia, m/s^2): the tire forces carry both, so they balance it
        a = -tot / sprung
        if name.startswith("bump"):
            cog_x = -mom[1] / tot[2]
            out["sprung_cog_x_mm"] = cog_x
        sid = d.call("add_study", name=f"Car {name} (beam, 4130)",
                     model="beam")["id"]
        d.call("set_study", id=sid, gravity=_v(a))   # the tubes' own mass
        for q, dofs in three_two_one(g):
            d.call("add_load", study=sid, type="held", point_mm=q,
                   link=True, hold=dofs)
        rest = [(p, tuple(k * a), None) for p, k in rest_masses(
            g, sprung_cog())]
        _add_loads(d, sid, on_tabs(g, loads) + driver_loads(g, a) +
                   tsac_tab_loads(g, a) + rest)
        key = "car " + name
        out[key], cases[key] = sid, [name]
    if rule_part:
        d.call("set_active_part", part=rule_part)
        rc = rule_cases(g)
        sid = d.call("add_study", name="Rule cases (beam, T 3.2.4 welded, "
                     "T 3.2.5 structural members)", model="beam",
                     material=WELDED)["id"]
        d.call("set_study", id=sid, load_cases=[{"name": n} for n, _, _ in rc])
        for q in _hold_points(g):
            d.call("add_load", study=sid, type="pinned", point_mm=_v(q),
                   link=True)
        for name, _, loads in rc:
            _add_loads(d, sid, loads, case=name)
        out["rules"] = sid
        cases["rules"] = [n for n, _, _ in rc]
        out["rule_ids"] = {n: rid for n, rid, _ in rc}
    return out, cases


def _merge(loads):
    """Loads at one point summed (two pickups on one point would be two
    rigid groups on one node)."""
    acc = {}
    for p, f, m in loads:
        k = tuple(round(c, 3) for c in p)
        a = acc.setdefault(k, [np.zeros(3), None])
        a[0] = a[0] + np.asarray(f)
        if m is not None:
            a[1] = (a[1] if a[1] is not None else np.zeros(3)) + np.asarray(m)
    return [(k, tuple(v[0]), None if v[1] is None else tuple(v[1]))
            for k, v in acc.items()]


def run(d, part, sid, rotation=None):
    d.call("set_active_part", part=part)
    d.call("run_study", id=sid, recompute=True)
    kw = {"rotation": rotation} if rotation else {}
    return d.call("study_results", id=sid, nodes=True, **kw)


def _end_nodes(res, members):
    """Each straight member's two end nodes (where its modelled span ends),
    as indices into a case's `nodes`."""
    xyz = np.array([n["at_mm"] for n in res["cases"][0]["nodes"]])
    span = {m["name"]: m["modelled_mm"] for m in res["frame"]["members"]}
    out = {}
    for m in members:
        if len(m["points"]) != 2 or m["name"] not in span:
            continue
        a, b = np.asarray(m["points"][0]), np.asarray(m["points"][1])
        L = np.linalg.norm(b - a)
        e = (b - a) / L
        ends = []
        for s in span[m["name"]]:
            q = a + e * s
            ends.append(int(np.argmin(np.linalg.norm(xyz - q, axis=1))))
        out[m["name"]] = (ends, e)
    return out


# Each rule case's allowable, T 3.2.4's welded values: T 4.5.3 and T 4.5.4
# ask the anchorages to SUPPORT their loads (no failure), so the welded
# ULTIMATE, 300 MPa, as fs_frame_fem judged them; T 5.5.2 checks the same
# structure at 7 kN against the welded YIELD, which the rules name there;
# the head restraint, the SES main hoop case and the accumulator's mounts
# at the welded yield, 180 MPa.
WELDED_ULTIMATE = 300.0
ULTIMATE_RULES = ("T 4.5.3", "T 4.5.4")


def rule_allowable(case_name):
    return WELDED_ULTIMATE if case_name.startswith(ULTIMATE_RULES) else \
        WELDED["yield_mpa"]


def _buckling_lengths(res, members):
    """Each straight member's longest run between the joints along it (a
    joint braces it there), pinned-pinned: Euler's length."""
    span = {m["name"]: m["modelled_mm"] for m in res["frame"]["members"]}
    at = {}
    for j in res["frame"]["joints"]:
        for nm in j["members"]:
            at.setdefault(nm, []).append(np.asarray(j["at_mm"], float))
    out = {}
    for m in members:
        if len(m["points"]) != 2 or m["name"] not in span:
            continue
        a, b = (np.asarray(q, float) for q in m["points"])
        e = (b - a) / np.linalg.norm(b - a)
        s0, s1 = span[m["name"]]
        ts = sorted({s0, s1} | {float((p - a) @ e) for p in
                                at.get(m["name"], [])
                                if s0 - 1.0 <= (p - a) @ e <= s1 + 1.0})
        out[m["name"]] = max(t1 - t0 for t0, t1 in zip(ts, ts[1:]))
    return out


def member_rows(res, kind, members):
    """Per member: the worst ratio of its combined stress to its allowable
    over the result's cases, the case, and the Euler ratio of its worst
    compression. kind: 'rule' (180 MPa welded, E 200) or 'design' (4130:
    435 / 1.5 = 290 MPa, E 205).

    The result's `axial_n` is a magnitude, so a straight member's sign is
    read from its end nodes' motion: shortening is compression (its axial
    force is constant along it, no load lands between its ends)."""
    from fs_rules import section_props
    allow = WELDED["yield_mpa"] / RULE_FOS if kind == "rule" else \
        YIELD_4130 / DESIGN_FOS
    E = (WELDED["young_gpa"] if kind == "rule" else E_4130) * 1000.0
    span = {m["name"]: m["modelled_mm"][1] - m["modelled_mm"][0]
            for m in res["frame"]["members"]}
    by = {m["name"]: m for m in members}
    ends = _end_nodes(res, members)
    bay = _buckling_lengths(res, members)
    out = {}
    for c in res["cases"]:
        U = np.array([n["displacement_mm"] for n in c["nodes"]])
        for row in c["members"]:
            nm = row["name"]
            m = by.get(nm)
            if m is None:
                continue
            al = rule_allowable(c["name"]) if kind == "rule" else allow
            util = row["combined_stress_mpa"] / al
            n = row["axial_n"]
            buck = None
            if nm in ends:
                (i0, i1), e = ends[nm]
                stretch = float(np.dot(U[i1] - U[i0], e))
                if stretch < 0.0 and n > 1.0:
                    _, i = section_props(m["od"], m["wall"])
                    pcr = math.pi ** 2 * E * i / bay.get(nm, span[nm]) ** 2
                    buck = pcr / n
            r = out.setdefault(nm, {"util": 0.0, "case": None,
                                    "buckling_ratio": None, "buck_case": None,
                                    "axial_n": 0.0})
            if util > r["util"]:
                r.update(util=util, case=c["name"],
                         stress_mpa=row["combined_stress_mpa"])
            r["axial_n"] = max(r["axial_n"], n)
            if buck is not None and (r["buckling_ratio"] is None or
                                     buck < r["buckling_ratio"]):
                r.update(buckling_ratio=buck, buck_case=c["name"])
    for r in out.values():
        r["kind"] = kind
        r["allowable_mpa"] = allow
    return out


# ---------------------------------------------------------------------------
# sizing: every member from its role's T 3.2.1 minimum, stepped up only
# where a case needs it
LADDERS = {
    # a hoop is bent round the 101.6 die: T 3.8.2 caps its OD at 33.8; the
    # main hoop's OD places the stations (fs_frame.layout), so it is the
    # spec's choice, not the sizing's
    "hoop": [(30.0, 2.0), (31.75, 2.4)],
    "main_hoop": [S.TUBE["main_hoop"]],
    "harness_bar": [(25.4, 2.4), (25.4, 2.6)],
    # one OD for the 25.4 members: a larger branch than the tube it lands on
    # straddles it, and a bigger tube moves every clearance it is part of
    "impact": [(25.4, 1.65), (25.4, 2.4), (25.4, 2.6)],
    "harness": [(25.4, 1.65), (25.4, 2.4), (25.4, 2.6)],
    "support": [(25.4, 1.2), (25.4, 1.65), (25.4, 2.4), (25.4, 2.6)],
    "structural": [(25.4, 1.2), (25.4, 1.65), (25.4, 2.4), (25.4, 2.6)],
    "free": [(16.0, 1.0), (19.05, 1.245), (25.4, 1.2), (25.4, 1.65),
             (25.4, 2.4), (25.4, 2.6)],
    "floor": [(16.0, 1.0), (19.05, 1.245), (25.4, 1.2), (25.4, 1.65)],
}
TORSION_TARGET = S.TARGET["torsional_stiffness_nm_per_deg"]


def _pair_names(name):
    base = name[:-2] if name[-2:] in (" L", " R") else name
    return {name, base + " L", base + " R"}


def need_ratios(results, members):
    """Per member the largest demand over every study: utilisation
    (stress / allowable) and the buckling minimum over Euler's ratio."""
    out = {}
    for key, (res, kind) in results.items():
        for nm, r in member_rows(res, kind, members).items():
            need = r["util"]
            why = (key, r["case"], "stress")
            if r["buckling_ratio"]:
                b = BUCKLING_MIN[kind] / r["buckling_ratio"]
                if b > need:
                    need, why = b, (key, r["buck_case"], "buckling")
            if need > out.get(nm, (0.0,))[0]:
                out[nm] = (need, why)
    return out


def run_all(d, sids, parts):
    out = {}
    for key, sid in sids.items():
        if not isinstance(sid, int):
            continue
        part = parts["rules"] if key == "rules" else parts["full"]
        res = run(d, part, sid, sids["rotation"] if key == "torsion"
                  else None)
        out[key] = (res, "rule" if key == "rules" else "design")
    return out


def torsion_of(results):
    c = results["torsion"][0]["cases"][0]
    return c["rotation"]["torsional_stiffness_nm_per_deg"]


def size(d, g, parts, ids, sids, log=print, max_iter=30):
    """Step members up their LADDERS until every case holds every member
    (need <= 1) and the torsion reaches TORSION_TARGET. A left/right pair
    moves together. Each round resizes the analysis parts' Pipes in place
    (one batch a part) and re-runs every study. Returns the log."""
    by = {m["name"]: m for m in g.members}
    steps = []
    for it in range(max_iter):
        results = run_all(d, sids, parts)
        need = need_ratios(results, g.members)
        k = torsion_of(results)
        over = {nm: v for nm, v in need.items() if v[0] > 1.0 + 1e-9}
        moved = []
        stuck = []
        for nm in sorted(over):
            for n2 in _pair_names(nm):
                m = by.get(n2)
                if m is None or n2 in moved:
                    continue
                lad = LADDERS[m["role"]]
                cur = (m["od"], m["wall"])
                i = lad.index(cur) if cur in lad else -1
                if i + 1 < len(lad):
                    m["od"], m["wall"] = lad[i + 1]
                    m["size"] = F.size_name(*lad[i + 1])
                    moved.append(n2)
                else:
                    stuck.append(n2)
        if stuck and not moved:
            # a member at the top of its ladder still over: the members
            # sharing that case's load path, the hardest-working first,
            # take more of it (a stiffer neighbour unloads it)
            moved = _relieve(results, over, stuck, by)
        if not moved and k < TORSION_TARGET:
            # torsion: the members working hardest in the torsion case
            # (strain energy in bending, axial and torsion, per kg more)
            moved = _stiffen(results, g, by)
        row = {"round": it + 1, "torsion_nm_per_deg": round(k),
               "mass_kg": round(frame_kg(g), 2),
               "over": {nm: [round(v[0], 2)] + list(v[1])
                        for nm, v in over.items()},
               "upsized": sorted(moved), "at_top_of_ladder": sorted(stuck)}
        steps.append(row)
        log(f"   round {it + 1}: {len(over)} over, torsion {k:.0f}, "
            f"{frame_kg(g):.2f} kg; up {len(moved)}: {sorted(moved)[:6]}"
            f"{' stuck ' + str(stuck) if stuck else ''}")
        if not moved:
            break
        for key in ("full", "rules"):
            resize(d, parts[key], ids[key], [by[n] for n in moved])
    return {"rounds": steps, "final": steps[-1]}


def _relieve(results, over, stuck, by, floor=0.7):
    moved = []
    for nm in stuck:
        key, case = over[nm][1][0], over[nm][1][1]
        res, kind = results[key]
        c = [c for c in res["cases"] if c["name"] == case][0]
        allow = rule_allowable(case) if kind == "rule" else \
            YIELD_4130 / DESIGN_FOS
        rows = sorted(c["members"], key=lambda r: -r["combined_stress_mpa"])
        for r in rows:
            if r["combined_stress_mpa"] / allow < floor:
                break
            for n2 in _pair_names(r["name"]):
                m = by.get(n2)
                if m is None or n2 in moved or n2 in stuck:
                    continue
                lad = LADDERS[m["role"]]
                cur = (m["od"], m["wall"])
                i = lad.index(cur) if cur in lad else -1
                if i + 1 < len(lad):
                    m["od"], m["wall"] = lad[i + 1]
                    m["size"] = F.size_name(*lad[i + 1])
                    moved.append(n2)
            if moved:
                break
    return moved


def _stiffen(results, g, by, n=2):
    """The torsion case's hardest-working members, by strain energy over
    each one's mass per metre: the next pair (or two) up the ladder."""
    from fs_rules import section_props
    res = results["torsion"][0]
    E = E_4130 * 1000.0
    Gm = E / (2.0 * 1.29)
    span = {m["name"]: m["modelled_mm"][1] - m["modelled_mm"][0]
            for m in res["frame"]["members"]}
    score = []
    for row in res["cases"][0]["members"]:
        m = by.get(row["name"])
        if m is None:
            continue
        lad = LADDERS[m["role"]]
        cur = (m["od"], m["wall"])
        i = lad.index(cur) if cur in lad else -1
        if i + 1 >= len(lad):
            continue
        a, i_ = section_props(m["od"], m["wall"])
        L = span.get(row["name"], 0.0)
        u = L * (row["axial_n"] ** 2 / (2 * E * a) +
                 row["moment_nmm"] ** 2 / (2 * E * i_) +
                 row["torque_nmm"] ** 2 / (2 * Gm * 2 * i_))
        a2, _ = section_props(*lad[i + 1])
        score.append((u / max(L * (a2 - a), 1e-9), row["name"]))
    score.sort(reverse=True)
    moved = []
    for _, nm in score:
        if len(moved) >= 2 * n:
            break
        for n2 in _pair_names(nm):
            m = by.get(n2)
            if m is None or n2 in moved:
                continue
            lad = LADDERS[m["role"]]
            i = lad.index((m["od"], m["wall"]))
            m["od"], m["wall"] = lad[i + 1]
            m["size"] = F.size_name(*lad[i + 1])
            moved.append(n2)
    return moved
