# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame's analysis: the app's beam study (docs/simulation/README.md
#beam-studies) of the frame's tubes, every number the app's.

The frame stage's two:

- **Torsion** (the part's own 4130, yield 435 MPa): a 1000 N.m couple
  through the front pickups, vertical, the rear pickups pinned.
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

The car's design cases (braking 1.5 g, cornering 1.6 g, bump 3 g,
traction 1 g: `car_spec`) are the car's stage's (stage_car_loads.py), which
loads them through the suspension's own mates (fs_frame_loads).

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


# The sprung masses that balance a design case (inertia relief): the
# driver, the accumulator and the rest of the sprung car spread over the
# frame's tubes as a body force (gravity's line load, scaled). What moves
# with the suspension carries its own weight and inertia in the reaction
# case that loads the frame (fs_frame_loads), so the sprung car balances the
# case at its own g; the small rest is held by three supports (3-2-1) at the
# lower wishbones' front pivots.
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
    tabs' tops): each bolt's force where its tab stands on its tube, with
    the moment of the bolt's offset from there, so the tube bends between
    its node and the tab. Returns [(point, force, moment)]."""
    import fs_accumulator as A
    cog = tsac_cog()
    ms, _, _ = A.mounts(g)
    bolts = [np.asarray(m["bolt_car_mm"], float) for m in ms]
    feet = []
    for m, bp in zip(ms, bolts):
        a, b = (np.asarray(q, float) for q in g.find(m["member"])["points"])
        t = float(np.clip((bp - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1))
        feet.append(a + t * (b - a))
    f = TSAC_KG * np.asarray(accel_ms2, float)
    shares = bolt_group(bolts, f, cog)
    return [(tuple(q), tuple(fs), tuple(np.cross(bp - q, fs)))
            for q, bp, fs in zip(feet, bolts,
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


def rest_masses(g, sprung, sprung_cog):
    """The sprung car's mass that is neither the frame's tubes, the driver
    nor the accumulator (controls, wings, bodywork, the not-modelled
    allowance) as point masses at frame nodes (REST_NODES, both sides),
    weighted so the whole sprung car's (`sprung` kg) centre of mass is
    `sprung_cog`: the
    centre the tire forces' load transfer assumes, so a design case is in
    balance and its three supports carry next to nothing. Returns
    [(point, kg)]."""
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


def tsac_cog():
    box = S.ACCUMULATOR_BOX
    return np.array([(box["x"][0] + box["x"][1]) / 2.0, 0.0,
                     box["z"][0] + TSAC_COG_OVER_FLOOR])


def study_specs(g):
    """The frame stage's studies as data: the torsion on the whole frame
    (its own 4130), and the rule cases on the structural members (T 3.2.4's welded values). Each: {key, name, on: "full" |
    "rules", supports [(point, None for pinned | the held axes)], gravity?,
    couple? (the twisted points), cases [{name, allowable_mpa, loads
    [(point, force, moment)]}], buckling (the factor on Euler's load),
    material?}. add_studies writes them into the app and sizing_key
    digests them: one source for both."""
    design = YIELD_4130 / DESIGN_FOS
    out = [{"key": "torsion", "name": "Torsion (beam, 4130)", "on": "full",
            "supports": [(q, None) for q in pickups_both(g, "rear")],
            "couple": pickups_both(g, "front"),
            "cases": [{"name": "torsion 1000 N.m", "allowable_mpa": design,
                       "loads": []}],
            "buckling": BUCKLING_MIN["design"]}]
    out.append({
        "key": "rules", "name": "Rule cases (beam, T 3.2.4 welded, "
        "T 3.2.5 structural members)", "on": "rules", "material": WELDED,
        "supports": [(_v(q), None) for q in _hold_points(g)],
        "cases": [{"name": n, "allowable_mpa": rule_allowable(n),
                   "loads": loads} for n, _, loads in rule_cases(g)],
        "buckling": BUCKLING_MIN["rule"]})
    return out


def car_spec(g, name, a, sprung, cog):
    """A design case of the whole car but for what its suspension brings
    (the reaction cases' mates: fs_frame_loads): the sprung car under its
    effective gravity `a` (m/s^2), `sprung` kg at `cog` with the frame's
    tubes, the driver, the accumulator and the rest of it."""
    a = np.asarray(a, float)
    rest = [(p, tuple(k * a), None) for p, k in rest_masses(g, sprung, cog)]
    return {"key": "car " + name, "name": f"Car {name} (beam, 4130)",
            "on": "full", "supports": three_two_one(g), "gravity": _v(a),
            "cases": [{"name": name, "allowable_mpa": YIELD_4130 / DESIGN_FOS,
                       "loads": driver_loads(g, a) + tsac_tab_loads(g, a)
                       + rest}],
            # (its case is named: the reaction cases of that name join it)
            "joined": True, "buckling": BUCKLING_MIN["design"]}


def add_studies(d, g, part, rule_part, specs=None):
    """study_specs (or `specs`) in the app: the design studies on `part`,
    the rule study on `rule_part`, each case stating what its members are held to (the
    rows' stress_ratio and buckling_ratio, the requirements and
    size_members read it). Returns ({key: study id, "rotation": the torsion
    probe, "rule_ids": {case: rule}}, {key: [case names]})."""
    out, cases = {}, {}
    for spec in study_specs(g) if specs is None else specs:
        key = spec["key"]
        d.call("set_active_part", part=part if spec["on"] == "full"
               else rule_part)
        kw = {"material": spec["material"]} if "material" in spec else {}
        sid = d.call("add_study", name=spec["name"], model="beam",
                     **kw)["id"]
        limits = {"buckling_safety_factor": spec["buckling"]}
        if spec.get("gravity") is not None:
            limits["gravity"] = spec["gravity"]
        named = len(spec["cases"]) > 1 or spec.get("joined", False)
        if named:
            limits["load_cases"] = [
                {"name": c["name"], "allowable_mpa": c["allowable_mpa"]}
                for c in spec["cases"]]
        else:
            limits["allowable_mpa"] = spec["cases"][0]["allowable_mpa"]
        d.call("set_study", id=sid, **limits)
        for q, hold in spec["supports"]:
            if hold is None:
                d.call("add_load", study=sid, type="pinned", point_mm=_v(q),
                       link=True)
            else:
                d.call("add_load", study=sid, type="held", point_mm=_v(q),
                       link=True, hold=hold)
        if spec.get("couple"):
            axis = {"axis_origin_mm": [0.0, 0.0, 0.0],
                    "axis_dir": [1.0, 0.0, 0.0]}
            d.call("add_load", study=sid, type="couple",
                   points_mm=spec["couple"], link=True,
                   torque_nmm=TORQUE_NM * 1000.0, direction=[0.0, 0.0, 1.0],
                   **axis)
            out["rotation"] = {"points_mm": spec["couple"], **axis}
        for c in spec["cases"]:
            _add_loads(d, sid, c["loads"],
                       case=c["name"] if named else None)
        out[key] = sid
        cases[key] = [c["name"] for c in spec["cases"]]
    out["rule_ids"] = {n: rid for n, rid, _ in rule_cases(g)}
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


def member_rows(res):
    """Per member, its worst use over the result's cases of what each case
    allows (add_studies states it: `allowable_mpa` and
    `buckling_safety_factor`), the app's own ratios: {name: {util, case,
    stress_mpa, buckling, buck_case, axial_n}}. `buckling` is the demand
    over Euler's load with the case's factor in it (at or under 1 holds),
    None for a bent member, which no Euler load describes: the hoops."""
    out = {}
    for c in res["cases"]:
        for row in c["members"]:
            r = out.setdefault(row["name"], {
                "util": 0.0, "case": None, "buckling": None,
                "buck_case": None, "axial_n": 0.0})
            if row["stress_ratio"] > r["util"]:
                r.update(util=row["stress_ratio"], case=c["name"],
                         stress_mpa=row["combined_stress_mpa"])
            r["axial_n"] = max(r["axial_n"], row["axial_n"])
            b = row.get("buckling_ratio")
            if b is not None and (r["buckling"] is None or
                                  b > r["buckling"]):
                r.update(buckling=b, buck_case=c["name"])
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
# a member's own ladder, in its role's place: the main hoop's base lands on
# the hoop's 30 mm feet, so it may be 30 mm itself (30 x 2 bends 1.2 times
# what 25.4 x 2.6 does at less mass); a floor cross on the 25.4 mm rails may
# not
LADDERS_OF = {
    "MH base": [(25.4, 1.2), (25.4, 1.65), (30.0, 2.0)],
}
# sized by the spec and not by a ladder: the app's stock table has neither
# (the post under the hoop's top is turned from bar, the accumulator's rear
# floor cross is 1 x 0.120 in)
SPEC_ROLES = ("mh_post", "mount_cross")
TORSION_TARGET = S.TARGET["torsional_stiffness_nm_per_deg"]




def need_ratios(results):
    """Per member its worst ratio over every study, stress or buckling:
    {name: (ratio, (study, case, "stress" | "buckling"))}."""
    out = {}
    for key, res in results.items():
        for nm, r in member_rows(res).items():
            for v, case, why in ((r["util"], r["case"], "stress"),
                                 (r["buckling"], r["buck_case"],
                                  "buckling")):
                if v is not None and v > out.get(nm, (0.0,))[0]:
                    out[nm] = (v, (key, case, why))
    return out


def torsion_of(res):
    c = res["cases"][0]
    return c["rotation"]["torsional_stiffness_nm_per_deg"]


def pairs(members):
    """Each member's name with its mirror image's: one size for both."""
    names = [m["name"] for m in members]
    out = []
    for n in names:
        if n.endswith(" L") and n[:-2] + " R" in names:
            out.append([n, n[:-2] + " R"])
        elif not (n.endswith(" R") and n[:-2] + " L" in names):
            out.append([n])
    return out


def size_request(g, sids, sims):
    """`size_members`' request on the frame's studies: every member may
    climb its role's ladder, a left and right pair together, and the
    torsion is a stiffness to reach (a requirement on the torsion study,
    `sids["torsion_requirement"]`)."""
    by_role = {}
    for m in g.members:
        if m["name"] not in LADDERS_OF and m["role"] not in SPEC_ROLES:
            by_role.setdefault(m["role"], []).append(m["name"])
    ladders = [(names, LADDERS[role]) for role, names in
               sorted(by_role.items())] + \
        [([nm], sizes) for nm, sizes in LADDERS_OF.items()]
    return {
        "studies": [{"simulation": sims["rules" if key == "rules" else
                                        "full"], "study": sid}
                    for key, sid in sids.items()
                    if key == "rules" or key == "torsion" or
                    key.startswith("car ")],
        "ladders": [{"members": names,
                     "sizes": [F.size_name(*z) for z in sizes]}
                    for names, sizes in ladders],
        "groups": [p for p in pairs(g.members) if len(p) > 1],
        "stiffness": [sids["torsion_requirement"]]}


# ---------------------------------------------------------------------------
# whose frame a set of sizes is
def sizing_key(g):
    """A digest of everything the sizes were found on: the members (their
    centrelines, bends, roles and sizes), every study's supports and loads,
    what each case allows, the ladders. fs_frame_sizes.json carries its
    frame's, and the frame stage holds it to the frame it builds: a pickup,
    a post, a mass or a load case that moved since makes the file another
    frame's, with or without studies run."""
    import hashlib
    import json

    def r(v, n):
        return [round(float(c), n) + 0.0 for c in v]
    loads = {}
    for spec in study_specs(g):
        loads[spec["key"]] = {
            "gravity": None if spec.get("gravity") is None
            else r(spec["gravity"], 2),
            "supports": [[r(p, 1), hold] for p, hold in spec["supports"]],
            "cases": [[c["name"], c["allowable_mpa"], [
                [r(p, 1), r(f, 0), None if m is None else
                 [round(x / 1000.0) + 0.0 for x in m]]
                for p, f, m in _merge(c["loads"])]] for c in spec["cases"]],
            "couple": None if spec.get("couple") is None else
            [r(p, 1) for p in spec["couple"]],
            "buckling": spec["buckling"], "material": spec.get("material")}
    body = {"members": [[m["name"], m["role"], m["od"], m["wall"],
                         m["former"], [r(p, 1) for p in m["points"]]]
                        for m in g.members],
            "loads": loads, "torsion": TORSION_TARGET,
            "ladders": {k: [list(z) for z in v] for k, v in (LADDERS | LADDERS_OF).items()}}
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()) \
        .hexdigest()[:16]
