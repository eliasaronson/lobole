#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 4: build the suspension in the app, run its motion studies, read
the kinematics back and hold them against the python search.

    tools/nix-run 'python3 generators/fs_ev/stage_suspension.py --port P'

Writes scratch/fs_ev/suspension.lob and scratch/fs_ev/suspension.json (the
receipt: every study, its timing, app vs python per metric, the
requirements' states). See fs_suspension.py for what is built.
"""
import argparse
import json
import math
import os
import sys
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = Path(HERE).resolve().parent.parent
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, str(ROOT / "python"))
from _lib import connect, fresh_project  # noqa: E402
import fs_hardpoints as H  # noqa: E402
import fs_folders as FF  # noqa: E402
import fs_spec as S  # noqa: E402
import fs_suspension as FS  # noqa: E402
import fs_skeleton as SK  # noqa: E402
from lobole import stages  # noqa: E402

SAMPLES = 25
STEER_BUMP_MM = 20.0   # the steer studies at droop / static / bump
# the rack from stop to stop at the travel's ends and at ride height
# (T 2.8.3, T 2.6.4: "at any steering angle and any ride height")
LOCK_STUDIES = {"lock_rebound": "rebound", "lock_static": "static",
                "lock_bump": "bump"}


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def poses_of(sample):
    return {p["occurrence"]: (quat_R(p["orientation"]),
                              np.array(p["position"], float))
            for p in sample["poses"]}


def lca_deg_at(g, travel):
    x = H.solve_pose(g, travel)
    _, f = H.pose_points(g, x)
    return math.degrees(H.lca_angle(g, f(g["LBJ"])))


DAMPER_CLOSED = H.DAMPER_CLOSED_MM   # 155.86: on its packer (the TTX25's
#                                     own bump is 143)
DAMPER_END_IN = 0.2    # the travel study stops this far (wheel mm) inside
#                        each end of the damper's stroke


def damper_ends(g):
    """The wheel's travel (mm from ride height with the driver) at which
    the damper is fully extended and fully closed (fs_hardpoints' TTX25:
    200 mm eye to eye, 57 stroke), by bisection on the python linkage. The
    app's `travel` study is driven between them, and its damper-length
    readings say whether these ARE the damper's ends (T 2.5.1's usable
    travel is what the damper allows)."""
    def z_at(target, lo, hi):
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            # the damper shortens as the wheel rises
            if H.rocker_state(g, mid)["damper_L"] > target:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)
    return z_at(H.DAMPER_EXT, -80.0, 0.0), z_at(DAMPER_CLOSED, 0.0, 80.0)


def wheel_from_pose(g, R, t, side):
    """Wheel centre, spin axis and contact point of a side's upright, in
    the LEFT corner's convention (the right mirrored back)."""
    wc0 = FS.mir(g["WC"], side)
    a0 = FS.mir(g["axis"], side)
    p0 = FS.mir(g["P"], side)
    wc, a, p = R @ wc0 + t, R @ a0, R @ p0 + t
    if side == "R":
        wc, a, p = FS.mir(wc, "R"), FS.mir(a, "R"), FS.mir(p, "R")
    camber = math.degrees(math.atan2(-a[2], a[1]))
    toe = math.degrees(math.atan2(-a[0], a[1]))
    return {"WC": wc, "a": a, "P": p, "camber": camber, "toe": toe,
            "travel": wc[2] - g["WC"][2]}


def analyse_heave(g, run, occ, ax):
    """Per-sample camber, toe, damper length, RC, contact-patch path, and the
    python numbers at the same travel."""
    up, rk = occ[f"upright_{ax}L"], occ[f"rocker_{ax}L"]
    rows = []
    x0 = None
    for s in run["samples"]:
        if not s.get("solved", True):
            continue
        P = poses_of(s)
        w = wheel_from_pose(g, *P[up], "L")
        wr = wheel_from_pose(g, *P[occ[f"upright_{ax}R"]], "R")
        Rr, tr = P[rk]
        dl = np.linalg.norm(Rr @ g["RKD"] + tr - g["DMF"])
        x0 = H.solve_pose(g, w["travel"], 0, x0)
        py = H.wheel_state(g, x0)
        rows.append({"travel": w["travel"], "travel_R": wr["travel"],
                     "camber": w["camber"], "toe": w["toe"],
                     "camber_R": wr["camber"], "toe_R": wr["toe"],
                     "P": w["P"], "damper_L": dl,
                     "py_camber": py["camber"], "py_toe": py["toe"],
                     "py_damper_L": H.rocker_state(g, w["travel"])["damper_L"]})
    rows.sort(key=lambda r: r["travel"])
    z = np.array([r["travel"] for r in rows])
    cam = np.array([r["camber"] for r in rows])
    toe = np.array([r["toe"] for r in rows])
    dl = np.array([r["damper_L"] for r in rows])
    Px = np.array([r["P"] for r in rows])
    # derivatives by central differences over the samples
    dcam = np.gradient(cam, z)
    dmr = -np.gradient(dl, z)
    dP = np.array([np.gradient(Px[:, k], z) for k in range(3)]).T
    i0 = int(np.argmin(np.abs(z)))
    rc = []
    for i in range(len(z)):
        p1, d1 = H.rc_line(Px[i], dP[i])
        sline = -p1[0] / d1[0]
        rc.append(p1[1] + sline * d1[1] - z[i])
    v = dP[i0]
    front = g["P"][0] < 100
    tan_sv = (-v[0] / v[2]) if front else (v[0] / v[2])
    frac = H.BRAKE_BIAS_F if front else H.DRIVE_FRAC_R
    toe0 = toe[i0]
    jb = (z >= -H.DROOP_MM - 0.5) & (z <= H.JOUNCE_MM + 0.5)
    app = {
        "camber_static_deg": float(cam[i0]),
        "camber_gain_deg_per_mm": float(dcam[i0]),
        "camber_bump_deg": float(np.interp(H.JOUNCE_MM, z, cam)),
        "camber_droop_deg": float(np.interp(-H.DROOP_MM, z, cam)),
        "rc_height_mm": float(rc[i0]),
        "rc_heave_mm_per_mm": float(np.gradient(np.array(rc), z)[i0]),
        "anti_pct": float(tan_sv * H.S.WHEELBASE_MM / H.COG_H * frac * 100),
        "bump_steer_deg": float(np.max(np.abs(toe[jb] - toe0))),
        "motion_ratio": float(dmr[i0]),
        "damper_stroke_used_mm": float(np.interp(-H.DROOP_MM, z, dl)
                                       - np.interp(H.JOUNCE_MM, z, dl)),
        "travel_range_mm": [float(z[0]), float(z[-1])],
        "symmetry_mm": float(max(abs(r["travel"] - r["travel_R"])
                                 for r in rows)),
    }
    worst = {
        "camber_deg": float(max(abs(r["camber"] - r["py_camber"]) for r in rows)),
        "toe_deg": float(max(abs(r["toe"] - r["py_toe"]) for r in rows)),
        "damper_mm": float(max(abs(r["damper_L"] - r["py_damper_L"])
                               for r in rows)),
    }
    curve = [{"travel": round(r["travel"], 3), "camber": round(r["camber"], 4),
              "toe": round(r["toe"] - toe0, 4),
              "damper_L": round(r["damper_L"], 3)} for r in rows]
    return app, worst, curve


def analyse_roll(g, run, occ, ax):
    """Roll angle from the two wheels' travel; ground camber of the bumped
    wheel; roll centre (y, z) from the two contact-patch lines."""
    upL, upR = occ[f"upright_{ax}L"], occ[f"upright_{ax}R"]
    aL, aR = occ[f"arb_{ax}L"], occ[f"arb_{ax}R"]
    half = g["P"][1]
    rows = []
    for s in run["samples"]:
        if not s.get("solved", True):
            continue
        P = poses_of(s)
        wl = wheel_from_pose(g, *P[upL], "L")
        wr = wheel_from_pose(g, *P[upR], "R")
        phi = math.degrees(math.atan2(wl["travel"] - wr["travel"], 2 * half))
        RL, RR = P[aL][0], P[aR][0]
        twist = math.degrees(math.atan2(RL[0, 2], RL[0, 0])
                             - math.atan2(RR[0, 2], RR[0, 0]))
        rows.append({"phi": phi, "wl": wl, "wr": wr, "twist": twist})
    rows.sort(key=lambda r: r["phi"])
    phi = np.array([r["phi"] for r in rows])
    gc = np.array([r["wl"]["camber"] + r["phi"] for r in rows])
    tw = np.array([r["twist"] for r in rows])
    PL = np.array([r["wl"]["P"] for r in rows])
    PR = np.array([FS.mir(r["wr"]["P"], "R") for r in rows])
    i0 = int(np.argmin(np.abs(phi)))
    i1 = int(np.argmin(np.abs(phi - 1.0)))
    # contact-patch velocities per degree of roll, both sides (real frame)
    dPL = np.array([np.gradient(PL[:, k], phi) for k in range(3)]).T
    dPR = np.array([np.gradient(PR[:, k], phi) for k in range(3)]).T

    def rc_at(i):
        p1, d1 = H.rc_line(PL[i], dPL[i])
        p2, d2 = H.rc_line(PR[i], dPR[i])
        return H.intersect(p1, d1, p2, d2)
    rc1 = rc_at(i1)
    app = {
        "roll_camber_deg_per_deg": float(np.gradient(gc, phi)[i0]),
        "rc_lat_mm_per_deg": float(rc1[0] / phi[i1]),
        "rc_roll1_height_mm": float(rc1[1]),
        "arb_twist_deg_per_deg_roll": float(np.gradient(tw, phi)[i0]),
        "roll_range_deg": [float(phi[0]), float(phi[-1])],
    }
    py = {"rc_roll1_height_mm": float(H.roll_centre(g, phi[i1])[1]),
          "rc_lat_mm_per_deg": float(H.roll_centre(g, phi[i1])[0] / phi[i1])}
    return app, py


def analyse_steer(g, run, occ, ax, travel):
    upL, upR = occ[f"upright_{ax}L"], occ[f"upright_{ax}R"]
    rows = []
    x0 = None
    for s in run["samples"]:
        if not s.get("solved", True):
            continue
        P = poses_of(s)
        wl = wheel_from_pose(g, *P[upL], "L")
        wr = wheel_from_pose(g, *P[upR], "R")
        rack = s["value"]
        tl, x0 = H.steer_angle(g, rack, wl["travel"], x0)
        tr, _ = H.steer_angle(g, -rack, wr["travel"])
        rows.append({"rack": rack, "toe_L": wl["toe"], "toe_R": wr["toe"],
                     "py_L": tl, "py_R": tr, "travel": wl["travel"],
                     "camber_L": wl["camber"]})
    rows.sort(key=lambda r: r["rack"])
    worst = float(max(max(abs(r["toe_L"] - r["py_L"]),
                          abs(r["toe_R"] - r["py_R"])) for r in rows))
    # Ackermann at a 20-degree inner wheel: the left wheel is the inner of
    # a left turn, where its toe is negative
    racks = np.array([r["rack"] for r in rows])
    inner = np.array([-r["toe_L"] for r in rows])
    outer = np.array([r["toe_R"] for r in rows])
    order = np.argsort(inner)
    s20 = float(np.interp(20.0, inner[order], racks[order]))
    di = 20.0
    do = float(np.interp(s20, racks, outer))
    T = 2 * g["P"][1]
    do_ideal = math.degrees(math.atan(1 / (1 / math.tan(math.radians(di))
                                           + T / H.S.WHEELBASE_MM)))
    return {"ackermann_pct": (di - do) / (di - do_ideal) * 100,
            "inner_at_lock_deg": float(max(inner)),
            "outer_at_lock_deg": float(np.interp(racks[np.argmax(inner)],
                                                 racks, outer)),
            "travel_mm": travel,
            "camber_range_deg": [float(min(r["camber_L"] for r in rows)),
                                 float(max(r["camber_L"] for r in rows))],
            "app_vs_python_toe_deg": worst,
            "curve": [{"rack": round(r["rack"], 3),
                       "toe_L": round(r["toe_L"], 4),
                       "toe_R": round(r["toe_R"], 4)} for r in rows]}



def mv_requirements(d, axle, occ, fids, studies, g):
    """The motion_value requirements of one axle, on its left corner."""
    ax = axle[0].upper()
    up = occ[f"upright_{ax}L"]
    spin = {"occurrence": up, "anchor": {"frame": fids["spin_L"]}}
    wc_z = {"quantity": "position", "a": spin, "along": [0, 0, 1]}
    z0 = float(g["WC"][2])
    T = H.TARGETS[axle]
    heave = studies["heave"]
    doc = occ["_assembly"]
    out = {}

    def req(key, reading, take, bound, at=None, against=wc_z,
            src="fs_hardpoints.TARGETS"):
        m = {"kind": "motion_value", "document": doc, "study": heave,
             "reading": reading, "take": take}
        if against is not None:
            m["against"] = against
        if at is not None:
            m["at"] = at
        r = d.call("add_requirement", name=f"{axle} {key}", measure=m,
                   bound=bound, source=src)
        out[f"mv {key}"] = r.get("id")
    # camber: the spin axis against +Y about -X (negative: top inboard)
    camber = {"quantity": "angle", "a": spin, "b": [0, 1.0, 0],
              "about": [-1.0, 0, 0]}
    toe = {"quantity": "angle", "a": spin, "b": [0, 1.0, 0],
           "about": [0, 0, 1.0]}
    cg, tol = T["camber_gain_deg_per_mm"]
    req("camber at ride height (deg)", camber, "at",
        {"kind": "within", "min": H.STATIC_CAMBER_DEG[axle] - 0.05,
         "max": H.STATIC_CAMBER_DEG[axle] + 0.05}, at=z0,
        src="fs_hardpoints.STATIC_CAMBER_DEG")
    req("camber gain (deg/mm)", camber, "slope",
        {"kind": "within", "min": cg - tol, "max": cg + tol}, at=z0)
    bs, btol = T["bump_steer_deg"]
    req("bump steer: toe max over the travel (deg)", toe, "max",
        {"kind": "at_most", "value": bs + btol}, against=None)
    req("bump steer: toe min over the travel (deg)", toe, "min",
        {"kind": "at_least", "value": bs - btol}, against=None)
    mr, mtol = T["motion_ratio"]
    dl = {"quantity": "distance",
          "a": {"occurrence": occ[f"damper_shaft_{ax}L"],
                "anchor": {"frame": fids["rkd_eye_L"]}},
          "b": {"occurrence": occ[f"damper_body_{ax}L"],
                "anchor": {"frame": fids["dmf_eye_L"]}}}
    # the damper's length falls as the wheel rises: the slope is -MR
    req("motion ratio (damper / wheel, as -slope)", dl, "slope",
        {"kind": "within", "min": -(mr + mtol), "max": -(mr - mtol)}, at=z0)
    return out


def travel_requirements(d, axle, occ, fids, studies, g):
    """T 2.5.1, read by the app off the `travel` study, which drives the
    wheel from the damper's full extension to its full bump: the damper's
    longest and shortest over the study (that the study IS the damper's
    stroke, within 1 mm and not past it), the wheel centre's rise over its
    ride height with the driver at full bump (the jounce) and its span (the
    usable travel). The rise is measured against a point the chassis holds
    at the wheel centre's static place, so the value is mm of travel."""
    ax = axle[0].upper()
    up = occ[f"upright_{ax}L"]
    spin = {"occurrence": up, "anchor": {"frame": fids["spin_L"]}}
    rise = {"quantity": "distance", "a": spin,
            "b": {"occurrence": occ[f"chassis_{axle}"],
                  "point_mm": [float(v) for v in g["WC"]]},
            "along": [0, 0, 1.0]}
    dl = {"quantity": "distance",
          "a": {"occurrence": occ[f"damper_shaft_{ax}L"],
                "anchor": {"frame": fids["rkd_eye_L"]}},
          "b": {"occurrence": occ[f"damper_body_{ax}L"],
                "anchor": {"frame": fids["dmf_eye_L"]}}}
    out = {}
    for key, reading, take, bound in (
            ("travel study: the damper's longest (mm, T 2.5.1)", dl, "max",
             {"kind": "within", "min": H.DAMPER_EXT - 1.0,
              "max": H.DAMPER_EXT}),
            ("travel study: the damper's shortest (mm, T 2.5.1)", dl, "min",
             {"kind": "within", "min": DAMPER_CLOSED,
              "max": DAMPER_CLOSED + 1.0}),
            ("jounce: wheel centre's rise at the damper's full bump "
             "(mm, T 2.5.1)", rise, "max", {"kind": "at_least",
                                            "value": 25.0}),
            ("usable travel: wheel centre's span over the damper's stroke "
             "(mm, T 2.5.1)", rise, "span", {"kind": "at_least",
                                             "value": 50.0})):
        r = d.call("add_requirement", name=f"{axle} {key}",
                   measure={"kind": "motion_value", "document":
                            occ["_assembly"], "study": studies["travel"],
                            "reading": reading, "take": take},
                   bound=bound, source="T 2.5.1", rule="T 2.5.1")
        out[f"{axle} {key}"] = r.get("id")
    return out


def t251_row(receipt):
    """The T 2.5.1 row from the travel requirements' states (both axles)."""
    import fs_rules as R
    reqs = {r["name"]: r for r in receipt.get("requirements", [])}
    val, ok, notes = {}, True, []
    for axle in receipt["axles"]:
        mine = {k: reqs.get(k) for k in
                receipt["axles"][axle].get("travel_requirements", {})}
        for k, r in mine.items():
            if r is None or r.get("state") != "pass":
                ok = False
                notes.append(f"{k}: {None if r is None else r.get('state')}")

        def get(s):
            return next((r.get("value") for k, r in mine.items()
                         if r and s in k), None)
        val[axle] = {"jounce_mm": get("jounce"),
                     "usable_travel_mm": get("usable travel"),
                     "damper_mm": [get("shortest"), get("longest")]}
    if not val:
        return None
    return R.report("T 2.5.1", ok, val, "; ".join(notes) or
                    "the app's motion values on each axle's `travel` study "
                    "(the wheel from the damper's full extension to its "
                    "full bump, ride height with the driver)",
                    by="stage_suspension")


LOAD_PATH = "load path"


def joint_reactions(d, axle, J, occ, mates, rel, hw):
    """What each joint of the left corner carries under the corner's load
    cases (fs_corner.load_cases: braking or traction, cornering, bump), the
    app's: a reaction case each on this assembly, the tyre's force at the
    contact patch on the upright (the corner's own inertia left on: the
    links' upper bound), under a configuration without the wishbones'
    kinematic revolutes, whose place their rod ends on the tabs take. The
    dampers and the rack hold. Per joint its largest force, the bolt in
    double shear and the clevis's ears in bearing (susp_hardware), and a
    `mate_reaction` requirement that it stays under both."""
    import fs_corner as C
    import susp_hardware as HW
    d.call("set_active_part", part=f"susp_{axle}")
    c = d.call("add_configuration", name=LOAD_PATH)["id"]
    d.call("set_configuration", id=c, suppressed_mates=[
        mates[f"{w}_{s}"] for w in ("lca", "uca") for s in FS.SIDES],
        suppressed_relations=list(rel.values()))
    ax = axle[0].upper()
    cp = [float(v) for v in H.OUTBOARD[axle]["left"]["contact_patch"]]
    hold = [{"mate": mates[f"damper_{s}"]} for s in FS.SIDES]
    if "rack" in mates:
        hold.append({"mate": mates["rack"]})
    names, forces = {}, {}
    for case, lc in C.load_cases(axle).items():
        r = d.request("add_reaction_case", {
            "name": case, "loads": [{
                "occurrence": occ[f"upright_{ax}L"], "point_mm": cp,
                "force_n": [float(v) for v in lc["F"]], "name": "tyre"}],
            "hold": hold, "configuration": c}, timeout=600)
        names[case] = r["case"]["id"]
        forces[case] = {m["mate"]: m for m in r["pose"]["mates"]}
    out, reqs = {}, []
    for k in HW.LOADED_JOINTS:
        j = J[(k, "L")]
        mate = mates["rocker_L"] if k == "rka" else \
            hw["joints"][f"{k} {ax}L"]["swivel"]
        got = {n: float(np.linalg.norm(f[mate]["force_n"]))
               for n, f in forces.items() if mate in f}
        case = max(got, key=got.get)
        row = forces[case][mate]
        dia = j["row"]["d_mm"]
        t = HW.ROCKER_PLATE_T if j["a"] == "rocker" else HW.TAB_T
        out[k] = {"force_n": round(got[case], 1), "case": case,
                  "vector_n": [round(float(v), 1) for v in row["force_n"]],
                  "indeterminate": bool(row.get("indeterminate")),
                  "bearing": j["part"], "bolt_d_mm": dia,
                  "bolt": HW.bolt_shear_check(got[case], dia),
                  "ears": HW.tab_bearing_check(got[case], dia, t)}
        q = d.call("add_requirement", name=f"{axle} {k}: what the joint "
                   "carries (N)", measure={
                       "kind": "mate_reaction", "document": occ["_assembly"],
                       "mate": mate, "cases": list(names.values()),
                       "quantity": "force"},
                   bound={"kind": "at_most",
                          "value": round(HW.joint_allowable(dia, t), 1)},
                   source="its 8.8 bolt in double shear and its clevis's "
                   "ears in bearing, each over 1.5 (susp_hardware)")
        reqs.append(q.get("id"))
    return out, reqs


def tab_bodies_on_tubes(d, axle, asm, J):
    """Each body of each frame tab (an ear, a bracket, a web-joined pair)
    against the frame's tubes in `chassis_<axle>`: its gap to the nearest.
    A tab part touching its tube by one ear while the other stood 9 mm
    beside it passed the per-part contact requirement; this is per body,
    and the stage refuses a body off its tube."""
    d.call("set_active_part", part=f"chassis_{axle}")
    tubes = [(b["created_by"], np.array(b["bbox_min"]),
              np.array(b["bbox_max"]))
             for b in d.call("get_state")["bodies"]]
    out = {}
    islands = []
    for j in J.values():
        pn = j.get("tab_part")
        if not pn:
            continue
        d.call("set_active_part", part=pn)
        bodies = d.call("get_state")["bodies"]
        d.call("set_active_part", part=asm)
        for b in bodies:
            lo, hi = np.array(b["bbox_min"]), np.array(b["bbox_max"])
            best = min((d.call("measure",
                               a={"feature_id": b["created_by"], "part": pn},
                               b={"feature_id": f,
                                  "part": f"chassis_{axle}"})["distance"]
                        for f, tlo, thi in tubes
                        if np.all(tlo <= hi + 30) and np.all(lo <= thi + 30)),
                       default=1e9)
            out[f"{pn}/{b['name']}"] = round(float(best), 3)
            # one solid: a cut that left an island of plate between two
            # tubes at a node (a loose fleck) is refused as well
            d.call("set_active_part", part=pn)
            r = d.call("split_for_printing", part=pn, body=b["name"],
                       dry_run=True, bed_mm=[2000.0, 2000.0, 2000.0])
            d.call("set_active_part", part=asm)
            n = sum(x.get("solids", 1) for x in r.get("pieces", []))
            if n != 1:
                islands.append(f"{pn}/{b['name']}: {n} solids")
    off = {k: v for k, v in out.items() if v > 0.05}
    if off or islands:
        raise SystemExit(f"{axle}: tab bodies off their tubes: {off}; "
                         f"in pieces: {islands}")
    return out


# a range written as a mate's limits, pulled in this far from where the
# parts first touch: inside the `travel` study's own inset from the
# damper's packer (DAMPER_END_IN, 0.2 mm of wheel, ~0.03 deg of wishbone),
# which ends where the packer meets the body (at 0.25 deg the limit
# stopped the study short of it)
RANGE_MARGIN_DEG = 0.02
RANGE_MARGIN_MM = 0.1


def driven_span(g, front):
    """The lower wishbone's rotation (deg) the motion studies drive or
    hold it at, (least, most): heave, roll, the travel study, and at the
    front the steer and lock configurations."""
    z_reb, z_bump = damper_ends(g)
    zs = [-H.DROOP_MM, H.JOUNCE_MM, -27.0, 27.0, z_reb + DAMPER_END_IN,
          z_bump - DAMPER_END_IN]
    if front:
        zs += [-STEER_BUMP_MM, STEER_BUMP_MM, 0.0]
    degs = [lca_deg_at(g, z) for z in zs]
    return min(degs), max(degs)


def mate_ranges(d, asm, mates, cf, front, need=None):
    """Each moving mate's range from where its parts first touch (the
    app's mate_range: docs/assemblies/README.md#finding-a-mates-range),
    the wishbones, rockers and (front) the rack, the corner under `heave`
    (both sides moving, the rack held) and the rack under the base
    configuration; then written as the mates' limits, each end pulled in by
    the margin. The rack keeps its stop (the lock + 1 mm, T 2.8.3) where
    that is inside the range found: a rack that touches before its stop is
    refused.

    `need` {mate: (least, most)}: what the studies drive the mate over. A
    range found inside it is refused as soon as that mate's range is found
    (the studies would stop on the limit), not after the other mates'
    ranges (~8-12 s each) and the studies."""
    d.call("set_active_part", part=asm)
    plan = [(f"{k}_{s}", "heave") for k in ("lca", "uca", "rocker")
            for s in FS.SIDES]
    if front:
        plan.append(("rack", None))
    found = {}
    for mn, c in plan:
        d.call("set_active_configuration", id=cf[c] if c else 0)
        r = d.request("mate_range", {"mate": mates[mn]}, timeout=1800)
        turns = r["dof"] == "rotation"
        u = "deg" if turns else "mm"
        row = {"dof": r["dof"], "seconds": round(r["seconds"], 1)}
        for end in ("min", "max"):
            e = r[end]
            row[end] = {"state": e["state"], f"limit_{u}": round(
                e.get(f"limit_{u}"), 3) if e.get(f"limit_{u}") is not None
                else None, "text": e.get("text")}
        row["excluded"] = [f"{x['a_name']} / {x['b_name']}"
                           for x in r.get("excluded", [])]
        found[mn] = row
        if need and mn in need and turns:
            lo_n, hi_n = need[mn]
            for end in ("min", "max"):
                v = row[end]["limit_deg"]
                inside = v is not None and (
                    v + RANGE_MARGIN_DEG > lo_n if end == "min"
                    else v - RANGE_MARGIN_DEG < hi_n)
                if inside:
                    raise SystemExit(
                        f"{asm} {mn}: its range ends at {v:.3f} deg "
                        f"({row[end]['text']}), inside the "
                        f"{lo_n:.3f}..{hi_n:.3f} deg the motion studies "
                        "drive it over: written as its limit, it would "
                        "stop them")
    d.call("set_active_configuration", id=0)
    lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
    for mn, row in found.items():
        turns = row["dof"] == "rotation"
        u = "deg" if turns else "mm"
        m = RANGE_MARGIN_DEG if turns else RANGE_MARGIN_MM
        lo, hi = (row[e][f"limit_{u}"] for e in ("min", "max"))
        if None in (lo, hi):
            row["written"] = None       # a free end: nothing to write
            continue
        lim = [lo + m, hi - m]
        if mn == "rack":
            stop = lock + 1.0
            if lim[0] > -stop or lim[1] < stop:
                raise SystemExit(
                    f"the rack meets the chassis at {lo:.2f} / {hi:.2f} mm "
                    f"({row['min']['text']}; {row['max']['text']}), "
                    f"inside its stop at +-{stop:.2f} mm")
            lim = [-stop, stop]
        d.call("set_mate", id=mates[mn], **{
            "rotation_range_deg" if turns else "offset_range_mm": lim})
        row["written"] = [round(v, 3) for v in lim]
    return found


def main():
    st = stages.current()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int)
    ap.add_argument("--axles", default="front,rear")
    args = ap.parse_args()
    out_dir = Path(st.out) if st is not None else Path(S.out_dir())
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    step = (st.step if st is not None else (lambda _name: nullcontext()))
    if st is None:
        d = connect(args.port)
        with step("new project"):
            fresh_project(d)
    else:
        d = st.app._remote
    B = FS.Builder(d)
    B.record = SK.Record()
    # the bought wheel and our centre: one part each, placed at all four
    # corners (corner_wheel)
    from lobole.sdk import App
    import corner_wheel as W
    with step("wheel and centre"):
        _, rim_how = W.build_rim(App(d))
        W.build_tire(App(d))
        W.build_centre(App(d))
    # the dampers: drawn at Öhlins' dimensions (fs_hardpoints.DAMPER_ENV,
    # the envelope the layout is cleared on). Öhlins' own model (its STEP
    # is open surface shells) comes in only with FS_EV_OHLINS_STEP=1, to
    # look at: the app refuses an open body's mass (it encloses no volume),
    # so a car carrying it cannot be weighed
    import vendor_step as VS
    with step("Öhlins model (cache)"):
        FS.OHLINS_BREP = VS.ohlins_breps(d) if os.environ.get(
            "FS_EV_OHLINS_STEP") == "1" else None
    receipt = {"what": "FS EV suspension, phase 4", "axles": {},
               "hardpoints": "generators/fs_ev/fs_hardpoints.json",
               "rim_from": rim_how,
               "damper_from": ("Öhlins' STEP (vendor_step.OHLINS: " +
                               VS.OHLINS["url"] + ")") if FS.OHLINS_BREP
               else "drawn at Öhlins' dimensions (fs_hardpoints."
               "DAMPER_ENV; FS_EV_OHLINS_STEP=1 imports their STEP, which "
               "the app cannot weigh: open shells)",
               "dampers": FS.DAMPER_PLACED}
    if st is not None and st.mode not in ("recompute", "check"):
        st.adopt()
    recompute_motion = (st is not None and st.mode in ("recompute", "check"))
    # the search's hardpoints as the project's variables and the Skeleton's
    # Frames, both axles first (a Frame added to the Skeleton later would
    # move the input of what the first axle reported); everything after
    # reads them back, so what is built beside the parts that stand on them
    # reads the same numbers
    geo = {}
    with step("skeleton"):
        for axle in args.axles.split(","):
            g = FS.corner_geometry(axle)
            SK.sync(d, axle, SK.rounded(SK.points_of(g)))
            B.skel[axle] = SK.read(d, axle)
            geo[axle] = SK.apply(g, B.skel[axle])
    for axle in args.axles.split(","):
        ax = axle[0].upper()
        g = geo[axle]
        J = FS.resolve_joints(d, axle, g)
        with step(f"{axle}: parts"):
            fids = FS.build_parts(B, axle, g, J)
        with step(f"{axle}: assembly, mates, bought joints"):
            name, occ, mates, rel, hw = FS.build_assembly(d, axle, g, J)
            sol = d.call("solve_assembly")
            n_occ = len(d.call("list_occurrences")["occurrences"])
        rec = {"assembly": name, "solve": {k: sol.get(k) for k in
                                           ("errored_mates", "dof", "loops_closed",
                                            "residual_mm", "redundant_mates")},
               "occurrences": n_occ,
               "joints": {k: {kk: vv for kk, vv in v.items()
                              if kk in ("designation", "a", "b", "bolt",
                                        "ball", "outer", "bearings",
                                        "static_tilt_deg", "alpha_deg")}
                          for k, v in hw["joints"].items()},
               "tabs": {j["tab_part"]: {"tube": j["tube"], "shape": j.get("tab_shape")}
                        for j in J.values() if j.get("tab_part")}}
        with step(f"{axle}: what each joint carries (reaction cases)"):
            rec["sizing"], rec["reaction_requirements"] = joint_reactions(
                d, axle, J, occ, mates, rel, hw)
        rec["joints_thread_past_nut_mm"] = {
            k: v["thread_past_nut_mm"] for k, v in hw["joints"].items()
            if "thread_past_nut_mm" in v}
        with step(f"{axle}: every tab body on a tube"):
            rec["tab_bodies_on_tubes"] = tab_bodies_on_tubes(d, axle, name, J)
        if sol.get("errored_mates") or sol.get("loops_closed") is False:
            # every study and range after it drives this assembly: one
            # that does not solve at rest solves no pose (said here, at
            # ~30 s, not as an empty analysis after the mate ranges)
            raise SystemExit(
                f"{axle}: the assembly does not solve at rest: "
                f"errored mates {sol.get('errored_mates')}, loops closed "
                f"{sol.get('loops_closed')}, residual "
                f"{sol.get('residual_mm')} mm")
        # configurations
        front = axle == "front"
        held = []
        if front:
            held.append({"mate": mates["rack"], "offset": 0.0})

        def cfg(cname, overrides, suppress):
            c = d.call("add_configuration", name=cname)["id"]
            d.call("set_configuration", id=c, mate_overrides=overrides,
                   suppressed_relations=[rel[k] for k in suppress])
            return c
        with step(f"{axle}: configurations"):
            cf = {"heave": cfg("heave", held, ["roll"]),
                  "roll": cfg("roll", held, ["heave"]),
                  # the four corners each on their own wishbone: neither
                  # coupling, nothing held. The assembly's active state
                  # (below), so a pose of the car (set_mate, a display
                  # pose of four travels) meets no relation; heave and roll
                  # are the studies' own configurations
                  "free": cfg("corners free", [], ["heave", "roll"])}
            th = {z: lca_deg_at(g, z) for z in
                  (-H.DROOP_MM - 2, H.JOUNCE_MM + 2, -STEER_BUMP_MM, STEER_BUMP_MM,
                   -27.0, 27.0)}
            if front:
                for k, z in (("steer_droop", -STEER_BUMP_MM), ("steer_static", 0.0),
                             ("steer_bump", STEER_BUMP_MM)):
                    cf[k] = cfg(k, [{"mate": mates["lca_L"],
                                     "rotation_deg": th.get(z, 0.0)}], ["roll"])
        with step(f"{axle}: mate ranges"):
            rec["mate_ranges"] = mate_ranges(
                d, name, mates, cf, front,
                need={"lca_L": driven_span(g, front)})
            # base (both couplings live) asks lca_R = -lca_L and = +lca_L
            # at once: only the rest pose satisfies it
            d.call("set_active_configuration", id=cf["free"])
            rec["active_configuration"] = "corners free"
        studies = {}

        def study(sname, driver, dof, lo, hi, c):
            r = d.call("add_motion_study", name=f"{axle} {sname}",
                       driver=driver, dof=dof, samples=SAMPLES,
                       check_clash=False, configuration=c,
                       **{"from": lo, "to": hi})
            if r.get("why_not"):
                raise SystemExit(f"{sname}: {r['why_not']}")
            studies[sname] = r["id"]
            return r["id"]
        # heave over exactly T 2.5.1's travel: the bump-steer and travel
        # requirements read the whole study
        th[-H.DROOP_MM] = lca_deg_at(g, -H.DROOP_MM)
        th[H.JOUNCE_MM] = lca_deg_at(g, H.JOUNCE_MM)
        study("heave", mates["lca_L"], "rotation",
              th[-H.DROOP_MM], th[H.JOUNCE_MM], cf["heave"])
        study("roll", mates["lca_L"], "rotation", th[-27.0], th[27.0],
              cf["roll"])
        # T 2.5.1's usable travel: the wheel from the damper's full
        # extension to its full bump (travel_requirements)
        z_reb, z_bump = damper_ends(g)
        ends = {"rebound": z_reb + DAMPER_END_IN, "bump": z_bump - DAMPER_END_IN}
        rec["travel_study"] = {"wheel_mm_at_damper_ends": {
            "extended": round(z_reb, 2), "closed": round(z_bump, 2)},
            "driven_mm": [round(ends["rebound"], 2), round(ends["bump"], 2)]}
        study("travel", mates["lca_L"], "rotation", lca_deg_at(g, ends["rebound"]),
              lca_deg_at(g, ends["bump"]), cf["heave"])
        if front:
            lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
            for k in ("steer_droop", "steer_static", "steer_bump"):
                study(k, mates["rack"], "offset", -lock, lock, cf[k])
            # T 2.8.3 / T 2.6.4: the rack from stop to stop (the slider's
            # range, 1 mm past the lock: fs_suspension) at full rebound,
            # static and full bump: the corner stage holds the wheel and the
            # corner off everything else over them (corner_motion)
            stop = lock + 1.0
            for k, z in LOCK_STUDIES.items():
                zz = ends[z] if z in ends else 0.0
                c_ = cfg(k, [{"mate": mates["lca_L"],
                              "rotation_deg": lca_deg_at(g, zz)}], ["roll"])
                study(k, mates["rack"], "offset", -stop, stop, c_)
            rec["lock_studies"] = {"rack_stop_mm": stop,
                                   "rack_lock_mm": lock,
                                   "wheel_mm": {k: round(ends.get(z, 0.0), 2)
                                                for k, z in LOCK_STUDIES.items()}}
        runs = {}
        d.call("set_active_part", part=name)
        for sname, sid in studies.items():
            with step(f"{axle}: run {sname}"):
                req_p = {"study": sid, "include_poses": True}
                if recompute_motion:
                    req_p["recompute"] = True
                r = d.request("run_motion_study", req_p, timeout=1800)
            if r.get("stopped_by"):
                # (a mate's limit, written by mate_ranges, inside the
                # stated travel: said here, not left to the analysis)
                raise SystemExit(f"{axle} {sname}: "
                                 f"{r['stopped_by'].get('text')}")
            unsolved = [s["index"] for s in r["samples"]
                        if not s.get("solved", True)]
            if r["samples"] and len(unsolved) == len(r["samples"]):
                raise SystemExit(f"{axle} {sname}: no pose of its "
                                 f"{len(unsolved)} solved")
            runs[sname] = r
            rec.setdefault("studies", {})[sname] = {
                "id": sid, "unsolved": unsolved,
                "branch_jumps": r.get("branch_jumps"),
                "worst_residual_mm": max((s.get("residual_mm") or 0)
                                         for s in r["samples"])}
        with open(out_dir / f"suspension_runs_{axle}.json", "w") as fh:
            json.dump(runs, fh)
        with step(f"{axle}: analysis"):
            app, worst, curve = analyse_heave(g, runs["heave"], occ, ax)
            rapp, rpy = analyse_roll(g, runs["roll"], occ, ax)
            app.update(rapp)
            rec["heave_curve"] = curve
            rec["app_vs_python_worst"] = worst
            rec["roll_python"] = rpy
            if front:
                st_an = {k: analyse_steer(g, runs[k], occ, ax, z) for k, z in
                         (("steer_droop", -STEER_BUMP_MM),
                          ("steer_static", 0.0),
                          ("steer_bump", STEER_BUMP_MM))}
                rec["steer"] = st_an
                app["ackermann_pct"] = st_an["steer_static"]["ackermann_pct"]
                app["inner_at_lock_deg"] = (
                    st_an["steer_static"]["inner_at_lock_deg"])
            # static geometry from the app's own frames
            st_m = H.static_metrics(axle, g)
            py = H.load()["ACHIEVED"][axle]
            rows = {}
            for k, (tv, tol) in H.TARGETS[axle].items():
                pyv = py["detail"].get(
                    k, py["targets"].get(k, {}).get("achieved"))
                av = app.get(k, st_m.get(k))
                rows[k] = {"target": tv, "tol": tol, "python": pyv, "app": av,
                           "met": None if av is None else
                           bool(abs(av - tv) <= tol)}
            for k in ("camber_bump_deg", "camber_droop_deg",
                      "roll_camber_deg_per_deg", "rc_roll1_height_mm",
                      "arb_twist_deg_per_deg_roll", "damper_stroke_used_mm"):
                rows[k] = {"python": py["detail"].get(k), "app": app.get(k)}
            rec["metrics"] = rows
        # what the app measures off its own studies: motion_value
        # requirements (camber and its gain, bump steer, the motion ratio,
        # T 2.5.1's travel), re-read from the study at every check, so a
        # pickup moved in the app moves them. A roll centre, the anti
        # numbers, Ackermann and the static geometry (KPI, scrub, caster,
        # trail) are points and angles the app cannot construct from the
        # links: those stay variables this stage writes from its own
        # analysis, held by expression requirements.
        with step(f"{axle}: variables + requirements"):
            reqs = mv_requirements(d, axle, occ, fids, studies, g)
            rec["travel_requirements"] = travel_requirements(
                d, axle, occ, fids, studies, g)
            MV = ("camber_gain_deg_per_mm", "bump_steer_deg", "motion_ratio")
            # (the numbers this stage reads off the studies and its own
            # geometry -- a roll centre, the anti, the static angles --
            # reported on the variable and the axle's hardpoints they were
            # computed from: a point moved in the app turns them stale,
            # where an expression on the variable would still read the old
            # number as true)
            import fs_rules as R
            nums = []
            for k, row in rows.items():
                if row.get("app") is None or "target" not in row or k in MV:
                    continue
                vname = f"susp_{ax.lower()}_{k}"
                d.call("set_variable", name=vname,
                       expression=f"{row['app']:.6g}", scope="project",
                       comment=f"{axle} {k}: from the app's motion studies "
                               f"(stage_suspension.py), python "
                               f"{row['python']:.4g}")
                nums.append({
                    "name": f"{axle} {k}", "value": float(row["app"]),
                    "within": (row["target"] - row["tol"],
                               row["target"] + row["tol"]),
                    "unit": ("1" if k.endswith("_mm_per_mm") else "mm/deg"
                             if k.endswith("_mm_per_deg") else "mm"
                             if k.endswith("_mm") else "deg"
                             if k.endswith("_deg") else "%"
                             if k.endswith("_pct") else "1"),
                    "source": "fs_hardpoints.TARGETS",
                    "inputs": {"variables": [vname] + SK.variables(axle)}})
            reqs.update({n.split(" ", 1)[1]: i for n, i in R.publish_numbers(
                R.as_app(d), nums, "suspension").items()})
            rec["motion_value_requirements"] = sorted(
                k for k in reqs if k.startswith("mv "))
            # every joint held together: a contact requirement per pair
            cids = []
            for nm, a_, b_ in hw["contacts"]:
                rr = d.call("add_requirement", name=f"contact {nm}",
                            measure={"kind": "contact", "document": occ[
                                "_assembly"], "a": a_, "b": b_,
                                "expect": "touching"},
                            bound={"kind": "pass"}, source="joint")
                cids.append(rr.get("id"))
            rec["contact_requirements"] = len(cids)
            with step(f"{axle}: clearance requirements"):
                doc = occ["_assembly"]
                clr = []
                for sname in (["steer_droop", "steer_static", "steer_bump"]
                              if front else ["heave"]):
                    for s in FS.SIDES:
                        for wp, other in ((wp, o) for wp in ("rim", "tire")
                                          for o in ("uca", "lca", "tierod",
                                                    "pushrod")):
                            rr = d.call("add_requirement",
                                        name=f"{axle} {wp} {s} clears {other} ({sname})",
                                        measure={"kind": "clearance",
                                                 "document": doc,
                                                 "a": occ[f"{wp}_{ax}{s}"],
                                                 "b": occ[f"{other}_{ax}{s}"],
                                                 "mode": "mesh",
                                                 "motion_study": studies[sname]},
                                        bound={"kind": "at_least",
                                               "value": 3.0},
                                        source="T 2.8.3")
                            clr.append(rr.get("id"))
                # members that pass close to each other: the tie rod over the LCA's
                # rear leg, the pushrod through the UCA's legs
                for sname in (["steer_droop", "steer_bump"] if front
                              else ["heave"]):
                    for s in FS.SIDES:
                        for a_, b_ in (("tierod", "lca"), ("pushrod", "uca")):
                            rr = d.call("add_requirement",
                                        name=f"{axle} {a_} {s} clears {b_} ({sname})",
                                        measure={"kind": "clearance",
                                                 "document": doc,
                                                 "a": occ[f"{a_}_{ax}{s}"],
                                                 "b": occ[f"{b_}_{ax}{s}"],
                                                 "mode": "exact",
                                                 "motion_study": studies[sname]},
                                        bound={"kind": "at_least",
                                               "value": 3.0},
                                        source="packaging")
                            clr.append(rr.get("id"))
                rec["clearance_requirements"] = clr
        rec["app"] = app
        receipt["axles"][axle] = rec
    with step("check requirements"):
        chk = d.request("check_requirements", {}, timeout=3600)
    receipt["requirements"] = [
        {"name": r.get("name"), "state": r.get("state"), "value": r.get("value")}
        for r in chk.get("requirements", [])]
    receipt["requirements_summary"] = chk.get("summary")
    # T 2.5.1 is the travel requirements' clause (their `rule`): the app
    # rolls them up; the row here is the receipt's summary of them
    row = t251_row(receipt)
    receipt["rules"] = [row] if row else []
    import fs_rules as R
    receipt["rule_requirements"] = R.record(R.as_app(d))
    receipt["tab_folders"] = FF.file_tabs(d)
    # what stands on the skeleton, and what was computed beside it
    # (fs_skeleton --stale reads scratch/fs_ev/skeleton.json)
    receipt["skeleton"] = B.record.save("suspension")
    receipt["total_s"] = round(time.time() - t0, 1)
    if st is not None:
        st.data.update(S.plain_json(receipt))
    else:
        with step("save"):
            d.call("save_project", path=str(out_dir / "suspension.lob"))
        with open(out_dir / "suspension.json", "w") as fh:
            json.dump(receipt, fh, indent=1, default=float)
        print("receipt:", out_dir / "suspension.json")


if __name__ == "__main__":
    main()
