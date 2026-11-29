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
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
from _lib import connect, fresh_project  # noqa: E402
import fs_hardpoints as H  # noqa: E402
import fs_suspension as FS  # noqa: E402

ROOT = Path(HERE).resolve().parent.parent
OUT = ROOT / "scratch" / "fs_ev"
SAMPLES = 25
STEER_BUMP_MM = 20.0   # the steer studies at droop / static / bump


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


class Timer:
    def __init__(self):
        self.rows = []
        self.t0 = time.time()

    def step(self, what, t):
        dt = time.time() - t
        self.rows.append({"step": what, "s": round(dt, 2)})
        print(f"  [{dt:7.1f} s] {what}", flush=True)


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int)
    ap.add_argument("--axles", default="front,rear")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    tm = Timer()
    d = connect(args.port)
    t = time.time()
    fresh_project(d)
    tm.step("new project", t)
    B = FS.Builder(d)
    receipt = {"what": "FS EV suspension, phase 4", "axles": {},
               "hardpoints": "generators/fs_ev/fs_hardpoints.json",
               "timing": tm.rows}
    for axle in args.axles.split(","):
        ax = axle[0].upper()
        g = FS.corner_geometry(axle)
        t = time.time()
        FS.build_parts(B, axle, g)
        tm.step(f"{axle}: parts", t)
        t = time.time()
        name, occ, mates, rel = FS.build_assembly(d, axle, g)
        sol = d.call("solve_assembly")
        tm.step(f"{axle}: assembly + mates ({len(occ)} occurrences)", t)
        rec = {"assembly": name, "solve": {k: sol.get(k) for k in
                                           ("errored_mates", "dof", "loops_closed",
                                            "residual_mm", "redundant_mates")}}
        if sol.get("errored_mates"):
            print("errored mates:", sol["errored_mates"])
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
        t = time.time()
        cf = {"heave": cfg("heave", held, ["roll"]),
              "roll": cfg("roll", held, ["heave"])}
        th = {z: lca_deg_at(g, z) for z in
              (-H.DROOP_MM - 2, H.JOUNCE_MM + 2, -STEER_BUMP_MM, STEER_BUMP_MM,
               -27.0, 27.0)}
        if front:
            for k, z in (("steer_droop", -STEER_BUMP_MM), ("steer_static", 0.0),
                         ("steer_bump", STEER_BUMP_MM)):
                cf[k] = cfg(k, [{"mate": mates["lca_L"],
                                 "rotation_deg": th.get(z, 0.0)}], ["roll"])
        tm.step(f"{axle}: configurations", t)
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
        study("heave", mates["lca_L"], "rotation",
              th[-H.DROOP_MM - 2], th[H.JOUNCE_MM + 2], cf["heave"])
        study("roll", mates["lca_L"], "rotation", th[-27.0], th[27.0],
              cf["roll"])
        if front:
            lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
            for k in ("steer_droop", "steer_static", "steer_bump"):
                study(k, mates["rack"], "offset", -lock, lock, cf[k])
        runs = {}
        for sname, sid in studies.items():
            t = time.time()
            r = d.request("run_motion_study", {"study": sid,
                                               "include_poses": True},
                          timeout=1800)
            tm.step(f"{axle}: run {sname} ({len(r.get('samples', []))} "
                    f"samples, clean={r.get('clean')})", t)
            unsolved = [s["index"] for s in r["samples"]
                        if not s.get("solved", True)]
            runs[sname] = r
            rec.setdefault("studies", {})[sname] = {
                "id": sid, "unsolved": unsolved,
                "branch_jumps": r.get("branch_jumps"),
                "worst_residual_mm": max((s.get("residual_mm") or 0)
                                         for s in r["samples"])}
        with open(OUT / f"suspension_runs_{axle}.json", "w") as fh:
            json.dump(runs, fh)
        t = time.time()
        app, worst, curve = analyse_heave(g, runs["heave"], occ, ax)
        rapp, rpy = analyse_roll(g, runs["roll"], occ, ax)
        app.update(rapp)
        rec["heave_curve"] = curve
        rec["app_vs_python_worst"] = worst
        rec["roll_python"] = rpy
        if front:
            st = {k: analyse_steer(g, runs[k], occ, ax, z) for k, z in
                  (("steer_droop", -STEER_BUMP_MM), ("steer_static", 0.0),
                   ("steer_bump", STEER_BUMP_MM))}
            rec["steer"] = st
            app["ackermann_pct"] = st["steer_static"]["ackermann_pct"]
            app["inner_at_lock_deg"] = st["steer_static"]["inner_at_lock_deg"]
        # static geometry from the app's own frames
        st_m = H.static_metrics(axle, g)
        py = H.load()["ACHIEVED"][axle]
        rows = {}
        for k, (tv, tol) in H.TARGETS[axle].items():
            pyv = py["detail"].get(k, py["targets"].get(k, {}).get("achieved"))
            av = app.get(k, st_m.get(k))
            rows[k] = {"target": tv, "tol": tol, "python": pyv, "app": av,
                       "met": None if av is None else abs(av - tv) <= tol}
        for k in ("camber_bump_deg", "camber_droop_deg",
                  "roll_camber_deg_per_deg", "rc_roll1_height_mm",
                  "arb_twist_deg_per_deg_roll", "damper_stroke_used_mm"):
            rows[k] = {"python": py["detail"].get(k), "app": app.get(k)}
        rec["metrics"] = rows
        tm.step(f"{axle}: analysis", t)
        # variables + expression requirements: the app cannot require a
        # motion-derived value directly (friction-suspension.md)
        t = time.time()
        reqs = {}
        for k, row in rows.items():
            if row.get("app") is None or "target" not in row:
                continue
            vname = f"susp_{ax.lower()}_{k}"
            d.call("set_variable", name=vname, expression=f"{row['app']:.6g}",
                   scope="project",
                   comment=f"{axle} {k}: from the app's motion studies "
                           f"(stage_suspension.py), python {row['python']:.4g}")
            rid = d.call("add_requirement", name=f"{axle} {k}",
                         measure={"kind": "expression", "expression": vname},
                         bound={"kind": "within",
                                "min": row["target"] - row["tol"],
                                "max": row["target"] + row["tol"]},
                         source="fs_hardpoints.TARGETS")
            reqs[k] = rid.get("id")
        # T 2.5.1: travel >= 50, jounce >= 25 (the studies' own range)
        vname = f"susp_{ax.lower()}_jounce_mm"
        d.call("set_variable", name=vname,
               expression=f"{app['travel_range_mm'][1]:.4g}", scope="project")
        d.call("add_requirement", name=f"{axle} jounce (T 2.5.1)",
               measure={"kind": "expression", "expression": vname},
               bound={"kind": "at_least", "value": 25.0}, source="T 2.5.1")
        vname = f"susp_{ax.lower()}_travel_mm"
        d.call("set_variable", name=vname,
               expression=f"{app['travel_range_mm'][1] - app['travel_range_mm'][0]:.4g}",
               scope="project")
        d.call("add_requirement", name=f"{axle} travel (T 2.5.1)",
               measure={"kind": "expression", "expression": vname},
               bound={"kind": "at_least", "value": 50.0}, source="T 2.5.1")
        # wheel/tire envelope clears the suspension members over the
        # studies (T 2.8.2: the rack stops keep tire and rim off every part)
        doc = occ["_assembly"]
        clr = []
        for sname in (["steer_droop", "steer_static", "steer_bump"] if front
                      else ["heave"]):
            for s in FS.SIDES:
                for other in ("uca", "lca", "tierod", "pushrod"):
                    rr = d.call("add_requirement",
                                name=f"{axle} wheel {s} clears {other} ({sname})",
                                measure={"kind": "clearance", "document": doc,
                                         "a": occ[f"wheel_{ax}{s}"],
                                         "b": occ[f"{other}_{ax}{s}"],
                                         "mode": "exact",
                                         "motion_study": studies[sname]},
                                bound={"kind": "at_least", "value": 3.0},
                                source="T 2.8.2")
                    clr.append(rr.get("id"))
        # members that pass close to each other: the tie rod over the LCA's
        # rear leg, the pushrod through the UCA's legs
        for sname in (["steer_droop", "steer_bump"] if front else ["heave"]):
            for s in FS.SIDES:
                for a_, b_ in (("tierod", "lca"), ("pushrod", "uca")):
                    rr = d.call("add_requirement",
                                name=f"{axle} {a_} {s} clears {b_} ({sname})",
                                measure={"kind": "clearance", "document": doc,
                                         "a": occ[f"{a_}_{ax}{s}"],
                                         "b": occ[f"{b_}_{ax}{s}"],
                                         "mode": "exact",
                                         "motion_study": studies[sname]},
                                bound={"kind": "at_least", "value": 3.0},
                                source="packaging")
                    clr.append(rr.get("id"))
        rec["clearance_requirements"] = clr
        tm.step(f"{axle}: variables + requirements", t)
        rec["app"] = app
        receipt["axles"][axle] = rec
    t = time.time()
    chk = d.request("check_requirements", {}, timeout=3600)
    tm.step("check requirements", t)
    receipt["requirements"] = [
        {"name": r.get("name"), "state": r.get("state"), "value": r.get("value")}
        for r in chk.get("requirements", [])]
    receipt["requirements_summary"] = chk.get("summary")
    t = time.time()
    d.call("save_project", path=str(OUT / "suspension.lob"))
    tm.step("save", t)
    receipt["total_s"] = round(time.time() - tm.t0, 1)
    with open(OUT / "suspension.json", "w") as fh:
        json.dump(receipt, fh, indent=1, default=float)
    print("receipt:", OUT / "suspension.json")


if __name__ == "__main__":
    main()
