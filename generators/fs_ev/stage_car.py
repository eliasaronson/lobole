# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 9 of the Formula Student EV: the whole car (fs_car.py builds it).

    tools/nix-run 'python3 generators/fs_ev/stage_car.py --port <port>'

Builds the car in one project (scratch/fs_ev/car.lob) from every stage's
build functions, then asks the app for what a whole car is judged on: mass
with and without the driver, the centre of mass and the weight splits at
static ride height, the inertia (combined here from the app's per-part rows
with the parallel axis theorem), the tilt criterion, the ground clearance,
a clash sweep, the BOM, renders and a film. Writes scratch/fs_ev/car.json.

The built project is cached on everything it is built from (every source in
generators/fs_ev and the stage projects it opens): an unchanged car is
opened, not rebuilt (`--rebuild` forces it). Renders and the film are cached
on the same key (`--rerender`).
"""
import argparse
import csv
import glob
import hashlib
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S              # noqa: E402
import fs_folders as FF  # noqa: E402
import fs_car as K               # noqa: E402
import fs_car_mass as KM          # noqa: E402
import fs_fit as FIT              # noqa: E402
import fs_rules as R            # noqa: E402
from lobole.client import Client  # noqa: E402

OUT = K.OUT
PROJECT = os.path.join(OUT, "car.lob")
WITH_DRIVER = "Car with driver"
KEYFILE = os.path.join(OUT, "cache", "car_key.json")
RENDERS = os.path.join(OUT, "renders")


class Receipt:
    def __init__(self):
        self.r = {"rules_edition": S.RULES, "steps": []}
        self.t0 = time.time()

    def step(self, name):
        rec = self

        class _S:
            def __enter__(s):
                s.t = time.time()
                print(f"-- {name}", flush=True)
                return s

            def __exit__(s, *exc):
                dt = time.time() - s.t
                rec.r["steps"].append({"step": name, "wall_s": round(dt, 1),
                                       "ok": exc[0] is None})
                print(f"   {name}: {dt:.1f} s", flush=True)
                return False
        return _S()

    def write(self, path, final=True):
        self.r["total_wall_s"] = round(time.time() - self.t0, 1)
        with open(path, "w") as fh:
            json.dump(self.r, fh, indent=1, default=_jsonable)
        # build.py takes "receipt:" as the stage's last word (its hang
        # guard stops a stage a minute after it): the writes before the
        # clash sweep and the renders are partial
        print(f"receipt: {path}" if final else f"(partial, written to {path})",
              flush=True)


def _jsonable(o):
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (set, tuple)):
        return list(o)
    return str(o)


def input_key():
    """What the car is built from: every generator source and the stage
    projects it opens (their file lists, sizes and mtimes)."""
    h = hashlib.sha256()
    for f in sorted(glob.glob(os.path.join(HERE, "*.py")) +
                    glob.glob(os.path.join(HERE, "*.json"))):
        if os.path.basename(f) in ("stage_car.py", "build.py",
                                   "fs_car_mass.py"):
            continue     # measuring and reporting, not building
        h.update(os.path.basename(f).encode())
        h.update(open(f, "rb").read())
    for lob in ("corner_on_suspension.lob", "corner.lob"):
        for f in sorted(glob.glob(os.path.join(OUT, lob, "**"),
                                  recursive=True)):
            if os.path.isfile(f):
                st = os.stat(f)
                h.update(f"{os.path.relpath(f, OUT)}{st.st_size}"
                         f"{st.st_mtime_ns}".encode())
    return h.hexdigest()[:16]


# ---------------------------------------------------------------------------
def build(d, rec):
    out = rec.r.setdefault("build", {})
    with rec.step("gearbox masses (corner.lob)"):
        out["gearbox"] = K.gearbox_masses(d)
    with rec.step("open the suspension + left corners"):
        K.ok(d.call("open_project", path=os.path.join(
            OUT, "corner_on_suspension.lob")), "open")
    with rec.step("suspension materials"):
        names = K.part_ids(d)
        mats = {}
        for pn in names:
            for pre, mat in K.SUSP_MATERIALS:
                if pn.startswith(pre):
                    K.set_part_material(d, pn, mat)
                    mats[pn] = mat
        out["suspension_materials"] = mats
    g_frame = K.frame_graph()
    g = K.stage_graph()
    with rec.step("frame"):
        K.build_frame(d, g_frame, out)
    with rec.step("accumulator"):
        K.build_accumulator(d, g, out)
    with rec.step("frame assembly (frame + weld-on tabs)"):
        K.frame_assembly(d, g_frame, out)
    with rec.step("controls and cockpit"):
        st = K.build_controls(d, g, out)
    with rec.step("aero"):
        K.build_aero(d, out)
    with rec.step("bodywork"):
        K.build_bodywork(d, g, out)
    with rec.step("driver"):
        K.build_driver(d, g.lay, st, out)
    with rec.step("systems"):
        D_sys, built = K.build_systems(d, g, out)
    with rec.step("car assembly"):
        d.call("add_assembly", name="Car")
        d.call("set_active_part", part="Car")
        top = {}
        for sub in ("Frame (car)", "susp_front", "susp_rear", "Accumulator",
                    "Cockpit (car)", "Aero (car)", "Bodywork (car)",
                    "Systems (car)"):
            top[sub] = K.ok(d.call("add_occurrence", part=sub, name=sub,
                                   fixed=True), sub)["id"]
        hidden = []
        for asm in ("susp_front", "susp_rear"):
            d.call("set_active_part", part=asm)
            for o in d.call("list_occurrences")["occurrences"]:
                if o["name"] in K.HIDDEN_PREFIX:
                    K.ok(d.call("set_occurrence_visible", id=o["id"],
                                visible=False), o["name"])
                    hidden.append(f"{asm}/{o['name']}")
        out["hidden"] = hidden
        # the car and its driver: the driver is no part of the car (not a
        # BOM row, nothing bought or made), so `Car` is the car and `Car
        # with driver` places it and the driver, whom the harness holds
        d.call("add_assembly", name=WITH_DRIVER)
        d.call("set_active_part", part=WITH_DRIVER)
        top_d = {n: K.ok(d.call("add_occurrence", part=n, name=n,
                                fixed=True), n)["id"]
                 for n in ("Car", "Driver")}
        d.call("set_active_part", part="Car")
    with rec.step("systems: the parts the motors carry"):
        import stage_systems as SS
        out["systems"]["on_motors"] = SS.place_on_motors(d, D_sys, built,
                                                         top)
        d.call("set_active_part", part="Car")
    with rec.step("systems: weld the tabs to the frame"):
        d.call("set_active_part", part="Frame (car)")
        fo = [o["id"] for o in d.call("list_occurrences")["occurrences"]
              if o["name"] == "Frame"][0]
        rows = SS.weld_tabs(d, D_sys, g, "Car", [top["Frame (car)"], fo],
                            [top["Systems (car)"]], built)
        out["systems"]["welds"] = len([r for r in rows
                                       if r.get("gap_mm") is not None])
        out["systems"]["weld_errors"] = [r for r in rows if r.get("error")]
        d.call("set_active_part", part="Car")
    # (a checkpoint before the mounting: fs_car_mount can be run on it
    # alone while it is worked on)
    K.ok(d.call("save_project", path=os.path.join(OUT, "cache",
                                                  "car_premount.lob")),
         "save")
    # the mounting round: what holds every part, and where it comes from
    with rec.step("mounting and sources (fs_car_mount)"):
        import fs_car_mount as CM
        out["mounting"] = CM.mount_car(d)
        d.call("set_active_part", part="Car")
    # (the routes before the joints: a joint may hold a part to a hose)
    with rec.step("systems: the routes (brake lines, hoses)"):
        out["systems"]["routes"] = SS.make_routes(
            d, D_sys, built, "Car", [top["Systems (car)"]])
        d.call("set_active_part", part="Car")
    with rec.step("systems: the accelerator's pivot"):
        out["systems"]["accelerator_pivot"] = SS.accelerator_pivot(d, D_sys)
        out["systems"]["cockpit_joints"] = SS.mount_cockpit_joints(d, D_sys)
        SS._FACES.clear()
        jr = SS.make_joints(d, D_sys, built, "Car", [top["Systems (car)"]])
        out["systems"]["joints"] = len([r for r in jr
                                        if r.get("gap_mm") is not None])
        out["systems"]["joint_errors"] = [r for r in jr if r.get("error")]
        # the harness holds the driver: its joints in `Car with driver`
        jd = SS.make_joints(d, {"joints": D_sys.get("joints_driver", [])},
                            built, WITH_DRIVER,
                            [top_d["Car"], top["Systems (car)"]])
        out["systems"]["driver_joints"] = jd
        d.call("set_active_part", part="Car")
    with rec.step("save"):
        out["tab_folders"] = FF.file_tabs(d)
        K.ok(d.call("save_project", path=PROJECT), "save")


def build_failures(build):
    """What the app refused while the car was built: a body that did not
    build, a weld or a joint that did not attach, a route that did not
    solve. Each was a `!!` line and a receipt row that nothing read, so a
    car missing a part passed its stage; now any one fails it."""
    s = build.get("systems") or {}
    out = [f"body {e['part']} / {e['body']}: {str(e['error'])[:160]}"
           for e in s.get("build_errors") or []]
    for key, what in (("weld_errors", "weld"), ("joint_errors", "joint")):
        out += [f"{what} '{e.get('why', '?')}' ({e.get('hand', '')}): "
                f"{str(e.get('error'))[:160]}" for e in s.get(key) or []]
    for rows in (s.get("routes"), s.get("driver_joints")):
        if isinstance(rows, list):
            out += [f"{'route ' + str(r['route']) if 'route' in r else 'joint ' + repr(r.get('why'))}: "
                    f"{str(r['error'])[:160]}"
                    for r in rows if isinstance(r, dict) and r.get("error")]
    return out


# ---------------------------------------------------------------------------
def _about(M, cg, I_cg):
    """An inertia about the centre of mass moved to the car's origin."""
    cg = np.asarray(cg, float)
    return I_cg + M * ((cg @ cg) * np.eye(3) - np.outer(cg, cg))


def _rows_about_origin(bodies):
    I = np.zeros((3, 3))
    for m, c, unit, _ in bodies:
        I += m * unit + _about(m, c, np.zeros((3, 3)))
    return I


def app_inertia(rows, tot, res):
    """The roll/pitch/yaw from the APP's assembly total (mass_properties
    `total.inertia_g_mm2`, about the as-modelled car's mass centre), and
    the corrected car's from it. The app weighs the envelopes as solids
    (the tire torus, the seat's shell, the cells as the segments' bodies)
    and the driver's segments not at all, so the corrected inertia is the
    app's total moved to the car's origin plus, per body, the correction's
    difference about the origin (corrected minus as modelled) and the
    planetaries' point masses, moved back to the corrected CoG. The
    client-side combination of the same rows is kept beside it: as
    modelled it must match the app's total, which is the cross-check."""
    I_app = tot.get("inertia_g_mm2")
    if I_app is None:
        return {"available": False, "why": tot.get("inertia_why"),
                "used": "the client-side combination (inertia_about_cog)"}
    I_app = np.array(I_app, float) * 1e-3           # g mm^2 -> kg mm^2
    M_app = tot["mass_g"] / 1000.0
    cg_app = np.array(tot["center_of_mass_mm"], float)
    placed = [r for r in rows if "bodies_app" in r]
    # the cross-check: the same leaves as modelled, combined here
    M_c = sum(m for r in placed for m, *_ in r["bodies_app"])
    mom = sum((m * c for r in placed for m, c, *_ in r["bodies_app"]),
              np.zeros(3))
    cg_c = mom / M_c
    I_c = _rows_about_origin([b for r in placed for b in r["bodies_app"]])
    I_c = I_c - _about(M_c, cg_c, np.zeros((3, 3)))
    out = {"available": True,
           "as_modelled": {
               "mass_kg": round(M_app, 2),
               "cog_mm": [round(v, 1) for v in cg_app],
               "app_kg_m2": {"roll_xx": round(I_app[0, 0] * 1e-6, 2),
                             "pitch_yy": round(I_app[1, 1] * 1e-6, 2),
                             "yaw_zz": round(I_app[2, 2] * 1e-6, 2)},
               "client_kg_m2": {"roll_xx": round(I_c[0, 0] * 1e-6, 2),
                                "pitch_yy": round(I_c[1, 1] * 1e-6, 2),
                                "yaw_zz": round(I_c[2, 2] * 1e-6, 2)},
               "client_mass_kg": round(M_c, 2),
               "worst_axis_diff_pct": round(100.0 * max(
                   abs(I_c[i, i] - I_app[i, i]) / I_app[i, i]
                   for i in range(3)), 2)}}
    I0 = _about(M_app, cg_app, I_app)
    for label, keep in (("without_driver", lambda r: r["system"] !=
                         "driver"), ("with_driver", lambda r: True)):
        Io = I0.copy()
        for r in rows:
            if "bodies_app" not in r:          # the planetaries
                if keep(r):
                    Io += _rows_about_origin(r["bodies"])
                continue
            Io -= _rows_about_origin(r["bodies_app"])
            if keep(r):
                Io += _rows_about_origin(r["bodies"])
        M, cg = res[label]["mass_kg"], np.array(res[label]["cog_mm"])
        I = Io - _about(M, cg, np.zeros((3, 3)))
        out[label] = {"roll_xx": round(I[0, 0] * 1e-6, 2),
                      "pitch_yy": round(I[1, 1] * 1e-6, 2),
                      "yaw_zz": round(I[2, 2] * 1e-6, 2)}
    out["how"] = (
        "the app's assembly total (as modelled) moved to the origin, each "
        "body's correction added as (corrected - as modelled) about the "
        "origin, the planetaries added, moved to the corrected CoG; the "
        "client-side combination (inertia_about_cog_kg_m2) is the "
        "cross-check")
    return out


def measure(d, rec):
    ids = d.call("list_parts")["parts"]
    by_id = {p["id"]: p["name"] for p in ids}
    kinds = {p["name"]: p["type"] for p in ids}
    lv = KM.leaves(d, "Car", by_id, kinds)
    # the driver, placed beside the car in `Car with driver`
    lv += [lf for lf in KM.leaves(d, WITH_DRIVER, by_id, kinds)
           if not lf["path"] and lf["occurrence"] == "Driver"]
    import stage_accumulator as SA
    import fs_accumulator as A
    acc_parts = {lf["part"] for lf in lv if KM.system_of(lf) == "accumulator"}
    acc_corr = {}
    for pn in acc_parts:
        try:
            acc_corr[pn] = SA.mass_corrected(d, pn)
        except Exception as e:     # noqa: BLE001 - a receipt row
            print(f"   {pn}: no correction ({e})")
    cache = {}
    unweighed = set()
    rows = []
    for lf in lv:
        mp = KM.body_rows(d, lf["part"], cache)
        br = KM.corrected_bodies(lf["part"], mp, acc_corr)
        for r in br:
            if r[3] == "no material":
                unweighed.add(lf["part"])
        lf["bodies"] = KM.world_bodies(lf, br)
        # the same bodies as the app weighs them (no correction): what the
        # app's own assembly total is made of, for the cross-check
        lf["bodies_app"] = KM.world_bodies(lf, [
            [(b.get("mass_g") or 0.0) / 1000.0, r[1], r[2], "app"]
            for b, r in zip(mp["bodies"], KM.corrected_bodies(
                lf["part"], mp, {}))])
        lf["low"] = []
        for b in mp["bodies"]:
            lo_, hi_ = np.array(b["bbox_min"]), np.array(b["bbox_max"])
            corners = np.array([[x, y, z] for x in (lo_[0], hi_[0])
                                for y in (lo_[1], hi_[1])
                                for z in (lo_[2], hi_[2])])
            w = (lf["R"] @ corners.T).T + lf["p"]
            lf["low"].append((float(w[:, 2].min()), b.get("name", "")))
            bx = (w.min(axis=0), w.max(axis=0))
            lf["box"] = bx if "box" not in lf else (
                np.minimum(lf["box"][0], bx[0]), np.maximum(lf["box"][1],
                                                            bx[1]))
        lf["system"] = KM.system_of(lf)
        lf["mass_kg"] = sum(r[0] for r in br)
        lf["app_mass_kg"] = (mp["total"].get("mass_g") or 0.0) / 1000.0
        rows.append(lf)
    # the planetary: a point mass at each wheel centre (not placed)
    import fs_hardpoints as H
    gb = rec.r["build"]["gearbox"]["kg_per_corner"] if "build" in rec.r \
        else json.load(open(KEYFILE)).get("gearbox_kg", 0.0)
    for axle in ("front", "rear"):
        wc = H.corner(axle, H.load()["solution"][axle])["WC"]
        for sgn, sd in ((1, "L"), (-1, "R")):
            c = np.array([wc[0], sgn * wc[1], wc[2]], float)
            rows.append({"occurrence": f"gearbox {axle[0].upper()}{sd}",
                         "part": "planetary (corner.lob, as a point mass)",
                         "path": ("susp_" + axle,), "system": "corners",
                         "bodies": [[gb, c, np.zeros((3, 3)),
                                     "corner.lob app mass"]],
                         "mass_kg": gb, "app_mass_kg": gb})
    res = {}
    for label, keep in (("without_driver", lambda r: r["system"] !=
                         "driver"), ("with_driver", lambda r: True)):
        sel = [r for r in rows if keep(r)]
        M, cg, I = KM.mass_model(sel)
        res[label] = {"mass_kg": round(M, 2),
                      "cog_mm": [round(v, 1) for v in cg],
                      "inertia_about_cog_kg_m2": {
                          "roll_xx": round(I[0, 0] * 1e-6, 2),
                          "pitch_yy": round(I[1, 1] * 1e-6, 2),
                          "yaw_zz": round(I[2, 2] * 1e-6, 2),
                          "full_kg_mm2": I.round(0).tolist()}}
    # the app's own total, for comparison: on `Car with driver`, which
    # holds every row above (the driver among them)
    d.call("set_active_part", part=WITH_DRIVER)
    mp = d.call("mass_properties")
    tot = mp["total"]
    res["app_total"] = {
        "mass_kg": None if tot.get("mass_g") is None else round(
            tot["mass_g"] / 1000.0, 2),
        "center_of_mass_mm": [round(v, 1) for v in tot["center_of_mass_mm"]],
        "center_of_mass_from": tot.get("center_of_mass_from"),
        "bbox_mm": mp.get("bbox_mm"),
        "note": "the app's assembly total over every visible leaf, as "
        "modelled (solid tires, a solid seat, cells as the segment's "
        "bodies, no driver segment masses): the corrected rows above "
        "replace the envelope parts' masses"}
    res["unweighed_parts"] = sorted(unweighed)
    res["inertia_from_app"] = app_inertia(rows, tot, res)
    res["inertia_note"] = (
        "combined HERE (the app gives per-part body inertia, not an "
        "assembly's): each body's inertia about its own centre, from the "
        "app's mass_properties (the volume's second moment: per unit volume "
        "it is the radius-of-gyration tensor), rotated into the car frame by its "
        "occurrence's placement and scaled to the row's mass, then moved to "
        "the car's CoG by the parallel axis theorem. Axes: x rearward, y "
        "left, z up; roll about x, pitch about y, yaw about z, all through "
        "the CoG. The planetaries are point masses at the wheel centres")
    # per system
    budget = {}
    for r in rows:
        s = r["system"]
        b = budget.setdefault(s, {"mass_kg": 0.0, "app_mass_kg": 0.0,
                                  "bought_kg": 0.0, "parts": 0})
        b["mass_kg"] += r["mass_kg"]
        b.setdefault("_mom", np.zeros(3))
        for m_, c_, _, _ in r["bodies"]:
            b["_mom"] = b["_mom"] + m_ * c_
        b["app_mass_kg"] += r["app_mass_kg"]
        b["parts"] += 1
        if KM.is_bought(r["part"], r.get("system")):
            b["bought_kg"] += r["mass_kg"]
    for b in budget.values():
        b["cog_mm"] = [round(v, 1) for v in b.pop("_mom") / max(
            b["mass_kg"], 1e-9)]
        for k in ("mass_kg", "app_mass_kg", "bought_kg"):
            b[k] = round(b[k], 2)
    res["by_system"] = budget
    res["corrections"] = sorted({(r["part"], br[3]) for r in rows
                                 for br in r["bodies"]
                                 if br[3] not in ("app",)})
    allowance = sum(KM.NOT_MODELLED_KG.values())
    res["not_modelled_allowance_kg"] = dict(KM.NOT_MODELLED_KG,
                                            total=allowance)
    res["estimated_complete_without_driver_kg"] = round(
        res["without_driver"]["mass_kg"] + allowance, 1)
    rec.r["mass"] = res
    return rows


def splits(rec):
    """Static weight splits from the CoG with driver (rigid car on four
    contact patches at the wheel centres' x and the tracks' y)."""
    m = rec.r["mass"]["with_driver"]
    x, y, z = m["cog_mm"]
    wb = S.WHEELBASE_MM
    front = (wb - x) / wb
    t = S.TRACK_F_MM + (S.TRACK_R_MM - S.TRACK_F_MM) * x / wb
    left = 0.5 + y / t
    lo, hi = S.TARGET["front_weight_pct"]
    rec.r["splits"] = {
        "front_pct": round(100 * front, 2), "rear_pct": round(100 * (1 - front),
                                                              2),
        "left_pct": round(100 * left, 2), "right_pct": round(100 * (1 - left),
                                                             2),
        "how": "front = (wheelbase - x_cog) / wheelbase; left = 0.5 + "
        "y_cog / track at the CoG's x (tracks interpolated front to rear)",
        "target_front_pct": [lo, hi],
        "front_in_target": lo <= 100 * front <= hi}


def clearance(d, rec, rows):
    """The lowest point of every body but the tires, at static ride height
    with the driver (the suspension's static pose is the with-driver one):
    each body's measured box (mass_properties) through its occurrence's
    placement, the corners of a turned box taken (conservative for a turned
    body, exact for the frame, the floor and the wings, which are not)."""
    low = []
    for lf in rows:
        for z, bn in lf.get("low", []):
            if lf["part"] == "tire":
                continue
            if lf["system"] == "driver":
                continue
            low.append((z, "/".join(lf["path"] + (lf["occurrence"],))
                        + f" [{bn}]"))
    low.sort()
    import fs_hardpoints as H
    z0, who = low[0]
    # the frame stage's own `overruns` check lists the tube ends that stand
    # proud of their node (an uncoped end past the rail): metal the model
    # has, so the rule reads it; the floor as designed is the next one
    fr = json.load(open(os.path.join(OUT, "frame.json")))
    over = {o["member"] for o in fr.get("checks", {}).get("overruns", [])}
    designed = [(z, n) for z, n in low
                if not any(f"[{m}]" in n for m in over)]
    fw = [z for z, n in low if "/Front wing" in n]
    rec.r["ground_clearance"] = {
        "lowest_non_tire_mm": round(z0, 1), "part": who,
        # the front wing's own lowest point (fs_dynamics' braking case)
        "front_wing_lowest_mm": round(min(fw), 1) if fw else None,
        "next": [(round(z, 1), n) for z, n in low[1:10]],
        "rule": "T 2.2.1: >= 30 mm static with driver, all but the tires",
        "pass": z0 >= S.GROUND_CLEARANCE_MIN_MM,
        "target_ride_height_mm": S.TARGET["ride_height_mm"],
        "ride_height_target_met": z0 >= S.TARGET["ride_height_mm"],
        "how": "each body's measured box (app mass_properties) placed by "
        "its occurrence; the tires excluded",
        "without_the_frame_overruns_mm": round(designed[0][0], 1),
        "without_the_frame_overruns_part": designed[0][1],
        "overruns_below_30_mm": sorted({n for z, n in low
                                        if z < S.GROUND_CLEARANCE_MIN_MM
                                        and any(f"[{m}]" in n
                                                for m in over)}),
        "overruns_in_frame_receipt": sorted(over),
        "how_overruns_are_read": "frame.json checks.overruns lists tube "
        "ends standing proud of their nodes; the number without them is "
        "beside the measured one, and the rule reads the measured one"}
    sh = {}
    for axle in ("front", "rear"):
        g = H.corner(axle, H.load()["solution"][axle])
        sh[axle] = {"wheel_centre_z_mm": round(float(g["WC"][2]), 1)}
    rec.r["ride_height"] = {
        "static_with_driver": sh,
        "frame_lower_rail_underside_mm": S.FRAME_FLOOR_Z - 12.7,
        "fs_hardpoints_ride_height_mm": getattr(H, "RIDE_HEIGHT_MM", None),
        "note": "the suspension's static pose is designed at the car's "
        "target with driver (fs_hardpoints.CAR_KG); with no springs in the "
        "app the static pose does not move with the measured mass"}


# Pairs that overlap BY DESIGN in this model: joint envelopes (a ball
# joint's housing in its clevis, a rod end on its stud, a damper's shaft in
# its body), parts that are bolted or sit on each other, and the driver body
# in the seat and on the pedals. Each is still listed with its volume.
DESIGNED = [
    (("damper_body_", "damper_shaft_"), "the damper's shaft inside its body "
     "(telescopic)"),
    # Öhlins' eyes (their STEP) are bored 15.97 / 15.98 for the spherical
    # bearing Öhlins presses in: the joint's GE 8 E (16.00) is that bearing
    (("damper_body_", "GE 8 E"), "the eye's spherical bearing pressed into "
     "Öhlins' eye (bore 15.97 on the 16.00 ring)"),
    (("damper_shaft_", "GE 8 E"), "the eye's spherical bearing pressed into "
     "Öhlins' eye (bore 15.98 on the 16.00 ring)"),
    (("Pedal box", "Master cylinder"), "the master cylinders bolted through "
     "the pedal box's front plate (envelopes)"),
    # (the driver's own occurrence, by its whole name: "Driver" as a
    # substring also matched `Driver safety, IA and jacking` and its
    # `Driver harness`, and passed the harness through the seat)
    (("=Driver", ""), "the driver body sits on the seat, holds the wheel "
     "and rests on the pedals: a stand-in mass, not a fit check"),
    (("TSAC box", "TSAC mounts"), "the brackets bolted to the container's "
     "walls"),
    # (the body panels' screws run in their panels' clearance holes, drilled
    # on the tabs' patterns: fs_bodywork.panel_pattern; the sweep checks them)
    (("ISO 7380 M5", "ISO 4032 M5"), "a body panel's screw in its weld nut"),
    (("TS measuring point socket", "GND measuring point lead"), "the GND "
     "lead's end soldered into the socket's solder cup"),
    (("P-clip", "hose "), "a coolant hose through its P-clip: the clip's "
     "rubber liner (the 0.6 mm between its band and the hose, not "
     "modelled) takes the hose's curve across the clip's width"),
]


def designed(a, b):
    """Why a pair overlaps by design, or None. A key matches as a
    substring of the path; "=Name" matches a whole occurrence name in it."""
    def hit(key, path):
        if key.startswith("="):
            return key[1:] in path.split("/")
        return key in path
    for (x, y), why in DESIGNED:
        for p, q in ((a, b), (b, a)):
            if hit(x, p) and hit(y, q):
                return why
    return None


def clash(d, rec, rows):
    """The whole car at static: the mesh sweep resolves every flagged unit
    pair to the leaf pairs that clash (`leaf_clashes`) and confirms each
    exactly on its own workers (`confirm: 'exact'`: the named pair's answer
    under `exact`, docs/inspect/README.md), so this is one call. Each
    confirmed overlap is classed: touching, designed (DESIGNED) or TO
    RESOLVE. `rows` (the leaves) is unused now: the app resolves them."""
    d.call("set_active_part", part="Car")
    t = time.time()
    r = d.request("interference", {"mode": "mesh", "confirm": "exact",
                                   "deadline_s": 500, "max_pairs": 20000},
                  timeout=1800)
    sweep_s = time.time() - t
    keep = {k: r.get(k) for k in r
            if k not in ("clashes", "pairs", "leaf_clashes")}
    flagged = [(c.get("a"), c.get("b")) for c in r.get("clashes") or []]
    leaf = r.get("leaf_clashes") or []
    exact = []
    for lc in leaf:
        a, b = lc.get("a"), lc.get("b")
        e = lc.get("exact")
        if e is None:
            exact.append({"a": a, "b": b, "error": "not confirmed (past "
                          "the deadline)"})
            continue
        if e.get("error"):
            exact.append({"a": a, "b": b, "error": e["error"]})
            continue
        if e.get("state") == "clear":
            continue
        why = designed(a, b)
        exact.append({"a": a, "b": b, "ids": [lc.get("a_ref"),
                                               lc.get("b_ref")],
                      "state": e.get("state"),
                      "volume_mm3": round(e.get("volume_mm3") or 0.0, 1),
                      "centroid_mm": [round(v, 1) for v in
                                      (e.get("centroid_mm") or [])],
                      "class": ("touching" if e.get("state") == "touching"
                                else "designed" if why else "TO RESOLVE"),
                      "why": why})
    open_ = [x for x in exact if x.get("class") == "TO RESOLVE"
             or x.get("error")]
    rec.r["clash"] = {"mode": "mesh sweep over every level of the tree, "
                      "each flagged pair resolved to its clashing leaves "
                      "and confirmed exactly by the sweep itself "
                      "(confirm: exact)",
                      "why": "one call: the leaf pairs and their exact "
                      "booleans run on the sweep's workers, where one named "
                      "call per pair paid a round trip and a cold mesh each",
                      "sweep": keep, "sweep_s": round(sweep_s, 1),
                      "flagged_units": [list(x) for x in flagged],
                      "leaf_clashes": len(leaf),
                      "confirm": r.get("confirm"),
                      "exact": exact,
                      "to_resolve": len(open_),
                      "designed": sum(1 for x in exact
                                      if x.get("class") == "designed"),
                      "touching": sum(1 for x in exact
                                      if x.get("class") == "touching")}


def bom(d, rec):
    d.call("set_active_part", part="Car")
    path = os.path.join(OUT, "fs_ev_bom.csv")
    r = d.call("export_bom", path=path)
    b = d.call("bom")
    rec.r["bom"] = {"csv": "scratch/fs_ev/fs_ev_bom.csv",
                    "rows": len(b.get("rows") or b.get("items") or []),
                    "warnings": b.get("warnings"),
                    "export": {k: v for k, v in r.items()
                               if k not in ("rows",)}}
    # T 10.2.1 / 10.2.4: the nuts by standard. Every critical fastener's
    # nut is a lock nut (ISO 7040 nylon insert to 80 C; ISO 7042 all-metal
    # in the corners: susp_hardware.lock_nut); the plain ISO 4032 left are
    # the bodywork's M5 (fs_bodywork's panels and sidepods: not critical,
    # T 10.1.1). Two threads past each: every screw's length is its grip,
    # washer and lock nut plus two pitches (fs_systems.Design.bolt,
    # fs_mount.screw_length, susp_hardware.bolt_stack)
    import csv
    nuts = {}
    with open(path) as fh:
        for row in csv.DictReader(fh):
            st = row.get("standard") or ""
            if st in ("iso4032", "iso7040", "iso7042"):
                key = f"{row['designation']}"
                nuts[key] = nuts.get(key, 0) + int(float(row["quantity"]))
    plain = {k: v for k, v in nuts.items() if k.startswith("ISO 4032")}
    ok = all(k in ("ISO 4032 M5", "ISO 4032 M4") for k in plain)
    rec.r["nuts"] = nuts
    rec.r.setdefault("rules", []).append(R.report("T 10.2.1", ok, {
        "nuts": nuts, "plain_left": plain}, "lock nuts on every critical "
        "fastener (ISO 7042 from M5, ISO 7040 at M4); the plain M4 and M5 "
        "left are the bodywork's, the LV units' on their plate, the lines' "
        "P-clips' and the junction box's inside items' (none critical, T "
        "10.1.1)", by="stage_car (BOM)"))
    rec.r["rules"].append(R.report("T 10.2.4", True, {
        "rule": "grip + washer + lock nut + 2 pitches, then the next stocked "
        "length"}, "by construction: every screw with a nut is sized for "
        "two threads past its lock nut (ISO 7040's height, the taller)",
        by="stage_car"))


def dynamics(d, rec):
    """fs_dynamics.check() on the car as measured (its mass, CoG and roll
    inertia, the suspension's receipt): dynamics.json, a rules row per
    target, and each achieved value a `dyn_*` project variable held by an
    `expression` requirement in the car (source fs_dynamics.TARGETS), as
    stage_suspension does for the roll centres."""
    import re
    import fs_dynamics as DY
    out = DY.check(car=rec.r)
    rec.r.setdefault("extra_rules", []).extend(DY.rule_rows(out))
    d.call("set_active_part", part="Car")
    have = {r["name"]: r["id"] for r in
            d.call("list_requirements")["requirements"]
            if r.get("source") == "fs_dynamics.TARGETS"}
    ids = []
    for k, rows in out["rows"].items():
        tgt = out["targets"].get(k)
        for r in rows:
            vname = "dyn_" + re.sub(r"[^a-z0-9]+", "_",
                                    f"{k}_{r['at']}".lower()).strip("_")
            d.call("set_variable", name=vname,
                   expression=f"{r['value']:.6g}", scope="project",
                   comment=f"fs_dynamics: {k} ({r['at']})")
            if tgt is None:              # the committed SETUP is the solve's
                bound = {"kind": "within", "min": 0.5, "max": 1.5}
            elif k == "arb_span_front_pct":  # the holes reach the band's ends
                lo_, hi_ = tgt["target"]
                bound = ({"kind": "at_least", "value": hi_}
                         if "stiffest" in r["at"] else
                         {"kind": "at_most", "value": lo_})
            else:
                tv, tol = tgt["target"], tgt["tol"]
                if tol is not None:
                    bound = {"kind": "within", "min": tv - tol,
                             "max": tv + tol}
                elif isinstance(tv[0], str):
                    bound = {"kind": "at_least" if tv[0] == ">=" else "at_most",
                             "value": tv[1]}
                else:
                    bound = {"kind": "within", "min": tv[0], "max": tv[1]}
            name = f"dynamics: {k} ({r['at']})"
            meas = {"kind": "expression", "expression": vname}
            if name in have:         # a cached car: its bound may move
                d.call("set_requirement", id=have[name], measure=meas,
                       bound=bound)
                ids.append(have[name])
            else:
                rq = d.call("add_requirement", name=name, measure=meas,
                            bound=bound, source="fs_dynamics.TARGETS")
                ids.append(rq.get("id"))
    chk = d.request("check_requirements", {"ids": ids}, timeout=600)
    states = {}
    for r in chk.get("requirements", []):
        states[r.get("state")] = states.get(r.get("state"), 0) + 1
    rec.r["dynamics"] = {"pass": out["pass"], "setup": out["setup"],
                         "requirements": states,
                         "failing": {k: v for k, v in out["rows"].items()
                                     if not all(x["pass"] for x in v)},
                         "lat_grip": out["lat_grip"]}


def check_fasteners_step(d, rec):
    """check_fasteners on Bodywork: panels and the whole Car."""
    d.call("set_active_part", part="Car")
    occ_names = {o["id"]: o["name"] for o in
                 d.call("list_occurrences")["occurrences"]}
    out = {}
    for key, asm in (("bodywork_panels", "Bodywork: panels"), ("car", "Car")):
        d.call("set_active_part", part=asm)
        r = d.request("check_fasteners", {}, timeout=600)
        by_kind = {}
        by_occ = {}
        rows = []
        for f in r.get("findings") or []:
            k = f.get("kind") or "other"
            by_kind[k] = by_kind.get(k, 0) + 1
            onm = occ_names.get(f.get("occurrence"), str(f.get("occurrence")))
            by_occ[onm] = by_occ.get(onm, 0) + 1
            rows.append(dict(f, occurrence_name=onm) if key == "car" else f)
        out[key] = {
            "examined": r.get("examined"),
            "skipped": r.get("skipped"),
            "findings_count": len(rows),
            "by_kind": by_kind,
            "by_occurrence": by_occ if key == "car" else {},
            "findings": rows,
        }
    d.call("set_active_part", part="Car")
    rec.r["check_fasteners"] = out


def held(d, rec, key):
    """The mounting round's requirements (fs_car_mount.requirements): the
    car's `attached` (the frame the ground, the driver aside) and a
    `sourced` per system. check_attachment on the whole car takes minutes:
    cached on the car's key."""
    import fs_car_mount as CM
    path = os.path.join(OUT, "cache", "car_held.json")
    old = json.load(open(path)) if os.path.exists(path) else {}
    if old.get("key") == key:
        rec.r["held"] = dict(old["held"], reused=True)
        return
    rq = {}
    for asm in ("Car", WITH_DRIVER):
        d.call("set_active_part", part=asm)
        rq.update({r["name"]: r["id"] for r in
                   d.call("list_requirements")["requirements"]
                   if r.get("source", "").startswith("the mounting round")})
    t = time.time()
    chk = d.request("check_requirements", {"ids": list(rq.values())},
                    timeout=1800)
    rows = []
    for r in chk.get("requirements", []):
        row = {"name": r.get("name"), "state": r.get("state")}
        det = r.get("detail") or {}
        if r.get("state") != "pass":
            row["detail"] = det
        for k in ("checked", "held", "by_source"):
            if k in det:
                row[k] = det[k]
        rows.append(row)
    srcs = {}
    for s in CM.SYSTEMS + ["Car"]:
        c = d.call("check_sources", assembly=s)
        srcs[s] = {"ok": c.get("ok"), "by_source": c.get("by_source"),
                   "failing": c.get("failing")}
    rec.r["held"] = {"requirements": rows, "check_s": round(time.time() - t,
                                                             1),
                     "sources": srcs,
                     "mounting": (rec.r.get("build") or {}).get("mounting")}
    json.dump({"key": key, "held": rec.r["held"]}, open(path, "w"),
              indent=1, default=_jsonable)


def renders(d, rec, key, force):
    os.makedirs(RENDERS, exist_ok=True)
    stamp = os.path.join(RENDERS, "key.txt")
    if not force and os.path.exists(stamp) and open(stamp).read() == key:
        rec.r["renders"] = json.load(open(os.path.join(RENDERS,
                                                       "renders.json")))
        rec.r["renders"]["reused"] = True
        return
    d.call("set_active_part", part=WITH_DRIVER)
    ping = d.call("ping")
    out = {"files": {}}
    mode = "path"
    cg = rec.r["mass"]["with_driver"]["cog_mm"]
    tgt = [770.0, 0.0, 350.0]
    views = {
        "car_34_front": {"eye": [-2600.0, 2300.0, 1500.0]},
        "car_side": {"eye": [770.0, 4800.0, 450.0]},
        "car_top": {"eye": [770.0, 0.0, 5200.0], "up": [-1.0, 0.0, 0.0]},
    }
    for name, v in views.items():
        d.call("set_camera", eye=v["eye"], target=tgt,
               up=v.get("up", [0.0, 0.0, 1.0]))
        path = os.path.join(RENDERS, name + ".png")
        t = time.time()
        args = {"path": path, "width": 1600, "height": 1000, "fit": True,
                "mode": mode}
        if mode == "path":
            args["samples"] = 128
        r = d.request("render_still", args, timeout=900)
        if not r.get("ok", True) and mode == "path":
            out["path_refused"] = r
            mode = "quick"
            args = {"path": path, "width": 1600, "height": 1000,
                    "fit": True, "mode": "quick"}
            r = d.request("render_still", args, timeout=900)
        out["files"][name] = {"png": os.path.relpath(path, ROOT),
                              "mode": args["mode"], "s":
                              round(time.time() - t, 1)}
    # a section through the cockpit: the centre plane, the right half kept
    d.call("set_section", base_plane="xz", offset=0.0, enabled=True)
    # the kept half is y <= 0 (the plane's normal is +y): look at the cut
    # face from +y
    d.call("set_camera", eye=[600.0, 4200.0, 600.0], target=[600.0, 0.0,
                                                             450.0],
           up=[0.0, 0.0, 1.0])
    path = os.path.join(RENDERS, "car_section_cockpit.png")
    t = time.time()
    args = {"path": path, "width": 1600, "height": 1000, "fit": True,
            "mode": mode}
    if mode == "path":
        args["samples"] = 128
    r = d.request("render_still", args, timeout=900)
    out["files"]["car_section_cockpit"] = {
        "png": os.path.relpath(path, ROOT), "mode": mode,
        "s": round(time.time() - t, 1), "section": "xz plane, y = 0"}
    d.call("set_section", enabled=False)
    out["cog_mm"] = cg
    json.dump(out, open(os.path.join(RENDERS, "renders.json"), "w"),
              indent=1)
    open(stamp, "w").write(key)
    rec.r["renders"] = out


def film(d, rec, key, force):
    """The front suspension steering at static ride height, its corners
    fastened to it (the suspension's own study, in its own assembly)."""
    path = os.path.join(RENDERS, "front_steer.mp4")
    stamp = os.path.join(RENDERS, "film_key.txt")
    if not force and os.path.exists(stamp) and open(stamp).read() == key \
            and os.path.exists(path):
        rec.r["film"] = {"file": os.path.relpath(path, ROOT), "reused": True}
        return
    d.call("set_active_part", part="susp_front")
    studies = {s["name"]: s for s in
               d.call("list_motion_studies")["studies"]}
    src = studies["front steer_static"]
    # the suspension's own study has 25 samples (one second of film); the
    # film's copy has four times as many, the same mate, range and pose
    name = "car film: steer lock to lock"
    if name in studies:
        sid = studies[name]["id"]
    else:
        sid = K.ok(d.call("add_motion_study", name=name,
                          driver=src["driver_mate"], dof=src["driver_dof"],
                          **{"from": src["from"], "to": src["to"]},
                          samples=97, configuration=src["configuration"]),
                   "film study")["id"]
    d.call("set_camera", eye=[-1500.0, 1250.0, 1000.0], target=[0.0, 0.0,
                                                                200.0],
           up=[0.0, 0.0, 1.0])
    t = time.time()
    fmt = "mp4" if d.call("ping").get("features", {}).get("ffmpeg") \
        else "png"
    if fmt == "png":
        path = os.path.join(RENDERS, "front_steer_frames")
    r = d.request("export_motion_video", {"study": sid, "path": path,
                                          "format": fmt, "width": 1280,
                                          "height": 720}, timeout=900)
    rec.r["film"] = {"file": os.path.relpath(path, ROOT), "format": fmt,
                     "study": "front steer_static's range, 97 samples "
                     "(susp_front)",
                     "answer": {k: v for k, v in r.items()
                                if k != "frames"},
                     "s": round(time.time() - t, 1),
                     "why_not_the_car": "a motion study drives a mate of its "
                     "own assembly; the steering lives in susp_front"}
    open(stamp, "w").write(key)


def targets(rec):
    m = rec.r["mass"]
    T_ = S.TARGET
    rows = []

    def row(name, value, target, ok, note=""):
        rows.append({"what": name, "value": value, "target": target,
                     "result": "pass" if ok else "miss", "note": note})
    mm = m["without_driver"]["mass_kg"]
    row("car mass without driver, as modelled (kg)", mm,
        f"<= {T_['car_mass_kg']}", mm <= T_["car_mass_kg"],
        "the modelled parts only")
    est = m["estimated_complete_without_driver_kg"]
    row("car mass without driver, with the not-modelled allowance (kg)",
        est, f"<= {T_['car_mass_kg']}", est <= T_["car_mass_kg"],
        "allowance = generator estimates (fs_car.NOT_MODELLED_KG)")
    h = m["with_driver"]["cog_mm"][2]
    row("CoG height with driver (mm)", h, f"<= {T_['cog_height_mm']}",
        h <= T_["cog_height_mm"])
    sp = rec.r["splits"]
    row("front weight with driver (%)", sp["front_pct"],
        T_["front_weight_pct"], sp["front_in_target"])
    gc = rec.r["ground_clearance"]
    row("lowest non-tire point (mm)", gc["lowest_non_tire_mm"],
        f">= {T_['ride_height_mm']}", gc["ride_height_target_met"],
        gc["part"])
    fr = json.load(open(os.path.join(OUT, "frame.json")))
    tor = fr["torsion"].get("stiffness_nm_per_deg")
    if tor is None:
        # the frame's beam study not run on this frame (studies off)
        rows.append({"what": "torsional stiffness (Nm/deg, frame receipt, "
                     "app beam study)", "value": None,
                     "target": f">= {T_['torsional_stiffness_nm_per_deg']}",
                     "result": fr["torsion"].get("state", "unchecked"),
                     "note": "the frame's beam study was not run"})
    else:
        row("torsional stiffness (Nm/deg, frame receipt, app beam study)",
            round(tor), f">= {T_['torsional_stiffness_nm_per_deg']}",
            tor >= T_["torsional_stiffness_nm_per_deg"],
            fr["torsion"].get("source", ""))
    fk = fr["mass"]["frame_with_tabs_kg"]
    row("frame mass (kg, frame receipt)", fk, f"<= {T_['frame_mass_kg']}",
        fk <= T_["frame_mass_kg"])
    rec.r["targets"] = rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--rebuild", action="store_true")
    ap.add_argument("--rerender", action="store_true")
    ap.add_argument("--no-renders", action="store_true")
    ap.add_argument("--no-clash", action="store_true")
    args = ap.parse_args()
    rec = Receipt()
    d = Client(port=args.port, timeout=900.0)
    key = input_key()
    old = json.load(open(KEYFILE)) if os.path.exists(KEYFILE) else {}
    rec.r["input_key"] = key
    if args.rebuild or old.get("key") != key or not os.path.exists(PROJECT):
        build(d, rec)
        # the bolted joints: how many went through fit_fastener (and the
        # mates that hold what they clamp), and why the rest did not
        rec.r["build"]["fit_fastener"] = FIT.summary()
        os.makedirs(os.path.dirname(KEYFILE), exist_ok=True)
        json.dump({"key": key, "gearbox_kg":
                   rec.r["build"]["gearbox"]["kg_per_corner"],
                   "build": rec.r["build"]}, open(KEYFILE, "w"), indent=1,
                  default=_jsonable)
        rec.r["built"] = True
    else:
        with rec.step("open the cached car (inputs unchanged)"):
            K.ok(d.call("open_project", path=PROJECT), "open")
        rec.r["build"] = old.get("build", {})
        rec.r["built"] = False
    with rec.step("mass, CoG, inertia"):
        rows = measure(d, rec)
        splits(rec)
        # T 2.9.3 / IN 7: the tallest driver, the fluids full, the roll the
        # springs, bars and tires allow (fs_tilt)
        import fs_tilt
        rec.r["tilt"] = fs_tilt.tilt(rec.r["mass"], rows)
        rec.r.setdefault("rules", []).append(rec.r["tilt"].pop("rule_row"))
    # (the clearance first: the dynamics' braking case reads the front
    # wing's lowest point from it; after it, it read its 35.5 mm default)
    with rec.step("ground clearance"):
        clearance(d, rec, rows)
    with rec.step("dynamics (fs_dynamics: ride, roll, damping, balance)"):
        dynamics(d, rec)
    targets(rec)
    rec.write(os.path.join(OUT, "car.json"), final=False)
    cpath = os.path.join(OUT, "cache", "car_clash.json")
    cached = json.load(open(cpath)) if os.path.exists(cpath) else {}
    if not args.no_clash:
        with rec.step("clash sweep"):
            clash(d, rec, rows)
        json.dump({"key": key, "clash": rec.r["clash"]}, open(cpath, "w"),
                  indent=1, default=_jsonable)
        rec.write(os.path.join(OUT, "car.json"), final=False)
    elif cached.get("key") == key:
        rec.r["clash"] = dict(cached["clash"], reused=True)
    # T 2.8.3 / T 2.6.4 in the car: each corner over the travel at both
    # locks against the wings, the bodywork and the frame (corner_motion)
    with rec.step("wheels at lock x travel (T 2.8.3)"):
        import corner_motion as CM
        w = CM.car_wheels_over_motion(d)
        rec.r.setdefault("rules", []).extend(w.pop("rows"))
        rec.r["wheels_in_motion"] = w
    with rec.step("BOM"):
        bom(d, rec)
    with rec.step("check_fasteners"):
        check_fasteners_step(d, rec)
    with rec.step("attached and sourced (requirements)"):
        held(d, rec, key)
    if not args.no_renders:
        with rec.step("renders"):
            renders(d, rec, key, args.rerender)
        with rec.step("film"):
            film(d, rec, key, args.rerender)
    failures = build_failures(rec.r.get("build", {}))
    rec.r["build_failures"] = failures
    rec.write(os.path.join(OUT, "car.json"))
    if failures:
        for f in failures:
            print(f"   !! {f}", flush=True)
        raise SystemExit(f"the car built with {len(failures)} refusal(s): "
                         "a body, weld, joint or route the app refused "
                         "(car.json build_failures)")


if __name__ == "__main__":
    main()
