#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Stage 0 of docs/plans/skeleton-modelling.md: how far the app as it is
carries a skeleton, on one front corner and at car scale.

    tools/nix-run 'python3 generators/fs_ev/prestudy_skeleton.py corner --port P'
    tools/nix-run 'python3 generators/fs_ev/prestudy_skeleton.py gui --port Q'
    tools/nix-run 'python3 generators/fs_ev/prestudy_skeleton.py car --port P'
    python3 generators/fs_ev/prestudy_skeleton.py report

corner  copies scratch/fs_ev/corner_on_suspension.lob to
        scratch/fs_ev/prestudy/corner.lob and, in it: a `Skeleton` part with
        the front-left lower wishbone's three hardpoints as project
        variables (hp_f_lca_f_*, hp_f_lca_r_*, hp_f_lbj_*) and an explicit
        Frame on each; lca_FL rebuilt on those variables (a Frame per
        sketch, the leg paths as point expressions); its two tabs unfixed
        and placed by fastened mates to the skeleton's Frames; the
        revolute's chassis-side Frame on the same variables. Then the front
        inboard pickup moved 5 mm up by set_variable and back, each edit
        measured: every document's input hash, every occurrence's
        placement, the wishbone's bodies, wall and app CPU time.
        `corner --through` (stage 1, datums on datums) puts the pivot
        axis on the points instead: lca_FL's `axis` and chassis_front's
        `lca_L` become Frames of kind `through` (origin the front pickup's
        variables, toward the rear's), and the housing planes on the axis
        become Offset frames of `axis`, so a moved pickup tilts all of them.
        It writes corner-through.json; both runs record every such frame's
        Z before and after the +5 mm (`frames`).
gui     the same +5 mm through the Variables panel (item_input) in a
        WINDOWED instance (tools/headless-preview.sh --gui Q) that has
        opened the corner's saved project, then back.
car     in scratch/fs_ev/prestudy/car.lob (a copy of car.lob): a project
        variable nothing reads (the floor of SyncProjectScope), then one the
        frame part's first path reads (the ceiling), each set twice (the
        first edit after a baked open, then a second).
        `car --only ceiling` is the driver tools/profile.sh --app runs.
report  writes scratch/fs_ev/prestudy-skeleton.md from the JSON the modes
        left in scratch/fs_ev/prestudy/.

Nothing here writes outside scratch/fs_ev/prestudy/ (and the report).
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "python"))
from lobole.client import Client  # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")
PRE = os.path.join(OUT, "prestudy")
SRC_CORNER = os.path.join(OUT, "corner_on_suspension.lob")
SRC_CAR = os.path.join(OUT, "car.lob")
CORNER = os.path.join(PRE, "corner.lob")
CORNER_BUILT = os.path.join(PRE, "corner_skeleton.lob")
CAR = os.path.join(PRE, "car.lob")

ASM = "susp_front"
LCA = "lca_FL"
TABS = {"lca_f": "tab_lca_f_FL", "lca_r": "tab_lca_r_FL"}
CHASSIS = "chassis_front"
CHASSIS_FRAME = "lca_L"           # the revolute's chassis-side Frame
POINTS = ("lca_f", "lca_r", "lbj")
MOVED = "hp_f_lca_f_z"            # the inboard pickup moved
STEP_MM = 5.0

# What the generator (fs_suspension.py, fs_frame.py, stage_suspension.py)
# derives from the front inboard lower pickup, beside lca_FL and its tab:
# the parts and records that should move with it, and why.
PYTHON_DEPENDS = [
    ("lca_FL", "part", "legs, housings, bolt rooms, blades from the three "
     "wishbone points (fs_suspension.py: wishbones)"),
    ("tab_lca_f_FL", "part", "its ears at the pickup on the pivot axis, "
     "notched for the leg (leg_notches) and coped to the frame member it is "
     "welded to (nearest_tube)"),
    ("chassis_front", "part", "the member the tab is welded to "
     "(fs_frame.py: the node beside the pickup) and the Frame `lca_L` the "
     "wishbone's revolute names"),
    ("ISO 12240-1 GE 12 E (lca_f FL outer)", "occurrence",
     "the spherical bearing's outer ring, fastened to lca_FL at the pickup "
     "by a mate with literal offsets"),
    ("GE 12 E inner ring, M12x55 bolt, washer, nut (lca_f FL)", "occurrence",
     "the joint's hardware, fastened to the tab at the pickup"),
    ("pushrod clevis on lca_FL", "feature", "its neck reaches the nearer "
     "leg's axis (fs_suspension.py: `pushrod clevis`)"),
    ("revolute `lca_L` axis", "mate", "the pivot axis lca_f -> lca_r"),
    ("susp_f_* motion numbers (rc height, anti, kpi...)", "variables",
     "measured by stage_suspension.py's motion studies, written as literals"),
    ("motion studies front-heave/roll/travel", "assembly",
     "their stored results are of the old geometry"),
]


def L(v):
    return [float(c) for c in v]


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


# ---------------------------------------------------------------------------
# measuring
class Meter:
    """Wall and app-CPU time around a call: the app's pid from ping, its
    utime+stime (every thread) from /proc."""

    def __init__(self, d):
        self.d = d
        self.pid = d.call("ping")["pid"]
        self.tick = os.sysconf("SC_CLK_TCK")

    def cpu(self):
        with open(f"/proc/{self.pid}/stat") as f:
            fields = f.read().rsplit(")", 1)[1].split()
        return (int(fields[11]) + int(fields[12])) / self.tick

    def time(self, fn):
        c0, t0 = self.cpu(), time.perf_counter()
        r = fn()
        return r, {"wall_s": round(time.perf_counter() - t0, 3),
                   "cpu_s": round(self.cpu() - c0, 3)}


def hashes(d):
    r = d.call("input_hashes")
    return {str(x["id"]): x.get("input_hash") for x in r["documents"]}


def doc_names(d):
    return {str(p["id"]): p["name"] for p in d.call("list_parts")["parts"]}


def placements(d, asm=ASM):
    d.call("set_active_part", part=asm)
    occ = d.call("list_occurrences")["occurrences"]
    return {f'{o["id"]}:{o["name"]}': L(o["transform"]["position"]) +
            L(o["transform"]["orientation"]) for o in occ}


def bodies(d, part):
    st = d.call("get_state", part=part)
    return {f'{b.get("name")}#{b.get("created_by")}':
            {"volume_mm3": round(b.get("volume_mm3", 0.0), 1),
             "bbox_min": [round(x, 3) for x in b.get("bbox_min", [])],
             "bbox_max": [round(x, 3) for x in b.get("bbox_max", [])]}
            for b in st.get("bodies", [])}


def broken(d, part):
    st = d.call("get_state", part=part)
    return [{"id": f["id"], "name": f.get("name"), "error": f["error"]}
            for f in st.get("features", []) if f.get("error")]


def snapshot(d):
    return {"hashes": hashes(d), "placements": placements(d),
            "lca_bodies": bodies(d, LCA)}


def diff(before, after, names):
    h0, h1 = before["hashes"], after["hashes"]
    changed = sorted(names.get(k, k) for k in h1 if h0.get(k) != h1[k])
    moved = {}
    for k, p1 in after["placements"].items():
        p0 = before["placements"].get(k)
        if p0 is None:
            continue
        dp = float(np.linalg.norm(np.subtract(p1[:3], p0[:3])))
        # q and -q are one rotation
        dq = float(min(np.linalg.norm(np.subtract(p1[3:], p0[3:])),
                       np.linalg.norm(np.add(p1[3:], p0[3:]))))
        if dp > 1e-6 or dq > 1e-9:
            moved[k] = {"dpos_mm": round(dp, 4),
                        "dpos": [round(x, 4) for x in
                                 np.subtract(p1[:3], p0[:3])],
                        "dquat": round(dq, 6)}
    lb = {}
    for k, b1 in after["lca_bodies"].items():
        b0 = before["lca_bodies"].get(k)
        if b0 is None or b0 != b1:
            lb[k] = {"before": b0, "after": b1}
    return {"documents_changed": changed, "occurrences_moved": moved,
            "lca_bodies_changed": lb}


def edit_record(d, meter, names, label, fn, before):
    r, t = meter.time(fn)
    regen = (r or {}).get("regen") if isinstance(r, dict) else None
    # the assembly as SyncProjectScope left it, then after an explicit solve
    after_sync = snapshot(d)
    solve, ts = meter.time(lambda: d.call("solve_assembly"))
    after_solve = snapshot(d)
    rec = {"label": label, "time": t, "regen": regen,
           "project_regen": (r or {}).get("project_regen")
           if isinstance(r, dict) else None,
           "after_sync": diff(before, after_sync, names),
           "solve_time": ts,
           "solve": {k: solve.get(k) for k in
                     ("errored_mates", "placed_by_mates",
                      "placed_by_transform", "held_apart_mates")},
           "after_solve": diff(before, after_solve, names),
           "lca_broken": broken(d, LCA),
           "unsatisfied": [{k: m.get(k) for k in
                            ("id", "name", "status", "error", "residual_mm")}
                           for m in solve.get("mates", [])
                           if m.get("status") not in ("satisfied",
                                                      "holding")]}
    return rec, after_solve


# ---------------------------------------------------------------------------
# corner: build the skeleton
def features(d, part):
    return {f["id"]: f for f in d.call("get_state", part=part)["features"]}


def add(d, feature):
    r = d.call("add_feature", feature=feature)
    failed = (r.get("regen") or {}).get("failed")
    if failed:
        raise SystemExit(f"{feature.get('name')}: {failed}")
    return r["id"]


def frame_spec(name, origin_expr, origin, z, x):
    return {"type": "Frame", "name": name, "kind": "explicit",
            "origin": L(origin), "origin_expr": origin_expr,
            "z_axis": L(z), "x_axis": L(x)}


def euler_xyz_deg(r):
    """Rx(a) Ry(b) Rz(c) = r, the order an Offset Frame applies."""
    b = math.asin(max(-1.0, min(1.0, r[0, 2])))
    a = math.atan2(-r[1, 2], r[2, 2])
    c = math.atan2(-r[0, 1], r[0, 0])
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def frame_matrix(origin, z, x):
    z = unit(z)
    x = np.asarray(x, float) - np.dot(x, z) * z
    x = unit(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, origin
    return m


def through_spec(name, origin_p, toward_p, origin, x):
    """A Frame through two pickups' variables, X to a point rigid with the
    first (its baked X): stage 1's pivot axis."""
    return {"type": "Frame", "name": name, "kind": "through",
            "origin": L(origin), "origin_expr": [var(origin_p, i)
                                                 for i in range(3)],
            "toward": [0.0, 0.0, 0.0],
            "toward_expr": [var(toward_p, i) for i in range(3)],
            "beside": [0.0, 0.0, 0.0],
            "beside_expr": offset_expr(origin_p, 100.0 * unit(x))}


def var(p, i):
    return f"hp_f_{p}_{'xyz'[i]}"


def offset_expr(p, delta):
    """The pickup p's variables plus a literal offset: a point that moves
    rigidly with p (its direction from p cannot follow anything)."""
    return [f"{var(p, i)} + ({delta[i]:.9g})" for i in range(3)]


def build_corner(d, log, through=False):
    F = features(d, LCA)
    by_name = {f.get("name"): f for f in F.values()}
    axis_f = by_name["axis"]
    bj_f = by_name["bj"]
    pv_axis = unit(axis_f["z_axis"])
    # the three points as the bake has them: the pivot frame's origin, the
    # rear housing's sketch centre (its 18 mm ring is centred), the ball
    # joint frame's origin
    hr = by_name["housing lca_r sketch"]["plane"]
    hr_w = by_name["housing lca_r"]["distance"]
    P = {"lca_f": np.array(axis_f["origin"], float),
         "lca_r": np.array(hr["origin"], float) +
         unit(hr["normal"]) * hr_w / 2,
         "lbj": np.array(bj_f["origin"], float)}
    log["points"] = {k: L(v) for k, v in P.items()}

    # --- project variables ---------------------------------------------
    for p, v in P.items():
        for i in range(3):
            d.call("set_variable", name=var(p, i), expression=f"{v[i]:.6f}",
                   comment=f"front-left {p} hardpoint, car frame mm "
                   "(prestudy_skeleton.py, from the baked lca_FL)")
    # --- the skeleton part ---------------------------------------------
    d.call("add_part", name="Skeleton")
    skel = {}
    for p in POINTS:
        z = pv_axis if p != "lbj" else unit(bj_f["z_axis"])
        x = unit(axis_f["x_axis"]) if p != "lbj" else unit(bj_f["x_axis"])
        skel[p] = add(d, frame_spec(p, [var(p, i) for i in range(3)], P[p],
                                    z, x))
    log["skeleton_frames"] = skel

    # --- lca_FL on the variables ---------------------------------------
    d.call("set_active_part", part=LCA)
    keep = {axis_f["id"], bj_f["id"]}
    ids = sorted(F)
    old = [F[i] for i in ids if i not in keep]
    d.call("batch", calls=[{"method": "delete_feature",
                            "params": {"feature_id": f["id"]}}
                           for f in reversed(old)])
    # the two frames that stay (the revolute names `axis` by id) on the
    # variables
    for f, p in ((axis_f, "lca_f"), (bj_f, "lbj")):
        spec = {k: v for k, v in f.items()
                if k in ("type", "name", "kind", "origin", "z_axis",
                         "x_axis")}
        spec["origin_expr"] = [var(p, i) for i in range(3)]
        if through and f is axis_f:  # the pivot axis on both pickups
            spec = through_spec("axis", "lca_f", "lca_r", P["lca_f"],
                                axis_f["x_axis"])
        d.call("modify_feature", feature_id=f["id"], feature=spec)
    axis_m = frame_matrix(P["lca_f"], pv_axis, axis_f["x_axis"])
    # leg lengths as part variables
    for leg in ("lca_f", "lca_r"):
        d.call("set_variable", scope="part", name=f"{leg}_len",
               expression="sqrt(" + " + ".join(
                   f"({var('lbj', i)} - {var(leg, i)})^2" for i in range(3))
               + ")", comment="pivot to ball joint (prestudy)")
    newid = {}

    def nearest(o):
        return min(POINTS, key=lambda p: np.linalg.norm(o - P[p]))

    # a Frame per sketch (its plane, rigid with the nearest pickup), first
    sk_frame = {}
    for f in old:
        if f["type"] != "Sketch" or not f["name"].startswith(
                ("housing", "leg")):
            continue
        pl = f["plane"]
        o = np.array(pl["origin"], float)
        p = nearest(o)
        name = f["name"].replace(" sketch", "") + " plane"
        if through and f["name"].startswith("housing") and p != "lbj":
            # a housing on the pivot axis: an Offset of `axis`, so it turns
            # with it (its place in the axis frame, from the bake)
            rel = np.linalg.inv(axis_m) @ frame_matrix(o, pl["normal"],
                                                       pl["uAxis"])
            sk_frame[f["id"]] = add(d, {
                "type": "Frame", "name": name, "kind": "offset",
                "parent_id": axis_f["id"], "offset": L(rel[:3, 3]),
                "rotation_deg": euler_xyz_deg(rel[:3, :3])})
            continue
        sk_frame[f["id"]] = add(d, frame_spec(
            name, offset_expr(p, o - P[p]), o, pl["normal"], pl["uAxis"]))
    log["sketch_frames"] = {str(k): v for k, v in sk_frame.items()}
    # then everything again, in order: sketches on their frames, leg paths
    # on expressions, the rest (the pushrod clevis) baked as it was
    for f in old:
        spec = {k: v for k, v in f.items()
                if k not in ("id", "error", "index", "status", "bodies",
                             "created", "warnings", "suppressed")}
        for ref in ("sketch_id", "path_id", "target_id", "tool_id"):
            if ref in spec:
                spec[ref] = newid[spec[ref]]
        if f["id"] in sk_frame:
            spec["plane_ref"] = sk_frame[f["id"]]
        if f["type"] == "Curve3D" and f["name"].startswith("leg "):
            leg = f["name"].split()[1]
            a, b = (np.array(q, float) for q in f["points"])
            ka = float(np.linalg.norm(a - P[leg]))
            kb = float(np.linalg.norm(b - P["lbj"]))
            u = [f"({var('lbj', i)} - {var(leg, i)})/{leg}_len"
                 for i in range(3)]
            spec["points_expr"] = [
                [f"{var(leg, i)} + {u[i]}*{ka:.9g}" for i in range(3)],
                [f"{var('lbj', i)} - {u[i]}*{kb:.9g}" for i in range(3)]]
        if f["type"] == "Frame" and f["name"] == "prl":
            pass  # the pushrod's pickup: not a moved point, stays baked
        newid[f["id"]] = add(d, spec)
    log["lca_new_ids"] = {str(k): v for k, v in newid.items()}

    # --- the revolute's chassis side on the same variables --------------
    C = {f.get("name"): f for f in features(d, CHASSIS).values()}
    cf = C[CHASSIS_FRAME]
    d.call("set_active_part", part=CHASSIS)
    spec = {k: v for k, v in cf.items()
            if k in ("type", "name", "kind", "origin", "z_axis", "x_axis")}
    spec["origin_expr"] = [var("lca_f", i) for i in range(3)]
    if through:
        spec = through_spec(CHASSIS_FRAME, "lca_f", "lca_r", P["lca_f"],
                            cf["x_axis"])
        if np.dot(unit(cf["z_axis"]), P["lca_r"] - P["lca_f"]) < 0:
            # its Z points away from lca_r: toward the mirror of lca_r
            spec["toward_expr"] = [
                f"2*{var('lca_f', i)} - {var('lca_r', i)}" for i in range(3)]
    d.call("modify_feature", feature_id=cf["id"], feature=spec)

    # --- the tabs: a Frame at the pickup, placed by mates ---------------
    tab_frame = {}
    for p, tab in TABS.items():
        d.call("set_active_part", part=tab)
        tab_frame[p] = add(d, frame_spec("pickup", ["", "", ""], P[p],
                                         pv_axis, axis_f["x_axis"]))
    d.call("set_active_part", part=ASM)
    occ = {o["name"]: o for o in d.call("list_occurrences")["occurrences"]}
    so = d.call("add_occurrence", part="Skeleton")["id"]
    d.call("set_occurrence_fixed", id=so, fixed=True)
    mates = {}
    for p, tab in TABS.items():
        oid = occ[tab]["id"]
        d.call("set_occurrence_fixed", id=oid, fixed=False)
        r = d.call("add_mate", type="fastened", name=f"skeleton {p}",
                   flipped=False,
                   a={"occurrence": so, "frame": skel[p]},
                   b={"occurrence": oid, "frame": tab_frame[p]})
        mates[p] = r.get("id")
    log["skeleton_occurrence"] = so
    log["tab_mates"] = mates
    log["solve_after_build"] = {
        k: v for k, v in d.call("solve_assembly").items()
        if k in ("errored_mates", "placed_by_mates", "placed_by_transform")}


def pivot_frames(d):
    """Z of every frame that should carry the pivot axis: lca_FL's `axis`
    and housing planes, chassis_front's `lca_L`."""
    out = {}
    for part, pred in ((LCA, lambda n: n == "axis" or n.startswith(
            "housing")), (CHASSIS, lambda n: n == CHASSIS_FRAME)):
        d.call("set_active_part", part=part)
        for f in d.call("get_state")["features"]:
            if f.get("type") == "Frame" and pred(f.get("name", "")):
                fr = d.call("frame", frame=f["id"])
                out[f"{part}/{f['name']}"] = L(fr["z"])
    return out


def tilts(z0, z1):
    return {k: round(math.degrees(math.acos(max(-1.0, min(1.0, float(
        np.dot(unit(z0[k]), unit(z1[k]))))))), 4) for k in z0 if k in z1}


def mode_corner(args):
    os.makedirs(PRE, exist_ok=True)
    if os.path.exists(CORNER):
        shutil.rmtree(CORNER)
    shutil.copytree(SRC_CORNER, CORNER)
    d = Client(args.port, timeout=3600)
    meter = Meter(d)
    log = {}
    r, log["open_time"] = meter.time(
        lambda: d.call("open_project", path=CORNER))
    names = doc_names(d)
    log["baked"] = snapshot(d)
    log["through"] = bool(args.through)
    _, log["build_time"] = meter.time(
        lambda: build_corner(d, log, through=args.through))
    names = doc_names(d)
    log["names"] = names
    base = snapshot(d)
    log["built_vs_baked"] = diff(log["baked"], base, names)
    log["built_lca_volume"] = sum(b["volume_mm3"] for b in
                                  base["lca_bodies"].values())
    log["baked_lca_volume"] = sum(b["volume_mm3"] for b in
                                  log["baked"]["lca_bodies"].values())
    d.call("set_active_part", part=ASM)
    log["skeleton_bom_rows"] = [
        {k: r.get(k) for k in ("part", "quantity", "source",
                               "unit_mass_g")}
        for r in d.call("bom")["rows"] if r.get("part") == "Skeleton"]
    d.call("save_project", path=CORNER_BUILT)
    v0 = next(p["value"] for p in d.call("list_variables")["variables"]
              if p["name"] == MOVED)
    log["moved"] = {"name": MOVED, "from": v0, "to": v0 + STEP_MM}
    edits = []
    z_before = pivot_frames(d)
    rec, s1 = edit_record(d, meter, names, f"{MOVED} +{STEP_MM} mm "
                          "(set_variable)",
                          lambda: d.call("set_variable", name=MOVED,
                                         expression=f"{v0 + STEP_MM:.6f}"),
                          base)
    rec["frame_tilt_deg"] = tilts(z_before, pivot_frames(d))
    edits.append(rec)
    rec, s2 = edit_record(d, meter, names, f"{MOVED} back (set_variable)",
                          lambda: d.call("set_variable", name=MOVED,
                                         expression=f"{v0:.6f}"), s1)
    rec["round_trip"] = diff(base, s2, names)
    edits.append(rec)
    # the same edit again: the regeneration cache is warm now
    rec, s3 = edit_record(d, meter, names, f"{MOVED} +{STEP_MM} mm again",
                          lambda: d.call("set_variable", name=MOVED,
                                         expression=f"{v0 + STEP_MM:.6f}"),
                          s2)
    edits.append(rec)
    d.call("set_variable", name=MOVED, expression=f"{v0:.6f}")
    d.call("set_active_part", part=ASM)
    d.call("solve_assembly")
    s4 = snapshot(d)
    # the bearing's outer ring is fastened to lca_FL by a mate with literal
    # offsets (the pickup's coordinates): bound to the variables, the joint's
    # loop closes again (a mate's offsets take expressions today)
    m = next(m for m in d.call("list_mates")["mates"]
             if m.get("name") == "lca_f FL outer")
    d.call("set_mate", id=m["id"], dx_expr=var("lca_f", 0),
           dy_expr=var("lca_f", 1), offset_expr=var("lca_f", 2))
    log["bound_mate"] = m["id"]
    rec, _ = edit_record(d, meter, names, f"{MOVED} +{STEP_MM} mm, the "
                         "outer ring's mate offsets on the variables",
                         lambda: d.call("set_variable", name=MOVED,
                                        expression=f"{v0 + STEP_MM:.6f}"),
                         s4)
    edits.append(rec)
    d.call("set_variable", name=MOVED, expression=f"{v0:.6f}")
    d.call("solve_assembly")
    log["edits"] = edits
    log["base"] = base
    out = "corner-through.json" if args.through else "corner.json"
    json.dump(log, open(os.path.join(PRE, out), "w"), indent=1)
    print(json.dumps({e["label"]: e["time"] for e in edits}, indent=1))
    print(json.dumps({"frame_tilt_deg": edits[0]["frame_tilt_deg"],
                      "unsatisfied": edits[0]["unsatisfied"],
                      "lca_broken": edits[0]["lca_broken"]}, indent=1))


# ---------------------------------------------------------------------------
# gui: the same edit through the Variables panel
def find_var_input(d, name):
    """The Variables panel's expression field of `name` (ui_items)."""
    items = d.call("ui_items", ref="Variables", depth=8).get("items", [])
    row = [i for i in items if name in (i.get("label") or "")]
    return items, row


def mode_gui(args):
    d = Client(args.port, timeout=3600)
    meter = Meter(d)
    log = {}
    d.call("open_project", path=CORNER_BUILT)
    names = doc_names(d)
    v0 = next(p["value"] for p in d.call("list_variables")["variables"]
              if p["name"] == MOVED)
    base = snapshot(d)
    d.call("set_active_part", part="Skeleton")
    d.call("focus_panel", name="Variables")
    for _ in range(3):
        d.call("ping")
    ref = args.ref or f"Variables/##expr_P_{MOVED}"
    log["ref"] = ref

    def ui_edit(value):
        r = d.call("item_input", ref=ref, value=f"{value:.6f}")
        # the panel commits on the next frame: wait until the value lands
        t0 = time.time()
        while time.time() - t0 < 600:
            v = next(p["value"] for p in
                     d.call("list_variables")["variables"]
                     if p["name"] == MOVED)
            if abs(v - value) < 1e-6:
                return r
        raise SystemExit("the Variables panel edit never landed")

    rec, s1 = edit_record(d, meter, names, f"{MOVED} +{STEP_MM} mm "
                          "(Variables panel)",
                          lambda: ui_edit(v0 + STEP_MM), base)
    rec2, s2 = edit_record(d, meter, names, f"{MOVED} back (Variables panel)",
                           lambda: ui_edit(v0), s1)
    rec2["round_trip"] = diff(base, s2, names)
    log["edits"] = [rec, rec2]
    json.dump(log, open(os.path.join(PRE, "gui.json"), "w"), indent=1)
    print(json.dumps({e["label"]: e["time"] for e in log["edits"]},
                     indent=1))


def idle_rate(meter, span_s=2.0):
    """The app's CPU seconds per second while nothing is asked of it (a
    window draws frames even then)."""
    c0 = meter.cpu()
    time.sleep(span_s)
    return (meter.cpu() - c0) / span_s


def settle(meter, base, quiet_s=1.5, cap_s=300):
    """Wall and CPU until the app is back at its idle rate `base` for
    quiet_s (a background tessellation job finished), less the idle the
    window spends anyway."""
    c0, t0 = meter.cpu(), time.perf_counter()
    last, idle = c0, 0.0
    while time.perf_counter() - t0 < cap_s:
        time.sleep(0.25)
        c = meter.cpu()
        idle = idle + 0.25 if c - last <= 0.25 * max(1.5 * base, 0.05) \
            else 0.0
        last = c
        if idle >= quiet_s:
            break
    wall = time.perf_counter() - t0 - idle
    return {"wall_s": round(wall, 3),
            "cpu_s": round(meter.cpu() - c0 - base * (wall + idle), 3)}


def mode_gui_car(args):
    """A project variable nothing reads, edited in the Variables panel of a
    windowed instance with the car's top assembly on screen: what the
    window costs beside SyncProjectScope."""
    d = Client(args.port, timeout=3600)
    meter = Meter(d)
    log = {}
    _, log["open"] = meter.time(lambda: d.call("open_project", path=CAR))
    d.call("set_variable", name="prestudy_unread", expression="10",
           comment="read by nothing (prestudy_skeleton.py)")
    top = args.asm or "Car"
    _, log["activate"] = meter.time(lambda: d.call("set_active_part",
                                                   part=top))
    base = idle_rate(meter)
    log["activate_settle"] = settle(meter, base)
    base = log["idle_cpu_per_s"] = idle_rate(meter)
    d.call("focus_panel", name="Variables")
    runs = []
    for v in (11.0, 12.0):
        _, t = meter.time(lambda: d.call(
            "item_input", value=f"{v}",
            ref="//Variables/###vars_table/"
                "###var_expr_project_prestudy_unread"))
        t2 = settle(meter, base)
        runs.append({"edit": f"unread variable = {v} (Variables panel, "
                     f"{top} on screen)", "call": t, "until_idle": t2})
        print(runs[-1])
    log["runs"] = runs
    json.dump(log, open(os.path.join(PRE, "gui_car.json"), "w"), indent=1)


# ---------------------------------------------------------------------------
# car: the floor and the ceiling of SyncProjectScope
FRAME_PART = "frame"


def first_path(d):
    parts = [p for p in d.call("list_parts")["parts"]
             if p["type"] == "part"]
    names = [p["name"] for p in parts]
    cand = [n for n in names if n == FRAME_PART] or \
        [n for n in names if "frame" in n.lower()]
    for n in cand:
        for f in d.call("get_state", part=n)["features"]:
            if f["type"] == "Curve3D":
                return n, f
    raise SystemExit(f"no frame part with a path among {cand}")


def mode_car(args):
    d = Client(args.port, timeout=3600)
    meter = Meter(d)
    out_path = os.path.join(PRE, f"car-{args.only}.json" if args.only
                            else "car.json")
    log = {}
    if not args.no_open:
        if not args.only or not os.path.exists(CAR):
            if os.path.exists(CAR):
                shutil.rmtree(CAR)
            shutil.copytree(SRC_CAR, CAR)
        _, log["open_time"] = meter.time(
            lambda: d.call("open_project", path=CAR))
    parts = d.call("list_parts")["parts"]
    log["documents"] = {t: sum(1 for p in parts if p["type"] == t)
                        for t in sorted({p["type"] for p in parts})}
    runs = log.setdefault("runs", [])
    if args.only in (None, "floor"):
        for k, v in enumerate((1.0, 2.0, 3.0)):
            r, t = meter.time(lambda: d.call(
                "set_variable", name="prestudy_unread", expression=str(v),
                comment="read by nothing (prestudy_skeleton.py)"))
            runs.append({"edit": f"unread variable, edit {k + 1}",
                         "time": t})
            print(runs[-1])
    if args.only in (None, "ceiling"):
        part, f = first_path(d)
        log["ceiling_feature"] = {"part": part, "id": f["id"],
                                  "name": f.get("name")}
        x0 = float(f["points"][0][0])
        d.call("set_variable", name="prestudy_node_x",
               expression=f"{x0:.6f}",
               comment=f"the first point of {part}'s path "
               f"'{f.get('name')}' (prestudy_skeleton.py)")
        d.call("set_active_part", part=part)
        spec = {k: v for k, v in f.items()
                if k not in ("id", "error", "index", "status", "bodies",
                             "created", "warnings", "suppressed")}
        pe = [["", "", ""] for _ in f["points"]]
        pe[0][0] = "prestudy_node_x"
        spec["points_expr"] = pe
        r, t = meter.time(lambda: d.call("modify_feature",
                                         feature_id=f["id"], feature=spec))
        runs.append({"edit": f"bind {part} '{f.get('name')}' point 0 x",
                     "time": t, "regen": summary(r.get("regen"))})
        print(runs[-1])
        # each a value not seen before: a value seen before is a hit in the
        # regeneration cache, which keeps earlier results by their key
        for k, dx in enumerate((STEP_MM, 2 * STEP_MM, 3 * STEP_MM)):
            r, t = meter.time(lambda: d.call(
                "set_variable", name="prestudy_node_x",
                expression=f"{x0 + dx:.6f}"))
            runs.append({"edit": f"variable the frame's first path reads, "
                         f"edit {k + 1} (x0+{dx:g})",
                         "time": t, "regen": summary(r.get("regen"))})
            print(runs[-1])
    json.dump(log, open(out_path, "w"), indent=1)


def summary(regen):
    if not isinstance(regen, dict):
        return regen
    return {k: regen.get(k) for k in ("ms", "executed", "cached", "failed",
                                     "rebuilt", "features")
            if k in regen}



# ---------------------------------------------------------------------------
# report
# Why each thing that did not follow did not: the relation the app lacks
# (the gap numbers are docs/plans/skeleton-modelling.md's "What is missing").
BLOCKERS = [
    ("lca_FL housings, bolt rooms, the revolute's axis",
     "orientation stays: a Frame's axes are literal directions and the "
     "expression language has no atan/acos/vector, so 'Z from lca_f toward "
     "lca_r' cannot be written (gap 1). 5 mm up at lca_f tilts the pivot "
     "axis by {tilt:.2f} deg; the housings and the revolute keep the old "
     "one."),
    ("lca_FL leg blades",
     "the blade's in-plane direction (toward its pivot) is a literal X on "
     "its Frame (gap 1)."),
    ("GE 12 E outer ring (lca_f FL outer)",
     "fastened to lca_FL's ORIGIN with the pickup's coordinates as literal "
     "offsets; the connector should name the housing's Frame, and set_mate "
     "cannot change a mate's connectors (re-anchoring = remove + add, a new "
     "id). The app says so itself: the joint's loop `Swivel` does not close "
     "(off by {swivel:.3f} mm). Binding the mate's dx/dy/offset to the "
     "variables closes it (shown as the last corner edit)."),
    ("revolute `lca_L` (chassis_front <-> lca_FL)",
     "could not be re-anchored to the skeleton: mate 46 is named by two "
     "relations (heave, roll), three motion studies and five "
     "configurations, and a new mate is a new id. Worked round by putting "
     "chassis_front's Frame `lca_L` on the variables (its origin; its axis "
     "is literal, gap 1)."),
    ("tab_lca_f_FL's shape",
     "the tab moves rigidly with its mate; its leg notch and its cope to "
     "the frame member are baked booleans against literal tools. Nothing "
     "says it now stands 5 mm off its tube: no joint mate between the tab "
     "and the member exists to answer held_apart (stage 7.2's weld mates)."),
    ("chassis_front member under the tab",
     "the frame's members are literal bent paths from fs_frame.py; no "
     "variable reaches them (stage 7.2)."),
    ("pushrod clevis on lca_FL",
     "kept baked (its prl point is not a skeleton point); its neck reaches "
     "a leg that moved (sub-mm here)."),
    ("susp_f_* motion numbers, motion study results",
     "literals written by stage_suspension.py; the assembly's input hash "
     "changed, so results keyed on it read stale, but nothing re-measures "
     "(Python's, marked in skeleton.json/--stale by the plan)."),
    ("Skeleton in the BOM",
     "a part with no body, placed so its Frames can be mated to, is a BOM "
     "row of its own: {bom} (gap 3)."),
    ("Skeleton and chassis_front input hashes",
     "unchanged though their Frames moved: a part's input hash covers its "
     "bodies (tolerances, print process), not its datums. Anything keyed on "
     "it (a Derived's content key over datums, stage 2) must add them."),
]

APP_ISSUES = [
    ("SyncProjectScope does not re-solve an assembly whose parts moved a "
     "mate's connector",
     "An assembly is solved again only when its OWN expressions changed "
     "(assembly::EvaluateExprs). A project variable that moves a Frame a "
     "fastened mate names leaves the occurrence where it was until the next "
     "solve_assembly, tab activation or assembly edit, offscreen and in the "
     "window alike (the corner's tab moved only after solve_assembly; once "
     "the outer ring's mate read a variable, the same edit moved it at "
     "once). Repro (any instance):\n\n"
     "```\nset_variable px=0; part A: Frame site origin_expr [px,'',''];\n"
     "part B: Frame seat + Cylinder; assembly: A fixed, B fastened "
     "site<->seat (flipped false)\nset_variable px=25 -> B at [0,0,0]; "
     "solve_assembly -> B at [25,0,0]\n```"),
    ("A project-variable edit in the window re-meshes every part of the "
     "assembly on screen",
     "SyncProjectScope ends with `syncedDocumentVersion = UINT64_MAX`, so "
     "the assembly renderer drops every cached part: the corner (92 parts, "
     "270 bodies) re-meshed in ~1 s on 8 threads for an edit that changed "
     "two bodies; the car (500 parts, 2192 bodies) in 4.5-5.5 s for a "
     "variable NOTHING reads."),
    ("A project-variable edit autosaves every document",
     "after one edit of an unread variable the window autosaved all 450 "
     "part documents of the car."),
    ("A baked part's input hash changes on its first regeneration",
     "in the window, chassis_front (opened from bake) changed its hash on "
     "the first edit that reached its Frame `lca_L`, and kept the new hash "
     "when the value went back: the rebuilt bodies hash differently from "
     "the baked ones, though only a datum moved. Offscreen, where the build "
     "had already regenerated it, the same edits left its hash alone. "
     "Results keyed on the hash (a study, a requirement) read stale after "
     "the first regeneration of an opened project."),
    ("set_active_part 'Car' in a windowed instance answered after ~5 min",
     "with no log line and no watchdog stall report, on a loaded machine "
     "(another car build running). Not investigated here."),
]


def _fold_profile(path):
    import collections
    import re
    samples, cur = [], None
    for line in open(path, errors="replace"):
        if line.strip() and not line.startswith(("\t", " ")):
            cur = []
            samples.append((line.split()[1], cur))
        elif line.strip() and cur is not None:
            m = re.match(r"\s*[0-9a-f]+ (.*?)(\+0x[0-9a-f]+)? \(", line)
            if m:
                cur.append(m.group(1))
    if not samples:
        return None
    main = collections.Counter(t for t, _ in samples).most_common(1)[0][0]
    ms = [st for t, st in samples if t == main]
    keys = ["CopeFeature::Execute", "CADShape::Volume", "PipeFeature::Execute",
            "CurveFeature::Execute", "Document::Regenerate",
            "ui::SyncProjectScope", "ModifyFeatureCommand", "OpenProject"]
    return {"samples": len(samples), "main_share": len(ms) / len(samples),
            "main": {k: sum(1 for st in ms if any(k in f for f in st)) /
                     len(ms) for k in keys}}


def _load(name):
    p = os.path.join(PRE, name)
    return json.load(open(p)) if os.path.exists(p) else None


def _t(t):
    return f"{t['wall_s']:.3f} s / {t['cpu_s']:.2f} s"


def _rpc_table(rt, top=6):
    if not rt:
        return ["(not run)"]
    out = ["| method | calls | total s | slowest s |", "|---|---|---|---|"]
    meth = rt["methods"]
    items = meth.items() if isinstance(meth, dict) else \
        [(m["method"], m) for m in meth]
    rows = []
    for name, m in items:
        if isinstance(m, dict):
            rows.append((name, m.get("n"), m.get("total_s"),
                         m.get("max_s")))
        else:
            rows.append((name, m[0], m[1], m[2]))
    rows.sort(key=lambda r: -(r[2] or 0))
    for r in rows[:top]:
        out.append(f"| {r[0]} | {r[1]} | {r[2]:.2f} | {r[3]:.2f} |")
    return out


def write_report(path):
    C, G, K = _load("corner.json"), _load("gui.json"), _load("car.json")
    KP, GC = _load("car-ceiling.json"), _load("gui_car.json")
    md = ["# Skeleton pre-study: one front corner, and the car",
          "",
          "Written by `generators/fs_ev/prestudy_skeleton.py report` from "
          "the JSON its modes left in scratch/fs_ev/prestudy/ (stage 0 of "
          "docs/plans/skeleton-modelling.md).", ""]
    if C:
        P = {k: np.array(v) for k, v in C["points"].items()}
        a0 = unit(P["lca_r"] - P["lca_f"])
        a1 = unit(P["lca_r"] - (P["lca_f"] + [0, 0, STEP_MM]))
        tilt = math.degrees(math.acos(min(1.0, float(a0 @ a1))))
        e1 = C["edits"][0]
        swivel = next((u["residual_mm"] for u in e1["unsatisfied"]
                       if u["name"] == "Swivel"), float("nan"))
        md += ["## What was built (corner)", "",
               f"- In a copy of corner_on_suspension.lob: project variables "
               f"hp_f_lca_f_*, hp_f_lca_r_*, hp_f_lbj_* (the front-left lower "
               f"wishbone's points) and a part `Skeleton` with an explicit "
               f"Frame on each (origin on the variables, axes literal).",
               "- lca_FL rebuilt on them: its frames `axis` and `bj` kept "
               "(ids the revolute names) with their origins on the "
               "variables; a Frame per sketch (origin = its pickup's "
               "variables + a literal offset, axes literal) under every "
               "housing, bolt room and blade sketch; the two leg paths as "
               "point expressions through part variables lca_f_len, "
               "lca_r_len (sqrt). The pushrod clevis left baked. Volume "
               f"before {C['baked_lca_volume']:.1f} mm3, after "
               f"{C['built_lca_volume']:.1f} mm3.",
               "- tab_lca_f_FL and tab_lca_r_FL unfixed, a Frame `pickup` "
               "added to each, and placed by fastened mates to the "
               "skeleton's Frames (Skeleton placed fixed in susp_front). "
               "chassis_front's Frame `lca_L` (the revolute's other side) "
               "on the same variables.",
               f"- Build: {_t(C['build_time'])} (wall / app CPU); "
               f"open {_t(C['open_time'])}.",
               f"- The edit: {MOVED} {C['moved']['from']:.3f} -> "
               f"{C['moved']['to']:.3f} (front inboard pickup 5 mm up).", "",
               "## Per edit: what followed", "",
               "Documents = input_hashes that changed; moved = occurrences "
               "whose placement changed, after SyncProjectScope alone and "
               "after solve_assembly; lca bodies = lca_FL bodies whose "
               "volume/bbox changed.", ""]
        for src, E in (("rpc", C["edits"]), ("window", (G or {}).get(
                "edits", []))):
            for e in E:
                s0, s1 = e["after_sync"], e["after_solve"]
                md += [f"### {e['label']}", "",
                       f"- time: set_variable/panel {_t(e['time'])}; "
                       f"solve_assembly {_t(e['solve_time'])}",
                       f"- documents changed: {', '.join(s1['documents_changed']) or 'none'}",
                       f"- moved by SyncProjectScope alone: "
                       f"{', '.join(k.split(':', 1)[1] for k in s0['occurrences_moved']) or 'nothing'}",
                       f"- moved after solve_assembly: "
                       + (", ".join(f"{k.split(':', 1)[1]} {v['dpos']}"
                                    for k, v in s1['occurrences_moved'].items())
                          or "nothing"),
                       f"- lca_FL bodies changed: "
                       f"{', '.join(k.split('#')[0] for k in s1['lca_bodies_changed']) or 'none'}",
                       f"- not satisfied after the solve: "
                       + (", ".join(f"{u['name']} ({u['error']})"
                                    for u in e["unsatisfied"]) or "none"),
                       f"- lca_FL features broken: {len(e['lca_broken'])}"]
                if "round_trip" in e:
                    rt = e["round_trip"]
                    md.append(f"- set back, against before the first edit: "
                              f"documents {rt['documents_changed'] or 'none'}, "
                              f"moved {list(rt['occurrences_moved']) or 'none'}, "
                              f"lca bodies {list(rt['lca_bodies_changed']) or 'none'}")
                md.append("")
        md += ["In the window, the first panel edit's tab moved without a "
               "solve only because the snapshot's switch to susp_front was "
               "that assembly's first activation in the session, which "
               "solves; the second, with susp_front already active, did not "
               "move it (the issue below). The window's second edit cost "
               "1.8 s wall / 7.9 s CPU: the re-mesh of all 92 parts.", "",
               "## What Python knows depends on the point, and did not "
               "follow", "",
               "| what | kind | why the generator ties it to lca_f |",
               "|---|---|---|"]
        md += [f"| {a} | {b} | {c} |" for a, b, c in PYTHON_DEPENDS]
        md += ["", "## Why: the feature or missing relation that blocked "
               "each", ""]
        bom = C.get("skeleton_bom_rows") or "(not measured)"
        md += [f"- **{a}**: " + b.format(tilt=tilt, swivel=swivel, bom=bom)
               for a, b in BLOCKERS]
        md.append("")
    md += ["## Car scale", ""]
    if K:
        md += [f"scratch/fs_ev/prestudy/car.lob, a copy of car.lob: "
               f"{K['documents']}; open {_t(K['open_time'])}. Offscreen "
               f"instance, set_variable over RPC (the machine was running "
               f"another car build: wall times vary by ~30%).", "",
               "| edit | wall / app CPU |", "|---|---|"]
        md += [f"| {r['edit']} | {_t(r['time'])} |" for r in K["runs"]]
        if KP:
            md += ["", "The same ceiling edits under tools/profile.sh "
                   "--app (a headless instance):", "",
                   "| edit | wall / app CPU |", "|---|---|"]
            md += [f"| {r['edit']} | {_t(r['time'])} |" for r in KP["runs"]]
        cf = K.get("ceiling_feature", {})
        md += ["", f"The ceiling's path is `{cf.get('name')}` (feature "
               f"{cf.get('id')}, the first) of part `{cf.get('part')}`: "
               "97 bent paths, 97 pipes, 92 copes, all after it in the "
               "chain, so every edit rebuilds the whole frame part. A value "
               "seen before is a hit in the regeneration cache (an earlier "
               "run that alternated x0 and x0+5 answered in 0.08 s), so "
               "each edit above uses a new value.", ""]
    rtc, rtk = _load("corner-rpc-times.json"), _load("car-rpc-times.json")
    md += ["### Split by RPC (tools/rpc-times.py)", "", "Corner mode:", ""]
    md += _rpc_table(rtc)
    md += ["", "Car mode:", ""]
    md += _rpc_table(rtk)
    prof = os.path.join(PRE, "profile", "stacks.txt")
    f = _fold_profile(prof) if os.path.exists(prof) else None
    if f:
        md += ["", "### The ceiling under tools/profile.sh --app", "",
               f"{f['samples']} samples (199 Hz, 32 KiB stacks); the main "
               f"thread holds {100 * f['main_share']:.0f}% of them (the rest "
               "OCC's boolean workers). Share of the main thread's samples "
               "under each frame (inclusive):", ""]
        md += [f"- {k}: {100 * v:.1f}%" for k, v in f["main"].items()]
        md += ["", "The time is the frame part's copes: each re-runs its "
               "booleans (and its volume check, CADShape::Volume) because "
               "the chain hash changed at feature 1. SyncProjectScope's own "
               "pass over the other ~450 parts is the floor above.", ""]
    glog = os.path.join(PRE, "gui_car.log")
    if not GC and os.path.exists(glog):
        import re
        lines = open(glog, errors="replace").read().splitlines()
        md += ["### The window (a variable nothing reads, Car on screen)",
               "", "From the windowed instance's log (scratch/fs_ev/"
               "prestudy/gui_car.log; the run's idle detector was wrong for "
               "a window and was stopped): after each edit of the unread "
               "variable --", ""]
        first = next((i for i, ln in enumerate(lines)
                      if "rpc: item_input" in ln), len(lines))
        for ln in lines[first:]:
            if "rpc: item_input" in ln:
                md.append(f"- {ln[1:9]}: the panel edit")
            m = re.search(r"Tessellation job: (\d+) bodies of (\d+) parts "
                          r"meshed in (\d+) ms on (\d+) threads", ln)
            if m:
                md.append(f"- {ln[1:9]}: every part re-meshed, "
                          f"{m.group(1)} bodies of {m.group(2)} parts in "
                          f"{int(m.group(3)) / 1000:.1f} s on {m.group(4)} "
                          "threads")
            if "Autosaved" in ln:
                md.append(f"- {ln[1:9]}: "
                          f"{ln.split('] ', 2)[-1].split(' to ')[0]}")
        md.append("")
    if GC:
        md += ["### The window (Variables panel, Car on screen)", ""]
        md += [f"- {r['edit']}: call {_t(r['call'])}, until the app is "
               f"idle again {_t(r['until_idle'])}" for r in GC["runs"]]
        md.append("")
    md += ["## App issues found", ""]
    for a, b in APP_ISSUES:
        md += [f"- **{a}.** {b}", ""]
    open(path, "w").write("\n".join(md) + "\n")
    print("wrote", path)


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("corner", "gui", "gui-car", "car",
                                     "report"))
    ap.add_argument("--port", type=int,
                    default=int(os.environ.get("LOBOLE_PORT", "0") or 0))
    ap.add_argument("--only", choices=("floor", "ceiling"))
    ap.add_argument("--no-open", action="store_true")
    ap.add_argument("--through", action="store_true",
                    help="corner: the pivot axis as stage 1's through "
                    "Frames")
    ap.add_argument("--ref")
    ap.add_argument("--asm")
    args = ap.parse_args()
    if args.mode == "corner":
        mode_corner(args)
    elif args.mode == "gui":
        mode_gui(args)
    elif args.mode == "gui-car":
        mode_gui_car(args)
    elif args.mode == "car":
        mode_car(args)
    else:
        write_report(os.path.join(OUT, "prestudy-skeleton.md"))


if __name__ == "__main__":
    main()
