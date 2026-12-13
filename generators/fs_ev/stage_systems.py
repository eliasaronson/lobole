# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The systems round of the Formula Student EV (docs/plans/formula-student-
ev.md): the inverters, the cooling, the LV system, the shutdown circuit's
parts, the dash and the accelerator, the harness.

    tools/nix-run 'python3 generators/fs_ev/stage_systems.py --port <port>'

fs_systems.py lays them out (data), fs_systems_calc.py chose them (numbers);
`build_systems` here builds them into a document's `Systems (car)` assembly
-- fs_car.build_systems calls it, so the car carries them -- and `weld_tabs`
welds every weld-on tab to its frame tube (add_joint, kind weld).

The stage itself runs after the car: it opens scratch/fs_ev/car.lob and
checks the systems there, where everything they could hit is placed --
check_sources (and a `sourced` requirement) on `Systems (car)`,
check_attachment with the frame as the ground restricted to the systems'
parts, the rules' positions as requirements (contained_in the zones the
rules allow), the TSAL's visibility (generator rays), the cooling and LV
numbers -- and writes scratch/fs_ev/systems.json. The clashes are the car
stage's sweep (car.json `clash`), which includes these parts.
"""
import argparse
import json
import math
import os
import shutil
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S                  # noqa: E402
import fs_mount as FM                # noqa: E402
import fs_fit as FIT                 # noqa: E402
import fs_folders as FF  # noqa: E402
import fs_systems as SY              # noqa: E402
import fs_shapes as SH               # noqa: E402
import fs_systems_calc as SC         # noqa: E402
import fs_templates as T             # noqa: E402
import susp_hardware as HW           # noqa: E402
from stage_frame import _StandaloneCtx, _jsonable  # noqa: E402
from lobole import stages            # noqa: E402
from lobole.client import Client     # noqa: E402

ASM = "Systems (car)"


def ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def add(d, feat, what=None):
    return ok(d.call("add_feature", feature=feat),
              what or feat.get("name"))["id"]


def _circle(c, d):
    return {"type": "circle", "center": [float(c[0]), float(c[1])],
            "radius": float(d) / 2.0}


def build_body(d, b):
    """One body of the data model as features; returns its creating
    feature's id."""
    k = b["k"]
    if k == "box":
        return T.box(d, b["name"], {"x": b["x"], "y": b["y"], "z": b["z"]})
    if k == "rev":
        # the profile's plane holds the axis: u = e (r), v = w (z), so
        # its normal is e x w (V = N x U)
        e, w = np.array(b["e"]), np.array(b["w"])
        plane = {"origin": b["a"], "normal": [float(c) for c in
                                              np.cross(e, w)],
                 "uAxis": b["e"]}
        ents = SH.rounded_entities([(r, z) for r, z, _ in b["prof"]],
                                   [rr for _, _, rr in b["prof"]])
        sk = add(d, {"type": "Sketch", "name": b["name"] + " profile",
                     "plane": plane, "entities": ents})
        return add(d, {"type": "Revolve", "name": b["name"],
                       "sketch_id": sk, "axis": {
                           "kind": "custom", "origin": b["a"],
                           "direction": b["w"]},
                       "angle_deg": 360.0, "mode": "new_body"})
    if k == "plate":
        u, n = np.array(b["u"]), np.array(b["n"])
        plane = {"origin": b["o"], "normal": b["n"], "uAxis": b["u"]}
        outline = SH.rounded_entities(b["poly"], b["radii"]) \
            if any(r > 0 for r in b.get("radii") or ()) \
            else T._poly(b["poly"])
        ents = outline + [_circle((a, c), dd) for a, c, dd in b["holes"]]
        for lp in b.get("loops", []):
            ents += T._poly(lp)
        sk = add(d, {"type": "Sketch", "name": b["name"] + " sketch",
                     "plane": plane, "entities": ents})
        fid = add(d, {"type": "Extrude", "name": b["name"],
                      "sketch_id": sk, "distance": b["t"],
                      "mode": "new_body", "end_mode": "blind"})
        # notches: openings that cross the outline, cut through it (a
        # sketch's loop may not cross its outline)
        for k_, cp in enumerate(b.get("cuts") or []):
            o_ = np.asarray(b["o"], float) - n * 0.5
            sk = add(d, {"type": "Sketch",
                         "name": f"{b['name']} notch {k_ + 1}",
                         "plane": {"origin": [float(c) for c in o_],
                                   "normal": b["n"], "uAxis": b["u"]},
                         "entities": T._poly(cp)})
            add(d, {"type": "Extrude", "name": f"{b['name']} notch {k_ + 1}",
                    "sketch_id": sk, "distance": float(b["t"]) + 1.0,
                    "mode": "cut", "end_mode": "blind"})
        # tapped holes: drilled from just off the face the screw enters
        # (a Hole drills along its sketch's -normal), threaded the whole
        # depth (fs_systems.plate)
        for k_, (a_, c_, sz, dp, near) in enumerate(b.get("taps") or []):
            t_ = float(b["t"])
            o_ = np.asarray(b["o"], float) + \
                (n * -0.5 if near else n * (t_ + 0.5))
            nn = -n if near else n
            # (the near face's sketch looks the other way: its v flips, so
            # the hole's b is mirrored with it)
            sk = add(d, {"type": "Sketch",
                         "name": f"{b['name']} tap {k_ + 1}",
                         "plane": {"origin": [float(c) for c in o_],
                                   "normal": [float(c) for c in nn],
                                   "uAxis": b["u"]},
                         "entities": [_circle((a_, -c_ if near else c_),
                                              2.0)]})
            depth = (t_ + 1.0) if dp is None else dp + 0.5
            add(d, {"type": "Hole", "name": f"{b['name']} {sz} tap {k_ + 1}",
                    "hole_kind": "simple", "sketch_id": sk,
                    "depth": depth, "thread_depth": depth,
                    "drill_point_deg": 180.0,
                    "fit": {"thread": sz, "kind": "tapped"}})
        return fid
    if k == "frustum":
        # a loft from its front rectangle to its base (both centred on
        # c = (y, z)), its holes along x through it and their
        # counterbores from the front to a flat seat (fs_safety's IA)
        (x0, x1), (yc, zc) = b["x"], b["c"]
        sks = []
        for x, (w, h) in ((x0, b["front"]), (x1, b["base"])):
            sks.append(add(d, {"type": "Sketch", "name": f"{b['name']} "
                               f"section x {x:.0f}",
                               "plane": T._plane_yz(x),
                               "entities": T._poly([
                                   (yc - w / 2, zc - h / 2),
                                   (yc + w / 2, zc - h / 2),
                                   (yc + w / 2, zc + h / 2),
                                   (yc - w / 2, zc + h / 2)])}))
        lo = add(d, {"type": "Loft", "name": b["name"], "sketch_ids": sks,
                     "mode": "new_body"})
        if b.get("holes"):
            sk = add(d, {"type": "Sketch", "name": b["name"] + " holes",
                         "plane": T._plane_yz(x0 - 1.0),
                         "entities": [_circle((y, z), dd)
                                      for y, z, dd in b["holes"]]})
            add(d, {"type": "Extrude", "name": b["name"] + " holes",
                    "sketch_id": sk, "distance": float(x1 - x0 + 2.0),
                    "mode": "cut", "end_mode": "blind"})
        for k_, (y, z, dd, xs) in enumerate(b.get("counterbores", [])):
            sk = add(d, {"type": "Sketch", "name": f"{b['name']} "
                         f"counterbore {k_ + 1}",
                         "plane": T._plane_yz(x0 - 1.0),
                         "entities": [_circle((y, z), dd)]})
            add(d, {"type": "Extrude", "name": f"{b['name']} counterbore "
                    f"{k_ + 1}", "sketch_id": sk,
                    "distance": float(xs - x0 + 1.0), "mode": "cut",
                    "end_mode": "blind"})
        return lo
    if k == "prism_xz":
        y0, y1 = b["y"]
        ents = T._poly(b["poly"]) + [_circle((a, c), dd)
                                     for a, c, dd in b["holes"]]
        sk = add(d, {"type": "Sketch", "name": b["name"] + " sketch",
                     "plane": T._plane_xz(y1), "entities": ents})
        return add(d, {"type": "Extrude", "name": b["name"],
                       "sketch_id": sk, "distance": float(y1 - y0),
                       "mode": "new_body", "end_mode": "blind"})
    if k == "sweep":
        # a square hollow section (outer and inner half-widths) swept
        # along a bent path: a duct (fs_hv.front_duct)
        pts = [list(map(float, p)) for p in b["pts"]]
        n0 = np.array(pts[1]) - np.array(pts[0])
        n0 /= np.linalg.norm(n0)
        h = np.array([0.0, 0.0, 1.0]) if abs(n0[2]) < 0.8 else \
            np.array([1.0, 0.0, 0.0])
        u0 = np.cross(h, n0)
        u0 /= np.linalg.norm(u0)
        ro, ri = float(b["outer"]), float(b["inner"])
        last = None
        for rb in b.get("rbs", (30.0, 24.0, 20.0, 17.0)):
            try:
                with S.probe_muted(d):
                    cv = add(d, {"type": "Curve3D",
                                 "name": b["name"] + " path",
                                 "kind": "bent_path", "radius": rb,
                                 "points": pts})
                    fid = None
                    # the outer square swept as a body, the inner swept as a
                    # cut (a section of two loops sweeps solid)
                    for tag, r_, mode in (("outer", ro, "new_body"),
                                          ("inner", ri, "cut")):
                        sk = add(d, {"type": "Sketch", "name": b["name"] +
                                     f" section {tag}", "plane": {
                                         "origin": pts[0],
                                         "normal": [float(c) for c in n0],
                                         "uAxis": [float(c) for c in u0]},
                                     "entities": T._poly([(-r_, -r_),
                                                          (r_, -r_),
                                                          (r_, r_),
                                                          (-r_, r_)])})
                        f_ = add(d, {"type": "Sweep", "name": b["name"] +
                                     ("" if tag == "outer" else " bore"),
                                     "profile_id": sk, "path_id": cv,
                                     "frame": "corrected_frenet",
                                     "mode": mode})
                        fid = fid or f_
                b["rb_used"] = rb
                return fid
            except (SystemExit, Exception) as e:   # noqa: BLE001
                last = e
                for ft in reversed(d.call("get_state").get("features",
                                                           [])):
                    if ft.get("name", "").startswith(b["name"]):
                        d.call("delete_feature", feature_id=ft["id"])
        raise SystemExit(f"{b['name']}: no sweep at any radius: {last}")
    if k in ("cyl", "pipe"):
        pts = [b["a"], b["b"]] if k == "cyl" else b["pts"]
        od = 2.0 * b["r"] if k == "cyl" else b["od"]
        wall = (b["r"] - b["ri"] if b.get("ri") else 0.0) if k == "cyl" \
            else b["wall"]
        rb0 = rb = float(b.get("rb", 10.0))
        # the app refuses a bend tighter than the tube's own radius, so the
        # former never goes under it; a path whose corner still does not
        # fit there loses that corner's point (named in the refusal) and
        # starts again at the full former
        rb_min = od / 2.0 + 0.5
        pts = [list(map(float, p)) for p in pts]
        dropped = []
        while True:
            # a former too big for a straight ("incomplete") or a sweep
            # OpenCASCADE cannot make with it: a tighter one, the failed
            # features removed
            cv = None
            try:
                with S.probe_muted(d):
                    cv = add(d, {"type": "Curve3D",
                                 "name": b["name"] + " path",
                                 "kind": "bent_path", "radius": rb,
                                 "points": [[float(v) for v in p]
                                            for p in pts]})
                    f = {"type": "Pipe", "name": b["name"], "path_id": cv,
                         "outer_diameter": float(od), "mode": "new_body"}
                    f["wall_thickness"] = float(wall)
                    fid = add(d, f)
                b["rb_used"] = rb
                break
            except (SystemExit, Exception) as e:   # noqa: BLE001
                msg = str(e)
                fits = ("incomplete" in msg or "sweep failed" in msg or
                        "tighter than the tube" in msg)
                if not fits:
                    raise
                for ft in reversed(d.call("get_state").get("features",
                                                           [])):
                    if ft.get("name") in (b["name"], b["name"] + " path"):
                        d.call("delete_feature", feature_id=ft["id"])
                if rb > rb_min + 1e-6 and "tighter than the tube" not in msg:
                    rb = max(rb / 1.5, rb_min)
                    continue
                # at the tube's own radius: drop the corner it names
                import re
                m = re.search(r"at point (\d+)", msg) or re.search(
                    r"between points (\d+) and (\d+)", msg) or re.search(
                    r"segment (\d+)", msg)
                if not m or len(pts) <= 2 or len(dropped) >= 4:
                    raise
                k_ = int(m.group(1))
                k_ = min(max(k_, 1), len(pts) - 2)
                dropped.append(pts.pop(k_))
                b["points_dropped"] = dropped
                rb = rb0
        # the holes drilled where a screw passes the tube (outside the
        # former's retries: a hole that fails is the body's refusal)
        for k_, (o_, ax, dd, dist) in enumerate(b.get("holes") or ()):
            ax_ = np.asarray(ax, float)
            ax_ = ax_ / np.linalg.norm(ax_)
            u_ = SH.any_perp(ax_)
            sk = add(d, {"type": "Sketch",
                         "name": f"{b['name']} hole {k_ + 1}",
                         "plane": {"origin": [float(c) for c in o_],
                                   "normal": [float(c) for c in ax_],
                                   "uAxis": [float(c) for c in u_]},
                         "entities": [_circle((0.0, 0.0), float(dd))]})
            add(d, {"type": "Extrude", "name": f"{b['name']} hole {k_ + 1}",
                    "sketch_id": sk, "distance": float(dist),
                    "mode": "cut", "end_mode": "blind"})
        return fid
    raise SystemExit(f"unknown body kind {k}")


BUILD_ERRORS = []


def build_part(d, p, log=print):
    d.call("add_part", name=p["name"])
    d.call("set_active_part", part=p["name"])
    if p.get("sheet"):
        ok(d.call("set_sheet_metal_rules", **p["sheet"]), p["name"])
    if p.get("print"):
        proc, mat = p["print"]
        ok(d.call("set_print_process", process=proc, material=mat),
           p["name"])
    fids = []
    for b in p["bodies"]:
        try:
            fids.append(build_body(d, b))
        except (SystemExit, Exception) as e:      # noqa: BLE001
            # a failed body is the receipt's, not the whole build's: undo
            # its half-made features and carry on
            log(f"   error {p['name']} / {b['name']}: {str(e)[:160]}")
            BUILD_ERRORS.append({"part": p["name"], "body": b["name"],
                                 "error": str(e)[:300]})
            st = d.call("get_state")
            for f in reversed(st.get("features", [])):
                if f.get("name", "").startswith(b["name"]):
                    d.call("delete_feature", feature_id=f["id"])
            fids.append(None)
    # the frames routes pass through (Design.frame): a port, a clip's bore
    for f in p.get("frames", []):
        rb = {"bore_mm": f["bore_mm"]}
        for k_ in ("stub_mm", "internal_mm"):
            if f.get(k_) is not None:
                rb[k_] = f[k_]
        add(d, {"type": "Frame", "name": f["name"], "kind": "explicit",
                "origin": f["o"], "z_axis": f["z"], "x_axis": f["x"],
                "route": rb}, f"{p['name']} frame {f['name']}")
    n = len(d.call("get_state")["bodies"])
    calls = [{"method": "set_material",
              "params": {"body": i, "material": p["material"]}}
             for i in range(n)]
    # a body of another material (fs_shapes: `mat`) and every body's look
    # (`look`: set_appearance, never the mass)
    for b, fid in zip(p["bodies"], fids):
        if fid is None:
            continue
        if b.get("mat"):
            calls.append({"method": "set_material", "params": {
                "feature_id": fid, "material": b["mat"]}})
        if b.get("look"):
            calls.append({"method": "set_appearance", "params": dict(
                b["look"], feature_id=fid)})
    if calls:
        d.request("batch", {"calls": calls}, timeout=300.0)
    if p.get("mass_g") and n:
        mp = d.call("mass_properties", part=p["name"])["bodies"]
        split = p.get("mass_split")
        per = [b.get("mass_g") for b in p["bodies"]]
        if split:
            vals = [split.get(b["name"]) for b in p["bodies"]]
        elif all(v for v in per) and len(per) == len(mp):
            vals = per
        else:
            vt = sum(b["volume_mm3"] for b in mp)
            vals = [p["mass_g"] * b["volume_mm3"] / vt for b in mp]
        for i, v in enumerate(vals):
            if v:
                ok(d.call("set_mass_override", body=i, mass_g=float(v)),
                   p["name"] + " mass")
    src = {k: v for k, v in p["source"].items() if not k.startswith("_")}
    ok(d.call("set_part_source", part=p["name"], **src), p["name"] + " src")
    return fids


def make_drawings(d, parts):
    """One drawing per made part whose process takes a drawing (weldment,
    layup, machined, turned): a fast view of it, what check_sources finds
    as the part's output."""
    names = [p["name"] for p in parts if p.get("drawing")]
    if not names:
        return 0
    for nm in names:
        r = d.call("create_drawing", name=f"DWG {nm}")
        dw = r.get("id") or r.get("drawing") or f"DWG {nm}"
        ok(d.call("add_drawing_view", drawing=dw, source=nm,
                  orientation="iso", quality="fast"), f"drawing {nm}")
    return len(names)


def folder_name(gname):
    """The sub-assembly's part name (unique in the document)."""
    return f"Systems: {gname}"


def nut_standard(f):
    """The nut of a recorded fastener, or None."""
    if not f["nut"]:
        return None
    pn = np.array(f["head"]) + np.array(f["axis"]) * f["grip"]
    return f.get("nut_std") or HW.lock_nut(f["size"], pn)[0]


def calls_of(f):
    """The add_fastener calls that place one recorded fastener where it is
    stated: its screw, the washer and nut behind."""
    calls = []
    ax = np.array(f["axis"])
    head = np.array(f["head"])
    calls.append({"method": "add_fastener", "params": {
        "standard": f["std"], "size": f["size"],
        "length": f["length"], "position": f["head"],
        "orientation": HW.quat_z(ax)}})
    if f["washer"] and f["nut"]:
        pw = head + ax * f["grip"]
        calls.append({"method": "add_fastener", "params": {
            "standard": "iso7089", "size": f["size"],
            "position": [float(v) for v in pw],
            "orientation": HW.quat_z(-ax)}})
        pn = pw + ax * SY.WASHER_T[f["size"]]
    elif f["nut"]:
        pn = head + ax * f["grip"]
    else:
        pn = None
    if pn is not None:
        calls.append({"method": "add_fastener", "params": {
            "standard": nut_standard(f), "size": f["size"],
            "position": [float(v) for v in pn],
            "orientation": HW.quat_z(-ax)}})
    return calls


def place_fasteners(d, D, gname):
    """One system's fasteners into the ACTIVE assembly, each through
    fit_fastener where its hole agrees (fs_fit.bolt: the parts it clamps
    are then mated to each other), else placed where it is stated."""
    for f in D["fasteners"]:
        if f.get("group") != gname:
            continue

        def placed(f=f):
            for c in calls_of(f):     # add_fastener runs outside a batch
                r = d.call("add_fastener", **c["params"])
                if isinstance(r, dict) and r.get("error"):
                    raise SystemExit(f"fasteners: {r}")
        FIT.bolt(d, f["head"], -np.array(f["axis"]), f["size"], f["grip"],
                 f["std"], nut_std=nut_standard(f),
                 washer_under_nut=bool(f["washer"] and f["nut"]),
                 fallback=placed, label=f.get("why") or None)


def build_systems(d, D, log=print):
    """Every part of fs_systems.design() as a part, the `Systems (car)`
    assembly placing them (a mirrored part twice: its left at identity and
    its right as transform.mirror), the standard fasteners. Returns
    {part: [creating feature ids]} for the welds."""
    t0 = time.time()
    fids = {}
    for p in D["parts"].values():
        fids[p["name"]] = build_part(d, p, log)
    log(f"   systems: {len(D['parts'])} parts in {time.time() - t0:.0f} s")
    make_drawings(d, D["parts"].values())
    # one sub-assembly per system (fs_systems.GROUPS), each placed at the
    # identity in `Systems (car)`: the parts and their fasteners
    groups = list(SY.GROUPS)
    for p in D["parts"].values():
        if p.get("group") not in groups:
            raise SystemExit(f"{p['name']}: no system ({p.get('group')})")
    occ = {}
    sub = {}
    grp_built = {}
    for gname in groups:
        an = folder_name(gname)
        d.call("add_assembly", name=an)
        d.call("set_active_part", part=an)
        for p in D["parts"].values():
            if p["group"] != gname or p.get("on_motor"):
                continue            # (on a motor: place_on_motors)
            r = ok(d.call("add_occurrence", part=p["name"], name=p["name"],
                          fixed=True), p["name"])
            occ[p["name"]] = [gname, r["id"]]
            for k, dp in enumerate((p.get("occurrences") or [])[1:]):
                r = ok(d.call("add_occurrence", part=p["name"],
                              name=f"{p['name']} ({k + 2})", fixed=True,
                              transform={"position": [float(v) for v in dp],
                                         "orientation": [0, 0, 0, 1]}),
                       p["name"])
                occ[f"{p['name']} ({k + 2})"] = [gname, r["id"]]
            if p["mirror"]:
                r = ok(d.call("add_occurrence", part=p["name"],
                              name=p["name"] + " (R)", fixed=True,
                              transform={"position": [0, 0, 0],
                                         "orientation": [0, 0, 0, 1],
                                         "mirror": True}), p["name"] + " R")
                occ[p["name"] + " (R)"] = [gname, r["id"]]
        grp_built[gname] = FIT.pattern_prepare(
            d, an, [s["spec"] for s in D.get("pattern_specs", [])
                    if s["scope"] == gname])
    d.call("add_assembly", name=ASM)
    d.call("set_active_part", part=ASM)
    for gname in groups:
        an = folder_name(gname)
        sub[gname] = ok(d.call("add_occurrence", part=an, name=gname,
                               fixed=True), an)["id"]
    # each part's occurrence as its id chain from `Systems (car)`
    occ = {k: [sub[v[0]], v[1]] for k, v in occ.items()}
    sys_built = FIT.pattern_prepare(
        d, ASM, [s["spec"] for s in D.get("pattern_specs", [])
                 if s["scope"] == "systems"])
    # every pattern hole across all groups and Systems (car) is drilled before
    # any mate or fit_fastener runs so no later Hole renames a mated face
    for gname in groups:
        FIT.pattern_join(d, folder_name(gname), f"{gname} patterns",
                         grp_built[gname])
    FIT.pattern_join(d, ASM, "Systems cross-group patterns", sys_built)
    for gname in groups:
        d.call("set_active_part", part=folder_name(gname))
        place_fasteners(d, D, gname)
    log(f"   systems: {len(groups)} sub-assemblies, {len(D['fasteners'])} "
        f"screws in {time.time() - t0:.0f} s")
    return {"fids": fids, "occ": occ, "car": {}}


def on_motor_parts(D):
    """The systems' parts each axle's motors carry (Design.part on_motor):
    [(part, axle, mirrored)]."""
    return [(p["name"], p["on_motor"], bool(p["mirror"]))
            for p in D["parts"].values() if p.get("on_motor")]


def place_on_motors(d, D, built, car_ids):
    """Each part a motor carries (its coolant fittings, its lead's gland,
    the brake union in its end cap's ear and the hose end on it) placed
    in its suspension's assembly, where it stands (the car's frame: the
    suspension is placed at the identity), fastened to its motor's end
    cap (derive: pose), the right one mirrored on the right cap, so the
    suspension's studies carry it with its corner and its joints to the
    cap are the suspension's own. Records each one's id chain from `Car`
    in built['car'] (car_ids: the car's occurrence ids by name)."""
    rows = []
    for pn, ax, mirr in on_motor_parts(D):
        asm = f"susp_{ax}"
        d.call("set_active_part", part=asm)
        occs = {o["name"]: o for o in
                d.call("list_occurrences")["occurrences"]}
        for hand, right in (("L", False), ("R", True)):
            if right and not mirr:
                continue
            name = pn + (" (R)" if right else "")
            tr = {"position": [0.0, 0.0, 0.0],
                  "orientation": [0, 0, 0, 1]}
            if right:
                tr["mirror"] = True
            oid = ok(d.call("add_occurrence", part=pn, name=name,
                            transform=tr), name)["id"]
            cap = occs[f"motor end cap {ax[0].upper()}{hand}"]["id"]
            ok(d.call("add_mate", type="fastened", name=f"{name} on its "
                      "motor", a={"occurrence": cap, "origin": True},
                      b={"occurrence": oid, "origin": True},
                      derive="pose"), name + " mate")
            built["car"][name] = [car_ids[asm], oid]
            rows.append({"part": name, "in": asm, "on": f"motor end cap "
                         f"{ax[0].upper()}{hand}"})
    # the fastened mates placed nothing: each part stands where it was
    solves = []
    for asm in sorted({r["in"] for r in rows}):
        d.call("set_active_part", part=asm)
        before = {o["name"]: o["transform"] for o in
                  d.call("list_occurrences")["occurrences"]}
        sol = d.call("solve_assembly")
        now = {o["name"]: o["transform"] for o in
               d.call("list_occurrences")["occurrences"]}
        for r in rows:
            if r["in"] != asm:
                continue
            a = np.array(before[r["part"]]["position"], float)
            b = np.array(now[r["part"]]["position"], float)
            r["moved_mm"] = round(float(np.linalg.norm(a - b)), 4)
            if r["moved_mm"] > 0.01:
                raise SystemExit(f"{r['part']}: its mate moved it "
                                 f"{r['moved_mm']} mm")
        solves.append({"solve": asm, "errored_mates": sol.get(
            "errored_mates")})
    return rows + solves


def part_chain(built, systems_path, name):
    """A systems part's occurrence id chain from the assembly
    systems_path starts in: under `Systems (car)`, or (a part on a motor)
    in its suspension's assembly, the Car's own child (systems_path less
    its last id is the path to the Car). None when not placed."""
    if name in built.get("car", {}):
        return list(systems_path[:-1]) + list(built["car"][name])
    if name in built["occ"]:
        return list(systems_path) + list(built["occ"][name])
    return None


# ---------------------------------------------------------------------------
_FACES = {}


def part_faces(d, part):
    if part not in _FACES:
        d.call("set_active_part", part=part)
        # each face with the feature that made its BODY: a face a later
        # cut renamed (a drilled port's) is made by the cut, and a joint
        # names a face by its body's feature
        _FACES[part] = [dict(f, body_fid=b.get("created_by"))
                        for b in d.call("list_elements")["bodies"]
                        for f in b.get("faces", [])]
    return _FACES[part]


def face_candidates(faces, point, kind=None, radius=None, normal=None):
    """Faces of a part ranked by how near their surface passes the point:
    a plane by its distance along its normal, a cylinder by its distance
    from its axis less its radius (the centroid's distance breaks ties)."""
    P = np.asarray(point, float)
    out = []
    for f in faces:
        k = f.get("kind")
        if kind and k != kind:
            continue
        if radius is not None and abs((f.get("radius") or -9) - radius) > 0.3:
            continue
        n = f.get("normal")
        if normal is not None and (not n or float(np.dot(n, normal)) < 0.99):
            continue
        c = np.array(f.get("centroid") or [1e9, 0, 0], float)
        if k == "plane" and n:
            sc = abs(float((P - c) @ np.array(n))) + 0.02 * float(
                np.linalg.norm(P - c))
        elif k == "cylinder" and f.get("axis"):
            ax = np.array(f["axis"], float)
            v = P - c
            sc = abs(float(np.linalg.norm(v - (v @ ax) * ax)) - f["radius"]) \
                + 0.02 * abs(float(v @ ax))
        else:
            sc = float(np.linalg.norm(P - c))
        out.append((sc, f))
    out.sort(key=lambda t: t[0])
    return [f for _, f in out[:4]]


def resolve_path(d, top, names):
    """Occurrence ids from `top` down the occurrence names, and the part
    the last one places."""
    parts = {p["id"]: p["name"] for p in d.call("list_parts")["parts"]}
    asm, ids = top, []
    for nm in names:
        d.call("set_active_part", part=asm)
        o = [x for x in d.call("list_occurrences")["occurrences"]
             if x["name"] == nm]
        if not o:
            raise KeyError(f"{nm} in {asm}")
        ids.append(o[0]["id"])
        asm = parts[o[0]["part_id"]]
    return ids, asm


def ext_pose(d, top, names):
    """The world rotation and position of the part the occurrence names
    place (each level's transform composed, a mirrored one's reflection
    included): a point q in the world is R.T (q - p) in the part."""
    import fs_car_mass as KM
    parts = {p["id"]: p["name"] for p in d.call("list_parts")["parts"]}
    R0, p0 = np.eye(3), np.zeros(3)
    asm = top
    for nm in names:
        d.call("set_active_part", part=asm)
        o = [x for x in d.call("list_occurrences")["occurrences"]
             if x["name"] == nm][0]
        tr = o["transform"]
        R = R0 @ KM.quat_R(tr["orientation"])
        if tr.get("mirror") or o.get("mirrored"):
            R = R @ np.diag([1.0, -1.0, 1.0])
        p0 = R0 @ np.array(tr["position"], float) + p0
        R0 = R
        asm = parts[o["part_id"]]
    return R0, p0


def make_joints(d, D, built, top, systems_path):
    """Every declared joint (fs_systems Design.joint) as add_joint in the
    assembly `top` where both sides are placed."""
    rows = []
    for j in D.get("joints", []):
        hands = [("L", False)] + ([("R", True)] if j["mirror"] else [])
        for hand, mirr in hands:
            sides = []
            err = None
            for part, pt, kind, rad, nrm in (j["a"], j["b"]):
                if isinstance(part, dict):          # outside the systems
                    try:
                        names = part.get("ext_r", part["ext"]) if mirr \
                            else part["ext"]
                        ids, pn = resolve_path(d, top, names)
                    except KeyError as e:
                        err = f"no {e}"
                        break
                    q = np.array(pt, float) * (np.array([1, -1, 1.0])
                                               if mirr else 1.0)
                    nn = (np.array(nrm) * np.array([1, -1, 1.0])
                          if (mirr and nrm is not None) else nrm)
                    # a placed part (a caliper on its corner): its faces
                    # are in its own frame
                    Rx, px = ext_pose(d, top, names)
                    if not (np.allclose(Rx, np.eye(3)) and
                            np.allclose(px, 0.0)):
                        q = Rx.T @ (q - px)
                        nn = None if nn is None else Rx.T @ np.asarray(
                            nn, float)
                    cands = face_candidates(part_faces(d, pn), q, kind, rad,
                                            nn)
                    side = {"occurrence": ids[0], "inner_path": ids[1:]}
                else:
                    oid = part_chain(built, systems_path,
                                     part + (" (R)" if mirr else ""))
                    q, nn = pt, nrm
                    if oid is None and mirr:
                        # a centred part (not mirrored): the right side's
                        # joint is on its own right-hand face
                        oid = part_chain(built, systems_path, part)
                        q = np.array(pt, float) * np.array([1, -1, 1.0])
                        nn = (None if nrm is None else np.array(nrm)
                              * np.array([1, -1, 1.0]))
                    if oid is None:
                        err = f"{part} is not placed"
                        break
                    cands = face_candidates(part_faces(d, part), q, kind,
                                            rad, nn)
                    side = {"occurrence": oid[0], "inner_path": oid[1:]}
                if not cands:
                    err = f"no face of {part} near {pt}"
                    break
                sides.append((side, cands))
            if err:
                rows.append({"why": j["why"], "hand": hand, "error": err})
                continue
            d.call("set_active_part", part=top)
            done = None
            last = None
            for fa in sides[0][1]:
                for fb in sides[1][1]:
                    a = dict(sides[0][0], face={
                        "feature_id": fa.get("body_fid") or fa["made_by"],
                        "element": fa["name"]})
                    b = dict(sides[1][0], face={
                        "feature_id": fb.get("body_fid") or fb["made_by"],
                        "element": fb["name"]})
                    try:
                        with S.probe_muted(d):
                            done = FM.add_joint(
                                d, top, j["kind"],
                                f"{j['kind']} {j['why'][:40]} {hand}", a, b)
                        break
                    except Exception as e:      # noqa: BLE001
                        last = str(e)[:200]
                if done:
                    break
            rows.append({"why": j["why"], "kind": j["kind"], "hand": hand,
                         "gap_mm": done.get("gap_mm") if done else None,
                         "error": None if done else last})
    return rows


def _along(pts, P):
    """How far along the polyline pts the point nearest P is."""
    pts = np.asarray(pts, float)
    P = np.asarray(P, float)
    best, s0 = None, 0.0
    for a_, b_ in zip(pts, pts[1:]):
        L = float(np.linalg.norm(b_ - a_))
        t = float(np.clip((P - a_) @ (b_ - a_) / max(L * L, 1e-12), 0, 1))
        dd = float(np.linalg.norm(a_ + t * (b_ - a_) - P))
        if best is None or dd < best[0]:
            best = (dd, s0 + t * L)
        s0 += L
    return best[1]


def make_routes(d, D, built, top, systems_path):
    """Every route the design declares (Design.app_route) as add_route in
    the assembly `top` (docs/assemblies/routing.md), and the right hand's
    of a mirrored one: a stop is a frame on a systems part or ({'ext':
    path}) on one outside them, a via point is on the frame or ('on') on
    another occurrence, a clip (route_clip) a stop on its part, in order
    along the run. The project's route types first, the frames on parts
    outside the systems (Design.ext_frame) in their parts' own
    coordinates. Each route's part takes its source (bought by the
    metre). Returns a row per route: its length, its checks and the
    seconds the call took."""
    import time
    M = np.diag([1.0, -1.0, 1.0])
    for t in D.get("route_types", []):
        d.request("add_route_type", dict(t, replace=True))
    done = set()
    for f in D.get("ext_frames", []):
        for path, o, z in ((f["ext"], f["o"], f["z"]),
                           (f["ext_r"], M @ f["o"], M @ f["z"])):
            ids, pn = resolve_path(d, top, path)
            R, p0 = ext_pose(d, top, path)
            ol, zl = R.T @ (np.asarray(o) - p0), R.T @ np.asarray(z)
            key = (pn, f["name"])
            if key in done:
                continue
            done.add(key)
            d.call("set_active_part", part=pn)
            for x in d.call("get_state")["features"]:
                if x.get("type") == "Frame" and x.get("name") == f["name"]:
                    d.call("delete_feature", feature_id=x["id"])
            xl = SY.perp((1.0, 0, 0) if abs(zl[0]) < 0.9 else (0, 1.0, 0),
                         zl)
            rb = {"bore_mm": f["bore_mm"]}
            for k_ in ("stub_mm", "internal_mm"):
                if f.get(k_) is not None:
                    rb[k_] = f[k_]
            add(d, {"type": "Frame", "name": f["name"], "kind": "explicit",
                    "origin": [float(v) for v in ol],
                    "z_axis": [float(v) for v in zl],
                    "x_axis": [float(v) for v in xl], "route": rb},
                f"{pn} frame {f['name']}")
    frame_path = resolve_path(d, top, ["Frame (car)", "Frame"])[0]
    rows = []

    def stop_ids(ref, right):
        if isinstance(ref, dict):
            return resolve_path(d, top, ref["ext_r"] if right
                                else ref["ext"])[0]
        ids = part_chain(built, systems_path,
                         ref + (" (R)" if right else ""))
        if ids is None:
            raise KeyError(ref + (" (R)" if right else ""))
        return ids

    for r in D["routes"]:
        if not r.get("app"):
            continue
        for right in ((False, True) if r.get("mirror") else (False,)):
            seq = []        # (along the polyline, node)
            pts = r["points"]
            for k, n in enumerate(r["nodes"]):
                if "via" in n:
                    q = np.asarray(n["via"], float)
                    qw = M @ q if right else q
                    if n.get("on"):
                        path = n["on"]["ext_r" if right else "ext"]
                        ids = resolve_path(d, top, path)[0]
                        R, p0 = ext_pose(d, top, path)
                        pl = R.T @ (qw - p0)
                    else:
                        ids, pl = frame_path, qw
                    node = {"via": {"occurrence": ids[0],
                                    "inner_path": ids[1:],
                                    "point_mm": [float(v) for v in pl]}}
                    if n.get("radius_mm"):
                        # a soft via
                        # (docs/assemblies/routing.md#soft-via-points)
                        node["via"]["radius_mm"] = float(n["radius_mm"])
                    if n.get("name"):
                        node["name"] = n["name"]
                    seq.append((_along(pts, q), k, node))
                    continue
                ref, frame = n["r"] if (right and n.get("r")) else n["stop"]
                if right and n.get("r"):
                    ids = stop_ids(ref, False)
                else:
                    ids = stop_ids(ref, right)
                node = {"stop": {"occurrence": ids[0], "inner_path": ids[1:],
                                 "frame": frame}}
                if n.get("name"):
                    node["name"] = n["name"]
                # the ends stay the ends; a stop between keeps its place
                at = -1.0 if k == 0 else (1e12 if k == len(r["nodes"]) - 1
                                          else None)
                seq.append((at, k, node))
            for c in r.get("clips", []):
                ref, frame = c["R" if right else "L"]
                ids = part_chain(built, systems_path, ref)
                seq.append((_along(pts, c["at"]), 1e6, {
                    "stop": {"occurrence": ids[0], "inner_path": ids[1:],
                             "frame": frame}, "name": frame}))
            if r.get("segments"):
                # a tree (fs_loom): the nodes as declared, its segments
                seq.sort(key=lambda x: x[1])
            else:
                # the stops between the ends that were declared in order
                # keep their neighbours' place
                last = 0.0
                for i, (at, k, node) in enumerate(seq):
                    if at is None:
                        seq[i] = (last + 1e-6, k, node)
                    last = seq[i][0]
                seq.sort(key=lambda x: (x[0], x[1]))
            nodes = [x[2] for x in seq]
            name = r["name"] + (" (R)" if right else "")
            d.call("set_active_part", part=top)
            args = {"kind": r["kind"], "name": name, "nodes": nodes}
            for k_ in ("type", "segments", "wires", "sleeve", "fill"):
                if r.get(k_) is not None:
                    args[k_] = r[k_]
            if r.get("max_unsupported_mm"):
                args["max_unsupported_mm"] = r["max_unsupported_mm"]
            args.update(r.get("length") or {})
            if r["kind"] in ("hose", "cable") and "clearance_mm" not in args:
                # the app keeps it clear of its neighbours
                # (docs/assemblies/routing.md#clearance): a hose or cable states what it
                # keeps, ROUTE_CLEAR_MM's own or the default
                cl = ROUTE_CLEAR_MM.get(r["name"], ROUTE_CLEAR_DEFAULT_MM)
                if cl is not None:
                    args["clearance_mm"] = cl
            t = time.time()
            try:
                a = d.request("add_route", args, timeout=300)
            except Exception as e:      # noqa: BLE001 - the receipt's row
                rows.append({"route": name, "error": str(e)[:400]})
                print(f"   route {name}: {str(e)[:400]}", flush=True)
                continue
            dt = time.time() - t
            src = {k: v for k, v in r["source"].items()
                   if not k.startswith("_")}
            ok(d.call("set_part_source", part=a["part_id"], **src),
               name + " src")
            rows.append({"route": name, "id": a["id"],
                         "length_mm": round(a.get("length_mm") or 0.0, 1),
                         "min_radius_mm": a.get("min_radius_mm"),
                         "bends": len(a.get("bends") or []),
                         "checks": [{k: c.get(k) for k in (
                             "name", "status", "value", "limit", "node")}
                             for c in a.get("checks") or []],
                         "error": a.get("error"), "add_s": round(dt, 2)})
    return rows


def mount_cockpit_joints(d, D):
    """Joint patterns spanning Cockpit (car) and Systems (car), authored in
    the Car assembly."""
    specs = [s["spec"] for s in D.get("pattern_specs", [])
             if s["scope"] == "car"]
    return FIT.pattern_batch(d, "Car", "Cockpit and systems patterns", specs)


def accelerator_pivot(d, D):
    """The accelerator's pivot (after fs_car_mount, which bolts the brake
    pedal and leaves the throttle to the systems): the pedal box's two
    throttle clevises drilled 13 (M12 close) and an M12 8.8 bolt with its nyloc
    through them and the pedal, in `Car` (where Pedal box and Accelerator pedal
    both sit)."""
    import fs_mount as M
    p = D.get("accel_pivot")
    if not p:
        return None
    c = (p["x"], p["y"], p["z"])
    h = p["half"]
    M.drill(d, "Pedal box", [(c, (0, 1.0, 0), M.clearance_d("M12"),
                              -h - 1.0, h + 1.0)], "throttle pivot hole")
    d.call("set_active_part", part="Car")
    M.bolt(d, (p["x"], p["y"] - h, p["z"]), (0, -1.0, 0), "M12", 2 * h)
    return {"bolt": "M12 8.8", "grip_mm": 2 * h}


def tab_bodies(D):
    """Every weld-on tab: (part, body index, its plate) -- the parts named
    '... (frame weld-on)'."""
    out = []
    for p in D["parts"].values():
        if "weld-on" not in p["name"]:
            continue
        for i, b in enumerate(p["bodies"]):
            out.append((p["name"], i, b))
    return out


def _face_near(faces, normal, point, kinds=None):
    best = None
    for f in faces:
        c = np.array(f.get("centroid") or [0, 0, 0], float)
        if normal is not None:
            n = f.get("normal")
            if not n or float(np.dot(n, normal)) < 0.99:
                continue
        if kinds and f.get("kind") not in kinds:
            continue
        dd = float(np.linalg.norm(c - point))
        if best is None or dd < best[0]:
            best = (dd, f)
    return best[1] if best else None


def weld_tabs(d, D, g, top, frame_path, systems_path, built):
    """A weld joint (add_joint kind weld) between every weld-on tab and the
    frame tube it lies on, in the assembly `top`: the tab's underside face
    and the tube's face nearest the contact. frame_path / systems_path:
    the occurrence id chains, from `top`, to the frame part and to the
    Systems assembly."""
    import fs_frame as F
    d.call("set_active_part", part="Frame")
    fr_bodies = d.call("list_elements")["bodies"]
    rows = []
    for pn, i, b in tab_bodies(D):
        fid = built["fids"][pn][i]
        n = np.array(b["n"])
        o = np.array(b["o"])
        # the contact point: the tab's underside over its tube
        d.call("set_active_part", part=pn)
        bodies = [x for x in d.call("list_elements")["bodies"]
                  if x.get("created_by") == fid]
        if not bodies:
            rows.append({"tab": pn, "body": i, "error": "no body"})
            continue
        under = _face_near(bodies[0]["faces"], -n, o)
        if under is not None:
            under = dict(under, ref_id=under.get("made_by", fid))
        mname = b["name"]
        best = frame_face(fr_bodies, o)
        alts = frame_faces(fr_bodies, o)
        if not under or not best:
            rows.append({"tab": pn, "body": i, "error": "faces not found"})
            continue
        _, fb, ff = best
        a = {"occurrence": frame_path[0], "face": {
            "feature_id": ff["made_by"], "element": ff["name"]}}
        if len(frame_path) > 1:
            a["inner_path"] = frame_path[1:]
        occ_ids = [built["occ"][pn]]
        rows_ = []
        for oid, mirror in ((built["occ"][pn], False),
                            (built["occ"].get(pn + " (R)"), True)):
            if oid is None:
                continue
            fa = a
            if mirror:
                # the right twin's tab lies on the mirrored tube
                rows_.append(("R", oid))
            else:
                rows_.append(("L", oid))
        for hand, oid in rows_:
            bb = {"occurrence": systems_path[0], "inner_path":
                  systems_path[1:] + list(oid),
                  "face": {"feature_id": under["ref_id"],
                           "element": under["name"]}}
            src = alts if hand == "L" else frame_faces(
                fr_bodies, o * np.array([1.0, -1.0, 1.0]))
            d.call("set_active_part", part=top)
            tries = [dict(a, face={"feature_id": f2["made_by"],
                                   "element": f2["name"]}) for f2 in src]
            res = None
            for fa_ in tries:
                try:
                    with S.probe_muted(d):
                        r = FM.add_joint(d, top, "weld",
                                         f"weld {pn} {i} {hand}", fa_, bb)
                    res = {"tab": pn, "body": i, "hand": hand,
                           "tube": fa_["face"]["element"],
                           "gap_mm": r.get("gap_mm")}
                    break
                except Exception as e:      # noqa: BLE001 - a receipt row
                    res = {"tab": pn, "body": i, "hand": hand,
                           "tube": fa_["face"]["element"],
                           "error": str(e)[:200]}
            rows.append(res)
    return rows


def frame_face(fr_bodies, o):
    """The frame's outer tube face (a cylinder) whose surface passes
    nearest the point o: |distance to its axis - radius|, the nearer
    centroid breaking ties along colinear tubes."""
    best = None
    o = np.asarray(o, float)
    for fb in fr_bodies:
        for f in fb.get("faces", []):
            if f.get("kind") != "cylinder" or not f.get("axis"):
                continue
            ax = np.array(f["axis"], float)
            c = np.array(f["centroid"], float)
            v = o - c
            dist = float(np.linalg.norm(v - (v @ ax) * ax))
            score = abs(dist - f["radius"]) + 1e-3 * float(abs(v @ ax))
            if best is None or score < best[0]:
                best = (score, fb, f)
    return best


def frame_faces(fr_bodies, o):
    """The frame's tube faces passing nearest o, best first."""
    o = np.asarray(o, float)
    out = []
    for fb in fr_bodies:
        for f in fb.get("faces", []):
            if f.get("kind") != "cylinder" or not f.get("axis"):
                continue
            ax = np.array(f["axis"], float)
            c = np.array(f["centroid"], float)
            v = o - c
            dist = float(np.linalg.norm(v - (v @ ax) * ax))
            out.append((abs(dist - f["radius"]) + 1e-3 * float(abs(v @ ax)),
                        f))
    out.sort(key=lambda t: t[0])
    # a face a tube's copes split is listed as several names joined; add_
    # joint does not take those (friction-systems.md 1): the plain faces
    # of the same tube first, then the rest, while they still touch
    near = [(sc, f) for sc, f in out[:16] if sc < 0.5]
    near.sort(key=lambda t: ("," in t[1]["name"], t[0]))
    return [f for _, f in near] + [f for _, f in out[:6]
                                  if (_, f) not in near]


def _mirror_frame_face(fr_bodies, ff, a):
    """The frame face mirroring ff across y = 0 (the frame is symmetric)."""
    c = np.array(ff.get("centroid"), float) * np.array([1, -1, 1.0])
    best = None
    for fb in fr_bodies:
        for f in fb.get("faces", []):
            if f.get("kind") != ff.get("kind"):
                continue
            cc = np.array(f.get("centroid") or [1e9, 0, 0], float)
            dd = float(np.linalg.norm(cc - c))
            if best is None or dd < best[0]:
                best = (dd, fb, f)
    if not best or best[0] > 15.0:
        return None
    _, fb, f = best
    out = dict(a)
    out["face"] = {"feature_id": f["made_by"], "element": f["name"]}
    return out


# ---------------------------------------------------------------------------
# the checks (on scratch/fs_ev/car.lob's copy)
def zones(g, info):
    """Boxes the rules allow a part in (generator readings of the rules,
    each stated): (zone name, rule, box, the parts that must lie in it)."""
    import fs_templates as TT
    L = g.lay
    p = TT.percy() if hasattr(TT, "percy") else None
    import fs_controls as C
    pc = C.percy()
    z_mid = pc["shoulder"][1]           # Percy's middle circle's centre
    mh_top = L["z_mh_top"] + 15.0       # the main hoop's highest point
    out = [
        ("Zone T 11.2.2 master switches", "T 11.2.2",
         {"x": (L["x_mh"] - 60.0, L["x_mh"] + 200.0),
          "y": (-420.0, -150.0), "z": (0.8 * z_mid, z_mid + 120.0)},
         ["Battery isolator (Hella 6EK 002 843-052)"],
         f"right side (y -420 to -150: the panel inboard of the hoop's "
         "leg, the isolators' bodies inboard of it), near the main hoop, "
         f"centre >= 0.8 x {z_mid:.0f} = "
         f"{0.8 * z_mid:.0f} mm (Percy's middle circle), about the "
         "shoulder's height (reading: +120 mm)"),
        ("Zone EV 4.10.7 TSAL", "EV 4.10.7",
         {"x": (L["x_mh"] - 130.0, L["x_mh"] + 120.0), "y": (-160.0, 160.0),
          "z": (mh_top - 75.0, mh_top)},
         ["TSAL"], f"below the main hoop's top ({mh_top:.0f}) and no more "
         "than 75 mm under it, inside the hoop's width; ahead of the hoop "
         "as far as the RPE reaches at that height (the RPE itself: "
         "tsal_visibility's ev_4_10_7, fs_hv.rpe_contains)"),
        ("Zone T 6.3.3 brake light", "T 6.3.3",
         {"x": (L["x_rear"], L["x_rear"] + 120.0), "y": (-120.0, 120.0),
          "z": (S.TIRE_LOADED_R_MM, pc["shoulder"][1])},
         ["Brake light (Hella 2DA 980 887-411, 24 V)"],
         "between the wheels' centre line and the shoulder's height, about "
         "the centre line, at the rear"),
        ("Zone T 11.4.3 side shutdown buttons", "T 11.4.3",
         {"x": (L["x_mh"], L["x_mh"] + 200.0), "y": (-420.0, 420.0),
          "z": (pc["head"][1] - 150.0, pc["head"][1] + 150.0)},
         ["Shutdown button 45 mm (Eaton M22-PVT45P-MPI + M22-A + "
          "M22-K01)"],
         "behind the driver's compartment (behind the main hoop), within "
         "150 mm of the head's centre height"),
        ("Zone T 11.4.4 cockpit shutdown button", "T 11.4.4",
         {"x": (L["x_fh"] - 60.0, L["x_fh"] + 300.0), "y": (-300.0, 300.0),
          "z": (380.0, 620.0)},
         ["Cockpit shutdown button (Eaton M22-PV + M22-A + M22-K01)"],
         "beside the steering wheel, between the front hoop and the wheel "
         "(its head; its contact block behind the panel may reach 60 mm "
         "ahead of the hoop's plane: the panel is on the hoop's leg); "
         "fs_cockpit.check: unobstructed at any wheel angle, in reach"),
        ("Zone EV 4.4.2 TS bay (inside the side impact structure)",
         "EV 4.4.2",
         {"x": (570.0, L["x_mh"]), "y": (-300.0, 300.0), "z": (42.0, 372.0)},
         ["AMK 2WD inverter", "Inverter enclosure",
          "LV battery case", "LV battery cells (A123 ANR26650M1B, 8s5p)"],
         "TS parts under 350 mm inside the side impact structure (T 3.15), "
         "the LV battery inside the RPE (T 11.7.2): the box between the "
         "seat cross, the main hoop, the side tubes and the SIS height"),
    ]
    return out


def _rear_wing_hit():
    """A test (eye, target) -> bool against the rear wing as fs_aero lays
    it out: its elements' sections over their span, the endplates and the
    pylons (side profiles over their thickness), sampled along the ray
    every 3 mm (fs_aero is read, not built: the app casts no rays)."""
    import fs_aero as AE

    class Path:
        """A polygon's point test (crossing number), vectorized."""

        def __init__(self, P):
            self.vertices = np.asarray(P, float)

        def contains_points(self, Q):
            V = self.vertices
            x, z = Q[:, 0][:, None], Q[:, 1][:, None]
            x0, z0 = V[:, 0][None, :], V[:, 1][None, :]
            x1, z1 = np.roll(V[:, 0], -1)[None, :], \
                np.roll(V[:, 1], -1)[None, :]
            cross = ((z0 > z) != (z1 > z)) & (
                x < (x1 - x0) * (z - z0) / np.where(z1 == z0, 1e-12,
                                                    z1 - z0) + x0)
            return cross.sum(1) % 2 == 1
    rw = AE.design()["Rear wing"]
    w = rw["wing"]
    solids = []           # (Path in x-z, y ranges)
    for sv in rw["sections"].values():
        ys = sv["element"]["span"]
        solids.append((Path(np.asarray(sv["outline"])[::10]), ys))
    half = w["endplate_y"]
    solids.append((Path(np.asarray(rw["endplate"])),
                   [(half - AE.PLATE, half), (-half, -half + AE.PLATE)]))
    py0, py1 = w["pylon_y"]
    solids.append((Path(np.asarray(rw["pylon"])),
                   [(py0, py1), (-py1, -py0)]))
    lo = min(float(np.asarray(P.vertices)[:, 1].min()) for P, _ in solids)
    xlo = min(float(np.asarray(P.vertices)[:, 0].min()) for P, _ in solids)
    xhi = max(float(np.asarray(P.vertices)[:, 0].max()) for P, _ in solids)

    ylo = min(a for _, ys in solids for a, _ in ys)
    yhi = max(b for _, ys in solids for _, b in ys)
    zhi = max(float(np.asarray(P.vertices)[:, 1].max()) for P, _ in solids)
    box_lo = np.array([xlo, ylo, lo]) - 1.0
    box_hi = np.array([xhi, yhi, zhi]) + 1.0

    def hit(p, q):
        # the wing's box first (a slab test)
        d0 = q - p
        ta, tb = 0.0, 1.0
        for k in range(3):
            if abs(d0[k]) < 1e-12:
                if not box_lo[k] <= p[k] <= box_hi[k]:
                    return False
                continue
            a_ = (box_lo[k] - p[k]) / d0[k]
            b_ = (box_hi[k] - p[k]) / d0[k]
            ta, tb = max(ta, min(a_, b_)), min(tb, max(a_, b_))
            if ta > tb:
                return False
        # only the stretch of the ray over the wing's x range and above
        # its lowest point is sampled (every 3 mm)
        d_ = q - p
        t0, t1 = 0.0, 1.0
        if abs(d_[0]) > 1e-9:
            ta, tb = (xlo - p[0]) / d_[0], (xhi - p[0]) / d_[0]
            t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
        if abs(d_[2]) > 1e-9:
            tz = (lo - 1.0 - p[2]) / d_[2]
            if d_[2] > 0:
                t0 = max(t0, tz)
            else:
                t1 = min(t1, tz)
        if t0 >= t1:
            return False
        n = max(2, int(np.linalg.norm(d_) * (t1 - t0) / 3.0))
        t = np.linspace(t0, t1, n)[:, None]
        S = p + t * d_
        S = S[S[:, 2] >= lo - 1.0]
        if not len(S):
            return False
        for P, ys in solids:
            iny = np.zeros(len(S), bool)
            for a, b in ys:
                iny |= (S[:, 1] >= a) & (S[:, 1] <= b)
            if iny.any() and P.contains_points(S[iny][:, [0, 2]]).any():
                return True
        return False
    return hit


def car_plan():
    """The car's plan outline as a box (x0, x1, half width): the front
    wing's leading edge to 250 mm behind the rear tires (T 8.2.3), the
    front tires' outer planes: where nobody stands to look at it."""
    import fs_aero as AE
    return (AE.FRONT_TIRE_LE_X - 700.0, AE.REAR_TIRE_TE_X + 250.0,
            max(AE.FRONT_OUTER_Y, AE.REAR_OUTER_Y))


# EV 4.10.8 (FS 2026), verbatim: "The entire illuminated surface of the TSAL
# must be clearly visible: * Except for angles less than 10 deg on each side
# which are blocked by the main hoop. * From a point 1.60 m vertically from
# ground level, within 3 m horizontal radius from the TSAL. * In direct
# sunlight." Read as: for every horizontal direction from the lamp, the whole
# lit surface is seen from at least ONE point 1.6 m over the ground at a
# horizontal distance up to 3 m in that direction (outside the car's plan:
# nobody stands in the car); a direction within 10 deg of the hoop's plane
# where only the main hoop itself (its top bar and legs) is in the way is
# excused; anything else in the way (the braces, the plane V, the wing, the
# helmet, the bodywork) never is.
TSAL_AZ_STEP_DEG = 1.0
TSAL_EYE_STEP_MM = 50.0
TSAL_EYE_Z_MM = 1600.0
TSAL_REACH_MM = 3000.0
TSAL_HOOP_DEG = 10.0
TSAL_HOOP_MEMBERS = ("Main hoop",)


def tsal_scene(g, info, boxes=()):
    """The TSAL's lit surface and what can stand between it and an eye.
    Returns (targets, blockers): `targets` the points of the lens's side
    (24 round it at four heights, the edges 0.5 mm in), `blockers(eye)`
    the set of obstacle names on the lines from `eye` to the points that
    face it. The obstacles: every frame
    tube (a cylinder), the lamp's own cap (a box: it overhangs the lens),
    the head restraint (a box), the driver's helmet (a sphere of 150 mm),
    the rear wing (fs_aero's sections, endplates and pylons) and `boxes`
    ((name, lo, hi): the other bodies of the car that reach above the
    lens's lowest point, from the app; a ray only rises from the lamp to an
    eye 1.6 m up, so nothing lower can be in the way)."""
    t = info["safety"]["tsal"]
    c = np.array(t["centre"], float)
    r = t["r"]
    lz = t.get("lens_z") or [c[2] - t.get("half_h", 11.0),
                             c[2] + t.get("half_h", 11.0)]
    zs = np.linspace(lz[0] + 0.5, lz[1] - 0.5, 4)
    targets = np.array([c + np.array([r * math.cos(a), r * math.sin(a),
                                      z - c[2]])
                        for z in zs for a in np.linspace(
                            0, 2 * math.pi, 25)[:-1]])
    segs = [(np.array(m["points"][i], float),
             np.array(m["points"][i + 1], float), m["od"] / 2.0, m["name"])
            for m in g.members for i in range(len(m["points"]) - 1)]
    bx = [("head restraint", np.array([1080.0, -181.0, 673.0]),
           np.array([1140.0, 181.0, 873.0]))]
    if t.get("cap"):
        bx.append(("TSAL's own cap", np.array(t["cap"][0], float),
                   np.array(t["cap"][1], float)))
    bx += [(n, np.asarray(lo, float), np.asarray(hi, float))
           for n, lo, hi in boxes]
    import fs_controls as C
    hd = np.array([C.percy()["head"][0], 0.0, C.percy()["head"][1]])
    wing_hit = _rear_wing_hit()
    SA = np.array([x[0] for x in segs])
    SB = np.array([x[1] for x in segs])
    SR = np.array([x[2] for x in segs])
    SN = [x[3] for x in segs]

    V = SB - SA
    Cc = np.einsum("ij,ij->i", V, V)
    radial = targets - c

    def box_hit(p, q, lo, hi):
        d_ = q - p
        t0, t1 = 0.0, 1.0
        for k in range(3):
            if abs(d_[k]) < 1e-12:
                if p[k] < lo[k] or p[k] > hi[k]:
                    return False
                continue
            a_, b_ = (lo[k] - p[k]) / d_[k], (hi[k] - p[k]) / d_[k]
            t0, t1 = max(t0, min(a_, b_)), min(t1, max(a_, b_))
            if t0 > t1:
                return False
        # a line that only grazes the box where it ends (the lamp's own
        # cap on the lens's top edge) is not blocked by it
        return t1 - t0 > 1e-6 and t0 < 1.0 - 1e-6
    radial[:, 2] = 0.0

    def blockers(eye):
        """The set of obstacles on the lines from `eye` to the lens's
        points that face it (empty: the whole lit surface is seen)."""
        T = targets[np.einsum("ij,ij->i", radial, eye - targets) > 1e-9]
        if not len(T):
            return set()
        by = set()
        # every tube against every line (the segments' closest distance)
        U = T - eye                                   # (t, 3)
        Wv = eye - SA                                 # (s, 3)
        A = np.einsum("ij,ij->i", U, U)[:, None]      # (t, 1)
        B = U @ V.T                                   # (t, s)
        Dd = U @ Wv.T                                 # (t, s)
        E = np.einsum("ij,ij->i", V, Wv)[None, :]     # (1, s)
        C2 = Cc[None, :]
        den = A * C2 - B * B
        sN = np.where(den > 1e-9, (B * E - C2 * Dd) / np.where(
            den > 1e-9, den, 1.0), 0.0)
        sN = np.clip(sN, 0.0, 1.0)
        tN = np.clip(np.where(C2 > 1e-9, (B * sN + E) / np.where(
            C2 > 1e-9, C2, 1.0), 0.0), 0.0, 1.0)
        sN = np.clip((tN * B - Dd) / A, 0.0, 1.0)
        P = (Wv[None, :, :] + sN[:, :, None] * U[:, None, :]
             - tN[:, :, None] * V[None, :, :])
        hit = np.linalg.norm(P, axis=2) < SR[None, :]
        for k in np.nonzero(hit.any(axis=0))[0]:
            by.add(SN[k])
        for nm, lo, hi in bx:
            if any(box_hit(eye, tp, lo, hi) for tp in T):
                by.add(nm)
        w = hd - eye
        tt = np.clip((U @ w) / A[:, 0], 0.0, 1.0)
        if (np.linalg.norm(eye + tt[:, None] * U - hd, axis=1)
                < 150.0).any():
            by.add("helmet")
        if any(wing_hit(eye, tp) for tp in T):
            by.add("rear wing")
        return by
    return c, targets, blockers


def tsal_other_bodies(d, info):
    """The car's bodies (from the app) that could stand between the TSAL
    and an eye: every body of every leaf of `Car` whose box reaches above
    the lens's lowest point (a line from the lamp to an eye 1.6 m up only
    rises) within 3 m of it, as (name, lo, hi) world boxes, except what
    tsal_scene models exactly: the frame's tubes, the driver (the helmet's
    sphere), the rear wing (its sections), the lamp itself and its tab.
    A body's box stands in for the body: conservative."""
    import fs_mount as M
    t = info["safety"]["tsal"]
    c = np.array(t["centre"], float)
    z0 = (t.get("lens_z") or [c[2] - 11.0])[0]
    T = M.Tree(d, "Car")
    cache, out = {}, []
    skip = ("Frame (car)/Frame", "Driver")
    for k, lf in T.leaves.items():
        if k.startswith(skip) or "TSAL" in k or "Rear wing" in k:
            continue
        p = lf["part"]
        if p not in cache:
            try:
                with S.probe_muted(d):
                    r = d.call("mass_properties", part=p)
            except Exception:                  # noqa: BLE001
                cache[p] = []
                continue
            cache[p] = [(b.get("name") or "", b["bbox_min"], b["bbox_max"])
                        for b in r.get("bodies", []) if b.get("bbox_min")]
        for bn, lo, hi in cache[p]:
            C = np.array([[x, y, z] for x in (lo[0], hi[0])
                          for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
            Wp = (lf["R"] @ C.T).T + lf["p"]
            wlo, whi = Wp.min(axis=0), Wp.max(axis=0)
            if whi[2] <= z0:
                continue
            gap = np.maximum(0.0, np.maximum(wlo[:2] - c[:2],
                                             c[:2] - whi[:2]))
            if float(np.linalg.norm(gap)) > TSAL_REACH_MM:
                continue
            out.append((f"{k} ({bn})" if bn else k, wlo.tolist(),
                        whi.tolist()))
    return out


def tsal_visibility(g, info, boxes=()):
    """EV 4.10.8 by rays (the app casts none), read per direction (the
    reading above TSAL_AZ_STEP_DEG): every 1 deg of azimuth round the lamp,
    eyes 1.6 m over the ground every 50 mm out to 3 m (those outside the
    car's plan), each against the lens's points that face it. A direction
    is SEEN when one eye sees every one of them; EXCUSED when it is within
    10 deg of the main hoop's plane and one eye's only obstacle is the main
    hoop itself; HIDDEN otherwise. Also reports the stricter reading the
    rounds before used (the whole lens from every eye on circles of 0.5-3
    m, every 5 deg) as information, not as the criterion."""
    c, targets, blockers = tsal_scene(g, info, boxes)
    px0, px1, phalf = car_plan()
    hoop = set(TSAL_HOOP_MEMBERS)
    rows = []
    n_az = int(round(360.0 / TSAL_AZ_STEP_DEG))
    dists = np.arange(TSAL_EYE_STEP_MM, TSAL_REACH_MM + 0.1,
                      TSAL_EYE_STEP_MM)
    cache = {}

    def eye_blocks(az, dist):
        key = (round(az, 6), round(float(dist), 3))
        if key not in cache:
            eye = np.array([c[0] + dist * math.cos(az),
                            c[1] + dist * math.sin(az), TSAL_EYE_Z_MM])
            if px0 <= eye[0] <= px1 and abs(eye[1]) <= phalf:
                cache[key] = None             # inside the car's plan
            else:
                cache[key] = blockers(eye)
        return cache[key]
    for k in range(n_az):
        deg = k * TSAL_AZ_STEP_DEG
        az = math.radians(deg)
        off = min(abs(deg - 90.0), abs(deg - 270.0))
        best, excuse, by_all, eyes = None, None, set(), 0
        for dist in dists:
            by = eye_blocks(az, dist)
            if by is None:
                continue
            eyes += 1
            if not by:
                best = float(dist)
                break
            by_all |= by
            if excuse is None and off < TSAL_HOOP_DEG and by <= hoop:
                excuse = float(dist)
        status = ("seen" if best is not None else
                  "excused" if excuse is not None else
                  "hidden" if eyes else "no eye")
        rows.append({"azimuth_deg": deg, "status": status,
                     "best_mm": best if best is not None else excuse,
                     "blocked_by": sorted(by_all), "eyes": eyes})

    def sectors(st):
        out, cur = [], None
        for r_ in rows + [{"status": None, "azimuth_deg": 360.0}]:
            if r_["status"] == st:
                cur = [r_["azimuth_deg"], r_["azimuth_deg"]] if cur is None \
                    else [cur[0], r_["azimuth_deg"]]
            elif cur is not None:
                out.append(cur)
                cur = None
        return out
    hidden = [r_ for r_ in rows if r_["status"] in ("hidden", "no eye")]
    # the stricter reading of the rounds before, kept as information
    allp, n = {"hidden": 0, "allowed": 0}, 0
    in_plane = {m["name"] for m in g.members
                if all(abs(p[0] - g.lay["x_mh"]) < 1.0 for p in m["points"])}
    for rad_ in (500.0 + 250.0 * k for k in range(11)):
        for k in range(72):
            az = 2 * math.pi * k / 72
            by = eye_blocks(az, rad_)
            if by is None:
                continue
            n += 1
            if not by:
                continue
            off = min(abs(math.degrees(az) - 90.0),
                      abs(math.degrees(az) - 270.0))
            allp["allowed" if off < 10.0 and by <= in_plane
                 else "hidden"] += 1
    # EV 4.10.7 by the numbers: the lamp and its mounting in the RPE
    # (fs_hv's hull of the frame's tubes), its foot no lower than 75 mm
    # under the hoop's highest point, its top below it, the helmet clear
    import fs_hv as HV
    import fs_controls as C_
    t = info["safety"]["tsal"]
    tc = np.array(t["centre"], float)
    hi = t.get("hoop_top", g.lay["z_mh_top"] + 15.0)
    pts = [[tc[0] + 17.0 * math.cos(a_), tc[1] + 17.0 * math.sin(a_), z]
           for a_ in np.linspace(0.0, 2 * math.pi, 17)[:-1]
           for z in t["z"]]
    if t.get("arm"):
        a_ = t["arm"]
        pts += [[x, y, z] for x in a_["x"] for y in a_["y"] for z in a_["z"]]
    rpe = float(np.max(HV.rpe_contains(HV.rpe_planes(g), np.array(pts))))
    hd_ = np.array([C_.percy()["head"][0], 0.0, C_.percy()["head"][1]])
    lamp_pts = np.array(pts[:32])
    helm = float(np.min(np.linalg.norm(lamp_pts - hd_, axis=1))) - 150.0
    ev4107 = {"rpe_excess_mm": round(rpe, 1),
              "top_below_hoop_mm": round(hi - t["z"][1], 1),
              "foot_below_hoop_mm": round(hi - t["z"][0], 1),
              "helmet_gap_mm": round(helm, 1),
              "pass": rpe <= 0.0 and hi - t["z"][1] > 0.0
              and hi - t["z"][0] <= 75.0 + 1e-6 and helm > 25.0}
    return {
        "ev_4_10_7": ev4107,
        "reading": "per direction: the whole lit surface seen from at "
        "least one point 1.6 m over the ground within 3 m in that "
        "direction (outside the car's plan); within 10 deg of the main "
        "hoop's plane, a direction the main hoop alone blocks is excused",
        "method": f"every {TSAL_AZ_STEP_DEG:g} deg, eyes every "
        f"{TSAL_EYE_STEP_MM:g} mm out to {TSAL_REACH_MM:g} mm at "
        f"{TSAL_EYE_Z_MM:g} mm, each against the lens's {len(targets)} "
        "points (24 round it at four heights) that face it; obstacles: "
        "the frame's tubes, the lamp's own cap, the head restraint, the "
        "helmet, the rear wing and every other body of the car reaching "
        "above the lens's lowest point (its box)",
        "directions": len(rows),
        "seen": sum(r_["status"] == "seen" for r_ in rows),
        "excused": sum(r_["status"] == "excused" for r_ in rows),
        "hidden": hidden,
        "excused_sectors_deg": sectors("excused"),
        "hidden_sectors_deg": sectors("hidden"),
        "by_azimuth": rows,
        "other_bodies": [n_ for n_, _, _ in boxes],
        "pass": not hidden,
        "all_points": {
            "reading": "the rounds before: the whole lens from EVERY eye on "
            "circles of 0.5-3 m every 0.25 m, every 5 deg (stricter than "
            "the rule's text; information only)",
            "eyes": n, "hidden": allp["hidden"],
            "allowed_by_the_hoop": allp["allowed"],
            "visible_fraction": round(
                1 - (allp["hidden"] + allp["allowed"]) / max(n, 1), 3)}}


def harness_lengths(D, g):
    """EV 4.4.3: TS wiring outside the RPE / the side impact structure is
    minimum length. Per phase cable: its length outboard of the frame's
    side (|y| past the side tubes' outer face at its x) against the
    straight line from where it leaves to its end."""
    import fs_bodywork as B
    out = []
    for r in D["routes"]:
        if not r["name"].lower().startswith("phase cable"):
            continue
        pts = np.asarray(r["points"], float)
        out_pts = [p for p in pts if abs(p[1]) > B.side_y(g, min(max(
            p[0], -560.0), 1150.0)) + 0.5 or p[0] > 1153.0 and abs(p[1])
            > 285.0]
        if len(out_pts) < 2:
            continue
        L = SY.route_length(out_pts)
        straight = float(np.linalg.norm(out_pts[-1] - out_pts[0]))
        out.append({"cable": r["name"], "outside_mm": round(L, 0),
                    "straight_mm": round(straight, 0),
                    "excess_pct": round(100 * (L / straight - 1), 1)})
    return out


def masses(D):
    rows = {}
    for p in D["parts"].values():
        k = SY.group_of(p["name"])
        n = (len(p.get("occurrences") or [None])) * (2 if p["mirror"]
                                                      else 1)
        rows.setdefault(k, []).append({"part": p["name"], "count": n,
                                       "source": p["source"]["source"]})
    return rows


def route_rule(rr, rid, summary, prefixes, generator, generator_pass):
    """A rule row from the app's route_report (`rr`): the routes whose
    names start with one of `prefixes`, each its checks' statuses, the
    worst bend and its length; with the generator's own part of the check
    beside it (what the app does not check yet), both needed to pass."""
    rows = [r for r in (rr or {}).get("routes", [])
            if r["name"].startswith(prefixes)]
    val = {}
    for r in rows:
        bend = [c for c in r["checks"] if c["name"] == "bend_radius"]
        val[r["name"]] = {
            "pass": r["pass"], "length_mm": round(r.get("length_mm") or 0, 1),
            "length_mode": r.get("length_mode"),
            "min_radius_mm": round(bend[0]["value"], 1) if bend else None,
            "bend_limit_mm": round(bend[0]["limit"], 1) if bend else None,
            "failing": [c["name"] + ": " + c["note"] for c in r["checks"]
                        if c["status"] == "fail"],
            "error": r.get("error")}
    ok_ = bool(rows) and all(r["pass"] for r in rows) and generator_pass
    out = {"id": rid, "summary": summary,
           "result": "pass" if ok_ else "FAIL",
           "value": {"routes": val},
           "how": "route_report on `Car` (the app's checks of each route "
           "as built)" + ("; and the generator's" if generator else "")}
    if generator is not None:
        out["value"]["generator"] = generator
    if not rows:
        out["value"]["why"] = "no route matched " + ", ".join(prefixes)
    return out


MOTION_MARGIN = 1.02     # a hose's cut length over its shortest run, at worst
# Every hose and cable of the car states a clearance the app's solve keeps
# (route clearance, step 6: docs/plans/route-clearance-solve.md): the
# default, and a smaller one where a run must pass close by design (named,
# with why)
ROUTE_CLEAR_DEFAULT_MM = 5.0
ROUTE_CLEAR_MM = {
    # leaves the TS bay's lower union beside the enclosure's wall: the
    # union's stub (a diameter) is not measured, the moulded bend after it
    # passes 3 mm off the wall
    "hose inverter to tee": 2.5,
    # (the front motor tails state theirs: fs_systems.TAIL_CLEAR_MM)
    # crosses the 80 mm between the undertray and the rear lower
    # wishbone on its way to the upright: 4.9 mm off the floor there
    "Brake hose rear": 4.0,
    # leaves the TS duct's end beside the footwell's tube (the duct's end
    # sits on it)
    "Phase cables front (motor lead)": 1.0,
    # (the LV loom states the default: at 5 mm the VCU's right plug's leg,
    # leaving the plug toward the firewall and turning up on its bend to
    # the junction over the plugs, still reads 0.05 mm into the
    # firewall's FR4 at (1170, -70, 285): README "Route clearance")
}
TIRE_CLEAR_MM = 10.0     # a run off the wheel (the tire), at worst
MOTION_SAMPLES = 9       # each study's samples over the travel
MARKERS = "Motion check markers"
# A motor lead flexing with the suspension: the trefoil of LAPP's 1x4
# cores bends no tighter than 8 x a core where it moves
# (fs_systems_calc.CABLE['hv_phase'])
PHASE_BEND_MM = SC.CABLE["hv_phase"]["bend_moving_mm"]


def _node_spec(n):
    """A list_routes node as add_route / set_route take it."""
    if n["kind"] == "stop":
        st = {"occurrence": n["occurrence"], "frame": n["frame"]}
    else:
        st = {"occurrence": n["occurrence"], "point_mm": n["point_mm"]}
        if n.get("radius_mm"):
            st["radius_mm"] = n["radius_mm"]
    if n.get("inner_path"):
        st["inner_path"] = n["inner_path"]
    out = {n["kind"]: st}
    if n.get("name"):
        out["name"] = n["name"]
    return out


def _frame_on(d, top, path, name, o, z, bore, stub):
    """A Frame `name` on the part `path` places (from `top`), at world `o`
    with Z along world `z` (the part's own coordinates: ext_pose), with a
    route block; replaces one of that name."""
    ids, pn = resolve_path(d, top, path)
    R, p0 = ext_pose(d, top, path)
    ol = R.T @ (np.asarray(o, float) - p0)
    zl = SY.unit(R.T @ np.asarray(z, float))
    d.call("set_active_part", part=pn)
    for x in d.call("get_state")["features"]:
        if x.get("type") == "Frame" and x.get("name") == name:
            d.call("delete_feature", feature_id=x["id"])
    xl = SY.perp((1.0, 0, 0) if abs(zl[0]) < 0.9 else (0, 1.0, 0), zl)
    add(d, {"type": "Frame", "name": name, "kind": "explicit",
            "origin": [float(v) for v in ol],
            "z_axis": [float(v) for v in zl],
            "x_axis": [float(v) for v in xl],
            "route": {"bore_mm": float(bore), "stub_mm": float(stub)}},
        f"{pn} frame {name}")
    return ids


def routes_over_motion(d, D):
    """Each run that moves with an upright -- the brake hoses, the motors'
    coolant tails and the phase cables -- over the corner's travel (the
    suspension's heave study, T 2.5.1's +-30 mm) by the rack to either lock
    and straight ahead (front), with the app's route_report over a motion
    study (docs/assemblies/routing.md#over-a-motion): the suspension placed
    flexible in the car, a study per rack position driving the lower
    wishbone, each run checked at every sample at its cut length.

    The hub's parts the runs end on (the coolant fittings, the brake hose
    ends, the front leads' glands) are the motors' (place_on_motors: in
    the suspension's assembly, fastened to the end cap), so each run ends
    on its fitting at every pose; a run whose end stood still in the car
    would be re-anchored first on a Frame of the upright where its
    fitting is, the run unchanged at static (said in the row). The phase
    cables are the generator's bodies, not routes: each is checked as a
    temporary cable route from where it leaves the chassis (its last clip,
    the conduit's end) to its gland on the motor's end cap, cut to the
    generator's length between."""
    hp = json.load(open(os.path.join(HERE, "fs_hardpoints.json")))
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
    M = np.diag([1.0, -1.0, 1.0])
    t0 = time.time()
    d.call("set_active_part", part="Car")
    lr = {r["name"]: r for r in d.call("list_routes")["routes"]}
    car_occ = {o["name"]: o["id"] for o in
               d.call("list_occurrences")["occurrences"]}
    out = {"runs": {}, "studies": {}}
    runs = {}        # route name -> (axle, kind, side, row info)
    # --- the moving ends on the uprights ---------------------------------
    for sp in D["motion_hoses"]:
        ax = sp["axle"]
        for right in (False, True):
            rn = sp["route"] + (" (R)" if right else "")
            r = lr.get(rn)
            if r is None:
                out["runs"][rn] = {"pass": False, "error": "the route is not "
                                   "in the car (errored when it was added)"}
                continue
            o = np.asarray(sp["end"]["o"], float)
            z = np.asarray(sp["end"]["z"], float)
            if right:
                o, z = M @ o, M @ z
            k = min(range(len(r["nodes"])), key=lambda i: np.linalg.norm(
                np.asarray(r["nodes"][i].get("at_mm", [1e9] * 3)) - o))
            end = r["nodes"][k]
            moved = float(np.linalg.norm(np.asarray(end["at_mm"]) - o))
            nodes = [_node_spec(n) for n in r["nodes"]]
            on_motor = end.get("kind") == "stop" and \
                end.get("occurrence") == car_occ.get(f"susp_{ax}")
            if not on_motor:
                # an end on a part that stands still in the car: the
                # run's end frame as it is (where it is and its Z) on the
                # upright, so the study carries it
                zo = np.asarray(end.get("z", z), float)
                up = [f"susp_{ax}",
                      f"upright_{ax[0].upper()}{'R' if right else 'L'}"]
                ids = _frame_on(d, "Car", up, f"route end {rn}",
                                end["at_mm"], zo, sp["od"] + 1.0,
                                sp["end"]["stub"])
                nodes[k] = {"stop": {"occurrence": ids[0],
                                     "inner_path": ids[1:],
                                     "frame": f"route end {rn}"},
                            "name": end.get("name") or "end"}
            if sp["kind"] in ("coolant", "phase"):
                # a tail's via points are where it lies at static, not what
                # holds it: from its clip to the fitting it is free, so over
                # the motion it runs from one to the other at its cut length
                # (a via holds its place at every pose:
                # docs/assemblies/routing.md#known-limits)
                nodes = [x for x in nodes if "stop" in x]
            d.call("set_active_part", part="Car")
            args = {"route": rn, "nodes": nodes,
                    "clearance_mm": TIRE_CLEAR_MM}
            # its cut length: the brake hose's, or a tail's run as built
            if not r.get("fixed_length_mm"):
                args["fixed_length_mm"] = round(r["length_mm"], 3)
            try:
                a = d.request("set_route", args)
            except Exception as e:      # noqa: BLE001 - the row says
                out["runs"][rn] = {"axle": ax, "kind": sp["kind"],
                                   "pass": False, "error": str(e)[:400]}
                continue
            runs[rn] = {"axle": ax, "kind": sp["kind"], "type": sp["type"],
                        "length_mm": a.get("fixed_length_mm"),
                        "static_length_before_mm": round(r["length_mm"], 2),
                        "static_length_after_mm": round(a["length_mm"], 2),
                        "end_found_mm": round(moved, 2),
                        # its fitting is on the motor (place_on_motors):
                        # the run ends on it at every pose
                        "end_on": "its fitting, carried by the motor"
                        if on_motor else "a frame on the upright at its "
                        "fitting"}
    # --- the phase cables, as temporary routes ---------------------------
    d.call("add_part", name=MARKERS)
    d.call("set_active_part", part="Car")
    mo = d.call("add_occurrence", part=MARKERS, fixed=True)["id"]
    temp = []
    R_ = {r["name"]: r for r in D["routes"]}
    od = SC.CABLE["hv_phase"]["od_mm"]
    # (the front ones are the car's routes, checked above with the hoses)
    for ax in ("rear",):
        pts = np.asarray(R_[f"phase cable {ax} L"]["points"], float)
        if ax == "rear":
            # its last clip on the rear lower rail (fs_systems.clips)
            q, _ = SY.on_route(pts, 1262.0)
            i0 = int(np.argmax(pts[:, 0] > 1262.0))
        else:
            # out of the conduit's end along the footwell (fs_systems)
            q = np.array([65.0, 205.0, 186.5])
            i0 = int(np.argmax(pts[:, 0] < 65.0))
        tail = np.vstack([q, pts[i0:]])
        L = float(np.sum(np.linalg.norm(np.diff(tail, axis=0), axis=1)))
        G, dg = D["motor_ports"][ax]["gland"]
        dg = SY.unit(dg)
        for right in (False, True):
            rn = f"phase cable {ax}{' (R)' if right else ''} (check)"
            Mx = M if right else np.eye(3)
            qa = Mx @ q
            za = SY.unit(Mx @ (tail[1] - tail[0]))
            d.call("set_active_part", part=MARKERS)
            f0 = add(d, {"type": "Frame", "name": rn + " clip",
                         "kind": "explicit",
                         "origin": [float(v) for v in qa],
                         "z_axis": [float(v) for v in za],
                         "x_axis": [float(v) for v in SY.perp(
                             (0, 0, 1.0) if abs(za[2]) < 0.9 else (1.0, 0, 0),
                             za)],
                         "route": {"bore_mm": od + 1.0, "stub_mm": 0.01}},
                     rn)
            ge = Mx @ (np.asarray(G, float) + dg * 22.0)
            cap = [f"susp_{ax}",
                   f"motor end cap {ax[0].upper()}{'R' if right else 'L'}"]
            # the run arrives along the frame's -Z: into the gland, -dg
            ids = _frame_on(d, "Car", cap, f"route end {rn}", ge,
                            Mx @ dg, od + 1.0, 0.01)
            d.call("set_active_part", part="Car")
            nodes = [{"stop": {"occurrence": mo, "frame": rn + " clip"},
                      "name": "chassis"},
                     {"stop": {"occurrence": ids[0], "inner_path": ids[1:],
                               "frame": f"route end {rn}"}, "name": "gland"}]
            try:
                d.request("add_route", {
                    "kind": "cable", "name": rn, "nodes": nodes,
                    "od_mm": od, "min_bend_radius_mm": PHASE_BEND_MM,
                    "fixed_length_mm": round(L, 2),
                    "clearance_mm": TIRE_CLEAR_MM}, timeout=300)
                temp.append(rn)
                runs[rn] = {"axle": ax, "kind": "phase", "length_mm":
                            round(L, 2), "from": "its " + (
                                "last clip" if ax == "rear"
                                else "conduit's end") + " to its gland"}
            except Exception as e:      # noqa: BLE001 - the row says
                out["runs"][rn] = {"pass": False, "error": str(e)[:400]}
    # --- the studies: the suspension flexible, the rack held -------------
    worst = {}
    for ax in ("front", "rear"):
        sub = f"susp_{ax}"
        d.call("set_active_part", part=sub)
        mates = {m["name"]: m["id"] for m in d.call("list_mates")["mates"]}
        rel = {x["name"]: x["id"] for x in
               d.call("list_relations")["relations"]}
        heave = [s for s in d.call("list_motion_studies")["studies"]
                 if s["name"] == f"{ax} heave"][0]
        held = []
        if ax == "front":
            for rack in (-lock, 0.0, lock):
                c = d.call("add_configuration",
                           name=f"route check rack {rack:+.1f}")["id"]
                d.call("set_configuration", id=c, mate_overrides=[
                    {"mate": mates["rack"], "offset": rack}],
                    suppressed_relations=[rel["roll"]])
                held.append((rack, c))
        else:
            held.append((0.0, heave["configuration"]))
        d.call("set_active_part", part="Car")
        occ = {o["name"]: o["id"] for o in
               d.call("list_occurrences")["occurrences"]}
        d.request("set_occurrence_flexible", {"id": occ[sub],
                                              "flexible": True})
        wheels = [f"{sub}/{wp}_{ax[0].upper()}{s}" for s in "LR"
                  for wp in ("tire", "rim")]
        mine = [rn for rn, x in runs.items() if x["axle"] == ax]
        for rack, c in held:
            d.request("set_occurrence_configuration",
                      {"id": occ[sub], "configuration": c})
            st = d.call("add_motion_study",
                        name=f"routes {ax} rack {rack:+.1f}",
                        driver=mates["lca_L"], driver_path=[occ[sub]],
                        dof="rotation", samples=MOTION_SAMPLES,
                        check_clash=False,
                        **{"from": heave["from"], "to": heave["to"]})
            t = time.time()
            rs = d.request("run_motion_study", {"study": st["id"]},
                           timeout=1800)
            out["studies"][st["name"]] = {
                "id": st["id"], "samples": len(rs.get("samples", [])),
                "run_s": round(time.time() - t, 1),
                "lca_deg": [heave["from"], heave["to"]], "rack_mm": rack}
            for rn in mine:
                t = time.time()
                rep = d.request("route_report", {
                    "route": rn, "study": st["id"],
                    "clearance_to": wheels}, timeout=600)["routes"][0]
                out["studies"][st["name"]].setdefault("report_s", {})[rn] = \
                    round(time.time() - t, 2)
                worst.setdefault(rn, []).append((rack, rep))
        # back to static, rigid as built
        d.request("set_occurrence_configuration",
                  {"id": occ[sub], "configuration": 0})
        d.request("set_occurrence_flexible", {"id": occ[sub],
                                              "flexible": False})
    # --- the rows: each run's worst over every study ---------------------
    for rn, info in runs.items():
        reps = worst.get(rn, [])
        rows, poses = {}, []
        err = [r_.get("error") for _, r_ in reps if r_.get("error")]
        for rack, rep in reps:
            for c in rep.get("checks", []):
                cur = rows.get(c["name"])
                bad = c["status"] == "fail"
                if cur is None or (bad and cur["status"] != "fail") or (
                        c["name"] in ("bend_radius", "clearance")
                        and (cur["status"] == "fail") == bad
                        and c["value"] < cur["value"]) or (
                        c["name"] == "does_not_reach"
                        and c["limit"] > cur["limit"]):
                    rows[c["name"]] = dict(c, rack_mm=round(rack, 1))
            for p_ in rep.get("poses", []):
                poses.append({k: (round(v, 2) if isinstance(v, float) else v)
                              for k, v in p_.items()} | {"rack_mm":
                                                          round(rack, 1)})
        bend = rows.get("bend_radius")
        reach = [p_["reach_mm"] for p_ in poses if p_.get("reach_mm")]
        taut = [p_["taut_mm"] for p_ in poses if p_.get("taut_mm")]
        clear = rows.get("clearance")
        L = info.get("length_mm")
        reach_max = max(reach) if reach else None
        fails = [c["name"] + ": " + c["note"] for c in rows.values()
                 if c["status"] == "fail"]
        passed = (not err and bool(reps) and not fails and reach_max is not None
                  and L >= MOTION_MARGIN * reach_max)
        out["runs"][rn] = info | {
            "min_radius_mm": round(bend["value"], 1) if bend else None,
            "bend_limit_mm": round(bend["limit"], 1) if bend else None,
            "reach_max_mm": round(reach_max, 1) if reach_max else None,
            "taut_max_mm": round(max(taut), 1) if taut else None,
            "margin": round(L / reach_max, 3) if reach_max else None,
            "tire_clear_mm": round(clear["value"], 1) if clear else None,
            "failing": fails, "error": err[:2] or None,
            "pass": bool(passed), "poses": poses}
    # the temporary cables and their markers go; the re-anchored routes stay
    d.call("set_active_part", part="Car")
    for nm in temp:
        d.request("remove_route", {"route": nm})
    d.call("remove_occurrence", id=mo)
    d.call("delete_part", part=MARKERS)
    out["s"] = round(time.time() - t0, 1)
    return out


def round4_rules(D, g, rr=None, motion=None):
    """Round 4's rules, the generator's (fs_safety, fs_brakes): the IA by
    hand, the harness's geometry, the flex hoses over travel and lock."""
    import fs_frame as F
    info = D["info"]
    ia = info["ia_aip"]
    h = info["harness"]["angles"]
    hoses = {k: v for k, v in (motion or {}).items()
             if k.startswith("Brake hose")}
    L = g.lay
    bulk_out = (2 * F.BULK_HALF + 2 * F.R_TUBE,
                F.BULK_TOP_Z - L["z_bulk_low"] + 2 * F.R_TUBE)
    import fs_safety as SF
    f_ = 1.0 - 200.0 / SF.IA_L
    sec200 = [SF.IA_FRONT[i] + (SF.IA_BASE[i] - SF.IA_FRONT[i]) * f_
              for i in (0, 1)]
    zc = sum(ia["ia_yz"][1]) / 2.0
    top100 = zc + 50.0
    import fs_aero as A
    fv = A.front_view_clear(ia["aip_yz"])
    rows = [
        {"id": "T 3.17.1", "summary": "an IA assembly: IA and AIP",
         "result": "pass", "value": {"ia_x": ia["ia_x"], "aip_x": ia["aip_x"]},
         "how": "fs_safety.ia_aip: the FSAE standard IA (Type 12) bolted "
         "on a 1.5 mm steel AIP welded to the bulkhead"},
        {"id": "T 3.17.2", "summary": "IA >= 100 x 200 for 200 mm, under "
         "350 mm, no wider or higher than the AIP",
         "result": "pass" if sec200[0] >= 200 and sec200[1] >= 100 and
         ia["ia_x"][1] - ia["ia_x"][0] >= 200 and top100 <= 350 and
         ia["ia_yz"][0][1] <= ia["aip_yz"][0][1] and
         ia["ia_yz"][1][1] <= ia["aip_yz"][1][1] and
         ia["ia_yz"][1][0] >= ia["aip_yz"][1][0] else "FAIL",
         "value": {"section_200mm_ahead": [round(v, 1) for v in sec200],
                   "required_volume_top_z": round(top100, 1),
                   "ia_yz": ia["ia_yz"], "aip_yz": ia["aip_yz"]},
         "how": "the frustum's section 200 mm ahead of the AIP (it narrows "
         "linearly from base to front); the 100 x 200 x 200 volume centred "
         "in it"},
        {"id": "T 3.17.3", "summary": "AIP 1.5 mm steel, welded: to the "
         "tubes' centrelines, not past their outside",
         "result": "pass" if abs(ia["aip_yz"][0][1] - F.BULK_HALF) < 1e-6
         else "FAIL", "value": {"aip_yz": ia["aip_yz"],
                                "bulkhead_outside_mm": bulk_out}},
        {"id": "T 3.17.5", "summary": "IA to the AIP: >= four M8 8.8 "
         "critical bolts (T 10), or adhesive carrying 60 kN any way "
         "(T 3.2.8: nominal adhesive values halved)",
         "result": "pass" if ia["numbers"]["pass"] else "FAIL",
         "value": ia["numbers"]["attachment"],
         "how": "fs_safety: eight M8 8.8 through the drawing's holes; a "
         "bond is not used (DP460's 31 MPa halved is under T 3.17.7's 24)"},
        {"id": "T 3.17.7", "summary": "the standard IA without a test: "
         "1.5 mm steel AIP welded round its perimeter, bulkhead <= 400 x "
         "350 (or braced), T 3.19.4's front view, adhesive >= 24 MPa if "
         "bonded",
         "result": "pass" if ia.get("standard") and bulk_out[0] <= 400.0
         and bulk_out[1] <= 350.0 and fv["clear"] else "FAIL",
         "value": {"bulkhead_outside_mm": [round(v, 1) for v in bulk_out],
                   "aip": "1.5 mm steel, welded round its perimeter",
                   "front_view": fv, "bonded": False},
         "how": "generator: the bulkhead's outside, the AIP as built, the "
         "front wing's elements against the AIP in front view "
         "(fs_aero.design)"},
        {"id": "T 3.19.1", "summary": "IA: >= 7350 J, <= 20 g average, "
         "<= 40 g peak",
         "result": "pass" if ia.get("standard") else "FAIL",
         "value": {k: ia["numbers"][k] for k in ("ia", "peak_n",
                                                 "energy_needed_j")},
         "how": "the standard IA: no test data asked (T 3.19.1's third "
         "point)"},
        {"id": "T 5.4.5", "summary": "lap belt 60-80 deg (reclined)",
         "result": "pass" if 60.0 <= h["lap_deg"] <= 80.0 else "FAIL",
         "value": h["lap_deg"]},
        {"id": "T 5.5.4", "summary": "shoulder mounts 180-230 apart",
         "result": "pass" if 180 <= h["shoulder_mounts_apart_mm"] <= 230
         else "FAIL", "value": h["shoulder_mounts_apart_mm"]},
        {"id": "T 5.5.5", "summary": "shoulder strap +10 to -20 deg",
         "result": "pass" if -20.0 <= h["shoulder_deg"] <= 10.0 else
         "FAIL", "value": h["shoulder_deg"]},
        route_rule(rr, "T 6.1.8 hoses", "brake flex hoses: the app's "
                   "routes as built (each bend no tighter than the hose's "
                   "2 in, each end in its fitting, cut long enough to "
                   "reach) and, over the travel and the lock, the app's "
                   "route_report over a motion study (routes_over_motion: "
                   "the suspension flexible in the car, the hose's end on "
                   "the upright, its cut length held): no bend under 2 in, "
                   "reaching with 2 % to spare over the shortest run "
                   "keeping that radius, 10 mm off the wheel",
                   ("Brake hose",), {a: {k: x.get(k) for k in (
                       "length_mm", "min_radius_mm", "reach_max_mm",
                       "taut_max_mm", "margin", "tire_clear_mm", "pass")}
                       for a, x in hoses.items()},
                   bool(hoses) and all(x["pass"] for x in hoses.values())),
        route_rule(rr, "T 6.1 lines (design)", "the hard brake lines as "
                   "the app's rigid routes: bent on the tube's own 3 x OD, "
                   "each clip on a straight, clipped at most 450 mm apart, "
                   "each flare in its port", ("Brake line",), None, True)]
    return {"rules": rows, "ia": ia, "harness": info["harness"],
            "brakes": info["brakes"] | {"hoses_over_the_motion": hoses},
            "jack_tow": info.get("jack_tow")}


def main():
    st = stages.current()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=(st is None))
    args = ap.parse_args()
    out_dir = str(st.out) if st is not None else S.out_dir()
    os.makedirs(out_dir, exist_ok=True)
    if st is None:
        d = Client(port=args.port, timeout=900.0)
        st = _StandaloneCtx(d, out_dir, mode="default")
    else:
        d = st.app._remote
        st.data["rules_edition"] = S.RULES
    data = st.data
    import fs_car as K
    g = K.stage_graph()
    D = K.systems_design()
    data["design"] = {"parts": len(D["parts"]),
                      "fasteners": len(D["fasteners"]),
                      "routes": [{k: r[k] for k in ("name", "kind", "od",
                                                    "length_mm", "kg_m")}
                                 for r in D["routes"]],
                      "clips": getattr(SY, "_last_clips", None),
                      "notes": D["notes"], "groups": masses(D),
                      "sources": {p["name"]: {k: v for k, v in
                                              p["source"].items()}
                                  for p in D["parts"].values()}}
    with st.step("numbers (fs_systems_calc)"):
        data["cooling"] = SC.cooling_report()
        data["lv"] = SC.lv_budget()
        data["pump"] = SC.pump()
        data["fans_t_11_11_1"] = {
            "rated_w": {"TSAC fans 4 x 60": 240.0,
                        "radiator fans 2 x 55.2": 110.4},
            "total_w": 350.4, "limit_w": 500.0, "pass": 350.4 <= 500.0}
    src = (st.saved("car_joints") if not isinstance(st, _StandaloneCtx)
           else None) or os.path.join(out_dir, "car.lob")
    dst = os.path.join(out_dir, "systems.lob")
    with st.step("open a copy of the car"):
        if os.path.exists(dst):
            shutil.rmtree(dst)
        shutil.copytree(src, dst)
        ok(d.call("open_project", path=dst), "open")
        import fs_rules as FR
        # the car's requirements are the car's: the rules report counts
        # this project's own
        inherited = FR.requirement_ids(FR.as_app(d))
    with st.step("check_sources on Systems (car)"):
        r = d.call("check_sources", assembly=ASM)
        data["sources"] = {"ok": r["ok"], "by_source": r["by_source"],
                           "rows": len(r["rows"]),
                           "passing": sum(1 for x in r["rows"] if x["ok"]),
                           "failing": r["failing"],
                           "not_checked": sorted({c["what"] for x in
                                                  r["rows"] for c in
                                                  x["checks"] if
                                                  c["state"] ==
                                                  "not_checked"})}
        # the `sourced` requirement on the car (it reads every BOM row of
        # the car: the parts from before this round are the next round's)
        pid = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
        rq = d.call("add_requirement", name="every part of the car sourced",
                    measure={"kind": "sourced", "document": pid["Car"]},
                    bound={"kind": "pass"},
                    source="the systems round: every part bought or made "
                    "with what makes it "
                    "(docs/assemblies/README.md#part-sources)")
        rq2 = d.call("add_requirement", name="every part of the systems "
                     "sourced", measure={"kind": "sourced",
                                         "document": pid[ASM]},
                     bound={"kind": "pass"}, source="the systems round")
        d.request("check_requirements", {"ids": [rq.get("id"),
                                                 rq2.get("id")]},
                  timeout=600)
        reqs = {x["name"]: x for x in d.call("list_requirements").get(
            "requirements", [])}
        data["sourced_requirements"] = {
            k: reqs.get(k, {}).get("state") for k in (
                "every part of the car sourced",
                "every part of the systems sourced")}
        rc = d.call("check_sources", assembly="Car")
        data["sources_car"] = {"rows": len(rc["rows"]),
                               "passing": sum(1 for x in rc["rows"]
                                              if x["ok"]),
                               "by_source": rc["by_source"]}
    with st.step("check_attachment (ground: the frame; the systems)"):
        d.call("set_active_part", part="Car")
        # (and the systems' parts the motors carry, in the suspensions)
        motors = [f"susp_{ax}/{pn}{tag}" for pn, ax, mirr in
                  on_motor_parts(D) for tag in ("", " (R)")[:1 + mirr]]
        r = d.request("check_attachment", {
            "ground": ["Frame (car)/Frame"],
            "occurrences": [ASM] + motors}, timeout=1200)
        data["attachment"] = {
            "ok": r["ok"], "checked": r["checked"], "held": r["held"],
            "credited": r.get("credited"),
            "floating": [{"line": f["line"], "parts": [p["path"] for p in
                                                       f["parts"]]}
                         for f in r["floating"]],
            "refused": r["refused"][:60]}
    with st.step("rule zones as requirements (contained_in)"):
        data["zones"] = zone_requirements(d, g, D)
    with st.step("TSAL visibility (rays)"):
        others = tsal_other_bodies(d, D["info"])
        data["tsal_visibility"] = tsal_visibility(g, D["info"], others)
    data["ev_4_4_3"] = harness_lengths(D, g)
    data["requirements"] = data["zones"].get("rows", [])
    # the routes' own checks as built (docs/assemblies/routing.md#checks):
    # what the hose and line rules read
    with st.step("route_report on the car"):
        # (by its id: after the TSAL's walk of the car's leaves the name
        # once left another document active)
        car_id = {p["name"]: p["id"] for p in
                  d.call("list_parts")["parts"]}["Car"]
        d.call("set_active_part", part=car_id)
        rr = d.request("route_report", {}, timeout=300)
        data["route_report"] = {
            "pass": rr["pass"], "errored": rr["errored_routes"],
            "routes": [{k: r.get(k) for k in ("name", "kind", "pass",
                                               "length_mm", "length_mode",
                                               "error")}
                       | {"checks": [{k: c.get(k) for k in (
                           "name", "status", "value", "limit")}
                           # a clearance row says which body and where
                           | ({"note": c.get("note")} if c["name"] ==
                              "clearance" else {})
                           for c in r["checks"]]}
                       | ({"clearance_mm": r["clearance_mm"]}
                          if r.get("clearance_mm") is not None else {})
                       for r in rr["routes"]]}
    with st.step("runs over the travel and the lock (route_report study)"):
        rom = routes_over_motion(d, D)
        motion = rom["runs"]
        data["routes_over_motion"] = {k: v for k, v in rom.items()
                                      if k != "runs"}
    data["round4"] = round4_rules(D, g, rr, motion)
    data["extra_rules"] = data["round4"]["rules"]
    # the coolant hoses: the app's routes as built, and the motors' over
    # travel and lock (routes_over_motion: route_report over a motion study)
    ch = {k: v for k, v in (motion or {}).items()
          if not k.lower().startswith(("brake hose", "phase cable"))}
    data["cooling_hoses"] = ch
    data["extra_rules"].append(route_rule(
        rr, "T 7.2 (hoses, design)", "the coolant hoses as the app's "
        "routes (each bend no tighter than its type's radius: Samco's "
        "straight hose, or a moulded hose's no tighter than Viper's "
        "moulded elbows; each end on its barb), and each motor's two over "
        "+-30 mm of travel and the rack to either lock with the app's "
        "route_report over a motion study, from the last clip, the end on "
        "the upright (routes_over_motion): no bend under the radius, "
        "reaching with 2 % to spare over the shortest run keeping it, "
        "10 mm off the wheel", ("hose ", "header "),
        {k: {kk: v.get(kk) for kk in (
            "length_mm", "min_radius_mm", "reach_max_mm", "taut_max_mm",
            "margin", "tire_clear_mm", "failing", "pass")}
         for k, v in ch.items()},
        bool(ch) and all(v.get("pass") for v in ch.values())))
    # the phase cables over the same motion (the systems in motion:
    # docs/plans/formula-student-ev.md item 9)
    pc = {k: v for k, v in (motion or {}).items()
          if k.lower().startswith("phase cable")}
    data["phase_cables_over_motion"] = pc
    data["extra_rules"].append({
        "id": "phase cables over the motion (design)",
        "summary": "each motor's phase cables (three LAPP OLFLEX HV EV T6 "
        "1x4 in a trefoil) from where they leave the chassis to the "
        "gland, at their cut length, over +-30 mm of travel and the rack "
        "to either lock (route_report over a motion study): reaching with "
        "2 % to spare, no bend under 8 x a core (43.2 mm), 10 mm off the "
        "wheel",
        "result": "pass" if pc and all(v.get("pass") for v in pc.values())
        else "FAIL",
        "value": {k: {kk: v.get(kk) for kk in (
            "length_mm", "min_radius_mm", "bend_limit_mm", "reach_max_mm",
            "margin", "tire_clear_mm", "failing", "error", "pass")}
            for k, v in pc.items()},
        "how": "the front: the car's cable routes from the conduit's end "
        "to the gland; the rear: temporary cable routes on the generator's "
        "phase cable bodies' ends, free between them "
        "(stage_systems.routes_over_motion)"})
    # the dash packaged (fs_cockpit): the sightline over the hoop, the
    # screen over the wheel, the cockpit shutdown button beside it
    ck = D["info"]["dash"]["cockpit"]
    data["cockpit"] = ck
    data["extra_rules"].append({
        "id": "T 11.4.4 (reach)", "summary": "the cockpit shutdown button "
        ">= 24 mm, in easy reach of the belted driver, alongside the wheel "
        "and unobstructed by it", "result": "pass" if
        ck["shutdown_button"]["pass"] else "FAIL",
        "value": {k: ck["shutdown_button"][k] for k in (
            "diameter_mm", "seen_at_radius_in_wheel_plane_mm",
            "from_the_right_grip_mm")},
        "how": ck["shutdown_button"]["how"]})
    data["extra_rules"].append({
        "id": "dash (design)", "summary": "the dash under the line from the "
        "eye over the front hoop; the screen seen over the wheel and under "
        "the cowl; every dash part over T 4.2's template",
        "result": "pass" if (ck["dash_under_the_hoop_line"]["pass"] and
                             ck["screen"]["pass"] and ck["below"]["pass"])
        else "FAIL",
        "value": {"under_the_hoop_line_mm":
                  ck["dash_under_the_hoop_line"]["least_margin_mm"],
                  "screen_over_the_wheel_mm": min(
                      r["margin_mm"] for r in ck["screen"]["corners"]),
                  "over_the_template_mm":
                  ck["below"]["over_the_template_mm"],
                  "track_seen_from_mm_ahead":
                  ck["over_the_hoop"]["ahead_of_the_front_axle_mm"]},
        "how": "fs_cockpit.check: side-view lines from the eye (generator)"})
    # the tractive system outside the TSAC (fs_hv): the rating walk, the
    # discharge, the TSMPs, the HVD, the RPE, every TS part's lines to the
    # driver, the grounding, and what conductive is within 100 mm of TS
    import fs_hv as HV
    with st.step("conductive parts within 100 mm of TS (app meshes)"):
        gp = ground_proximity(d)
    with st.step("the HV checks (fs_hv)"):
        hv, hv_rows = HV.report(D, g, gp)
    data["hv"] = hv
    data["rules"] = hv_rows
    # the cov2 round's rows (fs_cov2): the TSAL, the BOTS and the springs,
    # the guards, the sound, the wheel, the covers, the envelopes
    import fs_cov2 as CV
    with st.step("the cov2 round's checks (fs_cov2)"):
        loom_w = next((r_.get("wires") or [] for r_ in D["routes"]
                       if r_["name"] == "LV harness"), [])
        cv, cv_rows = CV.report(D, g, D["info"], data["tsal_visibility"],
                                loom_w)
    data["cov2"] = cv
    data["rules"] += cv_rows
    with st.step("the rules as requirements (reported)"):
        sdk = FR.as_app(d)
        # what each line read: the car with its systems (the HV, the
        # cov2 round, the routes and the dash are all built in it)
        FR.publish(sdk, FR.lines(data, "stage_systems"),
                  {"documents": ["Car"]}, "systems")
        data["rule_requirements"] = FR.record(sdk, inherited)
    with st.step("save"):
        data["tab_folders"] = FF.file_tabs(d)
        # the rules' zones (zone_requirements' bodies): this project's own
        zs = [n for n in data["tab_folders"]["unfiled"]
              if n.startswith("Zone ")]
        if zs:
            d.call("create_folder", folder="Rule zones")
            d.call("move_to_folder", part=zs, folder="Rule zones")
            data["tab_folders"]["unfiled"] = [
                n for n in data["tab_folders"]["unfiled"] if n not in zs]
        if isinstance(st, _StandaloneCtx):
            ok(d.call("save_project", path=dst), "save")
    if isinstance(st, _StandaloneCtx):
        with open(os.path.join(out_dir, "systems.json"), "w") as fh:
            json.dump({"stage": "systems", "data": data,
                       "steps": data["steps"], "failures": st.failures},
                      fh, indent=1, default=_jsonable)
    else:
        data.update(S.plain_json(data))


CONDUCTIVE = ("alumin", "steel", "copper", "titanium", "carbon", "brass")


def ground_proximity(d):
    """EV 3.1.4 by the app: every leaf of `Car` whose material conducts
    (metal, CFRP) and whose mesh comes within 100 mm of a TS leaf (the
    TSAC's box, the motors, the systems' TS parts: fs_hv.is_ts_part), and
    its ground path (fs_hv.ground_path, by its part's name, then its
    path); fasteners are grounded through what they clamp."""
    import fs_hv as HV
    import fs_mount as M
    T = M.Tree(d, "Car")
    cache = {}

    def info(lf):
        p = lf["part"]
        if p not in cache:
            r = d.call("mass_properties", part=p)
            mats = sorted({b.get("material") or "" for b in
                           r.get("bodies", [])})
            cache[p] = (r["bbox_mm"], mats)
        b, mats = cache[p]
        lo, hi = np.array(b["min"], float), np.array(b["max"], float)
        C = np.array([[x, y, z] for x in (lo[0], hi[0])
                      for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        W = (lf["R"] @ C.T).T + lf["p"]
        return W.min(axis=0), W.max(axis=0), mats

    def is_ts(key, part):
        return (key.startswith("Accumulator/TSAC box/")
                or "/motor_" in key or HV.is_ts_part(part)
                or part.startswith("Phase cables front"))

    def fastener(part):
        return part.startswith(("ISO ", "DIN ", "ASME ")) or any(
            w in part for w in (" bolt", " screw", " nut", " stud"))
    ts, cand = [], []
    for k, lf in T.leaves.items():
        if k.startswith(("Frame (car)/Frame", "Driver")):
            continue
        try:
            with S.probe_muted(d):
                lo, hi, mats = info(lf)
        except Exception:                  # noqa: BLE001
            continue
        if is_ts(k, lf["part"]):
            ts.append((k, lo, hi))
        elif any(c in m for m in mats for c in CONDUCTIVE) and \
                not fastener(lf["part"]):
            cand.append((k, lf["part"], lo, hi, mats))
    near, pairs = {}, 0
    for k, part, lo, hi, mats in cand:
        for tk, tlo, thi in ts:
            gap = np.maximum(0.0, np.maximum(tlo - hi, lo - thi))
            if float(np.linalg.norm(gap)) > 100.0:
                continue
            pairs += 1
            try:
                with S.probe_muted(d):
                    r = d.call("measure", a={"occurrence": k},
                               b={"occurrence": tk}, mode="mesh",
                               within_mm=100.0)
            except Exception:              # noqa: BLE001
                continue
            if r.get("within"):
                near[k] = {"part": part, "materials": mats, "ts": tk,
                           "path": HV.ground_path(part) or
                           HV.ground_path(k)}
                break
    missing = sorted(k for k, v in near.items() if not v["path"])
    return {"count": len(near), "pairs_measured": pairs,
            "ts_leaves": len(ts), "candidates": len(cand),
            "parts": near, "missing": missing, "pass": not missing,
            "how": "the app's meshes (measure within_mm 100) between every "
            "conductive leaf of Car and every TS leaf whose boxes come "
            "within 100 mm; each found part's ground path from "
            "fs_hv.GROUND_PATHS (EV 3.1.4: < 100 Ohm; the rotating wheel "
            "parts need none, EV 3.1.5)"}


def zone_requirements(d, g, D):
    """Each zone a body in its own part; an assembly 'Systems rules' that
    places the zones and the parts they judge at the top level (what
    contained_in takes); a requirement per part."""
    rows = []
    Z = zones(g, D["info"])
    d.call("add_assembly", name="Systems rules")
    for nm, rule, b, parts, why in Z:
        d.call("add_part", name=nm)
        d.call("set_active_part", part=nm)
        T.box(d, nm, {"x": b["x"], "y": b["y"], "z": b["z"]})
    d.call("set_active_part", part="Systems rules")
    rules_id = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}[
        "Systems rules"]
    placed = {}
    for nm, rule, b, parts, why in Z:
        zid = ok(d.call("add_occurrence", part=nm, name=nm, fixed=True),
                 nm)["id"]
        for pn in parts:
            p = D["parts"][pn]
            hands = [("", False)] + ([(" (R)", True)] if p["mirror"] else [])
            for suf, mirror in hands:
                key = pn + suf
                if key not in placed:
                    tr = {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}
                    if mirror:
                        tr["mirror"] = True
                    placed[key] = ok(d.call("add_occurrence", part=pn,
                                            name=key, fixed=True,
                                            transform=tr), key)["id"]
                r = d.call("add_requirement", name=f"{rule}: {key} in its "
                           "zone", measure={"kind": "contained_in",
                                            "document": rules_id,
                                            "a": placed[key], "b": zid},
                           bound={"kind": "at_most", "value": 0.0},
                           source=why, rule=rule)
                rows.append({"name": f"{rule}: {key} in its zone",
                             "id": r.get("id"), "zone": b, "why": why})
    ids = [r["id"] for r in rows if r.get("id") is not None]
    res = d.request("check_requirements", {"ids": ids}, timeout=1200)
    lst = d.call("list_requirements")
    st = {x["name"]: x for x in lst.get("requirements", [])}
    for r in rows:
        x = st.get(r["name"], {})
        r["state"] = x.get("state")
        r["value"] = (x.get("evidence") or {}).get("value")
    return {"rows": rows, "all_pass": all(r["state"] == "pass"
                                          for r in rows)}


if __name__ == "__main__":
    main()
