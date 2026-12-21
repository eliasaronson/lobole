# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The systems round of the Formula Student EV (docs/plans/formula-student-
ev.md): the inverters, the cooling, the LV system, the shutdown circuit's
parts, the dash and the accelerator, the harness.

    tools/nix-run 'python3 generators/fs_ev/stage_systems.py --port <port>'

fs_systems.py lays them out (data), fs_systems_calc.py chose them (numbers);
`build_systems` here builds them into a document's `Systems (car)` assembly
-- fs_car.build_systems calls it, so the car carries them -- and `weld_tabs`
welds every weld-on tab to its frame tubes (fs_mount.join, kind weld).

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
    if k == "step":
        # a bought part's vendor CAD (vendor_step: converted once to a
        # BREP in the cache), turned and placed; the active part is
        # switched back to after the conversion's scratch part
        import vendor_step as VS
        path = {"amk_2wd": VS.amk_2wd_step}[b["vendor"]](d)
        d.call("set_active_part", part=d_part[0])
        r = d.request("import_step", {
            "path": path, "keep_origin": True, "up_axis": "none",
            "placement": {"rotate_deg": b["rotate_deg"],
                          "translate_mm": b["translate_mm"]}}, timeout=600)
        if r.get("error") or (r.get("regen") or {}).get("failed"):
            raise SystemExit(f"{b['name']}: import_step: {r}")
        st = d.call("get_state")
        return max(f["id"] for f in st["features"])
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
    if k == "film":
        # a cut film (fs_markings): its entities as they are, letters too
        calls, _ = body_calls(b)
        sk = add(d, calls[0]["params"]["feature"])
        return add(d, dict(calls[1]["params"]["feature"], sketch_id=sk))
    if k == "hull_plate":
        # a plate whose outline is the app's hull of circles (sketch_hull
        # over construction circles: their tangent hull, no sampling)
        sk = add(d, {"type": "Sketch", "name": b["name"] + " sketch",
                     "plane": {"origin": b["o"], "normal": b["n"],
                               "uAxis": b["u"]},
                     "entities": [dict(_circle((a, c), 2.0 * r), id=i + 1,
                                       construction=True)
                                  for i, (a, c, r) in
                                  enumerate(b["circles"])]})
        d.call("sketch_hull", sketch=sk,
               entities=list(range(1, len(b["circles"]) + 1)))
        return add(d, {"type": "Extrude", "name": b["name"],
                       "sketch_id": sk, "distance": b["t"],
                       "mode": "new_body", "end_mode": "blind"})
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
        # sketch's loop may not cross its outline), each as a body taken
        # from this one: an extrusion that cuts goes through every body
        # made before it, and one sheet's notch slotted its neighbours
        cuts = [{"k": "plate", "name": f"notch {k_ + 1}",
                 "o": [float(c) for c in np.asarray(b["o"], float) - n * 0.5],
                 "u": b["u"], "n": b["n"], "poly": cp, "holes": [],
                 "t": float(b["t"]) + 1.0}
                for k_, cp in enumerate(b.get("cuts") or [])]
        fid = less_bodies(d, dict(b, cut_bodies=cuts + list(
            b.get("cut_bodies") or [])), fid)
        # a tube's own section cut through it (a seal round the tube: its
        # bore is the tube, not a polygon beside it)
        for k_, (pts_, od_) in enumerate(b.get("cut_pipes") or []):
            cv = add(d, {"type": "Curve3D",
                         "name": f"{b['name']} bore {k_ + 1} path",
                         "kind": "bent_path", "radius": 10.0,
                         "points": [[float(v) for v in q] for q in pts_]})
            add(d, {"type": "Pipe", "name": f"{b['name']} bore {k_ + 1}",
                    "path_id": cv, "outer_diameter": float(od_),
                    "wall_thickness": 0.0, "mode": "cut"})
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
        return less_bodies(d, b, fid)
    raise SystemExit(f"unknown body kind {k}")


def less_bodies(d, b, fid):
    """The bodies a seal closes round (`cut_bodies`) cut out of it as
    solids: its inside is each body itself (fs_systems.edge_trims)."""
    for k_, ob in enumerate(b.get("cut_bodies") or []):
        ob = dict(ob, name=f"{b['name']} cut {k_ + 1} {ob.get('name', '')}")
        tid = build_body(d, ob)
        fid = add(d, {"type": "Boolean",
                      "name": f"{b['name']} less {k_ + 1}",
                      "target_id": fid, "tool_id": tid,
                      "op": "subtract"})
    return fid


BUILD_ERRORS = []


def body_calls(b):
    """The add_feature calls that build body `b` without an answer between
    them (a box, a revolved profile, a plate with its tapped holes), each
    naming an earlier one by {"$ref": n} (1-based within the list), and
    the 1-based index of the call that makes the body; None for a body
    whose later features need an answer first (a pipe's former retried, a
    sweep, a hull, a notch or a cut through it). The same features, in the
    same order, as build_body adds them one call at a time."""
    def af(f):
        return {"method": "add_feature", "params": {"feature": f}}
    k = b["k"]
    if k == "box":
        (x0, x1), (y0, y1), (z0, z1) = b["x"], b["y"], b["z"]
        return [af({"type": "Sketch", "name": b["name"] + " profile",
                    "plane": T._plane_xy(z0),
                    "entities": T._poly([(x0, y0), (x1, y0), (x1, y1),
                                         (x0, y1)])}),
                af({"type": "Extrude", "name": b["name"],
                    "sketch_id": {"$ref": 1}, "distance": float(z1 - z0),
                    "mode": "new_body", "end_mode": "blind"})], 2
    if k == "rev":
        e, w = np.array(b["e"]), np.array(b["w"])
        plane = {"origin": b["a"], "normal": [float(c) for c in
                                              np.cross(e, w)],
                 "uAxis": b["e"]}
        ents = SH.rounded_entities([(r, z) for r, z, _ in b["prof"]],
                                   [rr for _, _, rr in b["prof"]])
        return [af({"type": "Sketch", "name": b["name"] + " profile",
                    "plane": plane, "entities": ents}),
                af({"type": "Revolve", "name": b["name"],
                    "sketch_id": {"$ref": 1}, "axis": {
                        "kind": "custom", "origin": b["a"],
                        "direction": b["w"]},
                    "angle_deg": 360.0, "mode": "new_body"})], 2
    if k == "film":
        return [af({"type": "Sketch", "name": b["name"] + " sketch",
                    "plane": {"origin": b["o"], "normal": b["n"],
                              "uAxis": b["u"]}, "entities": b["entities"]}),
                af({"type": "Extrude", "name": b["name"],
                    "sketch_id": {"$ref": 1}, "distance": b["t"],
                    "mode": "new_body", "end_mode": "blind"})], 2
    if k == "plate" and not (b.get("cuts") or b.get("cut_bodies")
                             or b.get("cut_pipes")):
        n = np.array(b["n"])
        plane = {"origin": b["o"], "normal": b["n"], "uAxis": b["u"]}
        outline = SH.rounded_entities(b["poly"], b["radii"]) \
            if any(r > 0 for r in b.get("radii") or ()) \
            else T._poly(b["poly"])
        ents = outline + [_circle((a, c), dd) for a, c, dd in b["holes"]]
        for lp in b.get("loops", []):
            ents += T._poly(lp)
        calls = [af({"type": "Sketch", "name": b["name"] + " sketch",
                     "plane": plane, "entities": ents}),
                 af({"type": "Extrude", "name": b["name"],
                     "sketch_id": {"$ref": 1}, "distance": b["t"],
                     "mode": "new_body", "end_mode": "blind"})]
        for k_, (a_, c_, sz, dp, near) in enumerate(b.get("taps") or []):
            t_ = float(b["t"])
            o_ = np.asarray(b["o"], float) + \
                (n * -0.5 if near else n * (t_ + 0.5))
            nn = -n if near else n
            calls.append(af({"type": "Sketch",
                             "name": f"{b['name']} tap {k_ + 1}",
                             "plane": {"origin": [float(c) for c in o_],
                                       "normal": [float(c) for c in nn],
                                       "uAxis": b["u"]},
                             "entities": [_circle((a_, -c_ if near else c_),
                                                  2.0)]}))
            depth = (t_ + 1.0) if dp is None else dp + 0.5
            calls.append(af({"type": "Hole",
                             "name": f"{b['name']} {sz} tap {k_ + 1}",
                             "hole_kind": "simple",
                             "sketch_id": {"$ref": len(calls)},
                             "depth": depth, "thread_depth": depth,
                             "drill_point_deg": 180.0,
                             "fit": {"thread": sz, "kind": "tapped"}}))
        return calls, 2
    return None


def _shift_refs(x, by):
    if isinstance(x, dict):
        if set(x) == {"$ref"}:
            return {"$ref": x["$ref"] + by}
        return {k: _shift_refs(v, by) for k, v in x.items()}
    if isinstance(x, list):
        return [_shift_refs(v, by) for v in x]
    return x


def _build_bodies(d, bodies, log=print):
    """Each body's creating feature id, in order: the bodies body_calls
    can say in one go as one batch (one regeneration, one round trip:
    the car's systems were ~3000 add_feature calls), the rest one call at
    a time; a batch the app refuses or whose regeneration fails is rolled
    back and its bodies built one by one, so a body that fails is named
    as before."""
    fids = [None] * len(bodies)
    pend = []                           # (index, calls, its creating call)

    def one(i):
        b = bodies[i]
        try:
            fids[i] = build_body(d, b)
        except (SystemExit, Exception) as e:      # noqa: BLE001
            # a failed body is the receipt's, not the whole build's: undo
            # its half-made features and carry on
            log(f"   error {d_part[0]} / {b['name']}: {str(e)[:160]}")
            BUILD_ERRORS.append({"part": d_part[0], "body": b["name"],
                                 "error": str(e)[:300]})
            st = d.call("get_state")
            for f in reversed(st.get("features", [])):
                if f.get("name", "").startswith(b["name"]):
                    d.call("delete_feature", feature_id=f["id"])

    def flush():
        if not pend:
            return
        calls, at = [], []
        for i, cl, ci in pend:
            at.append((i, len(calls) + ci))
            calls += _shift_refs(cl, len(calls))
        try:
            r = d.request("batch", {"calls": calls, "rollback_on": "regen"},
                          timeout=600.0)
            bad = r.get("failed") or (r.get("regen") or {}).get("failed")
        except Exception as e:      # noqa: BLE001 - one by one below
            r, bad = None, str(e)
        if r is not None and not bad:
            res = r.get("results") or []
            for i, n in at:
                fids[i] = res[n - 1].get("id")
        else:
            for i, _, _ in pend:
                one(i)
        pend.clear()

    for i, b in enumerate(bodies):
        bc = body_calls(b)
        if bc is None:
            flush()
            one(i)
        else:
            pend.append((i, bc[0], bc[1]))
    flush()
    return fids


d_part = [""]


def build_part(d, p, log=print):
    d.call("add_part", name=p["name"])
    d.call("set_active_part", part=p["name"])
    if p.get("sheet"):
        ok(d.call("set_sheet_metal_rules", **p["sheet"]), p["name"])
    if p.get("print"):
        proc, mat = p["print"]
        ok(d.call("set_print_process", process=proc, material=mat),
           p["name"])
    d_part[0] = p["name"]
    fids = _build_bodies(d, p["bodies"], log)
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
    src = {k: v for k, v in p["source"].items() if not k.startswith("_")}
    ok(d.call("set_part_source", part=p["name"], **src), p["name"] + " src")
    import fs_sight as FS
    if FS.is_cover(p["name"]):
        SY.set_service(d, p["name"], p["material"], SY.SILICONE_SERVICE
                       if p["name"].startswith(("Firewall grommet",
                                                SY.EDGE_TRIM)) else None)
    if p.get("mass_g") and n:
        split = p.get("mass_split")
        per = [b.get("mass_g") for b in p["bodies"]]
        if split or (all(v for v in per) and len(per) == n):
            # each body its own stated mass (a unit and its connector)
            vals = ([split.get(b["name"]) for b in p["bodies"]] if split
                    else per)
            d.call("set_active_part", part=p["name"])
            for i, v in enumerate(vals):
                if v:
                    ok(d.call("set_mass_override", body=i, mass_g=float(v)),
                       p["name"] + " mass")
        else:
            # the whole part's mass, shared by volume at every reading: the
            # catalogue's where its source gives it, so the two cannot drift
            cat = src.get("catalogue_mass_g")
            bought = src.get("source") == "bought"
            basis = ("datasheet" if bought and p["source"].get(
                "_verified", True) else "estimate")
            S.weigh_part(d, p["name"], None if cat and abs(
                cat - p["mass_g"]) <= 1e-6 * p["mass_g"] else p["mass_g"],
                basis=basis)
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
    calls.append({"method": "add_fastener", "params": S.with_class({
        "standard": f["std"], "size": f["size"],
        "length": f["length"], "position": f["head"],
        "orientation": HW.quat_z(ax)})})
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
    [(part, axle, the hands it stands on: "LR", the right one mirrored,
    or one hand's own, as drawn)]."""
    return [(p["name"], p["on_motor"], "LR" if p["mirror"] else
             p.get("on_hand") or "L")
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
    for pn, ax, hands in on_motor_parts(D):
        asm = f"susp_{ax}"
        d.call("set_active_part", part=asm)
        occs = {o["name"]: o for o in
                d.call("list_occurrences")["occurrences"]}
        for hand in hands:
            right = hand == "R" and len(hands) == 2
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
    import fs_tree as TR
    parts = {p["id"]: p["name"] for p in d.call("list_parts")["parts"]}
    R0, p0 = np.eye(3), np.zeros(3)
    asm = top
    for nm in names:
        d.call("set_active_part", part=asm)
        o = [x for x in d.call("list_occurrences")["occurrences"]
             if x["name"] == nm][0]
        tr = o["transform"]
        R = R0 @ TR.quat_R(tr["orientation"])
        if tr.get("mirror") or o.get("mirrored"):
            R = R @ np.diag([1.0, -1.0, 1.0])
        p0 = R0 @ np.array(tr["position"], float) + p0
        R0 = R
        asm = parts[o["part_id"]]
    return R0, p0


def join_declared(d, joints, top, path_of):
    """Every declared joint (fs_systems Design.joint) as a joined set
    (fs_mount.join, in the lowest assembly holding both sides): the two
    parts joined wherever they touch, a mate a face pair. A side's point
    and face kind say where the design means it; the app finds the faces
    that touch. path_of(part, mirrored): the side's occurrence path of
    names from `top` (None: not placed); a mirrored joint's right hand
    joins the parts' (R) twins. Returns a row per joint and hand."""
    rows, seen = [], set()
    for j in joints:
        hands = [("L", False)] + ([("R", True)] if j["mirror"] else [])
        for hand, mirr in hands:
            pa, pb = path_of(j["a"][0], mirr), path_of(j["b"][0], mirr)
            row = {"why": j["why"], "kind": j["kind"], "hand": hand}
            if pa is None or pb is None:
                miss = j["a"][0] if pa is None else j["b"][0]
                rows.append(dict(row, error=f"{miss} is not placed"))
                continue
            if (pa, pb) in seen:        # a centred part: one join holds
                continue
            seen.add((pa, pb))
            try:
                with S.probe_muted(d):
                    r = FM.join(d, top, j["kind"],
                                f"{j['kind']} {j['why'][:40]} {hand}",
                                [pa], [pb])
            except SystemExit as e:
                rows.append(dict(row, error=str(e)[:200]))
                continue
            ms = r.get("mates", [])
            if j.get("only_face"):
                drop = [m for m in ms if j["only_face"] not in [
                    (f or {}).get("element") for f in (m.get("face_a"),
                                                       m.get("face_b"))]]
                d.call("set_active_part", part=r["home"])
                for m in drop:
                    d.request("remove_mate", {"id": m["id"]})
                d.call("set_active_part", part=top)
                ms = [m for m in ms if m not in drop]
            rows.append(dict(
                row, joints=len(ms),
                gap_mm=max(m["gap_mm"] for m in ms) if ms else None,
                error=None if ms else
                f"apart: {[(x.get('nearest'), x.get('gap_mm')) for x in r.get('apart', [])]}"))
    return rows


def leaf_paths(d, top):
    """Every leaf under `top` by its id chain: its path of names."""
    import fs_tree as TR
    ps = d.call("list_parts")["parts"]
    out = {}
    for lf in TR.leaves(d, top, {p["id"]: p["name"] for p in ps},
                        {p["name"]: p["type"] for p in ps}):
        out.setdefault(tuple(lf["ids"]),
                       "/".join(lf["path"] + (lf["occurrence"],)))
    d.call("set_active_part", part=top)
    return out


def make_joints(d, D, built, top, systems_path):
    """Every declared joint (fs_systems Design.joint) in the assembly
    `top` (join_declared): a systems part by its occurrence, one outside
    them ('ext') by its path."""
    paths = leaf_paths(d, top)

    def path_of(part, mirr):
        if isinstance(part, dict):          # outside the systems
            return "/".join(part.get("ext_r", part["ext"]) if mirr
                            else part["ext"])
        oid = part_chain(built, systems_path,
                         part + (" (R)" if mirr else ""))
        if oid is None and mirr:
            # a centred part (not mirrored): both hands' joints on it
            oid = part_chain(built, systems_path, part)
        return None if oid is None else paths.get(tuple(oid))
    return join_declared(d, D.get("joints", []), top, path_of)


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


# the routes through the main firewall that pass through a grommet in an
# opening the car cuts
# (docs/assemblies/routing.md#allowance-and-the-grommet): the FR4 layer's
# hole the grommet's, seated on its driver-side face; the aluminium's the
# grommet's barrel, round the same run. None now: the LV loom and the rear
# brake trunk pass it through bulkhead fittings (fs_loom.BH_PART,
# fs_brakes.rear_tee), whose solid bodies fill their holes (T 4.8.2: a
# run's inside is no seal)
FIREWALL_OPENING_ROUTES = ()
FW_GROMMET_WALL = 4.0      # the grommet's barrel, radially (hole - run)
FW_GROMMET_BORE = 0.0      # its bore over the run's diameter: none, its
#                            lips seal on the run (a 0.5 mm gap round the
#                            LV loom let T 4.8.2's lines through)
FW_AL_HOLE_EXTRA = 0.3     # the aluminium's hole over the barrel, radially


# the vent hose's hole in the undertray: this much all round (a drilled
# hole in the CFRP sandwich, its edge sealed)
VENT_HOLE_CLEARANCE = 1.0


def firewall_openings(d, top="Car"):
    """A grommet and two openings (the firewall's two layers) where each
    FIREWALL_OPENING_ROUTES branch crosses the firewall inside its
    outline. Each grommet a bought part with its Frame (route:
    panel_hole_mm, bore_mm), placed in `top`; the app seats it and cuts
    the holes (stage_car_joints, after the routes and their clips).
    Returns a row per crossing: the openings' ids, the grommet's fit and
    the gap the run has in the aluminium's hole."""
    import math
    import fs_controls as C
    import fs_shapes as SHP
    layers = {}
    for nm in ("Firewall insulator (FR4, driver side)",
               "Firewall aluminium (TS side)"):
        d.call("set_active_part", part=nm)
        layers[nm] = d.call("mass_properties")["bbox_mm"]
    fr4_box = layers["Firewall insulator (FR4, driver side)"]
    x_fw = float(fr4_box["min"][0])
    z_top = float(fr4_box["max"][2])
    d.call("set_active_part", part=top)
    occ = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    ck = occ["Cockpit (car)"]
    d.call("set_active_part", part="Cockpit (car)")
    cocc = {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}
    fr4 = cocc["Firewall insulator (FR4, driver side)"]
    al = cocc["Firewall aluminium (TS side)"]
    d.call("set_active_part", part=top)
    rows = []
    for rt in d.call("list_routes")["routes"]:
        if rt["name"] not in FIREWALL_OPENING_ROUTES:
            continue
        nodes = {n["id"]: n["at_mm"] for n in rt["nodes"]}
        for bi, br in enumerate(rt.get("branches") or [{"nodes": [
                n["id"] for n in rt["nodes"]],
                "diameter_mm": rt["diameter_mm"]}]):
            P = [nodes[k] for k in br["nodes"]]
            for a, b in zip(P, P[1:]):
                if (a[0] - x_fw) * (b[0] - x_fw) >= 0:
                    continue
                t = (x_fw - a[0]) / (b[0] - a[0])
                z = a[2] + t * (b[2] - a[2])
                if z > z_top:
                    continue            # over the firewall's top
                run = float(br.get("diameter_mm") or rt["diameter_mm"])
                # (a run crossing at an angle: its section in the panel's
                # plane is run / cos, and across the grommet's length it
                # walks L tan further)
                ab = [b[i] - a[i] for i in range(3)]
                cos_ = abs(ab[0]) / math.sqrt(sum(c * c for c in ab))
                st = C.FW_INSULATOR + C.FW_AL
                g_len = st + 1.5 + 2.0
                walk = g_len * math.sqrt(max(1.0 - cos_ * cos_, 0.0)) / cos_
                bore = round(run / cos_ + walk + FW_GROMMET_BORE, 1)
                hole = round(bore - FW_GROMMET_BORE + 2 * FW_GROMMET_WALL, 1)
                gname = f"Firewall grommet ({rt['name']})"
                d.call("add_part", name=gname)
                d.call("set_active_part", part=gname)
                rb, rh = bore / 2.0, hole / 2.0
                # (its Z out of the FR4's driver-side face: a lip there,
                # the barrel through both layers, a lip behind them)
                build_body(d, SHP.rev("grommet", (0.0, 0.0, 0.0),
                                      (0.0, 0.0, 1.0),
                                      [(rb, -st - 1.5), (rh + 1.5, -st - 1.5),
                                       (rh + 1.5, -st), (rh, -st), (rh, 0.0),
                                       (rh + 3.0, 0.0), (rh + 3.0, 2.0),
                                       (rb, 2.0)]))
                add(d, {"type": "Frame", "name": "panel", "kind": "explicit",
                        "origin": [0.0, 0.0, 0.0], "z_axis": [0.0, 0.0, 1.0],
                        "x_axis": [1.0, 0.0, 0.0],
                        "route": {"bore_mm": bore, "panel_hole_mm": hole}},
                    gname + " frame")
                d.call("set_material", body=0, material="rubber")
                ok(d.call("set_part_source", part=gname, source="bought",
                          vendor="generic", part_number=(
                              f"silicone grommet, {hole:g} mm panel hole, "
                              f"{bore:g} mm bore, {st:g} mm panel")),
                   gname + " src")
                SY.set_service(d, gname, rating=SY.SILICONE_SERVICE)
                d.call("set_active_part", part=top)
                g = ok(d.call("add_occurrence", part=gname, name=gname,
                              fixed=False), gname)
                thr = [{"route": rt["id"], "branch": bi}] \
                    if rt.get("branches") else [{"route": rt["id"]}]
                a1 = d.request("add_opening", {
                    "panel": {"occurrence": ck, "inner_path": [fr4]},
                    "name": f"{rt['name']} through the firewall's FR4",
                    "through": thr,
                    "allowance": {"for": "grommet", "part": g["id"]}},
                    timeout=1200)
                a2 = d.request("add_opening", {
                    "panel": {"occurrence": ck, "inner_path": [al]},
                    "name": f"{rt['name']} through the firewall's aluminium",
                    "through": thr, "shape": "round",
                    "clearance_mm": (hole - run / cos_) / 2.0
                    + FW_AL_HOLE_EXTRA},
                    timeout=1200)
                o1, o2 = a1.get("opening") or {}, a2.get("opening") or {}
                rows.append({
                    "route": rt["name"], "branch": bi,
                    "at_mm": [round(v, 1) for v in (x_fw, a[1] + t * (
                        b[1] - a[1]), z)],
                    "run_mm": round(run, 2), "panel_hole_mm": hole,
                    "angle_deg": round(math.degrees(math.acos(cos_)), 1),
                    "bore_mm": bore, "openings": [o1.get("id"), o2.get("id")],
                    "fit": (o1.get("grommet") or {}).get("fit"),
                    "gap_mm": [round(c["gap_mm"], 2)
                               for c in o2.get("crossings", [])],
                    "errors": (a1.get("errored_openings") or [])
                    + (a2.get("errored_openings") or [])})
    return rows


# the coolant hoses through the TS bay's skirt ahead of the SIS diagonal's
# crossing (fs_hv.bay_skirt: D["info"]["bay_skirt"]["grommeted"]): a round
# hole in each layer cut round the hose as the app lays it, this much all
# round, with a split silicone grommet in it the model does not place
# (the opening's allowance)
SKIRT_HOLE_CLEARANCE = 0.5
SKIRT_GROMMET_MM = 1.0


def skirt_openings(d, D, top="Car"):
    """A hole in each of the TS bay skirt's two layers where each hose
    fs_hv.bay_skirt grommets crosses it (its low piece, ahead of the SIS
    diagonal's crossing: the app lays those hoses up to 15 mm off their
    drawn path, so the hole is cut round the run as laid). Returns a row
    per hose and layer: the opening's id, its crossings' gaps, errors."""
    import fs_hv as HV
    sk = (D.get("info") or {}).get("bay_skirt") or {}
    names = sk.get("grommeted") or []
    if not names:
        return []

    def occ_ids(part):
        d.call("set_active_part", part=part)
        return {o["name"]: o["id"] for o in
                d.call("list_occurrences")["occurrences"]}
    top_ = occ_ids(top)
    sysm = occ_ids("Systems (car)")
    sub = next(k for k in sysm if k.startswith("TS bay and inverters"))
    bay = occ_ids(f"Systems: {sub}") if f"Systems: {sub}" in {
        p["name"] for p in d.call("list_parts")["parts"]} else None
    if bay is None:
        raise SystemExit("skirt_openings: no part for the systems' "
                         f"sub-assembly {sub!r}")
    d.call("set_active_part", part=top)
    routes = {r["name"]: r["id"] for r in d.call("list_routes")["routes"]}
    rows = []
    for layer in (HV.SKIRT_AL, HV.SKIRT_IN):
        d.call("set_active_part", part=layer)
        body = next((b["created_by"] for b in d.call("get_state")["bodies"]
                     if b.get("name") == "skirt"), None)
        d.call("set_active_part", part=top)
        if body is None:
            raise SystemExit(f"skirt_openings: {layer} has no body 'skirt'")
        for rn in names:
            if rn not in routes:
                raise SystemExit(f"skirt_openings: no route {rn!r}")
            a = d.request("add_opening", {
                "panel": {"occurrence": top_["Systems (car)"],
                          "inner_path": [sysm[sub], bay[layer]],
                          "body_id": body},
                "name": f"{rn} through the {layer}",
                "through": [{"route": routes[rn]}], "shape": "round",
                "clearance_mm": SKIRT_HOLE_CLEARANCE,
                "allowance": {"for": "grommet", "mm": SKIRT_GROMMET_MM}},
                timeout=1200)
            o = a.get("opening") or {}
            rows.append({"route": rn, "layer": layer,
                         "opening": o.get("id"),
                         "gap_mm": [round(c["gap_mm"], 2)
                                    for c in o.get("crossings", [])],
                         "notch": any(x.get("notch") for x in
                                      o.get("outlines") or []),
                         "errors": (a.get("errored_openings") or [])
                         + ([o["error"]] if o.get("error") else [])})
    return rows


def vent_openings(d, top="Car"):
    """A hole in the undertray where each catch can's vent hose passes it
    to its end under the undertray (T 7.2.9: out of the bodywork), round,
    VENT_HOLE_CLEARANCE all round. Returns a row per side: the opening's
    id and its errors."""
    def occ_ids(part):
        d.call("set_active_part", part=part)
        return {o["name"]: o["id"] for o in
                d.call("list_occurrences")["occurrences"]}
    # (a sub-assembly's part is not named as its occurrence is)
    top_ = occ_ids(top)
    body = occ_ids("Bodywork (car)")
    under = occ_ids("Bodywork: undertray, nose, sidepods")
    sysm = occ_ids("Systems (car)")
    cool = occ_ids("Systems: Cooling")
    # (the sandwich: the part's largest body, its inserts the rest)
    d.call("set_active_part", part="Undertray")
    sheet = max(d.call("get_state")["bodies"],
                key=lambda b: b["volume_mm3"])["created_by"]
    d.call("set_active_part", part=top)
    rows = []
    for nm in (SY.VENT_PART, SY.VENT_PART + " (R)"):
        a = d.request("add_opening", {
            "panel": {"occurrence": top_["Bodywork (car)"],
                      "inner_path": [body["Undertray, nose and sidepods"],
                                     under["Undertray"]],
                      "body_id": sheet},
            "name": f"{nm} through the undertray",
            "through": [{"occurrence": top_["Systems (car)"],
                         "inner_path": [sysm["Cooling"], cool[nm]]}],
            "shape": "round", "clearance_mm": VENT_HOLE_CLEARANCE},
            timeout=1200)
        o = a.get("opening") or {}
        rows.append({"part": nm, "opening": o.get("id"),
                     "errors": a.get("errored_openings") or []})
    return rows


def make_routes(d, D, built, top, systems_path):
    """Every route the design declares (Design.app_route) as add_route in
    the assembly `top` (docs/assemblies/routing.md), and the right hand's
    of a mirrored one: a stop is a frame on a systems part or ({'ext':
    path}) on one outside them, a via point is on the frame or ('on') on
    another occurrence, in order along the run (the clips are the app's,
    on the built car: fs_clips). The project's route types first, the
    frames on parts outside the systems (Design.ext_frame) in their parts'
    own coordinates. Each route's part takes its source (bought by the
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
            if r["name"] in ROUTE_PRIORITY:
                args["priority"] = ROUTE_PRIORITY[r["name"]]
            if r["name"] in ROUTE_BUNDLED:
                args["bundled_with"] = [
                    n + (" (R)" if right else "")
                    for n in ROUTE_BUNDLED[r["name"]]]
            # (a motor hose's is asked with its tail, once its clips hold it:
            # fs_systems.motor_hose_tails)
            if r["kind"] in ("hose", "cable") and \
                    "clearance_mm" not in args and not r.get("tail"):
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


def weld_tabs(d, top, frame, systems):
    """A weld (a joint mate a face pair) between every weld-on tab (the
    parts named '... (frame weld-on)') and the frame tubes it lies on, in
    the assembly `top`: the app's joined sets (fs_mount.join), every body
    of a tab on a tube. frame / systems: the paths of names, from `top`,
    to the frame part and to the systems' assembly. Returns a row per
    mate (tab, gap_mm) and one per body apart (tab, body, and an error,
    or a warning where it meets its tube on an edge within reach)."""
    T_ = FM.Tree(d, top)
    tabs = sorted(k for k, lf in T_.leaves.items()
                  if k.startswith(systems + "/") and
                  "weld-on" in lf["part"])
    r = FM.join(d, top, "weld", "weld-on tabs on the frame", tabs, [frame],
                per_body=True)
    rows = [{"tab": m["a"], "gap_mm": m.get("gap_mm")}
            for m in r.get("mates", [])]
    for x in r.get("apart", []):
        # within the weld's reach but no face facing the tube's: the tab
        # meets the tube on an edge (a tube inclined under it), held by
        # the part's other welds; further off, it is not welded at all
        gap = x.get("gap_mm")
        edge = gap is not None and gap <= FM.JOINT_TOUCH_MM
        rows.append({"tab": x["path"], "body": x.get("body"),
                     "warning" if edge else "error":
                     f"{'on an edge only' if edge else 'apart'}: nearest "
                     f"{x.get('nearest')} {gap} mm"})
    return rows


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
    # the firewall's rear face (fs_controls.firewall: its insulator at the
    # stand-off behind the hoop, the aluminium behind that)
    x_fw_rear = (L["x_mh"] + S.TUBE["main_hoop"][0] / 2.0 + C.FW_STANDOFF
                 + C.FW_INSULATOR + C.FW_AL)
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
         "fs_sight's contained_in against the RPE's hull)"),
        # "approximately on the centreline in rear view" places the lamp,
        # it does not bound its length: a lamp centred on the centre line
        # whose ends stay within 150 mm of it (HELLA's slim lamp is 283
        # long; the old +-120 was a box round the 150 mm envelope it
        # replaced). fs_systems builds it symmetric about y 0
        ("Zone T 6.3.3 brake light", "T 6.3.3",
         {"x": (L["x_rear"], L["x_rear"] + 120.0), "y": (-150.0, 150.0),
          "z": (S.TIRE_LOADED_R_MM, pc["shoulder"][1])},
         ["Brake light (Hella 2DA 980 887-411, 24 V)"],
         "between the wheels' centre line and the shoulder's height, "
         "centred on the centre line (its ends within 150 mm of it), at "
         "the rear"),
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
        ("Zone T 7.2.8 catch cans", "T 7.2.8",
         {"x": (x_fw_rear, L["x_rear"] + 400.0), "y": (-800.0, 800.0),
          "z": (-50.0, z_mid)},
         ["Coolant catch can (OBP 0.5 L)"],
         f"rearward of the firewall's rear face (x {x_fw_rear:.1f}: "
         "the main hoop's rear surface, the stand-off, both layers) and "
         f"below the driver's shoulder level (z {z_mid:.0f}: the centre "
         "of Percy's shoulder circle, T 4.3's 95th percentile template); "
         "secure: the can's bracket on its welded tab, two M5"),
    ]
    dv = (info or {}).get("dv")
    if dv:
        bl_top = info["safety"]["brake_light"]["z"][1]
        out += [
            ("Zone T 14.9.2 side ASSIs", "T 14.9.2",
             {"x": (L["x_mh"] + 15.0, L["x_rear"]), "y": (-800.0, 800.0),
              "z": (600.0, mh_top - 160.0)},
             ["AS status indicator (side)"],
             "behind the driver's compartment (behind the main hoop's rear "
             f"face), from 600 mm up to 160 mm under the hoop's top "
             f"({mh_top:.0f}); one each side (the right the left's mirror)"),
            ("Zone T 14.9.2 rear ASSI", "T 14.9.2",
             {"x": (L["x_rear"] - 250.0, L["x_rear"] + 400.0),
              "y": (-40.0, 40.0), "z": (bl_top + 100.0, mh_top - 160.0)},
             ["AS status indicator (rear)"],
             "at the rear (reading: within 250 mm ahead of the frame's "
             "rear end, behind the rear axle), on the centreline (the "
             "lamp centred on it, "
             f"within +-40 mm), from 100 mm over the brake light's top "
             f"({bl_top:.0f}) up to 160 mm under the hoop's top"),
        ]
    return out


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


# EV 4.4.3: TS wiring outside the RPE cannot reach the cockpit opening or
# the driver wherever it breaks. A broken cable's free end swings about the
# hold on its side of the break (a clip, a gland, the duct's end), no
# further than the cable's length from that hold to the next: a ray from
# each hold in every direction, out to that length, meets the first solid
# in its way (a cable does not pass through a panel or a tube), and fails
# where that is the driver or where it passes into the cockpit opening's
# template (T 4.1.1) first. A hold that moves with a wheel (the motor's
# gland) is cast from where the upright puts it at each end of the travel
# and (front) the rack at either lock and straight ahead
# (fs_hardpoints' kinematics).
REACH_RAYS = 2000
REACH_STEP_MM = 10.0        # the opening's prism sampled along each ray
DRIVER_OCC = "Driver"
REACH_IGNORE = ("Phase cables", "Motor lead gland", "P-clip 12 mm",
                "Harness clip tabs")


def gland_poses(axle, P):
    """Where the upright carries a point P (the left corner's, car frame)
    over the travel's ends and static, and at the front the rack at
    either lock and straight ahead: a list of points."""
    import fs_hardpoints as H
    hp = H.load()
    g = H.corner(axle, hp["solution"][axle])
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
    racks = (-lock, 0.0, lock) if axle == "front" else (0.0,)
    out = []
    P = np.asarray(P, float)
    for rack in racks:
        for tz in (-H.DROOP_MM, 0.0, H.JOUNCE_MM):
            x = H.solve_pose(g, tz, rack)
            out.append(H.pose_points(g, x)[1](P))
    return out


def phase_holds(D):
    """Each motor lead outside the RPE as (cable, hold, points, free
    length): held at the chassis (the rear's last P-clip on the lower rail,
    the front's at the duct's end) and at its gland on the motor (where
    the upright carries it: gland_poses); its free length between them
    its length along the run."""
    R = {r["name"]: r for r in D["routes"]}
    out = []
    mir = np.diag([1.0, -1.0, 1.0])
    rear = np.asarray(R["phase cable rear L"]["points"], float)
    x_clip = 1272.0         # fs_systems.clips: its clip on the rear rail
    q, _ = SY.on_route(rear, x_clip)
    i0 = int(np.argmax(rear[:, 0] > x_clip))
    tail = np.vstack([q, rear[i0:]])
    L_r = SY.route_length(tail)
    front = R.get(SY.PHASE_FRONT)
    fp = np.asarray(front["points"], float)
    L_f = float(SY.PHASE_FRONT_LEN)
    gl = {"rear": gland_poses("rear", rear[-1]),
          "front": gland_poses("front", fp[-1])}
    for right in (False, True):
        M = mir if right else np.eye(3)
        tag = " (R)" if right else ""
        out.append((f"phase cable rear{tag}", "clip on the rear lower rail",
                    [M @ q], L_r))
        out.append((f"phase cable rear{tag}", "gland on the motor",
                    [M @ p for p in gl["rear"]], L_r))
        out.append((f"phase cable front{tag}", "the duct's end",
                    [M @ fp[0]], L_f))
        out.append((f"phase cable front{tag}", "gland on the motor",
                    [M @ p for p in gl["front"]], L_f))
    return out


def _in_poly(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def ev_4_4_3_reach(d, D, g, top="Car with driver"):
    """EV 4.4.3's reach (above): per cable, each hold's rays, what the
    nearest of them first met and whether any reached the driver or the
    cockpit opening. Returns {cable: {...}, "pass": bool}."""
    import fs_mount as FMn
    TW = FMn.Tree(d, top)
    ign = [{"occurrence": "/".join(str(i) for i in lf["ids"])}
           for k, lf in TW.leaves.items()
           if lf["part"].startswith(REACH_IGNORE)]
    lay = getattr(g, "lay", {}) or {}
    opening = T.opening_template(lay["opening_x"]) \
        if "opening_x" in lay else None
    z_open = lay.get("opening_z_bottom")
    out, ok_all = {}, True
    d.call("set_active_part", part=top)
    for cable, hold, Ps, L in phase_holds(D):
        R_ = float(L)
        a = d.request("ray_cast", {
            "origins_mm": [[float(v) for v in P] for P in Ps],
            "directions": {"sphere": REACH_RAYS}, "max_mm": R_,
            "ignore": ign}, timeout=600)
        driver, into, firsts = 0, 0, {}
        for ry in a.get("rays") or []:
            hit = ry.get("hit")
            occ = ry.get("occurrence") or ""
            dist = float(ry.get("distance_mm") or R_) if hit else R_
            if hit:
                nm = occ.split("/")[-1]
                firsts[nm] = min(firsts.get(nm, 1e9), dist)
                # (the driver's own occurrence, by its whole name: the
                # push bar is under "Driver safety, IA and jacking")
                if DRIVER_OCC in occ.split("/"):
                    driver += 1
                    continue
            if opening is not None and z_open is not None:
                o = np.asarray(ry["origin_mm"], float)
                u = np.asarray(ry["direction"], float)
                u = u / max(np.linalg.norm(u), 1e-12)
                for t in np.arange(0.0, dist, REACH_STEP_MM):
                    q = o + u * t
                    if q[2] >= z_open and _in_poly(q[0], q[1], opening):
                        into += 1
                        break
        ok_ = driver == 0 and into == 0
        ok_all = ok_all and ok_
        row = out.setdefault(cable, {"holds": [], "pass": True})
        row["holds"].append({
            "hold": hold, "at_mm": [[round(float(v), 1) for v in P]
                                    for P in Ps],
            "free_mm": round(float(L), 1),
            "rays": len(a.get("rays") or []), "to_driver": driver,
            "into_opening": into,
            "nearest": sorted(((round(v, 1), k) for k, v in firsts.items()),
                              key=lambda x: x[0])[:4]})
        row["pass"] = row["pass"] and ok_
    out["pass"] = ok_all
    return out


def dc_bends(D):
    """The HV DC runs' bends against the cable maker's minimum
    (fs_systems_calc.CABLE["hv_dc_16"]), at the inside of the bend: each
    run's former as drawn (the Pipe's, on the cable's axis) and the largest
    its corners admit (on every leg the tangents of the corners at its two
    ends fit it together; a leg at a run's end has one), less half the
    cable."""
    import math
    lim = SC.CABLE["hv_dc_16"]["bend_fixed_mm"]
    rows = {}
    for r in D["routes"]:
        if not r["name"].startswith("HV DC"):
            continue
        legs = np.diff(np.asarray(r["points"], float), axis=0)
        ln = np.linalg.norm(legs, axis=1)
        # tan(half the turn) at each leg's two ends: none at the run's
        t_ = [0.0] + [math.tan(math.acos(max(-1.0, min(1.0, float(
            u @ v) / (a * b)))) / 2.0) for u, v, a, b in
            zip(legs, legs[1:], ln, ln[1:])] + [0.0]
        best = min(float(a) / max(p + q, 1e-9)
                   for a, p, q in zip(ln, t_, t_[1:]))
        rb = min(float(r.get("bend_r") or 0.0), best)
        half = float(r["od"]) / 2.0
        rows[r["name"]] = {"inside_radius_mm": round(rb - half, 1),
                           "axis_radius_mm": round(rb, 1),
                           "corners_admit_mm": round(best - half, 1)}
    ok_ = bool(rows) and all(v["inside_radius_mm"] >= lim
                             for v in rows.values())
    return {"id": "HV DC cables' bends (design)",
            "summary": "each HV DC run (Coroplast 9-2611 16 mm2) bent no "
            f"tighter than the maker's minimum laid static ({lim:g} mm: 3 x "
            "its OD, at the inside of the bend)",
            "result": "pass" if ok_ else "FAIL",
            "value": {"limit_mm": lim, "source":
                      SC.CABLE["hv_dc_16"]["source"], "runs": rows},
            "how": "the generator's runs as drawn: the Pipe's former and "
            "the largest radius each run's corners admit, less half the "
            "cable's OD"}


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


# The routes that run together by design and may touch
# (docs/assemblies/routing.md#routes-keep-clear-of-each-other): each name
# and the earlier routes it is bundled with (the right side's each with its
# own, " (R)"). The two 3/4 in hoses at the TS bay's wall leave its upper
# and lower unions side by side (3.6 mm apart where they run together)
ROUTE_BUNDLED = {
    "hose inverter to tee": ("hose pump to inverter",),
}

# Routes solved before the rest (the later of two yields:
# docs/assemblies/routing.md#routes-keep-clear-of-each-other): each brake
# hose's run is set by its corner's travel, its length cut to it and
# checked over the motion, where a coolant hose round it has length to
# spare and steers
ROUTE_PRIORITY = {"Brake hose front": 1, "Brake hose rear": 1}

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
    # (the LV loom states the default 5 mm; what it holds of it is in the
    # route report, the trunk's least between the seat's side and the
    # front TS duct: README "Route clearance")
}
TIRE_CLEAR_MM = 10.0     # a run off the wheel (the tire), at worst
# a coolant hose off everything of the suspension it passes (the arms, the
# pushrod, the rocker, the damper, the tie rod) over the travel and the lock:
# the car's own clearance between a run and a body (ROUTE_CLEAR_DEFAULT_MM)
SUSP_CLEAR_MM = ROUTE_CLEAR_DEFAULT_MM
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


def susp_clear(rep, racks, samples):
    """A hose's least gap to the suspension over its studies, and where, from
    a route_report against the whole sub-assembly: a pose the report did not
    measure, a study short of its samples or an error fails it."""
    if not rep:
        return {"pass": False, "error": "not reported"}
    poses = rep.get("poses", [])
    got = [p for p in poses if p.get("clearance_mm") is not None]
    want = samples * len({p.get("study") for p in poses} - {None}
                         or {None})
    out = {"poses": len(got), "limit_mm": SUSP_CLEAR_MM}
    if rep.get("error") or len(got) < max(want, samples):
        return out | {"pass": False, "error": rep.get("error") or
                      f"{len(got)} of {max(want, samples)} poses measured"}
    worst = {}       # rack -> its nearest pose
    for p in got:
        k = round(racks[p["study"]], 1) if p.get("study") in racks else 0.0
        if k not in worst or p["clearance_mm"] < worst[k]["clearance_mm"]:
            worst[k] = p
    least = min(p["clearance_mm"] for p in worst.values())
    return out | {
        "least_mm": round(least, 2),
        "by_rack": {str(k): {"mm": round(p["clearance_mm"], 2),
                             "to": (p.get("nearest") or "-").split("/")[-1],
                             "sample": p.get("sample")}
                    for k, p in sorted(worst.items())},
        "pass": least >= SUSP_CLEAR_MM}


def routes_over_motion(d, D, restore=True):
    """Each run that moves with an upright -- the brake hoses, the motors'
    coolant tails and the phase cables -- over the corner's travel (the
    suspension's heave study, T 2.5.1's +-30 mm) by the rack to either lock
    and straight ahead (front), with the app's route_report over motion
    studies (docs/assemblies/routing.md#over-a-motion): the suspension
    placed flexible in the car, a study per rack position (held by the
    study's `holds`) driving the lower wishbone, each run checked at its
    cut length over all its axle's studies in one report, whose rows are
    the worst of them and name the study and the sample.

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
    hp = S.load_json(os.path.join(HERE, "fs_hardpoints.json"))
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
    M = np.diag([1.0, -1.0, 1.0])
    t0 = time.time()
    d.call("set_active_part", part="Car")
    lr = {r["name"]: r for r in d.call("list_routes")["routes"]}
    car_occ = {o["name"]: o["id"] for o in
               d.call("list_occurrences")["occurrences"]}
    out = {"runs": {}, "studies": {}}
    runs = {}        # route name -> (axle, kind, side, row info)
    # each run as built, put back once the studies are done: the check
    # frees a tail between its clip and its fitting and holds it off the
    # wheel, and a tail so solved at static lies where its slack falls
    # (into the radiator, at the front); the project is saved as built
    # and as route_report read it
    built = {}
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
            spans = None
            if sp["kind"] == "phase":
                # a tail's via points are where it lies at static, not what
                # holds it: from its clip to the fitting it is free, so over
                # the motion it runs from one to the other at its cut length
                # (a via holds its place at every pose:
                # docs/assemblies/routing.md#known-limits)
                nodes = [x for x in nodes if "stop" in x]
            elif sp["kind"] == "coolant" and r.get("spans"):
                # one hose: its run held by its clips and via points, its
                # tail (the span stating its length, from its last clip to
                # the fitting) free between them, so the tail's via points
                # go and the span keeps its length (the nodes renumbered
                # in order, the span by their new ids)
                sp_ = r["spans"][0]
                ix = {n["id"]: i for i, n in enumerate(r["nodes"])}
                i0, i1 = sorted((ix[sp_["from"]], ix[sp_["to"]]))
                keep = [i for i in range(len(nodes))
                        if not (i0 < i < i1 and "via" in nodes[i])]
                nodes = [nodes[i] for i in keep]
                new = {i: k + 1 for k, i in enumerate(keep)}
                spans = [{"from": new[ix[sp_["from"]]],
                          "to": new[ix[sp_["to"]]],
                          "length_mm": sp_["length_mm"]}]
            d.call("set_active_part", part="Car")
            built[rn] = r
            args = {"route": rn, "nodes": nodes,
                    "clearance_mm": TIRE_CLEAR_MM}
            if spans:
                args["spans"] = spans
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
    reps = {}        # route name -> its report over its axle's studies
    susp = {}        # a coolant hose's, its clearance to the suspension
    racks = {}       # study id -> the rack it holds
    for ax in ("front", "rear"):
        sub = f"susp_{ax}"
        d.call("set_active_part", part=sub)
        mates = {m["name"]: m["id"] for m in d.call("list_mates")["mates"]}
        rel = {x["name"]: x["id"] for x in
               d.call("list_relations")["relations"]}
        heave = [s for s in d.call("list_motion_studies")["studies"]
                 if s["name"] == f"{ax} heave"][0]
        cfg = heave["configuration"]
        if ax == "front":
            # the heave's configuration holds the rack at centre: one that
            # leaves it to the studies' holds (as corner_motion's)
            cfg = d.call("add_configuration",
                         name="route check (rack free)")["id"]
            d.call("set_configuration", id=cfg,
                   suppressed_relations=[rel["roll"]])
        d.call("set_active_part", part="Car")
        occ = {o["name"]: o["id"] for o in
               d.call("list_occurrences")["occurrences"]}
        d.request("set_occurrence_flexible", {"id": occ[sub],
                                              "flexible": True})
        d.request("set_occurrence_configuration",
                  {"id": occ[sub], "configuration": cfg})
        wheels = [f"{sub}/{wp}_{ax[0].upper()}{s}" for s in "LR"
                  for wp in ("tire", "rim")]
        sids = []
        for rack in ((-lock, 0.0, lock) if ax == "front" else (0.0,)):
            kw = {"from": heave["from"], "to": heave["to"]}
            if ax == "front":
                kw["holds"] = [{"mate": mates["rack"], "path": [occ[sub]],
                                "value_mm": rack}]
            st = d.call("add_motion_study",
                        name=f"routes {ax} rack {rack:+.1f}",
                        driver=mates["lca_L"], driver_path=[occ[sub]],
                        dof="rotation", samples=MOTION_SAMPLES,
                        check_clash=False, **kw)
            out["studies"][st["name"]] = {
                "id": st["id"], "lca_deg": [heave["from"], heave["to"]],
                "rack_mm": rack}
            sids.append(st["id"])
            racks[st["id"]] = rack
        # (run once all are added: a study added makes one already run stale)
        for x in [x for x in out["studies"].values() if x["id"] in sids]:
            t = time.time()
            rs = d.request("run_motion_study", {"study": x["id"]},
                           timeout=1800)
            x.update(samples=len(rs.get("samples", [])),
                     run_s=round(time.time() - t, 1))
        for rn in [rn for rn, x in runs.items() if x["axle"] == ax]:
            t = time.time()
            reps[rn] = d.request("route_report", {
                "route": rn, "studies": sids, "clearance_to": wheels},
                timeout=1800)["routes"][0]
            if len(sids) == 1:
                # (over one study the answer does not name it)
                for x in (reps[rn].get("checks", []) +
                          reps[rn].get("poses", [])):
                    x.setdefault("study", sids[0])
            out.setdefault("report_s", {})[rn] = round(time.time() - t, 2)
            if runs[rn]["kind"] == "coolant":
                # the same poses against the whole suspension, so no part of
                # it is left out by not being named
                t = time.time()
                susp[rn] = d.request("route_report", {
                    "route": rn, "studies": sids, "clearance_to": [sub]},
                    timeout=1800)["routes"][0]
                out.setdefault("susp_report_s", {})[rn] = round(
                    time.time() - t, 2)
        # back to static, rigid as built
        d.request("set_occurrence_configuration",
                  {"id": occ[sub], "configuration": 0})
        d.request("set_occurrence_flexible", {"id": occ[sub],
                                              "flexible": False})
    # --- the rows: each run's checks, the worst over its studies ---------
    for rn, info in runs.items():
        rep = reps.get(rn) or {}
        err = [rep["error"]] if rep.get("error") else []
        rows = rep.get("checks", [])

        def row_of(name):
            """Its row: a chain's one, or per stated span the one nearest
            failing (least over its limit)."""
            return min((c for c in rows if c["name"] == name), key=lambda c:
                       (c["status"] != "fail", c["value"] - c["limit"]),
                       default=None)

        def where(c):
            return {"rack_mm": round(racks[c["study"]], 1), **{
                k: c[k] for k in ("sample", "driver_deg") if k in c}} \
                if c and "study" in c else None
        poses = [{k: (round(v, 2) if isinstance(v, float) else v)
                  for k, v in p_.items()} |
                 {"rack_mm": round(racks[p_["study"]], 1)}
                 for p_ in rep.get("poses", [])]
        bend = row_of("bend_radius")
        reach = [p_["reach_mm"] for p_ in poses if p_.get("reach_mm")]
        taut = [p_["taut_mm"] for p_ in poses if p_.get("taut_mm")]
        clear = row_of("clearance")
        L = info.get("length_mm")
        reach_max = max(reach) if reach else None
        fails = [c["name"] + ": " + c["note"] for c in rows
                 if c["status"] == "fail"]
        passed = (not err and bool(rep) and not fails and reach_max is not None
                  and L >= MOTION_MARGIN * reach_max)
        out["runs"][rn] = info | {
            "min_radius_mm": round(bend["value"], 1) if bend else None,
            "bend_limit_mm": round(bend["limit"], 1) if bend else None,
            "reach_max_mm": round(reach_max, 1) if reach_max else None,
            "taut_max_mm": round(max(taut), 1) if taut else None,
            "margin": round(L / reach_max, 3) if reach_max else None,
            "tire_clear_mm": round(clear["value"], 1) if clear else None,
            "worst_at": {k: where(row_of(k)) for k in (
                "bend_radius", "does_not_reach", "clearance")},
            "failing": fails, "error": err[:2] or None,
            "pass": bool(passed), "poses": poses}
        if info["kind"] == "coolant":
            out["runs"][rn]["suspension"] = susp_clear(
                susp.get(rn), racks, MOTION_SAMPLES)
    out["s"] = round(time.time() - t0, 1)
    if not restore:
        # (the caller drops this model: it saved the car before, and opens
        # that again)
        return out
    # every run back as built (its nodes, spans, length and clearance),
    # so the saved project is the one the static route_report reads
    t1 = time.time()
    d.call("set_active_part", part="Car")
    out["restored"] = {}
    for rn, r in built.items():
        args = {"route": rn,
                "nodes": [_node_spec(n) for n in r["nodes"]],
                "spans": r.get("spans") or [],
                "clearance_mm": r.get("clearance_mm")}
        if r.get("fixed_length_mm"):
            args["fixed_length_mm"] = r["fixed_length_mm"]
        else:
            args["slack_pct"] = r.get("slack_pct", 0.0)
        if args["clearance_mm"] is None:
            args.pop("clearance_mm")
        a = d.request("set_route", args, timeout=300)
        out["restored"][rn] = round(a["length_mm"] - r["length_mm"], 3)
    # the temporary cables and their markers go
    for nm in temp:
        d.request("remove_route", {"route": nm})
    d.call("remove_occurrence", id=mo)
    d.call("delete_part", part=MARKERS)
    out["restore_s"] = round(time.time() - t1, 1)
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
        route_rule(rr, "T 6.1.8", "brake flex hoses: the app's "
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
        # the car's requirements are the car's (car.lob states and checks
        # them): copied here they would be carried unchecked, stale once
        # this stage moves what they read, and counted in this project's
        # roll-up. This project holds only the rows this stage states.
        carried = sorted(FR.requirement_ids(FR.as_app(d)))
        for rid in carried:
            d.call("remove_requirement", id=rid)
        data["car_requirements_dropped"] = len(carried)
        inherited = set()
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
        motors = [f"susp_{ax}/{pn}{tag}" for pn, ax, hands in
                  on_motor_parts(D) for tag in ("", " (R)")[:len(hands)]]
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
    data["ev_4_4_3"] = harness_lengths(D, g)
    data["requirements"] = data["zones"].get("rows", [])
    with st.step("runs over the travel and the lock (route_report study)"):
        # checked on a model this stage then drops: the car saved first and
        # opened again after, where putting 28 runs back as built (each a
        # solve), the temporary cables and their markers took 30-45 s
        ok(d.call("save_project", path=dst), "save before the motion")
        rom = routes_over_motion(d, D, restore=False)
        ok(d.call("open_project", path=dst), "open again")
        motion = rom["runs"]
        data["routes_over_motion"] = {k: v for k, v in rom.items()
                                      if k != "runs"}
    # the routes' own checks as built (docs/assemblies/routing.md#checks),
    # after the runs over the motion put them back as built: what the hose
    # and line rules read, and what the saved project holds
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
    data["round4"] = round4_rules(D, g, rr, motion)
    data["extra_rules"] = data["round4"]["rules"]
    # the catch cans' size and their vent hoses (T 7.2.6, T 7.2.9)
    data["extra_rules"] += catch_can_rows(d, D)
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
    # and off the suspension that moves past them, every hose of every
    # corner: one missing from the motion check fails it
    want = {sp["route"] + m for sp in D["motion_hoses"]
            if sp["kind"] == "coolant" for m in ("", " (R)")}
    sc = {k: (ch.get(k) or {}).get("suspension") or {
        "pass": False, "error": (ch.get(k) or {}).get("error") or
        "not measured"} for k in sorted(want)}
    data["extra_rules"].append({
        "id": "coolant hoses off the suspension (design)",
        "summary": f"each motor's two coolant hoses >= {SUSP_CLEAR_MM:g} mm "
        "from every part of its axle's suspension, both sides, over +-30 mm "
        "of travel and the rack to either lock",
        "result": "pass" if sc and all(v["pass"] for v in sc.values())
        else "FAIL", "value": sc,
        "how": "route_report over the motion studies with its clearance to "
        "the whole suspension sub-assembly (stage_systems."
        "routes_over_motion); the fitting a hose ends on, and a diameter of "
        "hose beside it, are not measured"})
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
        "id": "T 11.4.4", "summary": "the cockpit shutdown button "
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
    # what the rules ask of the car's outside (fs_seen, fs_markings): the
    # field of vision, the keep-outs round the wheels, the bodywork's side
    # sections and the markings as built
    import fs_markings as MK
    import fs_seen as SEEN
    import fs_sight as SIGHT
    import fs_mount as FMT
    with st.step("the outside: vision, keep-outs, sections, markings"):
        TWD = FMT.Tree(d, SIGHT.WITH_DRIVER)
        vis = SEEN.vision(d, g, TWD, SIGHT.WITH_DRIVER)
        abeam = SEEN.wheels_abeam(d, TWD, SIGHT.WITH_DRIVER)
        koz = SEEN.keep_out(d)
        sec = SEEN.side_sections(d, g)
        data["seen"] = {"vision": vis, "abeam": abeam,
                        "keep_out": koz, "sections": sec}
        seen_rows = SEEN.report(vis, abeam, koz, sec) + \
            MK.rows(d, D["info"]["markings"])
    import fs_probe as PB
    with st.step("the probe at the TS enclosures"):
        data["probe"] = PB.probe(d, TWD, SIGHT.WITH_DRIVER)
        seen_rows += PB.rows(data["probe"])
    # the envelopes and what they hold, EV 4.10.8's eyes, T 4.8.2's and
    # T 7.2.3's lines to the driver: requirements the app answers
    # (fs_sight). After the runs over the motion: their study and
    # temporary routes change the car, and a row checked before them
    # would be recorded stale
    import fs_sight as V
    with st.step("envelopes and lines of sight (fs_sight)"):
        data["sight"] = V.systems_sight(d, g, D)
    # T 2.3.1: rays from inside the cockpit against what closes it (the
    # AIP is the systems', so the whole car is needed)
    with st.step("T 2.3.1: rays from inside the cockpit (ray_cast)"):
        data["cockpit_rays"] = V.cockpit(d, g)
    # the tractive system outside the TSAC (fs_hv): the rating walk, the
    # discharge, the TSMPs, the HVD, the RPE, every TS part's lines to the
    # driver, the grounding, and what conductive is within 100 mm of TS
    import fs_hv as HV
    with st.step("conductive parts within 100 mm of TS (app meshes)"):
        gp = ground_proximity(d)
    with st.step("the HV checks (fs_hv)"):
        hv, hv_rows = HV.report(D, g, gp, data["sight"])
    data["hv"] = hv
    data["rules"] = hv_rows
    # the cov2 round's rows (fs_cov2): the TSAL, the BOTS and the springs,
    # the guards, the sound, the wheel, the covers, the envelopes
    import fs_cov2 as CV
    with st.step("the cov2 round's checks (fs_cov2)"):
        import fs_loom
        loom_w = [w for r_ in D["routes"] if r_["name"] in fs_loom.ROUTES
                  for w in r_.get("wires") or []]
        cv, cv_rows = CV.report(D, g, D["info"], loom_w, data["sight"])
    data["cov2"] = cv
    data["rules"] += cv_rows + seen_rows
    # the driverless hardware's rows the layout answers (fs_dv)
    import fs_dv as DV
    data["rules"] += DV.report(D)
    data["rules"].append(V.cockpit_row(data["cockpit_rays"]))
    # EV 4.4.3: where a broken motor lead can reach (ray_cast from its
    # holds), and the HV DC runs' bends against the cable maker's minimum
    with st.step("EV 4.4.3: the motor leads' reach (ray_cast)"):
        reach = ev_4_4_3_reach(d, D, g)
    data["ev_4_4_3_reach"] = reach
    import fs_rules as R_
    data["rules"].append(R_.report(
        "EV 4.4.3", reach["pass"],
        {k: {"pass": v["pass"],
             "holds": [{kk: h[kk] for kk in ("hold", "free_mm", "rays",
                                              "to_driver", "into_opening")}
                       for h in v["holds"]]}
         for k, v in reach.items() if k != "pass"},
        f"from each hold of each motor lead ({REACH_RAYS} rays over the "
        "sphere, out to its free length to the next hold; the gland's from "
        "each end of the travel and the lock): none meets the "
        "driver or passes into the cockpit opening's template before "
        "something solid (ray_cast on the car with its driver)"))
    data["extra_rules"].append(dc_bends(D))
    with st.step("the rules as requirements (reported)"):
        sdk = FR.as_app(d)
        # what each line read: the car with its systems (the HV, the
        # cov2 round, the routes and the dash are all built in it)
        # (a clause fs_sight's requirements answer is theirs alone: its
        # row in data["rules"] only summarises them for the receipt)
        FR.publish(sdk, FR.lines(data, "stage_systems",
                                 restated=V.RESTATED),
                   {"documents": ["Car"]}, "systems")
        data["rule_requirements"] = FR.record(sdk, inherited)
    with st.step("the requirements this stage moved, checked again"):
        # (the `sourced` rows were checked before the routes, the hulls
        # and the reported rows changed what they read: saved unchecked
        # they open stale)
        chk = d.request("check_requirements", {}, timeout=3600)
        states = {}
        for r in d.call("list_requirements").get("requirements", []):
            states[r.get("state")] = states.get(r.get("state"), 0) + 1
        data["recheck"] = {"checked": chk.get("checked"), "states": states}
        if states.get("stale"):
            st.fail("requirements", f"{states['stale']} stale after the "
                    "recheck")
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
    path); fasteners are grounded through what they clamp. A pair the app
    could not measure is `unread` and fails the row: it is not a part that
    is far enough."""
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
        elif any(c in m.replace("polycarbonate", "") for m in mats
                 for c in CONDUCTIVE) and \
                not fastener(lf["part"]):
            cand.append((k, lf["part"], lo, hi, mats))
    near, pairs, unread = {}, 0, []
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
            except Exception as e:         # noqa: BLE001
                unread.append(f"{k} to {tk}: {str(e)[:160]}")
                continue
            if r.get("within"):
                near[k] = {"part": part, "materials": mats, "ts": tk,
                           "path": HV.ground_path(part) or
                           HV.ground_path(k)}
                break
    missing = sorted(k for k, v in near.items() if not v["path"])
    return {"count": len(near), "pairs_measured": pairs,
            "ts_leaves": len(ts), "candidates": len(cand),
            "parts": near, "missing": missing, "unread": unread,
            "pass": not missing and not unread,
            "how": "the app's meshes (measure within_mm 100) between every "
            "conductive leaf of Car and every TS leaf whose boxes come "
            "within 100 mm; each found part's ground path from "
            "fs_hv.GROUND_PATHS (EV 3.1.4: < 100 Ohm; the rotating wheel "
            "parts need none, EV 3.1.5)"}


def catch_can_rows(d, D):
    """T 7.2.6: each catch can's volume against its circuit's; T 7.2.9:
    its vent hose's bore, its end under the chassis' bottom, and out of
    the bodywork (a ray down from the end, cast on the car, meets
    nothing)."""
    import fs_systems_calc as SC_
    need_l = max(0.1 * SC_.WATER_L, 0.1)
    rows = [{"id": "T 7.2.6", "summary": "", "result": "pass"
             if SY.CATCH_CAN_L >= need_l else "FAIL",
             "value": {"catch_can_l": SY.CATCH_CAN_L,
                       "circuit_l": SC_.WATER_L, "need_l": round(need_l, 3)},
             "how": "one 0.5 L can a circuit (OBP), against 10 % of the "
             "circuit's plain water (fs_systems_calc.WATER_L) or 100 mL"}]
    v = D.get("catch_can_vent")
    if not v:
        rows.append({"id": "T 7.2.9", "summary": "", "result": "FAIL",
                     "value": None, "how": "fs_systems drew no vent hose"})
        return rows
    end = np.asarray(v["points"][-1], float)
    car = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}["Car"]
    d.call("set_active_part", part=car)
    hits, first = {}, {}
    # (a ray down from just under the end meets nothing; one up from
    # there, through the hose's wall, meets the hose first: an end inside
    # a panel passed the first alone, its ray starting in the solid)
    wall = (v["id_mm"] + v["od_mm"]) / 4.0
    for side, sg in (("L", 1.0), ("R", -1.0)):
        o = end * [1.0, sg, 1.0] - [0.0, 0.0, 0.5]
        r = d.request("ray_cast", {"rays": [{
            "origin_mm": [float(c) for c in o], "direction": [0, 0, -1],
            "all": True}, {
            "origin_mm": [float(o[0] + wall), float(o[1]), float(o[2])],
            "direction": [0, 0, 1]}]}, timeout=120)
        hits[side] = [h.get("occurrence") for h in
                      (r["rays"][0].get("hits") or [])]
        first[side] = r["rays"][1].get("occurrence")
    below = v["end_z"] <= v["chassis_bottom_z"]
    clear = not any(hits.values())
    # (the part's name holds a "/": its path's end, not its last piece)
    out = all(f and f.endswith(("/" + v["part"], "/" + v["part"] + " (R)"))
              for f in first.values())
    ok_ = v["id_mm"] >= 3.0 and below and clear and out
    rows.append({"id": "T 7.2.9", "summary": "", "result": "pass" if ok_
                 else "FAIL",
                 "value": {"bore_mm": v["id_mm"],
                           "end_z_mm": round(v["end_z"], 1),
                           "chassis_bottom_z_mm":
                           round(v["chassis_bottom_z"], 1),
                           "under_the_end": hits,
                           "first_over_the_end": first},
                 "how": "fs_systems.catch_can_vent: each can's vent hose "
                 "from its breather, its bore, its end under the frame's "
                 "lowest tube, a ray down from the end (the app's "
                 "ray_cast on the car) meeting nothing and one up from "
                 "under it meeting the hose first: it ends outside the "
                 "bodywork, through the undertray's hole (vent_openings)"})
    return rows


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
