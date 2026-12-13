#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Follow a hardpoint: does the car move with its skeleton?
(docs/plans/skeleton-modelling.md, grown from prestudy_skeleton.py's corner
mode).

    tools/nix-run 'python3 generators/fs_ev/skeleton_follow.py --port P'
    tools/nix-run 'python3 generators/fs_ev/skeleton_follow.py --port P \\
        --project scratch/fs_ev/suspension.lob --points hp_f_lca_f_z'
    tools/nix-run 'python3 generators/fs_ev/skeleton_follow.py gui --port Q'

In a copy of the project (default scratch/fs_ev/car.lob, copied to
scratch/fs_ev/follow/), each of a fixed set of skeleton variables is moved
STEP mm by `set_variable` and set back, and each edit is held to:

- every part scripts/fs_skeleton's record says depends on the variable
  (it `follows` it, or was `computed` from it) has a new input hash or is
  on fs_skeleton.stale's list, and no other part changed;
- every occurrence placed on a moved Skeleton Frame moved, without a
  `solve_assembly`;
- the call's own `regen` names what it broke (kept, with the joint mates
  a solve then finds held apart);
- set back, every document's input hash returns.

Then a project variable nothing reads is set twice (it re-meshes nothing:
no document's hash moves), and every edit's wall and app-CPU time is kept.
`gui` does the first point through the Variables panel of a windowed
instance (tools/headless-preview.sh --gui Q), which has the copy open.

Writes scratch/fs_ev/follow/<project>.json and prints the verdicts; exits
1 if any check failed.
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
from lobole.client import Client  # noqa: E402
import fs_skeleton as SK  # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")
FOLLOW = os.path.join(OUT, "follow")
STEP_MM = 5.0
# one inboard pickup, an outboard point, the rocker, a rear pickup and a
# damper eye: each part of the suspension stands on one of them
POINTS = ["hp_f_lca_f_z", "hp_f_lbj_y", "hp_f_rkp_x", "hp_r_uca_r_z",
          "hp_r_dmf_x"]
TOL_MM = 1e-6


class Meter:
    """Wall and app-CPU time around a call (prestudy_skeleton.Meter)."""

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


def documents(d):
    return {p["id"]: p for p in d.call("list_parts")["parts"]}


def hashes(d):
    return {x["id"]: x.get("input_hash")
            for x in d.call("input_hashes")["documents"]}


def placements(d, asms):
    out = {}
    for a in asms:
        d.call("set_active_part", part=a)
        for o in d.call("list_occurrences")["occurrences"]:
            t = o["transform"]
            out[(a, o["id"])] = (o["name"], np.array(t["position"], float),
                                 np.array(t["orientation"], float))
    return out


def values(d):
    return {p["name"]: p.get("value") for p in
            d.call("list_variables")["variables"]}


def req_states(d):
    return {r["name"]: r.get("state") for r in
            d.call("list_requirements")["requirements"]}


def snapshot(d, asms):
    return {"hashes": hashes(d), "placements": placements(d, asms),
            "values": values(d), "requirements": req_states(d)}


def turned(a, b):
    """The rows whose state the edit changed, counted by (before, after)
    and named by their names' first words."""
    ch = [k for k in b if a.get(k) != b[k]]
    by = {}
    for k in ch:
        key = f"{a.get(k)} -> {b[k]}"
        by.setdefault(key, {})
        w = k.split(":")[0].split(" by ")[0]
        w = " ".join(w.split()[:2])
        by[key][w] = by[key].get(w, 0) + 1
    return {"rows": len(ch), "by": by}


def moved(a, b):
    out = {}
    for k, (n, p1, q1) in b.items():
        if k not in a:
            continue
        _, p0, q0 = a[k]
        dp = float(np.linalg.norm(p1 - p0))
        dq = float(min(np.linalg.norm(q1 - q0), np.linalg.norm(q1 + q0)))
        if dp > TOL_MM or dq > 1e-9:
            out[k] = {"name": n, "dpos_mm": round(dp, 4),
                      "dquat": round(dq, 6)}
    return out


def route_parts(d, asms):
    """The parts routes make ({id}): a route re-solves round what moved
    after the placements, so its part follows by itself."""
    out = set()
    for a in asms:
        d.call("set_active_part", part=a)
        for r in d.call("list_routes").get("routes", []):
            if r.get("part_id") is not None:
                out.add(r["part_id"])
    return out


def depends(record, name):
    """The parts the record says read the variable `name`."""
    out = {}
    for area, parts in record.get("areas", {}).items():
        for part, r in parts.items():
            if name in r.get("follows", ()) or name in r.get("computed", {}):
                out[part] = area
    return out


def on_frames(d, asms, frames):
    """{(assembly, occurrence id)} of what a fastened mate puts on one of
    the Skeleton's Frames named in `frames`."""
    skel = {p["id"] for p in d.call("list_parts")["parts"]
            if p["name"] == SK.SKELETON}
    d.call("set_active_part", part=SK.SKELETON)
    fid = {str(f["id"]) for f in d.call("get_state")["features"]
           if f["type"] == "Frame" and f["name"] in frames}
    out = set()
    for a in asms:
        d.call("set_active_part", part=a)
        occ = {o["id"]: o for o in d.call("list_occurrences")["occurrences"]}
        sk = {i for i, o in occ.items() if o.get("part_id") in skel or
              o.get("name") == SK.SKELETON}
        if not sk:
            continue
        for m in d.call("list_mates")["mates"]:
            for x, y in (("a", "b"), ("b", "a")):
                ea, eb = m.get(x) or {}, m.get(y) or {}
                fr = (ea.get("anchor") or {}).get("frame", ea.get("frame"))
                if ea.get("occurrence") in sk and str(fr) in fid:
                    out.add((a, eb.get("occurrence")))
    return out


def point_of(name):
    """hp_f_lca_f_z -> ('front', 'lca_f')."""
    _, a, rest = name.split("_", 2)
    pt = rest.rsplit("_", 1)[0]
    return {"f": "front", "r": "rear"}[a], pt


def frames_moved_by(name):
    """The Skeleton Frames a variable moves: its point's, and those its
    point turns (ORIENT)."""
    axle, pt = point_of(name)
    pts = {pt} | {q for q, (t, b) in SK.ORIENT.items() if pt in (t, b)}
    return {SK.frame_name(axle, q, s) for q in pts for s in SK.SIDES}


def edit(d, meter, name, value):
    r, t = meter.time(lambda: d.call("set_variable", name=name,
                                     expression=f"{value:.6f}"))
    keep = {k: r.get(k) for k in ("regen", "project_regen") if r.get(k)}
    # the requirements the edit moved, as its own answer names them
    keep["requirements"] = {}
    for q in r.get("requirements") or []:
        keep["requirements"].setdefault(q.get("state"), []).append(
            q.get("name"))
    return keep, t


def judge(d, base, after, record, name, docs, asms, on_moved, routes=()):
    """The checks of one moved variable."""
    changed = {docs[i]["name"] for i, h in after["hashes"].items()
               if base["hashes"].get(i) != h and i in docs and
               docs[i]["type"] == "part" and i not in routes}
    rerouted = sorted(docs[i]["name"] for i, h in after["hashes"].items()
                      if base["hashes"].get(i) != h and i in routes)
    dep = depends(record, name)
    st = {p for _, p, _ in SK.stale(after["values"], record)}
    missed = sorted(p for p in dep if p not in changed and p not in st)
    extra = sorted(p for p in changed if p not in dep and
                   p != SK.SKELETON)
    mv = moved(base["placements"], after["placements"])
    rows = turned(base["requirements"], after["requirements"])
    not_moved = sorted(f"{a}/{o}" for a, o in on_moved
                       if (a, o) not in mv)
    return {"parts_changed": sorted(changed), "routes_resolved": rerouted,
            "depend": sorted(dep), "stale_list": sorted(st),
            "missed": missed, "changed_unrecorded": extra,
            "requirements_turned": rows,
            "occurrences_moved": len(mv),
            "occurrences_moved_names": sorted({v["name"] for v in
                                               mv.values()})[:80],
            "on_moved_frames": len(on_moved),
            "on_moved_frames_not_moved": not_moved,
            "ok": not missed and not extra and not not_moved}


def returned(docs, base, back):
    """What did not come back: a part whose input hash moved, an
    occurrence placed more than TOL_MM (or 1e-9 of a quaternion) from where
    it was. An assembly's hash alone is no verdict: a loop the solver
    closed again from the moved state lands within its tolerance, not on
    the same bits."""
    parts = sorted(docs[i]["name"] for i, h in back["hashes"].items()
                   if base["hashes"].get(i) != h and i in docs and
                   docs[i]["type"] == "part")
    asm_hash = sorted(docs[i]["name"] for i, h in back["hashes"].items()
                      if base["hashes"].get(i) != h and i in docs and
                      docs[i]["type"] != "part")
    mv = moved(base["placements"], back["placements"])
    return parts + sorted(f"{a}/{v['name']}" for (a, _), v in mv.items()), \
        asm_hash


def copy_project(src):
    os.makedirs(FOLLOW, exist_ok=True)
    dst = os.path.join(FOLLOW, os.path.basename(src.rstrip("/")))
    if os.path.exists(dst):
        shutil.rmtree(dst)
    shutil.copytree(src, dst)
    return dst


def solve_held_apart(d, asm):
    d.call("set_active_part", part=asm)
    s = d.request("solve_assembly", {}, timeout=3600)
    return {"errored_mates": s.get("errored_mates"),
            "held_apart": [m.get("name") for m in s.get("mates", [])
                           if m.get("status") == "held_apart"],
            "held_apart_mates": s.get("held_apart_mates")}


def mode_rpc(a):
    d = Client(a.port, timeout=3600)
    meter = Meter(d)
    with open(SK.record_path() if a.record is None else a.record) as fh:
        record = json.load(fh)
    path = copy_project(a.project)
    log = {"project": a.project, "copy": path, "step_mm": a.step}
    _, log["open"] = meter.time(lambda: d.call("open_project", path=path))
    docs = documents(d)
    asms = [p["name"] for p in docs.values() if p["type"] == "assembly"]
    top = a.top or ("Car" if "Car" in asms else asms[0])
    if a.solve:      # (the placements a solve settles, before the edits)
        solve_held_apart(d, top)
    # (what the checks look up, before the first snapshot: activating a
    # document the open left unevaluated -- the Skeleton's Frames, an
    # assembly's routes -- moves input hashes once, and would read as the
    # first edit not set back)
    routes = route_parts(d, asms)
    names = a.points.split(",")
    on = {n: on_frames(d, asms, frames_moved_by(n)) for n in names}
    base = snapshot(d, asms)
    log["stale_before"] = [p for _, p, _ in SK.stale(base["values"],
                                                     record)]
    runs = []
    ok = not log["stale_before"]
    for name in names:
        v0 = base["values"].get(name)
        if v0 is None:
            raise SystemExit(f"{name}: no such variable in {path}")
        on_moved = on[name]
        rec = {"variable": name, "from": v0, "to": v0 + a.step}
        rec["regen"], rec["time"] = edit(d, meter, name, v0 + a.step)
        after = snapshot(d, asms)
        rec.update(judge(d, base, after, record, name, docs, asms,
                         on_moved, routes))
        if a.solve:
            rec["solve"], rec["solve_time"] = meter.time(
                lambda: solve_held_apart(d, top))
            # every joint a solve finds held apart, the edit's own answer
            # named
            named = {f.get("id") for x in ((rec["regen"].get("regen") or {})
                                           .get("assemblies") or [])
                     for f in x.get("failed") or []}
            unnamed = sorted(set(rec["solve"]["held_apart_mates"] or [])
                             - named)
            rec["held_apart_unnamed"] = unnamed
            rec["ok"] = rec["ok"] and not unnamed
        rec["back_regen"], rec["back_time"] = edit(d, meter, name, v0)
        back = snapshot(d, asms)
        ret, rec["assembly_hash_only"] = returned(docs, base, back)
        rec["not_returned"] = ret
        rec["requirements_not_returned"] = turned(base["requirements"],
                                                  back["requirements"])
        rec["ok"] = rec["ok"] and not ret
        ok = ok and rec["ok"]
        runs.append(rec)
        print(json.dumps({k: rec[k] for k in (
            "variable", "time", "parts_changed", "routes_resolved",
            "stale_list", "missed",
            "changed_unrecorded", "on_moved_frames",
            "on_moved_frames_not_moved", "not_returned", "ok")}))
        base = back
    log["runs"] = runs
    # the floor: a variable nothing reads
    floor = []
    for k, v in enumerate((1.0, 2.0)):
        h0 = hashes(d)
        r, t = meter.time(lambda: d.call(
            "set_variable", name="follow_unread", expression=str(v),
            comment="read by nothing (skeleton_follow.py)"))
        h1 = hashes(d)
        floor.append({"edit": k + 1, "time": t,
                      "documents_changed": sum(1 for i in h1
                                               if h0.get(i) != h1[i])})
    log["unread"] = floor
    ok = ok and all(f["documents_changed"] == 0 for f in floor)
    log["ok"] = ok
    out = os.path.join(FOLLOW, os.path.basename(path).replace(
        ".lob", ".json"))
    with open(out, "w") as fh:
        json.dump(log, fh, indent=1, default=str)
    print(json.dumps({"unread": floor, "ok": ok, "log": out}))
    sys.exit(0 if ok else 1)


def mode_gui(a):
    """The first point through the Variables panel of a windowed
    instance."""
    d = Client(a.port, timeout=3600)
    meter = Meter(d)
    with open(SK.record_path() if a.record is None else a.record) as fh:
        record = json.load(fh)
    path = copy_project(a.project)
    d.call("open_project", path=path)
    docs = documents(d)
    asms = [p["name"] for p in docs.values() if p["type"] == "assembly"]
    name = a.points.split(",")[0]
    routes = route_parts(d, asms)
    on_moved = on_frames(d, asms, frames_moved_by(name))
    base = snapshot(d, asms)
    v0 = base["values"][name]
    d.call("focus_panel", name="Variables")
    for _ in range(3):
        d.call("ping")
    ref = f"//Variables/###vars_table/###var_expr_project_{name}"

    def ui_edit(value):
        d.call("item_input", ref=ref, value=f"{value:.6f}")
        t0 = time.time()
        while time.time() - t0 < 600:
            if abs(values(d)[name] - value) < 1e-6:
                return
        raise SystemExit("the Variables panel's edit never landed")
    _, t = meter.time(lambda: ui_edit(v0 + a.step))
    after = snapshot(d, asms)
    rec = {"variable": name, "through": "Variables panel", "time": t}
    rec.update(judge(d, base, after, record, name, docs, asms, on_moved,
                     routes))
    _, rec["back_time"] = meter.time(lambda: ui_edit(v0))
    back = snapshot(d, asms)
    rec["not_returned"], rec["assembly_hash_only"] = returned(docs, base,
                                                              back)
    rec["ok"] = rec["ok"] and not rec["not_returned"]
    out = os.path.join(FOLLOW, os.path.basename(path).replace(
        ".lob", "-gui.json"))
    with open(out, "w") as fh:
        json.dump(rec, fh, indent=1, default=str)
    print(json.dumps(rec, default=str))
    sys.exit(0 if rec["ok"] else 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", nargs="?", default="rpc", choices=("rpc", "gui"))
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--project", default=os.path.join(OUT, "car.lob"))
    ap.add_argument("--record", help="skeleton.json (default: the stages')")
    ap.add_argument("--points", default=",".join(POINTS))
    ap.add_argument("--step", type=float, default=STEP_MM)
    ap.add_argument("--top", help="the assembly a solve checks for joints "
                    "held apart (default Car)")
    ap.add_argument("--solve", action="store_true",
                    help="after each move, solve the top assembly and keep "
                    "the joint mates it holds apart")
    a = ap.parse_args()
    (mode_gui if a.mode == "gui" else mode_rpc)(a)


if __name__ == "__main__":
    main()
