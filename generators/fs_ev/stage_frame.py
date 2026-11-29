# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phases 1-3 of the Formula Student EV (docs/plans/formula-student-ev.md):
the rules' templates, the frame, and the frame's stiffness and load cases.

    tools/nix-run 'python3 generators/fs_ev/stage_frame.py --port <port>'

Builds, in the app: the frame (one part, a body per member, coped), every
template as its own part, an assembly placing them, and the requirements
that hold the frame to the templates. Then asks the app what a shop and a
scrutineer ask (check_geometry, check_tube, check_frame, the requirements,
mass_properties, the cut list and bend schedule), runs the generator's beam
model (fs_frame_fem.py: torsional stiffness, the rules' load cases), builds
the cross-check sub-frame as ONE fused body and solves it in the app on the
GPU, and writes the receipt scratch/fs_ev/frame.json: every check, every
rule id with pass/fail/value, the mass, the stiffness from both models,
each study's solver and wall time, a timing line per step, and the negative
controls (a main hoop 10 mm too low fails T 4.3.1, a 1.0 mm hoop wall fails
T 3.2.1).

The app studies are cached (scratch/fs_ev/cache/frame_studies.json, keyed
on everything that defines them); `--recompute` runs them again.
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S            # noqa: E402
import fs_rules as R           # noqa: E402
import fs_templates as T       # noqa: E402
import fs_frame as F           # noqa: E402
import fs_frame_fem as M       # noqa: E402
from lobole.client import Client  # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")
CACHE = os.path.join(OUT, "cache", "frame_studies.json")
SUBFRAME_MESH_MM = 4.0      # one tet through a 2.4 mm wall is quadratic in
#                             bending; finer is not affordable on 7 m of tube


class Receipt:
    def __init__(self):
        self.r = {"rules_edition": S.RULES, "steps": [], "checks": {},
                  "rules": [], "studies": [], "friction": []}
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

    def write(self, path):
        self.r["total_wall_s"] = round(time.time() - self.t0, 1)
        with open(path, "w") as fh:
            json.dump(self.r, fh, indent=1, default=_jsonable)
        print(f"receipt: {path}")


def _jsonable(o):
    try:
        import numpy as np
        if isinstance(o, np.generic):
            return o.item()
        if isinstance(o, np.ndarray):
            return o.tolist()
    except ImportError:
        pass
    if isinstance(o, (set, tuple)):
        return list(o)
    return str(o)


def _check(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def slot_id(d, name):
    for p in d.call("list_parts")["parts"]:
        if p["name"] == name:
            return p["id"]
    raise SystemExit(f"no tab named {name!r}")


# ---------------------------------------------------------------------------
def build_frame(d, g, rec):
    d.call("rename_part", part=d.call("list_parts")["parts"][0]["name"],
           new_name="Frame")
    d.call("set_active_part", part="Frame")
    d.call("set_tube_rules", material=F.MATERIAL, former_radii_mm=F.FORMERS)
    f, copes = F.build(d, g)
    bodies = d.call("get_state")["bodies"]
    # One batch, every material before any appearance: set_material is
    # Deferrable, so the materials share ONE regeneration, and set_appearance
    # is not, so one between each pair flushed it 82 times. Two calls a body
    # one at a time were 31 s, three times the frame's own build.
    calls = [{"method": "set_material",
              "params": {"body": i, "material": F.MATERIAL}}
             for i in range(len(bodies))]
    calls += [{"method": "set_appearance",
               "params": {"body": i, "color": [0.30, 0.012, 0.010],
                          "roughness": 0.35, "metallic": 0.2}}
              for i in range(len(bodies))]
    d.request("batch", {"calls": calls}, timeout=600.0)
    rec.r["frame_build"] = {"members": len(g.members), "copes": copes,
                            "bodies": len(bodies)}
    return f


def overruns(d, g):
    """Metal standing proud of where a member should be: a body's box past
    its centreline's box by more than 1 mm (a mitre's overrun)."""
    st = d.call("get_state")["bodies"]
    cl = {m["name"]: m for m in g.members}
    out = []
    for b in st:
        m = cl.get(b["name"])
        if not m:
            continue
        lo = [min(p[i] for p in m["points"]) - m["od"] / 2 for i in range(3)]
        hi = [max(p[i] for p in m["points"]) + m["od"] / 2 for i in range(3)]
        over = max(max(lo[i] - b["bbox_min"][i], b["bbox_max"][i] - hi[i])
                   for i in range(3))
        if over > 1.0:
            out.append({"member": b["name"], "past_mm": round(over, 1)})
    return out


def shop_checks(d, g, rec):
    geo = d.call("check_geometry")
    bad = [b["name"] for b in geo["bodies"] if not b["valid"]]
    rec.r["checks"]["check_geometry"] = {
        "bodies": len(geo["bodies"]), "invalid": bad,
        "connected": geo.get("connected"),
        "components": len(geo.get("body_components") or []) or None,
        "warnings": geo.get("warnings", [])[:5]}
    tube = d.call("check_tube")
    rec.r["checks"]["check_tube"] = {
        "members": tube["members_checked"], "bends": tube["bends_checked"],
        "violations": tube["violations"], "not_checked": tube["not_checked"]}
    fr = d.request("check_frame", {}, timeout=600.0)
    rec.r["checks"]["check_frame"] = {
        "members": fr["members_checked"],
        "violations": [{"kind": v["kind"], "member": v.get("member"),
                        "message": v["message"][-150:]}
                       for v in fr["violations"]],
        "not_checked": fr["not_checked"]}
    rec.r["checks"]["overruns"] = overruns(d, g)
    # check_frame's question asked on the design graph (exact nodes, a
    # straight tube bracing every node along it): what is left is what the
    # design means to leave open, said why
    bays = F.untriangulated_bays(g)
    rec.r["checks"]["design_graph_bays"] = {
        "untriangulated": bays,
        "why_open": [
            "rear plane (x = x_rear) between the T 3.15.5 rungs: a diagonal "
            "would cross the rungs; the rear bay is a box whose sides, floor "
            "and top are triangulated, so the rear plane's corners are fixed "
            "and its rungs join points of two straight uprights",
            "transverse ring at the harness/post station inside the rear bay "
            "box: the same box argument",
            "main hoop braces + the rear top member + the hoop top: the "
            "usual open brace plane of a rearward-braced main hoop",
            "the main hoop's top between its V legs and braces, and the "
            "harness and floor planes closed by V's or panels, where the "
            "pin-jointed view counts a gap joint as two nodes"]}
    mass = d.call("mass_properties")
    rec.r["mass"] = {"frame_kg": round(mass["total"]["mass_g"] / 1000.0, 2),
                     "centre_of_mass_mm":
                         [round(c, 1) for c in
                          mass["total"]["center_of_mass_mm"]],
                     "source": "app mass_properties, steel 7850 kg/m^3",
                     "target_kg": S.TARGET["frame_mass_kg"]}
    shop = os.path.join(OUT, "frame")
    os.makedirs(shop, exist_ok=True)
    cut = d.call("export_cut_list", path=os.path.join(shop, "cut_list.csv"),
                 stock_length_mm=F.STOCK_LENGTH, kerf_mm=F.KERF)
    bends = d.call("export_bend_schedule",
                   path=os.path.join(shop, "bend_schedule.csv"))
    rec.r["checks"]["cut_list"] = {
        "rows": cut["rows"], "members": cut["members"],
        "sticks": len(cut["sticks"]), "stock_mm": F.STOCK_LENGTH,
        "offcut_m": round(cut["offcut_mm"] / 1000.0, 2),
        "path": os.path.relpath(os.path.join(shop, "cut_list.csv"), ROOT),
        "bends": bends["bends"]}


# ---------------------------------------------------------------------------
REQS = []   # (name, a part, b part, bound kind, value, source, expect)


def assembly_and_requirements(d, g, rec, made):
    L = g.lay
    d.call("add_assembly", name="Frame and templates")
    d.call("set_active_part", part="Frame and templates")
    occ = {}
    for part in ["Frame"] + list(made):
        occ[part] = d.call("add_occurrence", part=part, fixed=True)["id"]
    asm = slot_id(d, "Frame and templates")
    rod = T.ROD_R
    reqs = [
        ("T 4.3.1a helmet to the MH-FH line", "Percy helmet",
         "Helmet line front", "at_least", T.HELMET_LINE_MIN - rod,
         "T 4.3.1: >= 50 mm (the line drawn as a 0.5 mm rod)", "pass"),
        ("T 4.3.1b helmet to the MH-brace line", "Percy helmet",
         "Helmet line brace", "at_least", T.HELMET_LINE_MIN - rod,
         "T 4.3.1: >= 50 mm (the line drawn as a 0.5 mm rod)", "pass"),
        ("T 4.1.1 opening template clear of the frame", "Frame",
         "Opening template", "at_least", 0.1, "T 4.1.1", "pass"),
        ("T 4.2.1 cross-section template clear of the frame", "Frame",
         "Cross-section template", "at_least", 0.1, "T 4.2.1", "pass"),
        ("T 2.1.3 tire keep-out clear of the frame", "Frame",
         "Tire keep-out", "at_least", 0.1, "T 2.1.3 b/c", "pass"),
        ("T 4.2.3 Percy clear of the frame", "Frame", "Percy", "at_least",
         0.1, "the driver template fits inside the frame", "pass"),
        ("T 4.3.1a helmet, main hoop 10 mm low (negative control)",
         "Percy helmet", "Helmet line front (MH -10)", "at_least",
         T.HELMET_LINE_MIN - rod, "negative control: must FAIL", "fail"),
    ]
    out = []
    for name, a, b, kind, val, src, expect in reqs:
        r = d.call("add_requirement", name=name,
                   measure={"kind": "clearance", "document": asm,
                            "a": occ[a], "b": occ[b], "mode": "exact"},
                   bound={"kind": kind, "value": val}, source=src)
        out.append((r.get("id"), name, expect))
    # the beam model's numbers, as variables an expression requirement holds
    return occ, asm, out


def check_reqs(d, rec, reqs):
    res = d.request("check_requirements", {}, timeout=1800.0)
    rows = res.get("rows") or res.get("requirements") or []
    by = {r.get("id"): r for r in rows}
    out = []
    for rid, name, expect in reqs:
        row = by.get(rid, {})
        state = row.get("state")
        val = row.get("value")
        if val is None and isinstance(row.get("evidence"), dict):
            val = row["evidence"].get("value")
        out.append({"requirement": name, "state": state, "value": val,
                    "expected": expect,
                    "as_expected": (state == expect)})
    rec.r["checks"]["requirements"] = out
    return out


# ---------------------------------------------------------------------------
def subframe_part(d, g, rec):
    """The cross-check sub-frame as ONE body: the main hoop, its braces and
    the shoulder harness bar, unioned (no weld gap: the branches run into
    the hoop to its axis and the union fuses them)."""
    sf = M.subframe_ext(g)
    d.call("add_part", name="Sub-frame (fused)")
    d.call("set_active_part", part="Sub-frame (fused)")
    ids = []
    for m in sf["members"]:
        od = m["od"]
        c = _check(d.call("add_feature", feature={
            "type": "Curve3D", "name": m["name"] + " CL", "kind": "bent_path",
            "radius": m["former"],
            "points": [list(p) for p in m["points"]]}), m["name"])
        p = _check(d.call("add_feature", feature={
            "type": "Pipe", "name": m["name"], "path_id": c["id"],
            "outer_diameter": od, "wall_thickness": m["wall"]}), m["name"])
        ids.append(p["id"])
    target = ids[0]
    for i, tool in enumerate(ids[1:]):
        r = _check(d.call("add_feature", feature={
            "type": "Boolean", "name": f"Weld {i + 1}", "op": "union",
            "target_id": target, "tool_id": tool}), f"union {i + 1}")
        target = r["id"]
        for b in r.get("digest", {}).get("bodies", []):
            target = b["created_by"]
    st = d.call("get_state")["bodies"]
    if len(st) != 1:
        raise SystemExit(f"the sub-frame is {len(st)} bodies, not one")
    d.call("set_material", body=0, material="steel")
    return sf


def _faces(d):
    body = d.call("list_elements")["bodies"][0]
    return body["created_by"], body["faces"]


def _end_face(faces, p):
    best = None
    for f in faces:
        if f["kind"] != "plane":
            continue
        dd = math.dist(f["centroid"], p)
        if best is None or dd < best[0]:
            best = (dd, f["name"])
    if best is None or best[0] > 15.0:
        raise SystemExit(f"no end face at {p}: nearest {best}")
    return best[1]


def _outer_faces_near(faces, p, radius):
    cands = [f for f in faces if f["kind"] == "cylinder"
             and abs(f.get("radius", 0.0) - radius) < 0.05]
    return [f["name"] for f in sorted(cands, key=lambda f:
                                      math.dist(f["centroid"], p))]


def run_subframe_study(d, sf, name, loads, rec, cache, recompute):
    """One static study of the fused sub-frame: its six free ends clamped on
    their end faces; `loads` [(point, force vector N)] each spread over the
    tube's outer surface within 20 mm of the point. Cached on its inputs."""
    key = hashlib.sha256(json.dumps(
        [name, [m["points"] for m in sf["members"]],
         [m["od"] for m in sf["members"]],
         [(list(ld[0]), list(ld[1])) + tuple(ld[2:]) for ld in loads],
         SUBFRAME_MESH_MM,
         S.STEEL], default=list).encode()).hexdigest()
    if not recompute and key in cache:
        print(f"   {name}: cached")
        out = dict(cache[key], cached=True)
        rec.r["studies"].append(out)
        return out
    d.call("set_active_part", part="Sub-frame (fused)")
    body, faces = _faces(d)
    st = d.call("add_study", type="static", name=name)
    sid = st.get("id", st.get("study"))
    d.call("set_study", study=sid, mesh_size=SUBFRAME_MESH_MM,
           material={"young_gpa": S.STEEL["young_gpa"],
                     "poisson": S.STEEL["poisson"],
                     "density_kg_m3": S.STEEL["density_kg_m3"],
                     "yield_mpa": S.STEEL["yield_welded_mpa"]})
    for p in sf["held"]:
        d.call("add_load", study=sid, type="fixed", face=_end_face(faces, p))
    def radius_at(p):
        best = None
        for m in sf["members"]:
            dd, _, _ = F.poly_dist(tuple(p), m["points"])
            if best is None or dd < best[0]:
                best = (dd, m["od"] / 2.0)
        return best[1]

    for load in loads:
        p, f = load[0], load[1]
        kind = load[2] if len(load) > 2 else "region"
        mag = math.sqrt(sum(c * c for c in f))
        cands = _outer_faces_near(faces, p, radius_at(p))
        if not cands:
            raise SystemExit(f"{name}: no outer face near {p}")
        if kind == "remote":
            # the force AT the point, carried by the nearest piece of the
            # tube's outer face (RBE3-like: statically the same load)
            d.call("add_load", study=sid, type="remote", face=cands[0],
                   force_n=mag, direction=[c / mag for c in f],
                   point_mm=list(p))
        else:
            d.call("add_load", study=sid, type="force", face=cands[0],
                   magnitude=mag, direction=[c / mag for c in f],
                   region={"center_mm": list(p), "radius_mm": 20.0})
    t = time.time()
    d.call("run_study", study=sid, **{"async": True})
    solver = None
    while True:
        s = d.call("study_status", study=sid)
        solver = s.get("solver") or solver
        if not s.get("running"):
            break
        if time.time() - t > 1500.0:
            d.call("cancel_study", study=sid)
            raise SystemExit(f"{name}: ran past 25 min, cancelled")
        time.sleep(1.0)
    wall = time.time() - t
    if s.get("error") or not s.get("has_results"):
        raise SystemExit(f"{name}: did not solve: {s}")
    res = d.call("study_results", study=sid)
    # the top (or the first load point) as the comparison's probe
    probe_pt = loads[0][0]
    pf = _outer_faces_near(faces, probe_pt, radius_at(probe_pt))[0]
    pr = d.call("probe_study", study=sid, face=pf, at=list(probe_pt))
    out = {"study": name, "id": sid, "source": "app (solid tet10 FEM)",
           "solver": res.get("solver") or solver, "wall_s": round(wall, 1),
           "nodes": res.get("nodes"), "elements": res.get("elements"),
           "max_von_mises_mpa": res.get("max_von_mises_mpa"),
           "max_displacement_mm": res.get("max_displacement_mm"),
           "factor_of_safety": res.get("factor_of_safety"),
           "probe_at_mm": list(probe_pt),
           "probe_displacement_mm": pr.get("displacement_at_mm"),
           "reaction_total": res.get("reaction_total"),
           "applied_total": res.get("applied_total"),
           "mesh_mm": SUBFRAME_MESH_MM, "cached": False}
    print(f"   {name}: {out['solver']}, {wall:.0f} s, top moved "
          f"{out['probe_displacement_mm']}, peak "
          f"{out['max_von_mises_mpa']} MPa")
    cache[key] = out
    os.makedirs(os.path.dirname(CACHE), exist_ok=True)
    with open(CACHE, "w") as fh:
        json.dump(cache, fh, indent=1, default=_jsonable)
    rec.r["studies"].append(out)
    return out


# ---------------------------------------------------------------------------
def accumulator_tabs(d, g, rec, asm):
    """The accumulator's weld-on tabs (fs_accumulator.mounts reads them off
    this graph; built by its build_tab, not copied): one part per shape,
    placed in the frame's assembly on the member each is welded to, and
    listed with the frame's plates for the shop."""
    import fs_accumulator as A
    ms, shapes, _ = A.mounts(g)
    for i, key in enumerate(shapes):
        A.build_tab(d, i, key)
    d.call("set_active_part", part="Frame and templates")
    rows, per = [], {}
    for m in ms:
        part = A.tab_part(m["tab"])
        r = d.call("add_occurrence", part=part, name="Tab " + m["name"],
                   fixed=True, transform={
                       "position": [float(v) for v in m["position"]],
                       "orientation": [float(v) for v in m["orientation"]]})
        rows.append({"tab": m["name"], "part": part, "welded_to": m["member"],
                     "node": [round(c, 1) for c in m["node"]],
                     "bolt_offset_from_node_mm":
                         m["bolt_offset_from_node_mm"],
                     "occurrence": r.get("id")})
        per[part] = per.get(part, 0) + 1
    shop = os.path.join(OUT, "frame")
    os.makedirs(os.path.join(shop, "plates"), exist_ok=True)
    plates, kg = [], 0.0
    for part, n in sorted(per.items()):
        mp = d.call("mass_properties", part=part)
        g1 = mp["total"]["mass_g"]
        kg += n * g1 / 1000.0
        d.call("set_active_part", part=part)
        step = os.path.join(shop, "plates", part.replace(" ", "_")
                            .replace("(", "").replace(")", "") + ".step")
        d.call("export_step", path=step)
        size = [round(v, 1) for v in mp.get("bbox_mm", {})
                .get("size", [])]
        plates.append([os.path.relpath(step, shop), part, "steel",
                       f"{A.TAB_T:g} mm plate", "x".join(map(str, size)),
                       n, round(g1, 1)])
    with open(os.path.join(shop, "plates.csv"), "w", newline="") as fh:
        import csv
        w = csv.writer(fh)
        w.writerow(["file", "part", "material", "stock", "bbox_mm",
                    "quantity", "mass_g_each"])
        w.writerows(plates)
    rec.r["accumulator_tabs"] = {"tabs": rows, "count": len(rows),
                                 "mass_kg": round(kg, 3),
                                 "plates_csv": "scratch/fs_ev/frame/"
                                               "plates.csv"}
    return kg


def lift_check(d, g, rec):
    """EV 5.3.1: the accumulator comes out of the car STRAIGHT UP once the
    bolted members are off. fs_accumulator's container shell (floor, walls,
    lid and what is fixed outside them) and its brackets, built by its own
    functions, against the WELDED members near it (each built un-coped
    against what is not in the set, so the check is conservative), by
    check_insertion along +z. The negative control keeps the harness struts
    welded and must fail."""
    import copy
    import fs_accumulator as A
    import stage_accumulator as SA
    ms, shapes, _ = A.mounts(g)
    for fn in (A.build_floor, A.build_u, A.build_side, A.build_lid,
               A.build_envelopes):
        fn(d)
    for i, key in enumerate(shapes):
        A.build_bracket(d, i, key)
        A.build_gusset(d, i, key)
    SA.place_shell(d)
    SA.place_mounts(d, ms)
    box = S.ACCUMULATOR_BOX

    def near(m):
        xs = [q[0] for q in m["points"]]
        ys = [abs(q[1]) for q in m["points"]]
        return (max(xs) > box["x"][0] - 60.0 and min(xs) < box["x"][1] + 60.0
                and min(ys) < box["y"][1] + 80.0)
    parts = {}
    for tag, keep in (("welded", lambda m: not F.is_bolted(m)),
                      ("control", lambda m: not F.is_bolted(m) or
                       m["name"].startswith("Harness strut"))):
        sub = copy.copy(g)
        sub.members = [copy.deepcopy(m) for m in g.members
                       if near(m) and keep(m)]
        name = f"Frame near the accumulator ({tag})"
        d.call("add_part", name=name)
        d.call("set_active_part", part=name)
        d.call("set_tube_rules", material=F.MATERIAL,
               former_radii_mm=F.FORMERS)
        F.build(d, sub)
        parts[tag] = (name, [m["name"] for m in sub.members])
    d.call("add_assembly", name="Accumulator lift-out")
    d.call("set_active_part", part="Accumulator lift-out")
    o = {"shell": SA.occ(d, "TSAC shell", "TSAC shell"),
         "mounts": SA.occ(d, "TSAC mounts", "TSAC mounts")}
    for tag, (name, _) in parts.items():
        o[tag] = SA.occ(d, name, name)
    ax = {"origin_mm": [0, 0, 0], "direction": [0, 0, 1]}
    rows = []
    for what in ("shell", "mounts"):
        for tag in ("welded", "control"):
            t = time.time()
            r = d.call("check_insertion", a=o[what], b=o[tag],
                       entry="positive", axis=ax, rotations=1)
            rows.append({"lifted": "TSAC " + what, "past": parts[tag][0],
                         "pass": r.get("pass"),
                         "interfering_mm": r.get("interfering_mm"),
                         "travel_mm": r.get("travel_mm"),
                         "error": r.get("error"),
                         "expected": tag == "welded",
                         "wall_s": round(time.time() - t, 1)})
            print(f"   {what} past {tag}: pass={r.get('pass')} "
                  f"({time.time() - t:.1f} s)")
    rec.r["lift_check"] = {"rows": rows, "members": {k: v[1] for k, v in
                                                      parts.items()},
                           "ok": all(bool(x["pass"]) == x["expected"]
                                     for x in rows if x["lifted"] ==
                                     "TSAC shell")}
    return rec.r["lift_check"]["ok"]


# ---------------------------------------------------------------------------
def negative_controls(g, rec):
    L = g.lay
    p = L["percy"]
    low = (L["mh_top"][0], L["mh_top"][1] - 10.0)
    h = T.helmet_clearance(p, low, L["fh_top"], L["brace_low"])
    ok_wall, a, i = R.table2_check("hoop", S.TUBE["hoop"][0], 1.0)
    rec.r["negative_controls"] = [
        {"control": "main hoop 10 mm too low", "rule": "T 4.3.1a",
         "clearance_mm": round(h["front"], 1), "result":
         "FAIL (as it must)" if h["front"] < 50.0 else "PASSED: BROKEN CHECK"},
        {"control": "1.0 mm main hoop wall (25.4 x 1.0)",
         "rule": "T 3.2.1 hoop", "area_mm2": round(a, 1),
         "i_mm4": round(i), "result": "FAIL (as it must)" if not ok_wall
         else "PASSED: BROKEN CHECK"},
    ]
    return low


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--recompute", action="store_true",
                    help="run the app studies again even when cached")
    ap.add_argument("--no-studies", action="store_true")
    ap.add_argument("--save", help="save the project here")
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    rec = Receipt()
    old = os.path.join(OUT, "frame.json")
    if os.path.exists(old):
        try:
            rec.r["previous_run"] = {"mass_kg": json.load(open(old))
                                     ["mass"]["frame_kg"]}
        except (KeyError, ValueError):
            pass
    d = Client(port=args.port, timeout=600.0)

    with rec.step("design (node graph, right-sizing, rules)"):
        g = F.design()
        # right-size every member on the beam model (fs_frame_fem): the
        # lightest stocked tube per role that holds every load case
        sizing = M.size_members(g)
        rec.r["sizing"] = sizing
        mh = g.find("Main hoop")
        if (mh["od"], mh["wall"]) != tuple(S.TUBE["main_hoop"]):
            raise SystemExit(f"the sizing put the main hoop at {mh['size']} "
                             f"but the layout assumes fs_spec.TUBE"
                             f"['main_hoop'] {S.TUBE['main_hoop']}: update it")
        F.place_templates(g)
        rec.r["design_choices"] = [
            {"choice": "main hoop braces land on the hoop's top cross bar "
             "(26.5 mm apart, inside the main hoop V's legs) and run to the "
             "rear plane's top corners; the rear plane moves back to keep 30 "
             "deg in side view", "rule": "T 3.11.3",
             "x_rear_mm": round(g.lay["x_rear"], 1),
             "x_rear_tsac_mm": round(g.lay["x_rear_tsac"], 1)},
            {"choice": "accumulator lift-out path: the main hoop braces are "
             "BOLTED at both ends, one M10 8.8 on the tube centreline (T "
             "3.16.4), as are the rear top cross, its V's and the harness "
             "plane V, and the harness struts (two M8 8.8 + 2 mm backing "
             "plates an end, T 3.16.3: they crossed over the container); "
             "each bolted joint is checked at 30 kN (T 3.16.1) "
             "against the beam model's largest axial force. Routing the "
             "braces outboard of the box is not possible from the hoop's "
             "top, so bolting is the compliant and lighter choice",
             "rule": "T 3.16.4, T 3.16.3, T 3.16.1, EV 5.3.1"},
            {"choice": "a V in the main hoop's plane from the top cross bar "
             "to the harness nodes, and one below the SIS (firewall plane)",
             "rule": "SES MH (design requirement)"},
            {"choice": "floor: cross members only at lower-wishbone "
             "stations, diagonals only in the footwell; a bonded floor panel "
             "closes the rest (not in the beam model: conservative)",
             "rule": "T 4.7 floor closeout"},
            {"choice": "the shoulder-belt whole-frame case and the SES main "
             "hoop case are held at the hoops' feet and the rear bay's lower "
             "corners (translations): the car's structural corners",
             "rule": "T 4.5.3 whole frame, SES MH"}]
        rules = F.check_rules(g)
        L = g.lay
        rec.r["layout"] = {k: L[k] for k in (
            "x_bulkhead", "x_fh", "x_mh", "x_rear", "z_floor", "z_sis",
            "z_fh_top", "z_mh_top", "lowest_inside", "accumulator",
            "opening_x", "xs_z_bottom")}
        rec.r["layout"]["percy"] = {k: L["percy"][k] for k in
                                    ("hip", "shoulder", "head")}
        rec.r["layout"]["rear_rungs"] = g.rungs
        rec.r["pickups"] = {"source": g.pickup_source, "tabs": g.tabs,
                            "conflicts": g.conflicts,
                            "posts": g.posts,
                            "post_shift_mm": getattr(g, "post_shift", {}),
                            "post_fit_violation_mm":
                                getattr(g, "fit_violation_mm", None)}
        rec.r["members"] = [{"name": m["name"], "role": m["role"],
                             "kind": m["kind"], "size": m["size"]}
                            for m in g.members]
        rec.r["nodes_on_hoops"] = F.nodes_clear_of_bends(g)
        on_bend = [r for r in rec.r["nodes_on_hoops"] if r[2] < 0.0]
        if on_bend:
            raise SystemExit(f"joints on a hoop's bend: {on_bend}")
        mass, rows = F.summary(g)
        rec.r["mass_estimate_kg"] = round(mass, 2)
    with rec.step("spec rules (wheelbase, track)"):
        rules.append(R.report("T 2.9.1", S.WHEELBASE_MM >= 1525.0,
                              {"wheelbase_mm": S.WHEELBASE_MM}))
        tr = min(S.TRACK_F_MM, S.TRACK_R_MM) / max(S.TRACK_F_MM, S.TRACK_R_MM)
        rules.append(R.report("T 2.9.2", tr >= 0.75,
                              {"ratio": round(tr, 3)}))
    with rec.step("negative controls (computed)"):
        mh_low = negative_controls(g, rec)

    d.call("new_project")
    with rec.step("build the frame in the app"):
        build_frame(d, g, rec)
    with rec.step("shop checks (geometry, tube, frame, mass, cut list)"):
        shop_checks(d, g, rec)
    with rec.step("templates"):
        made = T.build(d, L)
        # the negative control's line, a main hoop 10 mm lower
        d.call("add_part", name="Helmet line front (MH -10)")
        d.call("set_active_part", part="Helmet line front (MH -10)")
        T.rod(d, "MH-FH line, MH 10 mm low", (mh_low[0], 0.0, mh_low[1]),
              (L["fh_top"][0], 0.0, L["fh_top"][1]), T.ROD_R)
        made["Helmet line front (MH -10)"] = "negative control"
    with rec.step("assembly and requirements"):
        occ, asm, reqs = assembly_and_requirements(d, g, rec, made)
    with rec.step("accumulator tabs (fs_accumulator.mounts)"):
        tabs_kg = accumulator_tabs(d, g, rec, "Frame and templates")
        rec.r["mass"]["tabs_kg"] = round(tabs_kg, 3)
        rec.r["mass"]["frame_with_tabs_kg"] = round(
            rec.r["mass"]["frame_kg"] + tabs_kg, 2)
    with rec.step("check requirements (exact clearances)"):
        rows = check_reqs(d, rec, reqs)
        koz = [r for r in rows if r["requirement"].startswith("T 2.1.3")][0]
        for rid in ("T 2.1.3b", "T 2.1.3c"):
            rules.append(R.report(rid, koz["state"] == "pass",
                                  {"frame_clearance_mm": koz["value"]},
                                  "app clearance requirement, exact",
                                  by="stage_frame (app)"))
        for rid in ("T 8.2.1", "T 8.2.2", "T 8.2.3"):
            rules.append(R.report(rid, None, None, "the aero box is built "
                                  "(part 'Aero box'); fs_aero.py checks its "
                                  "wings against it"))
        for rid in ("EV 5.3.4", "EV 5.5.5", "EV 5.5.8", "EV 5.5.9"):
            rules.append(R.report(rid, None, None, "fs_accumulator.py: the "
                                  "frame reserves its envelope "
                                  "(fs_spec.ACCUMULATOR_BOX)"))
        for r in rows:
            print(f"   {r['state']!s:8s} {r['value']!s:>10.10s}  "
                  f"{r['requirement']}")

    with rec.step("beam model: torsion and the rule load cases"):
        tor = M.torsion(g)
        rec.r["torsion"] = tor
        cases = M.rule_cases(g)
        rec.r["load_cases"] = cases
        bolted = [m["name"] for m in g.members if F.is_bolted(m)]
        worst = max(((c["axial_n"].get(b, 0), b, c["case"]) for c in cases
                     for b in bolted))
        rules.append(R.report("T 3.16.1", worst[0] <= 30000.0,
                              {"largest_axial_n": worst[0],
                               "member": worst[1], "case": worst[2]},
                              M.LABEL))
        for c in cases:
            rid = c["rule"]
            ok = c["factor_of_safety"] >= 1.0 and c.get("passes", True)
            rules.append(R.report(rid, ok,
                                  {"case": c["case"],
                                   "fos": c["factor_of_safety"],
                                   "load_point_moved_mm":
                                       c["load_point_displacement_mm"],
                                   "peak_mpa": c["max_von_mises_mpa"],
                                   "allowable_mpa": c["allowable_mpa"]},
                                  M.LABEL))
        d.call("set_variable", name="frame_torsion_nm_per_deg",
               expression=f"{tor['stiffness_nm_per_deg']:.1f}",
               scope="project",
               comment="frame torsional stiffness, N.m/deg: the "
                       "generator's beam model (fs_frame_fem.py), not the "
                       "app's")
        r = d.call("add_requirement",
                   name="frame torsional stiffness (beam model)",
                   measure={"kind": "expression",
                            "expression": "frame_torsion_nm_per_deg",
                            "unit": "N.m/deg"},
                   bound={"kind": "at_least", "value":
                          S.TARGET["torsional_stiffness_nm_per_deg"]},
                   source="fs_spec TARGET; computed by fs_frame_fem.py "
                          "(beam model, generator)")
        chk = d.request("check_requirements", {"ids": [r.get("id")]},
                        timeout=120.0)
        rec.r["checks"]["torsion_requirement"] = chk.get("rows") or chk
        print(f"   torsion {tor['stiffness_nm_per_deg']:.0f} N.m/deg "
              f"[{M.LABEL}]")

    with rec.step("accumulator lift-out (check_insertion, shell)"):
        ok = lift_check(d, g, rec)
        rules.append(R.report("EV 5.3.1", ok, {
            "rows": [(x["lifted"], x["past"], x["pass"])
                     for x in rec.r["lift_check"]["rows"]]},
            "the TSAC shell lifts straight up past every welded member "
            "once the bolted ones are off; with the harness struts welded "
            "it does not (the control)", by="stage_frame (app)"))
    if not args.no_studies:
        cache = {}
        if os.path.exists(CACHE):
            cache = json.load(open(CACHE))
        with rec.step("sub-frame: fused body"):
            sf = subframe_part(d, g, rec)
        with rec.step("sub-frame: app studies"):
            app1 = run_subframe_study(
                d, sf, "Sub-frame: main hoop top load (SES reference)",
                [(sf["top"], M.MH_TOP_LOAD)], rec, cache, args.recompute)
            a = math.radians(10.0)
            belt = [-13000.0 * math.cos(a), 0.0, -13000.0 * math.sin(a)]
            anchors = [(g.shoulder[0], s * g.shoulder[1], g.shoulder[2])
                       for s in (1, -1)]
            app2 = run_subframe_study(
                d, sf, "Sub-frame: shoulder belts 2 x 13 kN (T 4.5.3)",
                [(p, belt, "remote") for p in anchors], rec, cache,
                args.recompute)
        with rec.step("sub-frame: beam model, same members and loads"):
            b1 = M.subframe_beam(g, load=M.MH_TOP_LOAD)
            b2 = M.subframe_beam(g, load=belt, at_bar=anchors)
            rec.r["cross_check"] = []
            for name, app, beam in (("main hoop top load", app1, b1),
                                    ("shoulder belts", app2, b2)):
                ad = app.get("probe_displacement_mm") or [0, 0, 0]
                an = math.sqrt(sum(c * c for c in ad))
                bn = beam["probe_displacement_norm_mm"]
                rec.r["cross_check"].append({
                    "case": name,
                    "app_probe_displacement_mm": ad,
                    "beam_probe_displacement_mm":
                        beam["probe_displacement_mm"],
                    "app_norm_mm": round(an, 3),
                    "beam_norm_mm": round(bn, 3),
                    "beam_over_app": round(bn / an, 3) if an else None,
                    "app_peak_mpa": app.get("max_von_mises_mpa"),
                    "beam_peak_mpa": round(beam["max_von_mises_mpa"], 1),
                    "app_solver": app.get("solver")})
                print(f"   {name}: app {an:.2f} mm, beam {bn:.2f} mm")

    rec.r["rules"] = rules
    fails = [r for r in rules if r["result"] == "FAIL"]
    rec.r["rules_summary"] = {
        "checked": sum(1 for r in rules if r["result"] != "not checked"),
        "pass": sum(1 for r in rules if r["result"] == "pass"),
        "fail": [r["id"] for r in fails],
        "not_checked": [r["id"] for r in rules
                        if r["result"] == "not checked"]}
    if args.save:
        d.call("save_project", path=args.save)
    rec.write(os.path.join(OUT, "frame.json"))


if __name__ == "__main__":
    main()
