# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame stage of the Formula Student EV (generators/fs_ev/README.md):
the rules' templates, the frame, and the frame's analysis.

    tools/nix-run 'python3 generators/fs_ev/stage_frame.py --port <port>'

Builds, in the app: the frame (one part, a body per member, coped), its
structural members again as their own part (T 3.2.5: the rule cases count
only those), every template as its own part, an assembly placing them, and
the requirements that hold the frame to the templates and to its load
cases. Then asks the app what a shop and a scrutineer ask (check_geometry,
check_tube, check_frame, the requirements, mass_properties, the cut list
and bend schedule) and solves the frame's beam studies (fs_frame_beam.py:
the torsion, the car's braking / cornering / bump, every rule load case),
each answer held by a requirement. Writes the receipt
scratch/fs_ev/frame.json: every check, every rule id with pass/fail/value,
the mass, the studies, a timing line per step, and the negative controls
(a main hoop 10 mm too low fails T 4.3.1, a 1.0 mm hoop wall fails
T 3.2.1). The generator's own beam model (fs_frame_fem.py) is kept for one
line: the torsion, as a cross-check.

`--size` sizes every member on the beam studies (from its role's T 3.2.1
minimum, fs_spec.TUBE; the app's size_members), writes
fs_frame_sizes.json and stops: the next build builds them. That file
carries a digest of the frame and the loads it was found on
(fs_frame_beam.sizing_key); the stage holds it to the frame it builds and
reports `Frame sizes (design)`, so sizes found on another frame show in
the rules report with the studies off as well.
"""
import argparse
import copy
import json
import math
import os
import sys
import time
from contextlib import contextmanager

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S            # noqa: E402
import fs_folders as FF        # noqa: E402
import fs_rules as R           # noqa: E402
import fs_templates as T       # noqa: E402
import fs_frame as F           # noqa: E402
import fs_frame_beam as B      # noqa: E402
import fs_frame_fem as M       # noqa: E402
import fs_lugs as J            # noqa: E402
from lobole import stages      # noqa: E402
from lobole.client import Client  # noqa: E402

UNCHECKED = "unchecked (studies not run)"


class _StandaloneCtx:
    """Minimal StageContext fallback when stage_frame.py runs standalone."""

    def __init__(self, d, out, mode="default"):
        self.app_client = d
        self.out = out
        self.mode = mode
        self.data = {"rules_edition": S.RULES, "steps": [], "checks": {},
                     "rules": [], "studies": [], "friction": []}
        self.failures = []
        self._prev_receipt = None
        self.t0 = time.time()

    @contextmanager
    def step(self, name):
        t = time.time()
        print(f"-- {name}", flush=True)
        ok_ = True
        try:
            yield
        except BaseException:
            ok_ = False
            raise
        finally:
            dt = time.time() - t
            self.data["steps"].append({"step": name, "wall_s": round(dt, 1),
                                       "ok": ok_})
            print(f"   {name}: {dt:.1f} s", flush=True)

    def fail(self, what, error):
        self.failures.append({"what": what, "error": error})

    def study(self, sid, simulation=None, **_kw):
        if self.mode == "default":
            ss = self.app_client.call("study_status", id=sid,
                                      simulation=simulation)
            if ss.get("has_results") and not ss.get("stale"):
                res = self.app_client.call("study_results", id=sid,
                                           simulation=simulation)
                return stages.StudyRow(
                    {"study": sid, "how": "reused"}, res)
            return stages.StudyRow({"study": sid, "how": "unchecked"}, None)
        kw = {"id": sid, "simulation": simulation}
        if self.mode == "recompute":
            kw["recompute"] = True
        res = self.app_client.call("run_study", **kw)
        return stages.StudyRow(
            {"study": sid,
             "how": "reused" if res.get("reused") else "solved"}, res)

    def verify(self, **_kw):
        return self.app_client.request("check_requirements", {}, timeout=1800.0)

    def check(self, res, name="check"):
        return res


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
def build_frame(d, g, data):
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
    data["frame_build"] = {"members": len(g.members), "copes": copes,
                           "bodies": len(bodies)}
    # T 3.8.6: each hoop's inspection hole, through its near wall only
    holes = []
    for h in F.inspection_holes(g):
        n = h["normal"]
        o = [h["at_mm"][i] + n[i] * 1.0 for i in range(3)]
        sk = _check(d.call("add_feature", feature={
            "type": "Sketch", "name": f"{h['hoop']} inspection hole sketch",
            "plane": {"origin": o, "normal": n, "uAxis": h["axis"]},
            "entities": [T._circle((0.0, 0.0), F.INSPECTION_HOLE / 2.0)]}),
            h["hoop"] + " inspection hole sketch")
        hf = _check(d.call("add_feature", feature={
            "type": "Hole", "name": f"{h['hoop']} inspection hole",
            "hole_kind": "simple", "sketch_id": sk["id"],
            "diameter": F.INSPECTION_HOLE,
            "depth": 1.0 + h["wall"] + 0.5, "drill_point_deg": 180.0}),
            h["hoop"] + " inspection hole")
        holes.append({"hoop": h["hoop"], "feature": hf.get("id"),
                      "at_mm": h["at_mm"]})
    data["frame_build"]["inspection_holes"] = holes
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


def shop_checks(d, g, data, st=None):
    geo = d.call("check_geometry")
    if st is not None:
        st.check(geo, name="frame geometry")
    bad = [b["name"] for b in geo["bodies"] if not b["valid"]]
    checks = data.setdefault("checks", {})
    checks["check_geometry"] = {
        "bodies": len(geo["bodies"]), "invalid": bad,
        "connected": geo.get("connected"),
        "components": len(geo.get("body_components") or []) or None,
        "warnings": geo.get("warnings", [])[:5]}
    tube = d.call("check_tube")
    checks["check_tube"] = {
        "members": tube["members_checked"], "bends": tube["bends_checked"],
        "violations": tube["violations"], "not_checked": tube["not_checked"]}
    fr = d.request("check_frame", {}, timeout=600.0)
    checks["check_frame"] = {
        "members": fr["members_checked"],
        "violations": [{"kind": v["kind"], "member": v.get("member"),
                        "message": v["message"][-150:]}
                       for v in fr["violations"]],
        "not_checked": fr["not_checked"]}
    checks["overruns"] = overruns(d, g)
    # check_frame's question asked on the design graph (exact nodes, a
    # straight tube bracing every node along it): what is left is what the
    # design means to leave open, said why
    bays = F.untriangulated_bays(g)
    checks["design_graph_bays"] = {
        "untriangulated": bays,
        "why_open": [
            "the rear bay's top between the bolted cross and the hoop: its "
            "V's legs meet the cross, the hoop's SIS nodes are tied by the "
            "MH plane cross, the pin-jointed view counts gap joints as two "
            "nodes",
            "the main hoop's top stays + the rear top member: the usual "
            "open brace plane of a rearward-braced main hoop",
            "the cockpit's floor between the hoops' bases and the seat "
            "cross, and the rear bay's floor bays without a diagonal: the "
            "bonded floor panel closes them (left out of the beam study: "
            "conservative)"]}
    mass = d.call("mass_properties")
    data["mass"] = {"frame_kg": round(mass["total"]["mass_g"] / 1000.0, 2),
                    "centre_of_mass_mm":
                        [round(c, 1) for c in
                         mass["total"]["center_of_mass_mm"]],
                    "source": "app mass_properties, steel 7850 kg/m^3",
                    "target_kg": S.TARGET["frame_mass_kg"]}
    shop = os.path.join(S.out_dir(), "frame")
    os.makedirs(shop, exist_ok=True)
    cut = d.call("export_cut_list", path=os.path.join(shop, "cut_list.csv"),
                 stock_length_mm=F.STOCK_LENGTH, kerf_mm=F.KERF)
    bends = d.call("export_bend_schedule",
                   path=os.path.join(shop, "bend_schedule.csv"))
    checks["cut_list"] = {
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
    # (name, a, b, bound, value, source, expected, the rule it checks:
    # a negative control checks none, so it rolls up under no clause)
    reqs = [
        ("T 4.3.1a helmet to the MH-FH line", "Percy helmet",
         "Helmet line front", "at_least", T.HELMET_LINE_MIN - rod,
         "T 4.3.1: >= 50 mm (the line drawn as a 0.5 mm rod)", "pass",
         "T 4.3.1a"),
        ("T 4.3.1b helmet to the MH-brace line", "Percy helmet",
         "Helmet line brace", "at_least", T.HELMET_LINE_MIN - rod,
         "T 4.3.1: >= 50 mm (the line drawn as a 0.5 mm rod)", "pass",
         "T 4.3.1b"),
        ("T 4.1.1 opening template clear of the frame", "Frame",
         "Opening template", "at_least", 0.1, "T 4.1.1", "pass", "T 4.1.1"),
        ("T 4.2.1 cross-section template clear of the frame", "Frame",
         "Cross-section template", "at_least", 0.1, "T 4.2.1", "pass",
         "T 4.2.1"),
        ("T 2.1.3 tire keep-out clear of the frame", "Frame",
         "Tire keep-out", "at_least", 0.1, "T 2.1.3 b/c", "pass",
         "T 2.1.3"),
        ("T 4.2.3 Percy clear of the frame", "Frame", "Percy", "at_least",
         0.1, "the driver template fits inside the frame", "pass", ""),
        ("T 4.3.1a helmet, main hoop 10 mm low (negative control)",
         "Percy helmet", "Helmet line front (MH -10)", "at_least",
         T.HELMET_LINE_MIN - rod, "negative control: must FAIL", "fail",
         ""),
    ]
    out = []
    for name, a, b, kind, val, src, expect, rule in reqs:
        kw = {"rule": rule} if rule else {}
        r = d.call("add_requirement", name=name,
                   measure={"kind": "clearance", "document": asm,
                            "a": occ[a], "b": occ[b], "mode": "exact"},
                   bound={"kind": kind, "value": val}, source=src, **kw)
        out.append((r.get("id"), name, expect))
    # the beam model's numbers, as variables an expression requirement holds
    return occ, asm, out


def check_reqs(d, data, reqs, key="requirements", st=None,
               drop_negative=False):
    res = d.request("check_requirements",
                    {"ids": [r[0] for r in reqs if r[0] is not None]},
                    timeout=1800.0)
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
        if expect == "fail":
            if state != "fail" and st is not None:
                st.fail("negative control",
                        f"{name}: expected fail, got {state}")
            if drop_negative and rid is not None:
                d.call("remove_requirement", id=rid)
    data.setdefault("checks", {})[key] = out
    return out


# ---------------------------------------------------------------------------
def size_members(d, max_passes=4):
    """Every member from its role's T 3.2.1 minimum (fs_spec.TUBE), stepped
    up on the beam studies until every case holds every member and the
    torsion is reached: the frame and its structural members built at their
    minimums in a scratch project, and the app's size_members over their
    studies, without `apply` (the sizes are Python's, and the next build
    builds them). A size moves what hangs on the frame a little (the
    nearest tube to a pickup's tab, the tubes' own weight), so the frame
    is designed again at the sizes found and, if a centreline or a load
    moved, sized once more from there, until nothing steps. Writes
    fs_frame_sizes.json."""
    F.SIZES.clear()
    passes = []
    for _ in range(max_passes):
        g = F.redesign()
        F.place_templates(g)
        key = B.sizing_key(g)
        if passes and key == passes[-1]["key_as_sized"]:
            break                 # as found: nothing else moved with them
        d.call("new_project")
        t = time.time()
        B.build_analysis_part(d, g, g.members, "Frame")
        B.build_analysis_part(d, g, _structural(g), STRUCTURAL_PART)
        sids, _ = B.add_studies(d, g, "Frame", STRUCTURAL_PART)
        sids["torsion_requirement"] = _torsion_requirement(d, sids)
        sims = {"full": _sim_id_for_part(d, "Frame"),
                "rules": _sim_id_for_part(d, STRUCTURAL_PART)}
        built = time.time() - t
        t = time.time()
        r = d.request("size_members", B.size_request(g, sids, sims),
                      timeout=600.0)
        found = {nm: (grp["od_mm"], grp["wall_mm"])
                 for grp in r["groups"] for nm in grp["members"]}
        for m in g.members:
            m["od"], m["wall"] = found[m["name"]]
        F.SIZES.clear()
        F.SIZES.update({m["name"]: (m["od"], m["wall"]) for m in g.members
                        if (m["od"], m["wall"]) != tuple(S.TUBE[m["role"]])})
        passes.append({
            "key_as_sized": B.sizing_key(g), "feasible": r["feasible"],
            "stopped_by": r["stopped_by"], "over": r["over"],
            "stiffness": r.get("stiffness"),
            "not_judged": r.get("not_judged"),
            "steps": [[{k: st[k] for k in ("members", "from", "to", "why")}
                       for st in rd["steps"]] for rd in r["rounds"]],
            "worst": sorted(({"members": grp["members"],
                              "size": grp["after"], "ratio":
                              round(grp["worst"]["ratio"], 3),
                              "case": grp["worst"].get("case")}
                             for grp in r["groups"]),
                            key=lambda w: -w["ratio"])[:8],
            "mass_kg": [round(p["mass_after_kg"], 2) for p in r["parts"]
                        if p["name"] == "Frame"][0],
            "build_wall_s": round(built, 2),
            "search_wall_s": round(time.time() - t, 2)})
        print(f"   sized: {r['stopped_by']}, {len(F.SIZES)} members above "
              f"their minimum, {passes[-1]['mass_kg']} kg, the search "
              f"{passes[-1]['search_wall_s']} s")
        if not r["feasible"]:
            raise SystemExit(f"the sizing does not hold: {r['over']}; "
                             "fs_frame_sizes.json is unchanged")
    else:
        raise SystemExit(f"the sizes still move the loads after {max_passes} "
                         "passes; fs_frame_sizes.json is unchanged")
    last = passes[-1]
    sizes = {k: list(v) for k, v in F.SIZES.items()}
    with open(F.SIZES_JSON, "w") as fh:
        json.dump({"what": "the FS EV frame's members above their role's "
                   "T 3.2.1 minimum (fs_spec.TUBE), by the app's "
                   "size_members on the frame's beam studies: "
                   "stage_frame.py --size writes it",
                   "sized_on": key,
                   "passes": len(passes),
                   "torsion_nm_per_deg": round(
                       last["stiffness"][0]["value"]),
                   "mass_kg_centrelines": last["mass_kg"],
                   "sizes": sizes}, fh, indent=1, sort_keys=True)
        fh.write("\n")
    return {"passes": passes, "sizes": sizes, "sized_on": key}


def _structural(g):
    """The members a rule case counts (T 3.2.5)."""
    return [m for m in g.members if m["role"] not in ("free", "floor")]


def _torsion_requirement(d, sids):
    r = d.call("add_requirement",
               name="frame torsional stiffness (beam study)",
               measure={"kind": "study_result",
                        "document": slot_id(d, "Frame"),
                        "study": sids["torsion"],
                        "quantity": "torsional_stiffness",
                        "rotation": sids["rotation"]},
               bound={"kind": "at_least", "value": B.TORSION_TARGET},
               source="fs_spec TARGET: the front axle twisted against the "
               "rear")
    return r["id"]


SIZES_RULE = "Frame sizes (design)"


def sizes_row(g, data, rules, beam):
    """Whether fs_frame_sizes.json is this frame's: its digest against the
    frame as built (fs_frame_beam.sizing_key), or, for another frame's
    sizes, this build's beam studies holding every member. One that is
    neither fails, studies on or off."""
    want = B.sizing_key(g)
    have = S.load_json(F.SIZES_JSON).get("sized_on")
    same = want == have
    held = beam is not None and beam["need_ok"]
    data["sizes"].update(sized_on=have, this_frame=want, current=same)
    rules.append(R.report(SIZES_RULE, same or held, {
        "sized_on": have, "this_frame": want,
        "studies": "not run" if beam is None else
        "every member holds" if held else "members over"},
        "the sizes were found on this frame and its loads" if same else
        "the sizes were found on ANOTHER frame, but this build's beam "
        "studies hold every member at them" if held else
        "fs_frame_sizes.json was sized on ANOTHER frame: a pickup, a post, "
        "a mass or a load moved since. Run stage_frame.py --size, then "
        "build", by="stage_frame"))
    if not same:
        print("   !! fs_frame_sizes.json was sized on another frame: run "
              "stage_frame.py --size"
              + (" (the studies hold it as it is)" if held else ""))


# ---------------------------------------------------------------------------
STRUCTURAL_PART = "Frame (T 3.2.5 structural members)"


def _sim_id_for_part(d, part_name):
    pid = slot_id(d, part_name)
    for sm in d.call("list_simulations")["simulations"]:
        if sm["subject"]["id"] == pid:
            return sm["id"]
    raise SystemExit(f"no simulation for part {part_name!r}")


def _collect_beam_outputs(d, g, results, sids, cases, data, rules, reqs,
                          st=None, wall=0.0):
    """Build receipt['beam'], receipt['torsion'], and beam rule rows."""
    k = B.torsion_of(results["torsion"])
    need = B.need_ratios(results)
    by_member = {key: B.member_rows(res) for key, res in results.items()}
    out = {"source": "app beam study (Timoshenko, in-house)",
           "solve_wall_s": round(wall, 2), "studies": {},
           "structural_part": {
               "members": len(_structural(g)),
               "left_out": [m["name"] for m in g.members
                            if m["role"] in ("free", "floor")],
               "why": "T 3.2.5: the free members are under 1.2 mm or "
               "6695 mm^4, or carry no rule's load; a rule case does not "
               "count them"},
           "criteria": {
               "rule cases": "T 3.2.4 welded: E 200 GPa, yield 180 MPa; "
               "T 4.5.3 / T 4.5.4 against the welded ultimate 300 MPa "
               "(the anchorages must SUPPORT the load), the rest against "
               "the welded yield",
               "design cases": f"4130 normalized, yield {B.YIELD_4130:g} MPa "
               f"over a factor of {B.DESIGN_FOS:g}",
               "buckling": "Euler, pinned-pinned over the longest run "
               "between joints, >= 1 (rule cases) and >= 1.5 (design)"}}
    for key, res in results.items():
        kind = "rule" if key == "rules" else "design"
        cs = []
        for c in res["cases"]:
            allow = c["allowable_mpa"]
            row = {"case": c["name"] or key,
                   "max_combined_stress_mpa":
                       round(c["max_combined_stress_mpa"], 1),
                   "at": c["max_at"], "allowable_mpa": allow,
                   "factor": round(allow / c["max_combined_stress_mpa"], 2),
                   "max_fibre_stress_mpa":
                       round(c["max_fibre_stress_mpa"], 1),
                   "max_displacement_mm": round(c["max_displacement_mm"], 2),
                   "reaction_sum_n": round(sum(
                       math.sqrt(sum(f * f for f in r["force_n"]))
                       for r in c["reactions"]))}
            if c.get("rotation"):
                row["torsional_stiffness_nm_per_deg"] = round(
                    c["rotation"]["torsional_stiffness_nm_per_deg"], 1)
            cs.append(row)
        worst_b = max(((r["buckling"], nm, r["buck_case"])
                       for nm, r in by_member[key].items()
                       if r["buckling"]), default=None)
        out["studies"][key] = {
            "id": sids[key], "kind": kind, "nodes": res["nodes"],
            "elements": res["elements"], "solver": res["solver"],
            "unattached": res["frame"]["unattached"],
            "not_modelled": [n["body"] for n in res["frame"]["not_modelled"]],
            "linked_joints": sum(1 for j in res["frame"]["joints"]
                                 if j["linked"]),
            "cases": cs,
            "least_buckling_ratio": None if worst_b is None else
            {"ratio": round(B.BUCKLING_MIN[kind] / worst_b[0], 2),
             "member": worst_b[1], "case": worst_b[2]},
            # the bent members: Euler's load describes none of them, and
            # neither the app nor the generator judges their buckling
            "buckling_not_judged": sorted(
                nm for nm, r in by_member[key].items()
                if r["buckling"] is None)}
    out["torsion_nm_per_deg"] = round(k, 1)
    out["over"] = {nm: [round(v[0], 3)] + list(v[1])
                   for nm, v in need.items() if v[0] > 1.0 + 1e-9}
    out["worst_members"] = sorted(
        ([nm, round(v[0], 3)] + list(v[1]) for nm, v in need.items()),
        key=lambda r: -r[1])[:12]
    # T 3.16.1: every bolted primary-structure joint 30 kN in any direction:
    # the largest axial force a bolted member carries in a rule case
    rule_rows = by_member["rules"]
    bolted = [(rule_rows[m["name"]]["axial_n"], m["name"])
              for m in g.members if F.is_bolted(m) and m["name"] in rule_rows]
    worst = max(bolted)
    out["bolted_demand"] = {"largest_axial_n": round(worst[0]),
                            "member": worst[1]}
    rows = check_reqs(d, data, reqs, key="beam_requirements", st=st)
    out["requirements"] = rows
    # (a requirement on `buckling_ratio` reads `unresolved` where a bent
    # member is compressed, so the lines below judge the app's ratios)
    def buckles(key, case=None):
        return [row["name"] for c in results[key]["cases"]
                if case in (None, c["name"]) for row in c["members"]
                if (row.get("buckling_ratio") or 0.0) > 1.0]
    for c_name in cases["rules"]:
        rid = sids["rule_ids"][c_name]
        r_ = [x for x in rows if x["requirement"].startswith(c_name)]
        c = [x for x in out["studies"]["rules"]["cases"]
             if x["case"] == c_name][0]
        rules.append(R.report(
            rid, bool(r_) and all(x["state"] == "pass" for x in r_) and
            not buckles("rules", c_name),
            {"case": c_name, "max_mpa": c["max_combined_stress_mpa"],
             "at": c["at"], "allowable_mpa": c["allowable_mpa"],
             "factor": c["factor"],
             "load_point_moved_mm": c["max_displacement_mm"]},
            "app beam study (rule cases, T 3.2.5 structural members)",
            by="stage_frame (app)"))
    # the design cases as rows of the rules report (no rule asks them: a
    # frame that stops holding its suspension's loads must show there)
    for key in [k for k in sids if str(k).startswith("car ")]:
        c = out["studies"][key]["cases"][0]
        r_ = [x for x in rows if x["requirement"].startswith(key + ":")]
        buck = out["studies"][key]["least_buckling_ratio"]
        fos = B.YIELD_4130 / c["max_combined_stress_mpa"]
        rules.append(R.report(
            design_rule_id(key),
            bool(r_) and all(x["state"] == "pass" for x in r_) and
            not buckles(key),
            {"fos_on_yield": round(fos, 2), "max_mpa": c[
                "max_combined_stress_mpa"], "at": c["at"],
             "least_buckling_ratio": buck},
            "app beam study (the frame as built, 4130)",
            by="stage_frame (app)"))
    out["need_ok"] = not out["over"]
    data["beam"] = out
    data["torsion"] = {"stiffness_nm_per_deg": round(k, 1),
                       "source": "app beam study", "torque_nm": B.TORQUE_NM,
                       "held": "rear inboard pickups pinned (rigid tabs)",
                       "twisted": "front inboard pickups, vertical couple"}
    return out


def beam_studies(d, g, data, rules, st):
    """The frame's analysis, the app's beam study (fs_frame_beam): always
    build the analysis part, studies, and requirements, then run/reuse/skip
    each study via st.study according to the pipeline mode."""
    B.build_analysis_part(d, g, _structural(g), STRUCTURAL_PART)
    sids, cases = B.add_studies(d, g, "Frame", STRUCTURAL_PART)
    doc = slot_id(d, "Frame")
    sdoc = slot_id(d, STRUCTURAL_PART)
    sim_full = _sim_id_for_part(d, "Frame")
    sim_rules = _sim_id_for_part(d, STRUCTURAL_PART)

    reqs = []

    def req(name, doc_id, study, quantity, bound, source, rule="",
            **extra):
        m = {"kind": "study_result", "document": doc_id, "study": study,
             "quantity": quantity}
        m.update(extra)
        kw = {"rule": rule} if rule else {}
        r = d.call("add_requirement", name=name, measure=m, bound=bound,
                   source=source, **kw)
        reqs.append((r.get("id"), name, "pass"))

    reqs.append((_torsion_requirement(d, sids),
                 "frame torsional stiffness (beam study)", "pass"))
    for key in [k for k in sids if str(k).startswith("car ")]:
        req(f"{key}: least member factor (4130, beam study)", doc, sids[key],
            "factor_of_safety", {"kind": "at_least", "value": B.DESIGN_FOS},
            "a design case: 4130's 435 MPa over 1.5",
            rule=design_rule_id(key))
    for name in cases["rules"]:
        rid = sids["rule_ids"][name]
        if name.startswith(B.ULTIMATE_RULES):
            req(f"{name}: combined stress (welded ultimate)", sdoc,
                sids["rules"], "max_von_mises",
                {"kind": "at_most", "value": B.WELDED_ULTIMATE},
                f"{rid}: the anchorage supports its load (T 3.2.4 welded "
                "ultimate)", rule=rid, case=name)
        else:
            req(f"{name}: least member factor (welded yield)", sdoc,
                sids["rules"], "factor_of_safety",
                {"kind": "at_least", "value": B.RULE_FOS},
                f"{rid}, T 3.2.4 welded yield 180 MPa", rule=rid, case=name)
    ses = [n for n in cases["rules"] if n.startswith("SES")][0]
    req("SES main hoop: the main hoop itself (member factor)", sdoc,
        sids["rules"], "member_fos", {"kind": "at_least", "value": 1.0},
        "SES MH at the welded yield", rule="SES MH", member="Main hoop",
        case=ses)
    req("SES main hoop: the top moves <= 25 mm", sdoc, sids["rules"],
        "displacement_at", {"kind": "at_most", "value": B.SES_MH_MAX_MM},
        "SES MH deflection limit", rule="SES MH", at=list(B.ses_point(g)),
        case=ses)

    t = time.time()
    results = {}
    unchecked = False
    for key, sid in sids.items():
        if not isinstance(sid, int):
            continue
        sim_id = sim_rules if key == "rules" else sim_full
        row = st.study(sid, simulation=sim_id)
        if row.get("how") == "unchecked":
            unchecked = True
            continue
        kw = {"rotation": sids["rotation"]} if key == "torsion" else {}
        res = d.call("study_results", id=sid, simulation=sim_id, **kw)
        results[key] = res
    wall = time.time() - t

    if unchecked:
        # the rule and design cases' own requirements carry their rules
        # and read `unchecked` while their study has no result
        data["beam"] = {"state": UNCHECKED}
        data["torsion"] = {"state": UNCHECKED}
        return None
    return _collect_beam_outputs(d, g, results, sids, cases, data, rules, reqs,
                                 st=st, wall=wall)


def design_rule_id(key):
    """The rules-report id of a design study's key ('car braking 1.5 g')."""
    return "Frame design " + key[len("car "):]


DESIGN_RULE_IDS = [design_rule_id("car " + n) for n, _ in B.car_cases()]


def joint_rows(g, data, rules, laid=None):
    """T 3.16.1 / 3.16.3 / 3.16.4 and the harness's anchors (T 4.5.2,
    4.5.3) by hand (fs_joints): the attachments' CAPACITY, which the beam
    study's member forces (the demand, kept beside it) do not give. Drops
    a demand-only T 3.16.1 row a cached beam study carried."""
    import fs_joints as FJ
    rules[:] = [r for r in rules if r["id"] != "T 3.16.1"]
    dem = (data.get("beam") or {}).get("bolted_demand") or {}
    bj = FJ.bolted_joints(g, laid or J.layout(g))
    data["bolted_joints"] = bj
    rules.append(R.report("T 3.16.1", bj["pass"], {
        "least_capacity_n": bj["least_n"], "at": bj["least_at"],
        "limited_by": bj["limited_by"], "ends": bj["count_ends"],
        "largest_demand_n": dem.get("largest_axial_n"),
        "demand_member": dem.get("member"),
        "node_weld_with_the_bolts_as_a_free_arm": bj["weld_with_arm"],
        "negative_control_single_shear_m10_n":
        bj["negative_control"]["n"]}, bj["how"], by="fs_joints (hand)"))
    rules.append(R.report("T 3.16.3", all(
        r["bolts"].startswith(("2 x M8", "1 x M10")) for r in bj["joints"]),
        {r["member"]: r["bolts"] for r in bj["joints"]},
        "two M8 8.8 with 2 mm washers (ISO 7093-1; ISO 8738 where the two "
        "are in line) at every bolted primary-structure attachment but the "
        "main hoop's bracing (T 3.16.4)",
        by="fs_joints"))
    rules.append(R.report("T 3.16.4", all(
        r["bolts"] == "1 x M10 8.8" for r in bj["joints"]
        if r["member"].startswith("MH top stay")),
        {r["member"]: r["bolts"] for r in bj["joints"]
         if r["member"].startswith("MH top stay")},
        "one M10 8.8 on the tube's centreline only at the main hoop's "
        "bracing that unbolts, the two stays of its top (T 3.11's own "
        "braces, off its legs, are welded; the rear top and the harness "
        "struts are not its supports: T 1.1.15)", by="fs_joints"))
    ha = FJ.harness_anchors(g)
    data["harness_anchors"] = ha
    for k, nm in (("shoulder_tab", "shoulder tab"), ("lap_eye", "lap eye")):
        rules.append(R.report("T 4.5.3", ha[k]["pass"], {
            "anchor": nm, "load_n": ha[k]["load_n"],
            "least_capacity_n": ha[k]["least_n"], "modes": ha[k]["modes"]},
            ha["how"], by="fs_joints (hand)"))
    rules.append(R.report("T 4.5.2", ha["t_4_5_2"]["pass"], {
        "shoulder": ha["t_4_5_2"]["shoulder"], "lap": ha["t_4_5_2"]["lap"]},
        ha["t_4_5_2"]["reading"], by="fs_joints"))
    import fs_controls as C
    hr = C.cockpit(g)[4]
    hc = FJ.head_restraint_corner(hr)
    data["head_restraint_corner"] = hc
    rules.append(R.report("T 5.7.3", hc["pass"], {
        "case": "890 N at the plate's corners (hand)",
        "worst_mpa": hc["worst_mpa"], "fos": hc["fos"]}, hc["how"],
        by="fs_joints (hand)"))


def check_frame(st):
    """Pipeline --check hook: read the already-solved beam studies from the
    open frame.lob and refresh beam/torsion/rules on st.data."""
    d = st.app._remote
    prev = ((st._prev_receipt or {}).get("data")
            if isinstance(st._prev_receipt, dict) else None)
    if isinstance(prev, dict):
        st.data.update(copy.deepcopy(prev))
    g = F.design()
    F.place_templates(g)
    ids = {"T 3.16.1", SIZES_RULE} | {r for _, r, _ in B.rule_cases(g)} | \
        set(DESIGN_RULE_IDS)
    rules = [r for r in st.data.get("rules", []) if r["id"] not in ids]

    sim_full = _sim_id_for_part(d, "Frame")
    sim_rules = _sim_id_for_part(d, STRUCTURAL_PART)
    rot = {"points_mm": B.pickups_both(g, "front"),
           "axis_origin_mm": [0.0, 0.0, 0.0], "axis_dir": [1.0, 0.0, 0.0]}
    sids = {"rotation": rot,
            "rule_ids": {n: rid for n, rid, _ in B.rule_cases(g)}}
    cases = {"rules": [n for n, _, _ in B.rule_cases(g)]}
    car_by_title = {f"Car {name} (beam, 4130)": "car " + name
                    for name, _ in B.car_cases()}
    results = {}
    for sr in d.call("list_studies", simulation=sim_full)["studies"]:
        nm = sr["name"]
        if nm == "Torsion (beam, 4130)":
            sids["torsion"] = sr["id"]
            res = d.call("study_results", id=sr["id"], simulation=sim_full,
                         rotation=rot)
            results["torsion"] = res
        elif nm in car_by_title:
            key = car_by_title[nm]
            sids[key] = sr["id"]
            results[key] = d.call("study_results", id=sr["id"],
                                  simulation=sim_full)
    for sr in d.call("list_studies", simulation=sim_rules)["studies"]:
        if sr["name"].startswith("Rule cases ("):
            sids["rules"] = sr["id"]
            results["rules"] = d.call("study_results", id=sr["id"],
                                      simulation=sim_rules)

    reqs = [
        (r["id"], r["name"], "pass")
        for r in d.call("list_requirements")["requirements"]
        if (r.get("measure") or {}).get("kind") == "study_result"
    ]
    beam = _collect_beam_outputs(d, g, results, sids, cases, st.data, rules,
                                 reqs, st=st, wall=0.0)
    sizes_row(g, st.data, rules, beam)
    joint_rows(g, st.data, rules)
    st.data["rules"] = rules
    st.data["checked_only"] = True
    fails = [r for r in rules if r["result"] == "FAIL"]
    st.data["rules_summary"] = {
        "checked": sum(1 for r in rules if r["result"] != "not checked"),
        "pass": sum(1 for r in rules if r["result"] == "pass"),
        "fail": [r["id"] for r in fails],
        "not_checked": [r["id"] for r in rules
                        if r["result"] == "not checked"]}


# ---------------------------------------------------------------------------
def accumulator_tabs(d, g, data, asm):
    """The accumulator's weld-on tabs (fs_accumulator.mounts reads them off
    this graph; built by its build_tab, not copied): one part per shape,
    placed in the frame's assembly on the member each is welded to, and
    listed with the frame's plates for the shop."""
    import fs_accumulator as A
    ms, shapes, _ = A.mounts(g)
    for i, key in enumerate(shapes):
        A.build_tab(d, i, key)
    d.call("set_active_part", part=asm)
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
    out_dir = S.out_dir()
    shop = os.path.join(out_dir, "frame")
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
    csv_p = os.path.join(shop, "plates.csv")
    with open(csv_p, "w", newline="") as fh:
        import csv
        w = csv.writer(fh)
        w.writerow(["file", "part", "material", "stock", "bbox_mm",
                    "quantity", "mass_g_each"])
        w.writerows(plates)
    data["accumulator_tabs"] = {
        "tabs": rows, "count": len(rows), "mass_kg": round(kg, 3),
        "plates_csv": os.path.relpath(csv_p, ROOT)
        if os.path.abspath(csv_p).startswith(ROOT + os.sep) else csv_p}
    return kg


def build_joints(d, g, data):
    """The bolted joints as bodies (fs_lugs): the members cut to them in
    `Frame`, the forks, the tongues and the washers as parts of their own."""
    laid = J.layout(g)
    d.call("set_active_part", part="Frame")
    J.trim_members(d, laid)
    J.build_forks(d, g, laid)
    J.build_tongues(d, g, laid)
    J.build_washers(d, laid)
    d.call("set_active_part", part="Frame")
    return laid


def joint_masses(d, data):
    """The joints' parts weighed, added to the frame's mass; their bolts and
    nuts are the car's hardware."""
    kg = {}
    for part in J.PARTS.values():
        d.call("set_active_part", part=part)
        kg[part] = round(d.call("mass_properties")["total"]["mass_g"]
                         / 1000.0, 3)
    d.call("set_active_part", part="Frame")
    m = data["mass"]
    m["tubes_kg"] = m["frame_kg"]
    m["joints_kg"] = kg
    m["frame_kg"] = round(m["tubes_kg"] + sum(kg.values()), 2)


def joint_clashes(d, data, occ):
    """The joints against the frame, each other and the templates."""
    mine = [occ[p] for p in J.PARTS.values()]
    # (not the aero box, which holds the car, nor the helmet's lines, which
    # are drawn between the frame's nodes)
    others = [o for p, o in occ.items() if p not in J.PARTS.values() and
              not p.startswith(("Helmet line", "Aero box"))]
    pairs = [{"a": a, "b": b} for i, a in enumerate(mine)
             for b in mine[i + 1:] + others]
    r = d.request("interference", {"pairs": pairs}, timeout=600.0)
    rows = [{"a": c["a_name"], "b": c["b_name"],
             "volume_mm3": c.get("volume_mm3")}
            for c in r["answers"] if c["clash"]]
    data["checks"]["joint_clashes"] = {"pairs": len(pairs), "clashes": rows}
    return rows


LIFT_TILT_DEG = J.LIFT_TILT_DEG      # a hoist's line (see lift_check)


def lift_check(d, g, data, laid):
    """EV 5.3.1: the accumulator comes out of the car along one straight
    line, LIFT_TILT_DEG rearward of plumb (its front brackets pass the
    forks on the harness bar and the hoop's top, 15 mm behind them at the
    bar's height), once the bolted members are off. fs_accumulator's container shell (floor, walls,
    lid and what is fixed outside them) and its brackets, built by its own
    functions, against the WELDED members near it (each built un-coped
    against what is not in the set, so the check is conservative), by
    check_insertion. The shell's negative control keeps the harness struts
    welded and must fail."""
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
    # the forks that stay on the car
    stay = [(j, s) for j, s in laid if j["host"] is None]
    name = "Frame joint forks that stay"
    J.build_forks(d, g, stay, part=name)
    parts["forks"] = (name, [j["name"] for j, _ in stay])
    d.call("add_assembly", name="Accumulator lift-out")
    d.call("set_active_part", part="Accumulator lift-out")
    o = {"shell": SA.occ(d, "TSAC shell", "TSAC shell"),
         "mounts": SA.occ(d, "TSAC mounts", "TSAC mounts")}
    for tag, (name, _) in parts.items():
        o[tag] = SA.occ(d, name, name)
    tilt = math.radians(LIFT_TILT_DEG)
    ax = {"origin_mm": [0, 0, 0],
          "direction": [math.sin(tilt), 0.0, math.cos(tilt)]}
    rows = []
    for what in ("shell", "mounts"):
        for tag in ("welded", "forks", "control"):
            if tag == "control" and what == "mounts":
                continue      # (the brackets stop short of the struts)
            t = time.time()
            r = d.call("check_insertion", a=o[what], b=o[tag],
                       entry="positive", axis=ax, rotations=1)
            rows.append({"lifted": "TSAC " + what, "past": parts[tag][0],
                         "pass": r.get("pass"),
                         "interfering_mm": r.get("interfering_mm"),
                         "travel_mm": r.get("travel_mm"),
                         "error": r.get("error"),
                         "expected": tag != "control",
                         "wall_s": round(time.time() - t, 1)})
            print(f"   {what} past {tag}: pass={r.get('pass')} "
                  f"({time.time() - t:.1f} s)")
    data["lift_check"] = {"tilt_deg": LIFT_TILT_DEG, "rows": rows, "members": {k: v[1] for k, v in
                                                    parts.items()},
                          "ok": all(bool(x["pass"]) == x["expected"]
                                    for x in rows)}
    return data["lift_check"]["ok"]


# ---------------------------------------------------------------------------
def negative_controls(g, data):
    L = g.lay
    p = L["percy"]
    low = (L["mh_top"][0], L["mh_top"][1] - 10.0)
    h = T.helmet_clearance(p, low, L["fh_top"], L["brace_low"])
    ok_wall, a, i = R.table2_check("hoop", S.TUBE["hoop"][0], 1.0)
    data["negative_controls"] = [
        {"control": "main hoop 10 mm too low", "rule": "T 4.3.1a",
         "clearance_mm": round(h["front"], 1), "result":
         "FAIL (as it must)" if h["front"] < 50.0 else "PASSED: BROKEN CHECK"},
        {"control": "1.0 mm main hoop wall (25.4 x 1.0)",
         "rule": "T 3.2.1 hoop", "area_mm2": round(a, 1),
         "i_mm4": round(i), "result": "FAIL (as it must)" if not ok_wall
         else "PASSED: BROKEN CHECK"},
    ]
    # T 4.2.3: a foot raised to 20 mm over the footwell's top must fail the
    # side view
    lc = F.leg_control(g, 20.0)
    data["negative_controls"].append(
        {"control": "a foot 20 mm over the footwell's top", "rule": "T 4.2.3",
         "side_view_margin_mm": lc["side"][0], "where": lc["side"][1],
         "result": "FAIL (as it must)" if lc["side"][0] < 0.0
         else "PASSED: BROKEN CHECK"})
    return low


def main():
    st = stages.current()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=(st is None))
    if st is None:
        ap.add_argument("--save", help="save the project here")
        ap.add_argument("--studies", action="store_true")
        ap.add_argument("--recompute", action="store_true")
    ap.add_argument("--size", action="store_true",
                    help="size the members on the beam studies (every "
                    "member from its role's T 3.2.1 minimum), write "
                    "fs_frame_sizes.json and stop; the next build builds "
                    "them")
    args = ap.parse_args()
    if args.size:
        r = size_members(Client(port=args.port, timeout=600.0))
        print(json.dumps(r, indent=1, default=_jsonable))
        return

    out_dir = str(st.out) if st is not None else S.out_dir()
    os.makedirs(out_dir, exist_ok=True)
    if st is None:
        d = Client(port=args.port, timeout=600.0)
        mode = ("recompute" if args.recompute else
                "studies" if args.studies else "default")
        st = _StandaloneCtx(d, out_dir, mode=mode)
        d.call("new_project")
    else:
        d = st.app._remote
        st.data["rules_edition"] = S.RULES
        st.data["checks"] = {}

    data = st.data
    old = os.path.join(out_dir, "frame.json")
    prev = st._prev_receipt
    if isinstance(prev, dict) and isinstance(prev.get("data"), dict):
        prev_mass = (prev["data"].get("mass") or {}).get("frame_kg")
        if prev_mass is not None:
            data["previous_run"] = {"mass_kg": prev_mass}
    elif os.path.exists(old):
        try:
            old_j = json.load(open(old))
            old_data = old_j.get("data", old_j)
            data["previous_run"] = {"mass_kg": old_data["mass"]["frame_kg"]}
        except (KeyError, ValueError):
            pass

    with st.step("design (node graph, sizes, rules)"):
        g = F.design()
        data["sizes"] = {"source": os.path.relpath(F.SIZES_JSON, ROOT),
                         "stepped_up": {m["name"]: m["size"]
                                        for m in g.members
                                        if (m["od"], m["wall"]) !=
                                        tuple(S.TUBE[m["role"]])}}
        F.place_templates(g)
        data["design_choices"] = [
            {"choice": "the main hoop's braces leave its legs "
             f"{F.MH_BRACE_BELOW:g} mm under its top's axis and run welded, "
             "outside the accumulator's way out, to the rear upper rail's "
             "node at the harness struts; two stays more run from the foot "
             "of a post under the top's centre to the rear plane's top "
             "corners", "rule": "T 3.11.3",
             "x_rear_mm": round(g.lay["x_rear"], 1),
             "x_rear_tsac_mm": round(g.lay["x_rear_tsac"], 1)},
            {"choice": "accumulator lift-out path: the main hoop's top stays "
             "are BOLTED at both ends, one M10 8.8 on the tube centreline (T "
             "3.16.4), as are the rear top cross, its V's and the harness "
             "plane V, and the harness struts (two M8 8.8 and washers an "
             "end, T 3.16.3: they crossed over the container); "
             "each is a tongue in the member's end between two cheeks "
             "welded to the node, open along the member's way out, and "
             "checked at 30 kN (T 3.16.1)",
             "rule": "T 3.16.4, T 3.16.3, T 3.16.1, EV 5.3.1"},
            {"choice": "a V in the main hoop's plane from the top post's foot "
             "to the harness nodes, a crosspiece from there to each brace's "
             "head, and a V below the SIS (firewall plane)",
             "rule": "SES MH (design requirement)"},
            {"choice": "floor: cross members only at lower-wishbone "
             "stations, diagonals only in the footwell; a bonded floor panel "
             "closes the rest (not in the beam model: conservative)",
             "rule": "T 4.7 floor closeout"},
            {"choice": "every rule case on the whole structural frame, held "
             "at the hoops' feet and the rear bay's lower corners "
             "(translations): the car's structural corners",
             "rule": "T 4.5.3, T 4.5.4, T 5.5.2, T 5.7.3, SES MH, EV 5.5.8"},
            {"choice": "the SES load goes from the top's centre down a short "
             "post inside the ring-shaped TSAL to the foot where the V, the "
             "crosspieces and the stays meet: nothing else leaves the top's "
             "centre, so nothing but the hoop hides the lamp",
             "rule": "SES MH, EV 4.10.8"},
            {"choice": "the shoulder harness bar as low as T 5.5.5 allows "
             f"with 3 deg to spare ({F.BELT_DEG:g} deg down): its struts "
             "take more of the belts' pull along their length",
             "rule": "T 4.5.3, T 5.5.5"},
            {"choice": "the rear plane an M of four legs, not three rungs "
             "(T 3.15.5 holds with 3 mm to spare; 1.20 m of tube for "
             "1.44)", "rule": "T 3.15.5"},
            {"choice": "the accumulator bolts to the frame at four nodes "
             "(fs_frame.tsac_mount_nodes), each a truss node of the rear "
             "bay's floor", "rule": "EV 5.5.8, EV 5.5.9"}]
        rules = F.check_rules(g)
        L = g.lay
        data["layout"] = {k: L[k] for k in (
            "x_bulkhead", "z_bulk_low", "x_rail_kink", "x_fh", "x_mh",
            "x_rear", "z_floor", "z_sis",
            "z_fh_top", "z_mh_top", "lowest_inside", "accumulator",
            "opening_x", "xs_z_bottom")}
        data["layout"]["percy"] = {k: L["percy"][k] for k in
                                   ("hip", "shoulder", "head")}
        data["layout"]["rear_rungs"] = g.rungs
        data["pickups"] = {"source": g.pickup_source, "tabs": g.tabs,
                           "conflicts": g.conflicts,
                           "posts": g.posts,
                           "post_shift_mm": getattr(g, "post_shift", {}),
                           "post_fit_violation_mm":
                               getattr(g, "fit_violation_mm", None)}
        data["members"] = [{"name": m["name"], "role": m["role"],
                            "kind": m["kind"], "size": m["size"]}
                           for m in g.members]
        data["nodes_on_hoops"] = F.nodes_clear_of_bends(g)
        on_bend = [r for r in data["nodes_on_hoops"] if r[2] < 0.0]
        if on_bend:
            raise SystemExit(f"joints on a hoop's bend: {on_bend}")
        mass, rows = F.summary(g)
        data["mass_estimate_kg"] = round(mass, 2)
    with st.step("spec rules (wheelbase, track)"):
        rules.append(R.report("T 2.9.1", S.WHEELBASE_MM >= 1525.0,
                              {"wheelbase_mm": S.WHEELBASE_MM}))
        tr = min(S.TRACK_F_MM, S.TRACK_R_MM) / max(S.TRACK_F_MM, S.TRACK_R_MM)
        rules.append(R.report("T 2.9.2", tr >= 0.75,
                              {"ratio": round(tr, 3)}))
    with st.step("negative controls (computed)"):
        mh_low = negative_controls(g, data)

    with st.step("build the frame in the app"):
        build_frame(d, g, data)
    with st.step("the bolted joints"):
        laid = build_joints(d, g, data)
    with st.step("shop checks (geometry, tube, frame, mass, cut list)"):
        shop_checks(d, g, data)
        joint_masses(d, data)
    with st.step("templates"):
        made = T.build(d, L)
        # the negative control's line, a main hoop 10 mm lower
        d.call("add_part", name="Helmet line front (MH -10)")
        d.call("set_active_part", part="Helmet line front (MH -10)")
        T.rod(d, "MH-FH line, MH 10 mm low", (mh_low[0], 0.0, mh_low[1]),
              (L["fh_top"][0], 0.0, L["fh_top"][1]), T.ROD_R)
        made["Helmet line front (MH -10)"] = "negative control"
    with st.step("assembly and requirements"):
        occ, asm, reqs = assembly_and_requirements(
            d, g, data, list(made) + list(J.PARTS.values()))
    with st.step("the joints against the frame and the templates"):
        hit = joint_clashes(d, data, occ)
        if hit:
            raise SystemExit(f"a bolted joint stands in something: {hit}")
    with st.step("accumulator tabs (fs_accumulator.mounts)"):
        tabs_kg = accumulator_tabs(d, g, data, "Frame and templates")
        data["mass"]["tabs_kg"] = round(tabs_kg, 3)
        data["mass"]["frame_with_tabs_kg"] = round(
            data["mass"]["frame_kg"] + tabs_kg, 2)
    with st.step("check requirements (exact clearances)"):
        # the clearances carry their rules (T 2.1.3's keep-out among them);
        # the aero box (T 8.2) and the accumulator's envelope (EV 5.3.4,
        # 5.5.5, 5.5.9) are checked where their parts are built
        rows = check_reqs(d, data, reqs, st=st, drop_negative=True)
        for r in rows:
            print(f"   {r['state']!s:8s} {r['value']!s:>10.10s}  "
                  f"{r['requirement']}")

    with st.step("beam study: torsion, the car's design cases, the rule "
                 "cases"):
        beam = beam_studies(d, g, data, rules, st)
        sizes_row(g, data, rules, beam)
        joint_rows(g, data, rules, laid)
        if beam:
            print(f"   torsion {beam['torsion_nm_per_deg']:.0f} N.m/deg; "
                  f"over: {beam['over'] or 'none'}")
    with st.step("torsion cross-check (fs_frame_fem, the generator's "
                 "Euler-Bernoulli model)"):
        tor = M.torsion(g)
        data["torsion"]["cross_check"] = {
            "generator_nm_per_deg": round(tor["stiffness_nm_per_deg"], 1),
            "app_over_generator": round(beam["torsion_nm_per_deg"] /
                                        tor["stiffness_nm_per_deg"], 3)
            if beam else None,
            "note": "the generator measures the twist by sum(uz y)/sum(y^2) "
            "and models tabs as 1000x-stiff beams; the app by a least-"
            "squares rotation and exact rigid links"}
    with st.step("accumulator lift-out (check_insertion, shell)"):
        ok = lift_check(d, g, data, laid)
        rules.append(R.report("EV 5.3.1", ok, {
            "rows": [(x["lifted"], x["past"], x["pass"])
                     for x in data["lift_check"]["rows"]]},
            "the TSAC's shell and mounts lift out along a straight line "
            f"{LIFT_TILT_DEG:g} deg rearward of plumb past every welded "
            "member and every joint's fork once the bolted ones are off; with the harness struts welded "
            "it does not (the control)", by="stage_frame (app)"))
    data["rules"] = rules
    fails = [r for r in rules if r["result"] == "FAIL"]
    data["rules_summary"] = {
        "checked": sum(1 for r in rules if r["result"] != "not checked"),
        "pass": sum(1 for r in rules if r["result"] == "pass"),
        "fail": [r["id"] for r in fails],
        "not_checked": [r["id"] for r in rules
                        if r["result"] == "not checked"]}
    data["tab_folders"] = FF.file_tabs(d)
    st.verify(recompute=False)
    with st.step("the rules as requirements (reported)"):
        app = R.as_app(d)
        beam = ({r for _, r, _ in B.rule_cases(g)} | set(DESIGN_RULE_IDS)
                | {"T 3.16.1"})
        # what each line read: the frame and its templates as built from
        # the node graph; a beam case's also the structural members' part
        R.publish(app, R.lines(data, "stage_frame"), lambda ln: {
            "documents": ["Frame and templates"] + (
                [STRUCTURAL_PART] if ln["id"] in beam else [])}, "frame")
        data["rule_requirements"] = R.record(app)
    if isinstance(st, _StandaloneCtx):
        if args.save:
            S.save_built(d, args.save)
        with open(os.path.join(out_dir, "frame.json"), "w") as fh:
            json.dump({"stage": "frame", "data": data, "steps": data["steps"],
                       "failures": st.failures}, fh, indent=2, default=_jsonable)
    else:
        data.update(S.plain_json(data))


if __name__ == "__main__":
    main()
