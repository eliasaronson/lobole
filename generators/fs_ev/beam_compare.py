#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The app's beam study against fs_frame_fem's beam model, on the FS EV frame.

    beam_compare.py --port P --project scratch/fs_ev/frame.lob [--out F]

The generator's model (fs_frame_fem.py: Euler-Bernoulli, 1000x-stiffer tabs)
and the app's (add_study model: beam: Timoshenko, exact rigid links) on the
same frame: the torsional stiffness, and every rule case that the generator
solves on the WHOLE frame (the "attachment structure alone" cases model a
subset of members, which a beam study of the part does not), each case's
peak combined stress and load-point displacement. The instance on `--port`
must be one the caller started; the project it opens should be a copy (a
save writes its autosave beside it).
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_frame as F           # noqa: E402
import fs_frame_fem as M       # noqa: E402
import fs_spec as S            # noqa: E402
from lobole.client import Client  # noqa: E402


def rel(a, b):
    return (a - b) / b if b else float("nan")


def mirror(p):
    return [p[0], -p[1], p[2]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--project", required=True)
    ap.add_argument("--out")
    args = ap.parse_args()

    g = F.design()
    M.size_members(g)
    F.place_templates(g)
    gen_t = M.torsion(g)
    gen_cases = [c for c in M.rule_cases(g)
                 if c["held"].startswith("the hoops' feet")]
    # Its numbers unrounded (_case rounds to 0.1 MPa and 0.01 mm, half a
    # percent of a 0.4 mm deflection): the same solve, read again.
    import numpy as np
    for c in gen_cases:
        mod, at, fixed = M._whole(g, c["points"])
        loads = {}
        for k, f in enumerate(c["load_n"]):
            loads[at[k]] = loads.get(at[k], np.zeros(6)) + \
                np.r_[np.asarray(f, float), 0, 0, 0]
        U = mod.solve(fixed, loads)
        st = mod.stresses(U)
        c["max_von_mises_mpa"] = float(st[0][0])
        c["load_point_displacement_mm"] = float(max(
            np.linalg.norm(U[at[k]][:3]) for k in range(len(c["load_n"]))))

    d = Client(port=args.port, timeout=600.0)
    d.call("open_project", path=os.path.abspath(args.project))
    d.call("set_active_part", part="Frame")
    material = {"young_gpa": S.STEEL["young_gpa"],
                "poisson": S.STEEL["poisson"],
                "density_kg_m3": S.STEEL["density_kg_m3"],
                "yield_mpa": M.SY_WELD}
    out = {"generator": {"torsion": gen_t}, "app": {}, "compare": {}}

    # --- torsion: rear pickups pinned (tabs), a vertical couple at the
    # front pickups, the twist read about x -----------------------------
    front = [list(p) for p in g.pickups["front"].values()]
    rear = [list(p) for p in g.pickups["rear"].values()]
    front = front + [mirror(p) for p in front]
    rear = rear + [mirror(p) for p in rear]
    sid = d.call("add_study", name="Torsion (beam)", model="beam",
                 material=material)["id"]
    for p in rear:
        d.call("add_load", study=sid, type="pinned", point_mm=p, link=True)
    d.call("add_load", study=sid, type="couple", points_mm=front, link=True,
           torque_nmm=1e6, axis_origin_mm=[0, 0, 0], axis_dir=[1, 0, 0],
           direction=[0, 0, 1])
    d.call("run_study", id=sid, recompute=True)
    r = d.call("study_results", id=sid, rotation={
        "points_mm": front, "axis_origin_mm": [0, 0, 0],
        "axis_dir": [1, 0, 0]})
    case = r["cases"][0]
    # The generator's own measure, sum(uz y) / sum(y^2), on the app's
    # displacements at the same points.
    pts = case["load_points"][0]["points"]
    num = sum(q["displacement_mm"][2] * q["at_mm"][1] for q in pts)
    den = sum(q["at_mm"][1] ** 2 for q in pts)
    theta_gen_form = math.degrees(num / den)
    app_t = {"stiffness_nm_per_deg":
             case["rotation"]["torsional_stiffness_nm_per_deg"],
             "rotation_deg": case["rotation"]["rotation_deg"],
             "stiffness_by_generators_formula_nm_per_deg":
             1000.0 / theta_gen_form,
             "nodes": r["nodes"], "elements": r["elements"],
             "mass_kg": r["frame"]["mass_kg"],
             "path_mass_kg": r["frame"]["path_mass_kg"],
             "members": len(r["frame"]["members"]),
             "joints": len(r["frame"]["joints"]),
             "linked_joints": sum(1 for j in r["frame"]["joints"]
                                  if j["linked"]),
             "unattached": r["frame"]["unattached"],
             "not_modelled": [n["body"] for n in r["frame"]["not_modelled"]],
             "solve_seconds": r.get("solve_seconds")}
    out["app"]["torsion"] = app_t
    out["compare"]["torsion"] = {
        "generator_nm_per_deg": gen_t["stiffness_nm_per_deg"],
        "app_nm_per_deg": app_t["stiffness_nm_per_deg"],
        "app_by_generators_formula": app_t[
            "stiffness_by_generators_formula_nm_per_deg"],
        "rel": rel(app_t["stiffness_by_generators_formula_nm_per_deg"],
                   gen_t["stiffness_nm_per_deg"])}

    # --- the whole-frame rule cases: one study, a case each ------------
    hold = []
    for nm in ("FH foot", "MH foot", "rear low"):
        q = list(g.nodes[nm + " L"])
        hold += [q, mirror(q)]
    names = [c["case"] for c in gen_cases]
    sid = d.call("add_study", name="Rule cases (beam)", model="beam",
                 material=material)["id"]
    d.call("set_study", id=sid, load_cases=[{"name": n} for n in names])
    for q in hold:
        d.call("add_load", study=sid, type="pinned", point_mm=q, link=True)
    for c in gen_cases:
        for p, f in zip(c["points"], c["load_n"]):
            d.call("add_load", study=sid, type="force", point_mm=list(p),
                   link=True, force_n=list(f), case=c["case"])
    d.call("run_study", id=sid, recompute=True)
    r = d.call("study_results", id=sid)
    rows = []
    for c, a in zip(gen_cases, r["cases"]):
        assert a["name"] == c["case"]
        dload = max(math.sqrt(sum(x * x for x in q["displacement_mm"]))
                    for lp in a["load_points"] for q in lp["points"])
        per = {m["name"]: m["combined_stress_mpa"] for m in a["members"]}
        row = {"case": c["case"],
               "generator_peak_mpa": c["max_von_mises_mpa"],
               "generator_at": c["at_member"],
               "app_peak_mpa": a["max_combined_stress_mpa"],
               "app_at": a["max_at"],
               "app_at_generators_member_mpa": per.get(c["at_member"]),
               # The generator's measure: the extreme fibre, no 2V/A.
               "app_fibre_peak_mpa": a["max_fibre_stress_mpa"],
               "app_fibre_at": a["max_fibre_at"],
               "fibre_rel": rel(a["max_fibre_stress_mpa"],
                                c["max_von_mises_mpa"]),
               "peak_rel": rel(a["max_combined_stress_mpa"],
                               c["max_von_mises_mpa"]),
               "generator_load_point_mm": c["load_point_displacement_mm"],
               "app_load_point_mm": dload,
               "displacement_rel": rel(dload,
                                       c["load_point_displacement_mm"])}
        rows.append(row)
    out["compare"]["cases"] = rows
    out["app"]["rule_cases_receipt"] = r.get("receipt")

    text = json.dumps(out, indent=1, default=str)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)
    t = out["compare"]["torsion"]
    print(f"torsion: generator {t['generator_nm_per_deg']:.0f}, app "
          f"{t['app_nm_per_deg']:.0f} (least squares about x), "
          f"{t['app_by_generators_formula']:.0f} by the generator's formula "
          f"({100 * t['rel']:+.2f} %)")
    for row in rows:
        print(f"  {row['case'][:44]:44s} peak gen {row['generator_peak_mpa']:7.1f}"
              f" ({row['generator_at']}) app {row['app_peak_mpa']:7.1f} "
              f"({row['app_at']}) {100 * row['peak_rel']:+.2f} %; fibre "
              f"{row['app_fibre_peak_mpa']:7.1f} ({row['app_fibre_at']}) "
              f"{100 * row['fibre_rel']:+.2f} %;  load pt "
              f"gen {row['generator_load_point_mm']:.2f} app "
              f"{row['app_load_point_mm']:.2f} mm "
              f"{100 * row['displacement_rel']:+.2f} %")


if __name__ == "__main__":
    main()
