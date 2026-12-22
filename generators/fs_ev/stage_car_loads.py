# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame under the car's design cases, through its own suspension.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_loads'

Opens car_joints' project (the car with its corners, weighed by car_mass),
places the Frame in each suspension assembly, welds the tabs to it, and
solves the braking, cornering, bump and traction cases of the car as
weighed there (fs_frame_loads); a beam study a case on the Frame reads
what each of its mates carries, beside the driver, the accumulator and the
rest of the sprung car (fs_frame_beam.car_spec). A requirement each:
FoS >= 1.5 on 4130's 435 MPa, and Euler's load over 1.5. Saves
cache/car_loads.lob.

    ... stage_car_loads.py --port P --size

opens that project and sizes the members on its studies and the frame
stage's (torsion and the rule cases), writes fs_frame_sizes.json and
stops: the next build builds them, and reads the loads again on the frame
they make.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_frame as F              # noqa: E402
import fs_frame_beam as B         # noqa: E402
import fs_frame_loads as L        # noqa: E402
import fs_rules as R              # noqa: E402
import fs_spec as S               # noqa: E402
import stage_frame as SF          # noqa: E402

UNCHECKED = SF.UNCHECKED
# supports that carry this much say the car's masses and its tyres' forces
# are not one balanced instant (N, summed: 4 % of the car's weight; the
# car's 2 mm off its centreline, which the case leaves out, is 100)
UNBALANCED_N = 150.0


def rule_id(name):
    return "Frame design " + name


def build(d, g, car, cog, data):
    """The assemblies' load paths, the cases and the Frame's studies.
    Returns {study key: id}."""
    on = L.frames_on_frame(d, g)
    kg, first = 0.0, np.zeros(3)
    data["suspension"] = {}
    for axle in L.AXLES:
        lp = L.load_path(d, axle, on)
        corners = L.corner_bodies(d, axle, lp)
        ans = L.reaction_cases(d, axle, lp, car, corners)
        for m, c in corners.values():
            kg, first = kg + m, first + m * c
        data["suspension"][axle] = {
            "welds": lp["welds"],
            "corner_kg": {s: round(m, 2) for s, (m, _) in corners.items()},
            "corner_cog_mm": {s: [round(float(v), 1) for v in c]
                              for s, (_, c) in corners.items()},
            "cases": {n: {
                "determinate": r["pose"]["determinate"],
                "on_the_frame": sorted((
                    {"mate": x["name"],
                     "force_n": [round(v, 1) for v in x[side]["force_n"]],
                     "moment_n_mm": [round(v) for v in
                                     x[side]["moment_n_mm"]],
                     "point_mm": [round(v, 1) for v in x[side]["point_mm"]]}
                    for x in r["pose"]["mates"] if not x.get("unloaded")
                    for side in ("on_a", "on_b")
                    if x[side]["occurrence"] == lp["frame"]),
                    key=lambda w: w["mate"])} for n, r in ans.items()}}
    sprung = car[0] - kg
    c = (car[0] * np.asarray(cog, float) - first) / sprung
    data["sprung"] = {"kg": round(sprung, 2),
                      "cog_mm": [round(float(v), 1) for v in c]}
    specs = [B.car_spec(g, n, L.gravity_of(t, car[0]), sprung, c)
             for n, t in L.cases(car).items()]
    sids, _ = B.add_studies(d, g, L.FRAME, None, specs=specs)
    out = {}
    for spec in specs:
        n = spec["cases"][0]["name"]
        sid = sids[spec["key"]]
        out[spec["key"]] = sid
        d.call("set_active_part", part=L.FRAME)
        for axle in L.AXLES:
            r = d.request("load_cases_from_reactions", {
                "study": sid, "assembly": f"susp_{axle}", "cases": [n],
                "join": True}, timeout=600)
            if not r.get("loads"):
                raise SystemExit(f"susp_{axle} {n}: no mate of the Frame "
                                 f"loads it: {r}")
    return out


def requirements(d, sids):
    doc = CS.doc_id(d, L.FRAME)
    out = {}
    for key, sid in sids.items():
        r = d.call("add_requirement",
                   name=f"{key}: least member factor (4130, beam study)",
                   measure={"kind": "study_result", "document": doc,
                            "study": sid, "quantity": "factor_of_safety"},
                   bound={"kind": "at_least", "value": B.DESIGN_FOS},
                   source="a design case: 4130's 435 MPa over 1.5",
                   rule=rule_id(key[len("car "):]))
        out[key] = r["id"]
    return out


def judge(d, results, sids, reqs, data):
    """The studies' rows and the rules' lines, a line a case."""
    by_member = {k: B.member_rows(r) for k, r in results.items()}
    data["beam"] = SF.study_rows(results, sids, by_member)
    chk = d.request("check_requirements", {"ids": list(reqs.values())},
                    timeout=1800)
    state = {r["id"]: r.get("state") for r in chk.get("requirements", [])}
    lines = []
    for key, row in data["beam"].items():
        c = row["cases"][0]
        left = c["reaction_sum_n"]
        lines.append(R.report(
            rule_id(key[len("car "):]), state.get(reqs[key]) == "pass" and
            not SF.buckles(results[key]) and left <= UNBALANCED_N, {
                "fos_on_yield": round(B.YIELD_4130 /
                                      c["max_combined_stress_mpa"], 2),
                "max_mpa": c["max_combined_stress_mpa"], "at": c["at"],
                "least_buckling_ratio": row["least_buckling_ratio"],
                "supports_carry_n": left},
            "app beam study of the frame as built (4130), loaded by the "
            "suspensions' mate reactions", by="stage_car_loads (app)"))
    need = B.need_ratios(results)
    data["worst_members"] = sorted(
        ([nm, round(v[0], 3)] + list(v[1]) for nm, v in need.items()),
        key=lambda r: -r[1])[:12]
    return lines


def size(port):
    """fs_frame_sizes.json from the saved project's design cases and the
    frame stage's torsion and rule cases on the same members."""
    from lobole.client import Client
    d = Client(port=port, timeout=1800.0)
    path = os.path.join(S.out_dir(), "cache", "car_loads.lob")
    CS.ok(d.call("open_project", path=path), path)
    g = F.design()
    F.place_templates(g)
    B.build_analysis_part(d, g, SF._structural(g), SF.STRUCTURAL_PART)
    sids, _ = B.add_studies(d, g, L.FRAME, SF.STRUCTURAL_PART)
    sims = {"full": SF._sim_id_for_part(d, L.FRAME),
            "rules": SF._sim_id_for_part(d, SF.STRUCTURAL_PART)}
    names = {f"Car {n} (beam, 4130)": "car " + n for n in
             L.cases(L.design_car())}
    d.call("set_active_part", part=L.FRAME)
    for st in d.call("list_studies", simulation=sims["full"])["studies"]:
        if st["name"] in names:
            sids[names[st["name"]]] = st["id"]
    sids["torsion_requirement"] = SF._torsion_requirement(d, sids)
    # (from the minimums, not from the sizes the frame has)
    r = d.request("size_members", B.size_request(g, sids, sims),
                  timeout=1800.0)
    if not r["feasible"]:
        raise SystemExit(f"the sizing does not hold: {r['over']}; "
                         "fs_frame_sizes.json is unchanged")
    for grp in r["groups"]:
        for nm in grp["members"]:
            m = g.find(nm)
            m["od"], m["wall"] = grp["od_mm"], grp["wall_mm"]
    sizes = {m["name"]: [m["od"], m["wall"]] for m in g.members
             if (m["od"], m["wall"]) != tuple(S.TUBE[m["role"]])}
    F.SIZES.clear()
    F.SIZES.update({k: tuple(v) for k, v in sizes.items()})
    g2 = F.redesign()
    F.place_templates(g2)
    mass = [p["mass_after_kg"] for p in r["parts"]
            if p["name"] == L.FRAME][0]
    with open(F.SIZES_JSON, "w") as fh:
        json.dump({"what": "the FS EV frame's members above their role's "
                   "T 3.2.1 minimum (fs_spec.TUBE), by the app's "
                   "size_members on the car's design cases and the frame's "
                   "torsion and rule cases: stage_car_loads.py --size "
                   "writes it", "sized_on": B.sizing_key(g2),
                   "torsion_nm_per_deg": round(r["stiffness"][0]["value"]),
                   "mass_kg_centrelines": round(mass, 2),
                   "sizes": sizes}, fh, indent=1, sort_keys=True)
        fh.write("\n")
    print(json.dumps({"sizes": sizes, "mass_kg": mass, "worst": sorted(
        ([grp["members"][0], grp["after"], round(grp["worst"]["ratio"], 3),
          grp["worst"].get("case")] for grp in r["groups"]),
        key=lambda w: -w[2])[:12]}, indent=1))


def main():
    st = CS.context("car_loads")
    d = CS.client(st)
    mass = CS.data_of("car_mass")
    wd = mass["mass"]["with_driver"]
    car = (wd["mass_kg"], wd["cog_mm"][2],
           1.0 - wd["cog_mm"][0] / S.WHEELBASE_MM)
    data = {"car": {"kg": car[0], "cog_mm": wd["cog_mm"],
                    "front_share": round(car[2], 4),
                    "design_car": L.design_car()}}
    with st.step("open the car"):
        CS.open_saved(st, "car_joints")
        app = R.as_app(d)
        if mass["read_project"] != CS.project_hash(d):
            raise SystemExit("car_joints' project is not the one car_mass "
                             "weighed: run car_mass again")
        inherited = R.requirement_ids(app)
    if st.mode not in ("recompute", "check"):
        st.adopt()
    g = F.design()
    F.place_templates(g)
    with st.step("the load path, the reaction cases, the studies"):
        sids = build(d, g, car, [wd["cog_mm"][0], 0.0, wd["cog_mm"][2]],
                     data)
        reqs = requirements(d, sids)
    sim = SF._sim_id_for_part(d, L.FRAME)
    results = {}
    d.call("set_active_part", part=L.FRAME)
    with st.step("the beam studies"):
        t = time.time()
        for key, sid in sids.items():
            if st.study(sid, simulation=sim).get("how") != "unchecked":
                results[key] = d.call("study_results", id=sid,
                                      simulation=sim)
        data["solve_wall_s"] = round(time.time() - t, 2)
    if len(results) == len(sids):
        lines = judge(d, results, sids, reqs, data)
        R.publish(app, lines, {"documents": [L.FRAME, "susp_front",
                                             "susp_rear"]}, "car_loads")
        data["rules"] = lines
    else:
        data["beam"] = {"state": UNCHECKED}
    data["rule_requirements"] = R.record(app, inherited)
    CS.finish(st, data)


if __name__ == "__main__":
    if "--size" in sys.argv:
        ap = argparse.ArgumentParser()
        ap.add_argument("--port", type=int, required=True)
        ap.add_argument("--size", action="store_true")
        size(ap.parse_args().port)
    else:
        main()
