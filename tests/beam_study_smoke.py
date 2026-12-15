#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A beam study of a tube frame over the RPC, headless
(docs/simulation/README.md#beam-studies).

A small box frame of tubes with a diagonal in each side, twisted through a
couple: the run's own answer says what it modelled (joints, unattached ends,
bodies left out); requirements read a member's factor of safety, the frame's
torsional stiffness and a point's motion; a saved and reopened project says
its beam study has not been run rather than reading another's numbers; and
the refusals change nothing.

Usage: beam_study_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused without '{needle}': {e}")
        return
    raise AssertionError(f"{method} {params} was accepted")


def tube(d, name, a, b, od=25.4, wall=1.65, od_expr=None):
    path = d.call("add_feature", feature={
        "type": "Curve3D", "name": name + " CL", "kind": "bent_path",
        "radius": 2 * od, "points": [list(a), list(b)]})["id"]
    feature = {"type": "Pipe", "name": name, "path_id": path,
               "outer_diameter": od, "wall_thickness": wall}
    if od_expr:
        feature["outer_diameter_expr"] = od_expr
    pipe = d.call("add_feature", feature=feature)["id"]
    d.call("set_material", feature_id=pipe, material="steel_4130_normalized")
    return pipe


def main():
    binary = os.path.abspath(sys.argv[1])
    work = tempfile.mkdtemp(prefix="designer_beam_")
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        L, W, H = 1200.0, 600.0, 400.0
        c = [(0, 0, 0), (L, 0, 0), (L, W, 0), (0, W, 0)]
        top = [(x, y, H) for x, y, _ in c]
        # The posts' OD is a project variable, for the sweep below.
        d.call("set_variable", name="post_od", expression="25.4")
        for i in range(4):
            tube(d, f"Low {i}", c[i], c[(i + 1) % 4])
            tube(d, f"High {i}", top[i], top[(i + 1) % 4])
            tube(d, f"Post {i}", c[i], top[i], od_expr="post_od")
            tube(d, f"Side diag {i}", c[i], top[(i + 1) % 4], od=19.05,
                 wall=1.245)
        tube(d, "Floor diag", c[0], c[2], od=19.05, wall=1.245)
        tube(d, "Roof diag", top[1], top[3], od=19.05, wall=1.245)
        doc = d.call("list_parts")["parts"][0]["id"]

        # --- refusals that change nothing --------------------------------
        refused(d, "add_study", "a beam study is static", name="M",
                model="beam", type="modal")
        refused(d, "add_study", "solid, beam", name="T", model="truss")
        sims = d.call("list_simulations")
        expect(not (sims.get("simulations") if isinstance(sims, dict)
                    else sims),
               f"a refused add_study leaves no simulation: {sims}")
        sid = d.call("add_study", name="Twist", model="beam")["id"]
        refused(d, "add_load", "a beam study takes", study=sid,
                type="pressure", point_mm=[0, 0, 0])
        refused(d, "add_load", "farther than one OD", study=sid,
                type="fixed", point_mm=[600, 300, 200])
        refused(d, "add_load", "anchored by exactly one", study=sid,
                type="fixed")
        solid = d.call("add_study", name="Solid")["id"]
        refused(d, "add_load", "a beam study's", study=solid, type="pinned",
                point_mm=[0, 0, 0])
        d.call("remove_study", id=solid)
        expect(not d.call("list_studies")["studies"][0]["loads"],
               "every refused add_load left the study as it was")

        # --- the study ----------------------------------------------------
        for p in (c[0], c[3]):
            d.call("add_load", study=sid, type="pinned", point_mm=list(p))
        d.call("add_load", study=sid, type="held", point_mm=list(c[0]),
               hold=["ry"])
        front = [list(c[1]), list(c[2])]
        d.call("add_load", study=sid, type="couple", points_mm=front,
               torque_nmm=1e5, axis_origin_mm=[0, W / 2, 0],
               axis_dir=[1, 0, 0], direction=[0, 0, 1])
        refused(d, "run_study", "no mesh to refine", id=sid,
                converge="always")
        r = d.call("run_study", id=sid, recompute=True)
        expect(r["model"] == "beam" and r["solver"].startswith("cpu (beam"),
               f"a beam answer: {r.get('model')} {r.get('solver')}")
        frame = r["frame"]
        expect(len(frame["members"]) == 18 and frame["unattached"] == [] and
               frame["not_modelled"] == [],
               f"every member in, nothing loose, nothing left out: "
               f"{len(frame['members'])} {frame['unattached']}")
        expect(r["receipt"]["claims"][0]["basis"] == "predicted",
               "a prediction")
        refused(d, "run_study", "", id=sid, rotation={})  # study_results'

        # --- the fields it is drawn by ------------------------------------
        # (docs/simulation/README.md#the-result-drawn-on-the-tubes)
        refused(d, "set_result_display", "combined_stress", study=sid,
                field="von_mises")
        shown = d.call("set_result_display", study=sid, field="axial_force")
        expect(shown.get("unit") == "N", f"the signed axial force: {shown}")
        d.call("set_result_display", study=sid, field="combined_stress",
               range_max="yield")
        d.call("set_result_display", study=sid, field="none")

        # --- the frame as a VTU, each element a line ----------------------
        # (docs/simulation/README.md#vtu-export)
        vtu = os.path.join(work, "frame.vtu")
        out = d.call("export_study_result", id=sid, path=vtu)
        expect(out["cell_type"] == "VTK_LINE" and
               out["cells"] == r["elements"] and out["points"] == r["nodes"]
               and out["point_data"] == ["displacement", "rotation"] and
               "combined_mpa" in out["cell_data"],
               f"the frame written: {out}")
        text = open(vtu).read()
        expect(text.count("\n3\n") >= 1 and
               f'NumberOfCells="{r["elements"]}"' in text,
               "VTK_LINE cells in the file")

        rot = {"points_mm": front, "axis_origin_mm": [0, W / 2, 0],
               "axis_dir": [1, 0, 0]}
        k = d.call("study_results", id=sid, rotation=rot)["cases"][0][
            "rotation"]["torsional_stiffness_nm_per_deg"]
        expect(k and k > 0, f"a torsional stiffness: {k}")

        # --- some members, and the axial force signed ----------------------
        some = d.call("study_results", id=sid, members=["Post 1", "Post 2"])
        names = [m["name"] for m in some["cases"][0]["members"]]
        expect(sorted(names) == ["Post 1", "Post 2"] and
               some["members_asked"] == ["Post 1", "Post 2"],
               f"the two members asked for, and no others: {names}")
        for m in some["cases"][0]["members"]:
            expect(m["axial_min_n"] <= m["axial_max_n"] and
                   abs(m["axial_n"] - max(abs(m["axial_min_n"]),
                                          abs(m["axial_max_n"])))
                   < 1e-6 * max(1.0, m["axial_n"]),
                   f"the signed axial force brackets its magnitude: {m}")
        refused(d, "study_results", "the members are", id=sid,
                members=["Post 9"])
        refused(d, "study_results", "'members' must be an array", id=sid,
                members="Post 1")

        # --- supports per load case ----------------------------------------
        # (docs/simulation/README.md#supports-per-load-case): each case held
        # at its own corners, one study, the cases solved by support set.
        cs = d.call("add_study", name="Cases", model="beam")["id"]
        d.call("set_study", id=cs, load_cases=[{"name": "front"},
                                               {"name": "rear"}])
        held = {}
        for case, corners in (("front", (c[0], c[3])), ("rear", (c[1], c[2]))):
            held[case] = [d.call("add_load", study=cs, type="fixed",
                                 point_mm=list(p), case=case)["id"]
                          for p in corners]
        d.call("add_load", study=cs, type="force", point_mm=list(top[1]),
               force_n=[0, 0, -1000.0], case="front")
        d.call("add_load", study=cs, type="force", point_mm=list(top[0]),
               force_n=[0, 0, -1000.0], case="rear")
        d.call("run_study", id=cs, recompute=True)
        res = d.call("study_results", id=cs)
        for k_case, case in enumerate(("front", "rear")):
            got = sorted(x["load"] for x in res["cases"][k_case]["reactions"])
            expect(got == sorted(held[case]),
                   f"{case} is held by its own supports: {got}")
            down = sum(x["force_n"][2] for x in res["cases"][k_case]
                       ["reactions"])
            expect(abs(down - 1000.0) < 1e-6 * 1000.0,
                   f"{case}'s supports carry its load: {down}")
        refused(d, "add_load", "front", study=cs, type="fixed",
                point_mm=list(c[0]), case="side")
        d.call("remove_study", id=cs)

        # --- requirements on it --------------------------------------------
        refused(d, "add_requirement", "with quantity member_stress",
                name="x", measure={"kind": "study_result", "document": doc,
                                   "study": sid, "quantity": "member_fos"},
                bound={"kind": "at_least", "value": 1.0})
        d.call("add_requirement", name="the posts hold",
               measure={"kind": "study_result", "document": doc,
                        "study": sid, "quantity": "member_fos",
                        "member": "Post 1"},
               bound={"kind": "at_least", "value": 1.0})
        d.call("add_requirement", name="stiff enough",
               measure={"kind": "study_result", "document": doc,
                        "study": sid, "quantity": "torsional_stiffness",
                        "rotation": rot},
               bound={"kind": "at_least", "value": 0.5 * k})
        d.call("add_requirement", name="the corner moves",
               measure={"kind": "study_result", "document": doc,
                        "study": sid, "quantity": "displacement_at",
                        "at": list(c[1])},
               bound={"kind": "at_most", "value": 100.0})
        rows = d.call("check_requirements")["requirements"]
        expect(all(row["state"] == "pass" for row in rows),
               f"all three pass: {rows}")
        stiff = [row for row in rows if row["name"] == "stiff enough"][0]
        expect(abs(stiff["value"] - k) < 1e-6 * k,
               f"the requirement reads the probe: {stiff['value']} vs {k}")

        # --- a design sweep reads them as the check does --------------------
        # (docs/requirements/README.md#studies-at-every-point): at the
        # model's own post OD the sweep's copy solves the same frame, so each
        # reading is the check's, through the sweep's own beam reader.
        sw = d.call("design_sweep", variables=[
            {"name": "post_od", "min": 22.0, "max": 28.8}], samples=3,
            study_budget_s=120.0)
        expect(not sw["not_swept"], f"every beam requirement swept: "
               f"{sw['not_swept']}")
        at_own = sw["base"]["requirements"]
        for row in rows:
            got = [x for x in at_own if x["id"] == row["id"]][0]
            expect(abs(got["value"] - row["value"]) <=
                   1e-6 * max(1.0, abs(row["value"])),
                   f"'{row['name']}': the sweep reads {got['value']}, "
                   f"the check {row['value']}")
        thin = [p for p in sw["points"]
                if abs(p["values"]["post_od"] - 22.0) < 1e-9][0]
        fos_thin = [x for x in thin["requirements"]
                    if x["name"] == "the posts hold"][0]["value"]
        fos_own = [x for x in at_own if x["name"] == "the posts hold"][0][
            "value"]
        expect(fos_thin < fos_own,
               f"thinner posts hold less: {fos_thin} vs {fos_own}")

        # --- the same frame on CalculiX (B32R), beside the in-house beams ---
        # (docs/simulation/README.md#a-beam-study-on-calculix)
        if d.call("ping").get("features", {}).get("calculix"):
            d.call("set_study", id=sid, solver="calculix")
            rc = d.call("run_study", id=sid, recompute=True)
            agree = rc.get("in_house_agreement", {})
            expect(rc["solver"].startswith("calculix") and
                   agree.get("max_displacement_rel", 1) < 0.05 and
                   agree.get("max_von_mises_rel", 1) < 0.05,
                   f"CalculiX's answer beside the in-house one: "
                   f"{rc['solver']} {agree}")
            kc = d.call("study_results", id=sid, rotation=rot)["cases"][0][
                "rotation"]["torsional_stiffness_nm_per_deg"]
            expect(abs(kc - k) < 0.05 * k,
                   f"the same frame's stiffness on CalculiX: {kc} vs {k}")
            d.call("set_study", id=sid, solver="auto")
            d.call("run_study", id=sid, recompute=True)
        else:
            print("beam_study_smoke: no CalculiX here, its run skipped")

        # --- a reopened beam study has not been run -------------------------
        path = os.path.join(work, "frame.lob")
        d.call("save_project", path=path)
        d.call("open_project", path=path)
        studies = d.call("list_studies")["studies"]
        expect(not studies[0]["has_results"],
               "a beam result is not saved, and the study says so")
        refused(d, "study_results", "has not been run", id=sid)
        # Run again: solved, or reused from this session's run of the same
        # inputs; either way the same numbers.
        r2 = d.call("study_results", id=sid, rotation=rot) if d.call(
            "run_study", id=sid) else None
        expect(abs(r2["cases"][0]["rotation"]["torsional_stiffness_nm_per_deg"]
                   - k) < 1e-9 * k, "the same frame, the same stiffness")
        print(f"beam_study_smoke: OK -- {k:.0f} N*m/deg, "
              f"{r['nodes']} nodes, {r['elements']} elements")
        return 0


if __name__ == "__main__":
    sys.exit(main())
