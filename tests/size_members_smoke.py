#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""size_members over the RPC, headless
(docs/simulation/README.md#sizing-the-members).

A frame in one part and the same post in another, sized together: the search
changes nothing until it is asked to, the sizes it applies are one undo step
over both parts, and the studies solved again on the rebuilt Pipes hold every
member at or under 1. A pair of Pipes asked to be one moves together, and so
does a Pipe with its mirrored copy, sized by the side that works harder, a ladder too short and
a search that is cancelled leave the document as it was, a stiffness
requirement is reached and passes its own check, and the refusals change
nothing.

Usage: size_members_smoke.py <path-to-designer-binary>
"""
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402

LADDER = ["16x1", "19.05x1.245", "25.4x1.2", "25.4x1.65", "25.4x2.4"]
POST, ARM, OUT, LOAD = 400.0, 300.0, 150.0, 400.0
ALLOWABLE = 197.0


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, needle, **params):
    try:
        d.call("size_members", **params)
    except RuntimeError as e:
        expect(needle in str(e), f"refused without '{needle}': {e}")
        return
    raise AssertionError(f"size_members {params} was accepted")


def tube(d, name, a, b, od=16.0, wall=1.0, od_expr=None):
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


def crank(d, side, tag):
    """A post, an arm off its top, an outrigger off the arm's end."""
    top, end = (0, side * 50.0, POST), (0, side * (50.0 + ARM), POST)
    tube(d, "Post" + tag, (0, side * 50.0, 0), top)
    tube(d, "Arm" + tag, top, end)
    tube(d, "Out" + tag, end, (OUT, end[1], POST))
    return (0, side * 50.0, 0), (OUT, end[1], POST)


def stress(designation, n, m, t, v):
    """A section's combined stress from D and t alone, by hand."""
    od, wall = (float(x) for x in designation.split("x"))
    R, r = od / 2, od / 2 - wall
    a = math.pi * (R * R - r * r)
    i = math.pi / 4 * (R ** 4 - r ** 4)
    return math.hypot(n / a + m * R / i,
                      math.sqrt(3) * (t * R / (2 * i) + 2 * v / a))


def pipes(d, parts):
    """Every Pipe's size, by part and name."""
    out = {}
    for part in parts:
        d.call("set_active_part", name=part)
        for f in d.call("get_state")["features"]:
            if f["type"] == "Pipe":
                out[part, f["name"]] = (f["outer_diameter"],
                                        f["wall_thickness"])
    return out


def ratios(answer):
    return {(c["name"], m["name"]): (m["stress_ratio"], m["buckling_ratio"])
            for c in answer["cases"] for m in c["members"]}


def main():
    binary = os.path.abspath(sys.argv[1])
    env = dict(os.environ, LOBOLE_TEST_SIZING_MS="0")
    with launch(binary, env=env) as app:
        d = app.client
        d.call("new_project")
        d.call("rename_part", part=0, new_name="Frame")
        base_l, tip_l = crank(d, 1.0, " L")
        base_r, tip_r = crank(d, -1.0, " R")
        frame = d.call("list_parts")["parts"][0]["id"]
        st = d.call("add_study", name="Down", model="beam")["id"]
        sim = d.call("list_simulations")["simulations"][0]["name"]
        for base in (base_l, base_r):
            d.call("add_load", study=st, type="fixed", point_mm=list(base))
        # The right side carries a tenth of the left's load.
        d.call("add_load", study=st, type="force", point_mm=list(tip_l),
               force_n=[0, 0, -LOAD])
        d.call("add_load", study=st, type="force", point_mm=list(tip_r),
               force_n=[0, 0, -LOAD / 10])
        studies = [{"simulation": sim, "study": st}]

        # --- what a case allows --------------------------------------------
        before = json.dumps(d.call("list_studies"), sort_keys=True)
        for params, needle in (
                ({"allowable_mpa": -5}, "stress above 0"),
                ({"allowable_mpa_expr": "no_such"}, "no_such"),
                ({"load_cases": [{"name": "a", "allowable": 5}]},
                 "it takes name, weight, allowable_mpa"),
                ({"allowable_mpa": 5, "model": "solid"}, "")):
            try:
                d.call("set_study", id=st, **params)
            except RuntimeError as e:
                expect(needle in str(e), f"set_study {params}: {e}")
            else:
                raise AssertionError(f"set_study {params} was accepted")
        expect(json.dumps(d.call("list_studies"), sort_keys=True) == before,
               "every refused set_study left the study as it was")
        d.call("set_study", id=st, allowable_mpa=ALLOWABLE)
        r = d.call("run_study", id=st, recompute=True)
        case = r["cases"][0]
        expect(case["allowable_mpa"] == ALLOWABLE and
               case["buckling_safety_factor"] == 1.0, f"the case: {case}")
        for m in case["members"]:
            expect(abs(m["stress_ratio"] - m["combined_stress_mpa"] /
                       ALLOWABLE) < 1e-9, f"the ratio of {m['name']}: {m}")

        # --- a search that changes nothing ---------------------------------
        d.call("set_active_part", name="Frame")
        sizes = pipes(d, ["Frame"])
        pairs = [[n + " L", n + " R"] for n in ("Post", "Arm", "Out")]
        ladders = [{"members": [n for p in pairs for n in p],
                    "sizes": LADDER}]
        ask = {"studies": studies, "groups": pairs, "ladders": ladders}
        a = d.call("size_members", **ask)
        expect(a["feasible"] and a["stopped_by"] == "holds" and
               a["over"] == [] and a.get("applied") is None,
               f"a feasible answer, not applied: {a}")
        by_hand = {}
        for name, n, m, t, v in (
                ("Post", LOAD, LOAD * math.hypot(ARM, OUT), 0, 0),
                ("Arm", 0, LOAD * ARM, LOAD * OUT, LOAD),
                ("Out", 0, LOAD * OUT, 0, LOAD)):
            by_hand[name] = next(s for s in LADDER
                                 if stress(s, n, m, t, v) <= ALLOWABLE)
        for g in a["groups"]:
            name = g["members"][0][:-2]
            expect(len(g["members"]) == 2 and g["before"] == "16x1" and
                   g["after"] == by_hand[name],
                   f"{name}: {g['after']}, by hand {by_hand[name]}")
            expect(g["set_by"]["why"] == "stress" and
                   g["set_by"]["because"]["member"] == name + " L",
                   f"the loaded side set {name}: {g['set_by']}")
        expect(by_hand == {"Post": "25.4x2.4", "Arm": "25.4x1.65",
                           "Out": "25.4x1.2"}, f"by hand: {by_hand}")
        expect(pipes(d, ["Frame"]) == sizes, "the search changed no Pipe")

        # --- a ladder too short --------------------------------------------
        short = dict(ask, ladders=[{"members": ladders[0]["members"],
                                    "sizes": LADDER[:3]}], apply=True)
        s = d.call("size_members", **short)
        expect(not s["feasible"] and s["stopped_by"] == "ladders" and
               s["applied"] is False and s["not_applied"] and
               {o["member"] for o in s["over"]} == {"Post L", "Arm L"} and
               all(o["at_top"] and o["ratio"] > 1 and o["study"] == st
                   for o in s["over"]),
               f"infeasible, naming the members: {s['over']}")
        expect(pipes(d, ["Frame"]) == sizes, "nothing applied")

        # --- refusals ------------------------------------------------------
        for needle, params in (
                ("does not take `size`", {"studies": studies, "ladders": [
                    {"members": ["Post L"], "sizes": LADDER, "size": 1}]}),
                ("the members are", dict(ask, groups=[["Post L", "Pst"]])),
                ("is in two groups", dict(ask, groups=[
                    ["Post L", "Arm L"], ["Arm L", "Out L"]])),
                ("has two ladders", dict(ask, ladders=ladders * 2)),
                ("a ladder goes up", {"studies": studies, "ladders": [
                    {"members": ["Post L"],
                     "sizes": ["25.4x1.65", "16x1"]}]}),
                ("25.4", {"studies": studies, "ladders": [
                    {"members": ["Post L"], "sizes": ["25.4x1.7"]}]}),
                ("has no study 99", {"studies": [
                    {"simulation": sim, "study": 99}]}),
                ("no simulation", {"studies": [
                    {"simulation": "Nope", "study": st}]}),
                ("listed twice", {"studies": studies * 2}),
                ("no requirement 4242", dict(ask, stiffness=[4242])),
                ("max_rounds is at least 1", dict(ask, max_rounds=0)),
                ("laders", dict(ask, laders=[]))):
            refused(d, needle, **params)
        expect(pipes(d, ["Frame"]) == sizes, "the refusals changed no Pipe")

        # --- two parts, one undo step ---------------------------------------
        # A second part with the left post alone, loaded harder: the name is
        # one tube in both.
        d.call("add_part", name="Rule members")
        d.call("set_active_part", name="Rule members")
        tube(d, "Post L", base_l, (base_l[0], base_l[1], POST))
        d.call("add_simulation", name="Rule")
        rule = d.call("add_study", name="Side", model="beam",
                      simulation="Rule")["id"]
        d.call("add_load", study=rule, simulation="Rule", type="fixed",
               point_mm=list(base_l))
        d.call("set_study", id=rule, simulation="Rule", load_cases=[
            {"name": "push", "allowable_mpa": 180.0}])
        d.call("add_load", study=rule, simulation="Rule", type="force",
               point_mm=[base_l[0], base_l[1], POST], force_n=[300, 0, 0],
               case="push")
        both = studies + [{"simulation": "Rule", "study": rule}]
        parts = ["Frame", "Rule members"]
        sizes = pipes(d, parts)
        got = d.call("size_members", **dict(ask, studies=both, apply=True))
        expect(got["feasible"] and got["applied"] is True and
               got["regen"]["ok"] and not got["regen"]["failed"],
               f"applied, and nothing broke: {got}")
        now = pipes(d, parts)
        for g in got["groups"]:
            want = (g["od_mm"], g["wall_mm"])
            for m in g["members"]:
                expect(now["Frame", m] == want, f"{m}: {now} vs {want}")
        expect(now["Rule members", "Post L"] == now["Frame", "Post L"],
               "one tube in both parts")
        masses = {p["name"]: p for p in got["parts"]}
        expect(set(masses) == set(parts) and all(
            p["mass_after_kg"] > p["mass_before_kg"]
            for p in masses.values()), f"each part's mass: {masses}")
        # Solved again, as anyone would: every ratio holds.
        for sim_name, study in ((sim, st), ("Rule", rule)):
            d.call("run_study", id=study, simulation=sim_name,
                   recompute=True)
            read = ratios(d.call("study_results", id=study,
                                 simulation=sim_name))
            expect(read and all(s <= 1.0 and (b is None or b <= 1.0)
                                for s, b in read.values()),
                   f"'{sim_name}' holds as rebuilt: {read}")
        d.call("set_active_part", name="Frame")
        mats = {b.get("material") for b in d.call("get_state")["bodies"]}
        expect(mats == {"steel_4130_normalized"},
               f"a resized Pipe keeps its material: {mats}")
        d.call("undo")
        expect(pipes(d, parts) == sizes, "one undo gives both parts back")
        d.call("redo")
        expect(pipes(d, parts) == now, "and one redo sizes them again")

        # --- a stiffness the sizes must reach --------------------------------
        d.call("set_active_part", name="Frame")
        tip = {"kind": "study_result", "document": frame, "study": st,
               "quantity": "displacement_at", "at": list(tip_l)}
        d.call("run_study", id=st, simulation=sim, recompute=True)
        moves = next(p["displacement_mm"] for p in
                     d.call("study_results", id=st, simulation=sim)["cases"]
                     [0]["load_points"][0]["points"])
        moves = math.sqrt(sum(x * x for x in moves))
        req = d.call("add_requirement", name="the tip holds still",
                     measure=tip,
                     bound={"kind": "at_most", "value": 0.9 * moves})["id"]
        taller = dict(studies=studies, groups=pairs, stiffness=[req],
                      ladders=[{"members": ladders[0]["members"],
                                "sizes": LADDER + ["25.4x2.6"]}])
        # Sized for strength alone it misses; its ladders' top may not.
        k = d.call("size_members", **dict(taller, apply=True))
        expect(k["feasible"] and k["applied"] and k["stiffness"][0]["met"] and
               k["stiffness"][0]["value"] <= 0.9 * moves and
               any(s["why"] == "stiffness" and s["requirement"] == req
                   for row in k["rounds"] for s in row["steps"]),
               f"the target reached: {k['stiffness']} {k['rounds']}")
        row = next(x for x in d.call("check_requirements")["requirements"]
                   if x["id"] == req)
        expect(row["state"] == "pass" and
               abs(row["value"] - k["stiffness"][0]["value"]) <
               1e-6 * row["value"],
               f"the requirement reads what the search did: {row}")

        # --- the member quantities a requirement bounds ---------------------
        solved = d.call("study_results", id=st, simulation=sim)["cases"][0]
        post = next(m for m in solved["members"] if m["name"] == "Post L")
        for q, key, bound in (
                ("member_axial_min", "axial_min_n",
                 {"kind": "at_least", "value": -1e5}),
                ("member_axial_max", "axial_max_n",
                 {"kind": "at_most", "value": 1e5}),
                ("member_stress_ratio", "stress_ratio",
                 {"kind": "at_most", "value": 1.0}),
                ("member_buckling_ratio", "buckling_ratio",
                 {"kind": "at_most", "value": 1.0}),
                ("member_strain_energy", "strain_energy_mj",
                 {"kind": "at_most", "value": 1e9})):
            d.call("add_requirement", name=q, bound=bound, measure={
                "kind": "study_result", "document": frame, "study": st,
                "quantity": q, "member": "Post L"})
        for q in ("stress_ratio", "buckling_ratio"):
            d.call("add_requirement", name=q,
                   bound={"kind": "at_most", "value": 1.0},
                   measure={"kind": "study_result", "document": frame,
                            "study": st, "quantity": q})
        rows = {x["name"]: x
                for x in d.call("check_requirements")["requirements"]}
        expect(post["axial_min_n"] < -0.99 * LOAD,
               f"the post is pushed: {post['axial_min_n']}")
        for q, key in (("member_axial_min", "axial_min_n"),
                       ("member_axial_max", "axial_max_n"),
                       ("member_stress_ratio", "stress_ratio"),
                       ("member_buckling_ratio", "buckling_ratio"),
                       ("member_strain_energy", "strain_energy_mj")):
            expect(rows[q]["state"] == "pass" and
                   abs(rows[q]["value"] - post[key]) < 1e-6 *
                   max(1.0, abs(post[key])),
                   f"{q} reads the row: {rows[q]} vs {post[key]}")
        worst = max(m["stress_ratio"] for m in solved["members"])
        expect(abs(rows["stress_ratio"]["value"] - worst) < 1e-9,
               f"the worst member's: {rows['stress_ratio']} vs {worst}")
        try:
            d.call("add_requirement", name="x",
                   bound={"kind": "at_most", "value": 1.0},
                   measure={"kind": "study_result", "document": frame,
                            "study": st, "quantity": "member_stress_ratio"})
        except RuntimeError as e:
            expect("member" in str(e), f"a member quantity needs one: {e}")
        else:
            raise AssertionError("a member quantity with no member")

        # --- a Pipe sized by an expression -----------------------------------
        d.call("set_variable", name="brace_od", expression="16")
        tube(d, "Brace", base_l, (OUT, base_l[1], 0), od_expr="brace_od")
        refused(d, "takes its size from an expression", **ask)
        d.call("undo"), d.call("undo"), d.call("undo")

        # --- a Pipe and its mirrored copy: one size, each judged -------------
        d.call("new_project")
        d.call("rename_part", part=0, new_name="Pair")
        post = tube(d, "Post", (0, 100, 0), (0, 100, POST))
        d.call("add_feature", feature={
            "type": "Pattern", "name": "Other side", "kind": "mirror",
            "source_id": post, "base_plane": "xz", "count": 2})
        st = d.call("add_study", name="Down", model="beam")["id"]
        d.call("set_study", id=st, allowable_mpa=ALLOWABLE)
        for y, push in ((100, 10.0), (-100, 100.0)):
            d.call("add_load", study=st, type="fixed", point_mm=[0, y, 0])
            d.call("add_load", study=st, type="force", point_mm=[0, y, POST],
                   force_n=[push, 0, 0])
        bodies = [b["name"] for b in d.call("get_state")["bodies"]]
        expect(len(bodies) == 2, f"the post and its copy: {bodies}")

        def by_hand(size, push):
            return stress(size, 0, push * POST, 0, push) / ALLOWABLE

        # A cantilever each, ten times the push on the copy.
        solved = {m["name"]: m["stress_ratio"] for m in d.call(
            "run_study", id=st, recompute=True)["cases"][0]["members"]}
        for body, push in zip(bodies, (10.0, 100.0)):
            expect(abs(solved[body] / by_hand("16x1", push) - 1) < 0.02,
                   f"{body} bends under its own push: {solved}")
        a = d.call("size_members", studies=[st], apply=True,
                   ladders=[{"members": ["Post"], "sizes": LADDER}])
        expect(a["feasible"] and a["applied"], f"sized: {a['stopped_by']}")
        need = next(s for s in LADDER if by_hand(s, 100.0) <= 1.0)
        expect(by_hand("16x1", 10.0) < 1.0 and need != "16x1",
               "only the copy needs a larger tube")
        (post_size,) = pipes(d, ["Pair"]).values()
        expect(post_size == tuple(float(x) for x in need.split("x")),
               f"the copy's load sizes the Pipe: {post_size}, not {need}")
        group, = a["groups"]
        expect(set(group["members"]) == set(bodies) and
               group["set_by"]["because"]["member"] == bodies[1],
               f"one group, set by the copy: {group}")
        # Solved again on the rebuilt pair, each body holds.
        again = {n: r for (_, n), (r, _) in ratios(d.call(
            "run_study", id=st, recompute=True)).items()}
        for body, push in zip(bodies, (10.0, 100.0)):
            expect(again[body] <= 1.0 and
                   abs(again[body] / by_hand(need, push) - 1) < 0.02,
                   f"{body} on {need}: {again}")

        # A piece a Split cut off has no Pipe of its own to size or solve.
        d.call("undo")
        d.call("add_feature", feature={
            "type": "Split", "name": "Saw", "body_id": post,
            "base_plane": "xy", "offset": POST / 2})
        refused(d, "Split 'Saw'", studies=[st])
        try:
            d.call("run_study", id=st, recompute=True)
        except RuntimeError as e:
            expect("Split 'Saw'" in str(e), f"run_study names it: {e}")
        else:
            raise AssertionError("a split tube was solved")

    # A round held 300 ms, so a cancel lands while it runs.
    with launch(binary, env=dict(os.environ,
                                 LOBOLE_TEST_SIZING_MS="300")) as app:
        d = app.client
        d.call("new_project")
        d.call("rename_part", part=0, new_name="Frame")
        base, tip = crank(d, 1.0, "")
        st = d.call("add_study", name="Down", model="beam")["id"]
        d.call("add_load", study=st, type="fixed", point_mm=list(base))
        d.call("add_load", study=st, type="force", point_mm=list(tip),
               force_n=[0, 0, -LOAD])
        d.call("set_study", id=st, allowable_mpa=ALLOWABLE)
        sizes = pipes(d, ["Frame"])
        before = d.call("get_state")["revision"]
        job = d.call("size_members", studies=[st], apply=True,
                     **{"async": True})
        expect(job["started"] and job["job"], f"a job: {job}")
        deadline = time.time() + 30
        while True:
            s = d.call("size_members_result")
            if s.get("running") and s["fraction"] > 0:
                break
            expect(s.get("running") and time.time() < deadline,
                   f"the search is under way: {s}")
            time.sleep(0.02)
        refused(d, "is running", studies=[st])
        d.call("cancel_study", job=job["job"])
        while d.call("size_members_result", job=job["job"]).get("running"):
            expect(time.time() < deadline, "the cancelled search ends")
            time.sleep(0.02)
        c = d.call("size_members_result", job=job["job"])
        expect(c["cancelled"] and not c["feasible"] and
               c["applied"] is False and "cancelled" in c["not_applied"] and
               len(c["rounds"]) < 5, f"cancelled, not applied: {c}")
        expect(pipes(d, ["Frame"]) == sizes and
               d.call("get_state")["revision"] == before,
               "the cancelled search left the part as it was")
        # The synchronous call waits on the same job and answers it whole.
        w = d.call("size_members", studies=[st], apply=True)
        expect(w["feasible"] and w["applied"] and w["job"] > job["job"],
               f"the synchronous call: {w['stopped_by']}")
        try:
            d.call("size_members_result", job=987654)
        except RuntimeError as e:
            expect("987654" in str(e), str(e))
        else:
            raise AssertionError("an unknown job was answered")
    print("size_members_smoke: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
