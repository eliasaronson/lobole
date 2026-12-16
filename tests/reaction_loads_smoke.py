#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Loads read from an assembly's reaction cases, over the RPC, headless
(docs/simulation/README.md#a-load-from-a-reaction-case,
docs/requirements/README.md#mate-reactions,
docs/simulation/README.md#a-spread-load).

A bar fastened by its root face to a fixed block and pressed near its tip:
a solid study of the bar held at its tip and loaded by the root mate's
reaction answers the same stress as one loaded by hand with that wrench,
and its support carries the press. The result goes stale when the case
moves what the mate carries, and only then; the rerun balances again.
`load_cases_from_reactions` makes a load case per reaction case. The same
through a tube on a beam study, and a spread load whose supports carry its
force. A mate_reaction requirement reads the worst of two cases and goes
stale when a case moves. Refused calls name what is accepted.

Skips (exit 77) on a build without Netgen.

Usage: reaction_loads_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402

import smoke_shapes as shapes  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.18, "dofs": 14000, "elements": 20300}

SKIP = 77


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def near(a, b, tol):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused without '{needle}': {e}")
        return
    raise AssertionError(f"{method} {params} was accepted")


def face(d, axis, at):
    els = d.call("list_elements")["bodies"][0]
    name = [f["name"] for f in els["faces"]
            if abs(abs(f["normal"][axis]) - 1) < 1e-9
            and abs(f["centroid"][axis] - at) < 1e-6][0]
    return {"feature_id": els["created_by"], "element": name}


def study_row(d, sid):
    return [s for s in d.call("list_studies")["studies"] if s["id"] == sid][0]


def frame(d, name, origin):
    d.call("add_feature", feature={
        "type": "Frame", "name": name, "kind": "explicit", "origin": origin,
        "z_axis": [1, 0, 0], "x_axis": [0, 1, 0]})


def main():
    binary = os.path.abspath(sys.argv[1])
    with launch(binary, memory_ceiling=MEMORY_CEILING) as app:
        d = app.client
        if not d.call("ping").get("features", {}).get("mesher"):
            print("reaction_loads_smoke: SKIP (built without Netgen)")
            return SKIP
        d.call("new_project")
        solid(d)
        beam(d)
    print("reaction_loads_smoke: ok")
    return 0


def solid(d):
    d.call("add_part", name="block")
    shapes.box(d, (-20, 0, 0), (20, 20, 10), "Block", material="steel")
    seat = face(d, 0, 0.0)
    d.call("add_part", name="bar")
    shapes.box(d, (0, 0, 0), (100, 20, 10), "Bar", material="steel")
    root, tip = face(d, 0, 0.0), face(d, 0, 100.0)
    d.call("add_assembly", name="rig")
    g = d.call("add_occurrence", part="block", fixed=True)["id"]
    b = d.call("add_occurrence", part="bar")["id"]
    mate = d.call("add_mate", type="fastened", name="root",
                  a={"occurrence": g, "face": seat},
                  b={"occurrence": b, "face": root})["id"]
    press = d.call("add_reaction_case", name="press", loads=[
        {"occurrence": b, "point_mm": [80, 10, 5],
         "force_n": [0, 0, -100]}])["case"]["id"]
    heavy = d.call("add_reaction_case", name="heavy", loads=[
        {"occurrence": b, "point_mm": [50, 10, 5],
         "force_n": [0, 0, -150]}])["case"]["id"]
    pose = d.call("mate_reactions", case=press)["poses"][0]
    row = [m for m in pose["mates"] if m["mate"] == mate][0]
    on_bar = row["on_b"]
    expect(on_bar["occurrence"] == b and
           near(on_bar["force_n"], [0, 0, 100], 1e-9),
           f"the root holds the bar up: {on_bar}")

    # ---- the requirement: the worst of two cases -------------------------
    rig = [p for p in d.call("list_parts")["parts"] if p["name"] == "rig"][0]
    refused(d, "add_requirement", "exactly one of the two", name="x",
            measure={"kind": "mate_reaction", "document": rig["id"],
                     "mate": mate, "quantity": "force"},
            bound={"kind": "at_most", "value": 200.0})
    refused(d, "add_requirement", "unknown quantity 'pull'", name="x",
            measure={"kind": "mate_reaction", "document": rig["id"],
                     "cases": [press], "mate": mate, "quantity": "pull"},
            bound={"kind": "at_most", "value": 200.0})
    rid = d.call("add_requirement", name="root carries", measure={
        "kind": "mate_reaction", "document": rig["id"],
        "cases": [press, heavy], "mate": mate, "quantity": "force"},
        bound={"kind": "at_most", "value": 200.0})["id"]
    req = d.call("check_requirements", ids=[rid])["requirements"][0]
    expect(req["state"] == "pass" and abs(req["value"] - 150.0) < 1e-9 and
           req["unit"] == "N" and req["detail"]["worst_case"] == heavy,
           f"the worst of the two: {req}")
    moment = d.call("add_requirement", name="root bends", measure={
        "kind": "mate_reaction", "document": rig["id"], "case": press,
        "mate": mate, "quantity": "moment"},
        bound={"kind": "at_most", "value": 1e5})["id"]
    req = d.call("check_requirements", ids=[moment])["requirements"][0]
    expect(req["unit"] == "N*mm" and abs(req["value"] - 8000.0) < 1e-6,
           f"100 N at 80 mm from the root: {req}")
    # Renaming the mate moves nothing it carries: still current.
    d.call("set_mate", id=mate, name="root joint")
    req = [r for r in d.call("list_requirements")["requirements"]
           if r["id"] == rid][0]
    expect(req["state"] == "pass", f"a name is not a load: {req}")

    # ---- a solid study of the bar, loaded by the root's reaction ---------
    d.call("set_active_part", part="bar")
    sid = d.call("add_study", name="From the rig")["id"]
    d.call("set_simulation", mesh_size_mm=4.0)
    d.call("add_load", study=sid, type="fixed", face=tip)
    before = d.call("list_studies")
    for needle, params in [
            ("does not take `force_n`",
             {"assembly": "rig", "reaction_case": "press", "mate": mate,
              "force_n": 10.0}),
            ("no reaction case \"nope\"",
             {"assembly": "rig", "reaction_case": "nope", "mate": mate}),
            ("no mate 999", {"assembly": "rig", "reaction_case": "press",
                             "mate": 999}),
            ("not an assembly", {"assembly": "bar", "reaction_case": "press",
                                 "mate": mate}),
            ("'side' must be one of: a, b",
             {"assembly": "rig", "reaction_case": "press", "mate": mate,
              "side": "c"}),
            ("does not place the study's part",
             {"assembly": "rig", "reaction_case": "press", "mate": mate,
              "side": "a"})]:
        refused(d, "add_load", needle, study=sid, type="mate_reaction",
                **params)
    expect(d.call("list_studies") == before,
           "the refused loads changed nothing")
    lid = d.call("add_load", study=sid, type="mate_reaction", assembly="rig",
                 reaction_case="press", mate="root joint")["id"]
    listed = [x for x in study_row(d, sid)["loads"] if x["id"] == lid][0]
    expect(listed["type"] == "mate_reaction" and listed["mate"] == mate and
           listed["reaction_case"] == press, f"listed: {listed}")
    hid = d.call("add_study", name="By hand")["id"]
    d.call("add_load", study=hid, type="fixed", face=tip)
    f = on_bar["force_n"]
    fn = math.sqrt(sum(x * x for x in f))
    d.call("add_load", study=hid, type="remote", face=root, force_n=fn,
           direction=[x / fn for x in f], point_mm=on_bar["point_mm"],
           moment_n_mm=on_bar["moment_n_mm"])
    r = d.call("run_study", id=sid)
    h = d.call("run_study", id=hid)
    expect(near(r["reaction_total"]["force_n"], [0, 0, -100], 0.1),
           f"the tip's support carries the press: {r['reaction_total']}")
    # The same loads up to the last bits of the wrench's arithmetic.
    vm, vh = r["max_von_mises_mpa"]["value"], h["max_von_mises_mpa"]["value"]
    expect(abs(vm - vh) <= 1e-9 * vh and vm > 0,
           f"the same stress as by hand: {r['max_von_mises_mpa']} vs "
           f"{h['max_von_mises_mpa']}")
    expect(not study_row(d, sid)["stale"], "current after its run")

    # Only what the mate carries makes it stale.
    d.call("set_active_part", part="rig")
    d.call("set_mate", id=mate, name="root")
    d.call("set_active_part", part="bar")
    expect(not study_row(d, sid)["stale"], "a name is not a load")
    d.call("set_active_part", part="rig")
    refused(d, "remove_reaction_case", "From the rig", id=press)
    d.call("set_reaction_case", id=press, loads=[
        {"occurrence": b, "point_mm": [60, 10, 5], "force_n": [0, 0, -100]}])
    req = [x for x in d.call("list_requirements")["requirements"]
           if x["id"] == moment][0]
    expect(req["state"] == "stale", f"the press moved: {req}")
    d.call("set_active_part", part="bar")
    expect(study_row(d, sid)["stale"], "the press moved: stale")
    r2 = d.call("run_study", id=sid)
    expect(near(r2["reaction_total"]["force_n"], [0, 0, -100], 0.1) and
           r2["max_von_mises_mpa"]["value"] < vm,
           f"rerun, it balances again: {r2['reaction_total']}")

    # ---- a load case per reaction case -----------------------------------
    cid = d.call("add_study", name="Cases")["id"]
    d.call("add_load", study=cid, type="fixed", face=tip)
    out = d.call("load_cases_from_reactions", study=cid, assembly="rig")
    expect(out["cases"] == ["press", "heavy"] and len(out["loads"]) == 2 and
           out["skipped"] == [], f"one case each: {out}")
    refused(d, "load_cases_from_reactions", "has a load case 'press'",
            study=cid, assembly="rig", cases=["press"])
    res = d.call("run_study", id=cid)
    expect(len(res["cases"]) == 2, f"two cases solved: {list(res)}")


def beam(d):
    d.call("add_part", name="post")
    frame(d, "seat", [0, 0, 0])
    d.call("add_part", name="tube")
    path = d.call("add_feature", feature={
        "type": "Curve3D", "name": "CL", "kind": "bent_path", "radius": 50,
        "points": [[0, 0, 0], [500, 0, 0]]})["id"]
    pipe = d.call("add_feature", feature={
        "type": "Pipe", "name": "Tube", "path_id": path,
        "outer_diameter": 25.4, "wall_thickness": 1.65})["id"]
    d.call("set_material", feature_id=pipe, material="steel_4130_normalized")
    frame(d, "root", [0, 0, 0])
    d.call("add_assembly", name="beam rig")
    g = d.call("add_occurrence", part="post", fixed=True)["id"]
    t = d.call("add_occurrence", part="tube")["id"]
    mate = d.call("add_mate", type="fastened", name="weld",
                  a={"occurrence": g, "frame": "seat"},
                  b={"occurrence": t, "frame": "root"}, flipped=False)["id"]
    hang = d.call("add_reaction_case", name="hang", loads=[
        {"occurrence": t, "point_mm": [400, 0, 0],
         "force_n": [0, 0, -100]}])["case"]["id"]
    pose = d.call("mate_reactions", case=hang)["poses"][0]
    row = [m for m in pose["mates"] if m["mate"] == mate][0]["on_b"]

    d.call("set_active_part", part="tube")
    sid = d.call("add_study", name="Hung", model="beam")["id"]
    d.call("add_load", study=sid, type="fixed", point_mm=[500, 0, 0])
    refused(d, "add_load", "takes no face", study=sid, type="mate_reaction",
            assembly="beam rig", reaction_case="hang", mate=mate,
            face={"feature_id": pipe, "element": "x"})
    d.call("add_load", study=sid, type="mate_reaction", assembly="beam rig",
           reaction_case="hang", mate="weld")
    hid = d.call("add_study", name="Hung by hand", model="beam")["id"]
    d.call("add_load", study=hid, type="fixed", point_mm=[500, 0, 0])
    d.call("add_load", study=hid, type="force", point_mm=row["point_mm"],
           force_n=row["force_n"], link=True)
    d.call("add_load", study=hid, type="moment", point_mm=row["point_mm"],
           moment_nmm=row["moment_n_mm"], link=True)
    d.call("run_study", id=sid, recompute=True)
    d.call("run_study", id=hid, recompute=True)
    got = d.call("study_results", id=sid)["cases"][0]["reactions"]
    want = d.call("study_results", id=hid)["cases"][0]["reactions"]
    expect(near(got[0]["force_n"], [0, 0, -100], 1e-6),
           f"the far end carries the hang: {got}")
    expect(near(got[0]["force_n"], want[0]["force_n"], 1e-9) and
           near(got[0]["moment_nmm"], want[0]["moment_nmm"], 1e-6),
           f"the same as by hand: {got} vs {want}")

    # A spread load: three points carry a force off the tube's axis.
    spr = d.call("add_study", name="Spread", model="beam")["id"]
    d.call("add_load", study=spr, type="fixed", point_mm=[0, 0, 0])
    refused(d, "add_load", "all of point_mm, force_n and points_mm",
            study=spr, type="spread", point_mm=[250, 0, 0],
            force_n=[0, 0, -90])
    refused(d, "add_load", "on a line", study=spr, type="spread",
            point_mm=[250, 0, 0], force_n=[0, 0, 0],
            moment_nmm=[1000, 0, 0],
            points_mm=[[100, 0, 0], [200, 0, 0], [300, 0, 0]])
    d.call("add_load", study=spr, type="spread", point_mm=[250, 0, 0],
           force_n=[0, 0, -90], moment_nmm=[0, 900, 0],
           points_mm=[[100, 0, 0], [200, 0, 0], [300, 0, 0]])
    listed = study_row(d, spr)["loads"][1]
    expect(listed["type"] == "spread" and
           listed["force_xyz_n"] == [0, 0, -90], f"listed: {listed}")
    d.call("run_study", id=spr, recompute=True)
    held = d.call("study_results", id=spr)["cases"][0]["reactions"][0]
    expect(near(held["force_n"], [0, 0, 90], 1e-6),
           f"the support carries the spread force: {held}")
    # About the support: 90 N down at x = 250 and the 900 N*mm.
    expect(abs(held["moment_nmm"][1] - (-(250 * 90) - 900)) < 1e-6 * 250 * 90,
           f"and its moment: {held}")


if __name__ == "__main__":
    sys.exit(main())
