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

A slider-crank at speed (docs/assemblies/README.md#worst-cases): its rod's
worst cases from add_worst_reaction_cases load a study of the rod, whose
stress in the worst case is the one a remote load typed in with
mate_reactions' wrench at that sample gives. A faster crank makes it stale
and the rerun's stress grows by w^2; a longer crank moves the worst instant,
and a requirement on the rod's pin goes stale with it; a renamed mate does
not.

A frame under two axles (docs/assemblies/README.md#a-cases-configuration):
each axle an assembly whose arm is bolted to the frame's tube, the front
one also on a kinematic revolute to a fixed stand-in, which a configuration
takes out. Its case, solved under that configuration whichever is active,
puts the whole load on the bolt; the frame's beam study takes both axles'
cases into one load case (`join`), and its support carries the two loads
as a study loaded by hand with mate_reactions' wrenches does. Switching
the tab's configuration leaves the study current; a case following the
active configuration goes stale.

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
        d.call("new_project")
        crank(d)
        d.call("new_project")
        two_axles(d)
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


def zframe(d, name, origin, origin_expr=None):
    f = {"type": "Frame", "name": name, "kind": "explicit", "origin": origin,
         "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]}
    if origin_expr:
        f["origin_expr"] = origin_expr
    d.call("add_feature", feature=f)


def hole(d, x):
    """The rod's bore at x: its cylindrical face."""
    els = d.call("list_elements")["bodies"][0]
    name = [f["name"] for f in els["faces"]
            if f.get("kind") == "cylinder"
            and abs(f["centroid"][0] - x) < 1e-6][0]
    return {"feature_id": els["created_by"], "element": name}


def worst_stress(res, names):
    rows = {c["name"]: c["max_von_mises_mpa"]["value"] for c in res["cases"]}
    return max((rows[n], n) for n in names)


def crank(d):
    R, L, G = 40.0, 160.0, 800.0
    d.call("add_part", name="bed")
    zframe(d, "O", [0, 0, 0])
    frame(d, "rail", [R + L, 0, 0])
    d.call("add_part", name="crank")
    d.call("set_variable", name="crank_r", expression=str(R))
    zframe(d, "O", [0, 0, 0])
    zframe(d, "A", [R, 0, 0], ["crank_r", "0", "0"])
    d.call("add_part", name="rod")
    shapes.box(d, (-10, -8, 0), (L + 20, 16, 8), "Rod", material="steel")
    shapes.cylinder(d, (0, 0, 0), "z", 4, 8, "Big bore", mode="cut")
    shapes.cylinder(d, (L, 0, 0), "z", 4, 8, "Small bore", mode="cut")
    big, small = hole(d, 0.0), hole(d, L)
    end = face(d, 0, -10.0)
    d.call("add_part", name="piston")
    shapes.box(d, (R + L - 15, -15, -15), (30, 30, 30), "Piston",
               material="steel")
    zframe(d, "P", [R + L, 0, 0])
    frame(d, "rail", [R + L, 0, 0])
    d.call("add_assembly", name="crank rig")
    bed = d.call("add_occurrence", part="bed", fixed=True)["id"]
    cr = d.call("add_occurrence", part="crank")["id"]
    rod = d.call("add_occurrence", part="rod")["id"]
    pis = d.call("add_occurrence", part="piston")["id"]

    def mate(name, kind, a, b):
        return d.call("add_mate", type=kind, name=name, a=a, b=b,
                      flipped=False)["id"]
    pivot = mate("pivot", "revolute", {"occurrence": bed, "frame": "O"},
                 {"occurrence": cr, "frame": "O"})
    big_end = mate("big end", "revolute", {"occurrence": cr, "frame": "A"},
                   {"occurrence": rod, "face": big})
    small_end = mate("small end", "revolute",
                     {"occurrence": rod, "face": small},
                     {"occurrence": pis, "frame": "P"})
    mate("rail", "slider", {"occurrence": bed, "frame": "rail"},
         {"occurrence": pis, "frame": "rail"})
    study = d.call("add_motion_study", driver=pivot, **{"from": 0, "to": 360},
                   samples=73, check_clash=False)["id"]
    d.call("run_motion_study", study=study)

    # The gas pushing the piston back, and the parts' inertia at speed.
    gas = [{"occurrence": pis, "point_mm": [R + L, 0, 0],
            "force_n": [-G, 0, 0], "name": "gas"}]
    request = {"loads": gas, "hold": [{"mate": pivot}], "speed_rpm": 3000.0}
    count = len(d.call("list_reaction_cases")["cases"])
    refused(d, "add_worst_reaction_cases", "unknown quantity 'push'",
            motion_study=study, occurrence="rod", quantities=["push"],
            **request)
    refused(d, "add_worst_reaction_cases", "speed_rpm, not speed_mm_s",
            motion_study=study, occurrence="rod", loads=gas,
            hold=[{"mate": pivot}], speed_mm_s=10.0)
    refused(d, "add_worst_reaction_cases", "mate 'pivot'",
            motion_study=study, occurrence="rod", loads=gas,
            speed_rpm=3000.0)
    out = d.call("add_worst_reaction_cases", motion_study=study,
                 occurrence="rod", quantities=["force", "shear"], **request)
    names = [c["name"] for c in out["cases"]]
    expect(names == ["rod: force at big end", "rod: shear at big end",
                     "rod: force at small end", "rod: shear at small end"],
           f"a case per mate and quantity: {names}")
    # A pin's force and its shear are one push: one instant each pin.
    expect(len(out["shared_instants"]) >= 2, f"shared: {out}")
    refused(d, "add_worst_reaction_cases", "already",
            motion_study=study, occurrence="rod", quantities=["force"],
            **request)
    expect(len(d.call("list_reaction_cases")["cases"]) == count + 4,
           "a refused call adds none")
    force = {c["mate"]: c for c in out["cases"] if c["quantity"] == "force"}
    over = d.call("mate_reactions", study=study, **request)
    for w in over["worst"]:
        if w["mate"] in force:
            expect(w["sample"] == force[w["mate"]]["sample"] and
                   abs(w["value"] - force[w["mate"]]["value"]) <=
                   1e-9 * w["value"],
                   f"the case stands where mate_reactions' worst is: {w} "
                   f"{force[w['mate']]}")
    listed = {c["case"]["name"]: c for c in
              d.call("list_reaction_cases")["cases"]}
    first = listed["rod: force at big end"]
    expect(first["case"]["worst"] == {"mate": big_end, "quantity": "force"}
           and first["sample"] == force[big_end]["sample"]
           and "driver_deg" in first and first["case"]["speed_rpm"] == 3000,
           f"listed with the instant it chose: {first}")
    # The rod's pin bound by a requirement on the worst case.
    rig = [p for p in d.call("list_parts")["parts"]
           if p["name"] == "crank rig"][0]
    rid = d.call("add_requirement", name="small end", measure={
        "kind": "mate_reaction", "document": rig["id"],
        "case": force[small_end]["id"], "mate": small_end,
        "quantity": "force"}, bound={"kind": "at_most", "value": 1e6})["id"]
    req = d.call("check_requirements", ids=[rid])["requirements"][0]
    expect(req["state"] == "pass" and
           abs(req["value"] - force[small_end]["value"]) <=
           1e-9 * req["value"], f"the requirement reads the case: {req}")

    # ---- the rod's study from its worst cases ----------------------------
    worst = ["rod: force at big end", "rod: force at small end"]
    d.call("set_active_part", part="rod")
    # One mesh for both studies, not refined round each one's own peaks:
    # the comparison is of loads.
    sid = d.call("add_study", name="Worst")["id"]
    d.call("set_study", id=sid, mesh_size=4.0, converge="never")
    d.call("add_load", study=sid, type="fixed", face=end)
    made = d.call("load_cases_from_reactions", study=sid,
                  assembly="crank rig", cases=worst)
    expect(made["cases"] == worst and len(made["loads"]) == 4,
           f"two load cases, both pins in each: {made}")
    res = d.call("run_study", id=sid)
    vm, at = worst_stress(res, worst)
    # By hand: the wrench at that case's sample, typed in as remote loads.
    pick = [c for c in out["cases"] if c["name"] == at][0]["sample"]
    d.call("set_active_part", part="crank rig")
    pose = d.call("mate_reactions", study=study, sample=pick,
                  **request)["poses"][0]
    d.call("set_active_part", part="rod")
    rows = {m["mate"]: m for m in pose["mates"]}
    hid = d.call("add_study", name="By hand")["id"]
    d.call("set_study", id=hid, mesh_size=4.0, converge="never")
    d.call("add_load", study=hid, type="fixed", face=end)
    for mid, side, f in [(big_end, "on_b", big), (small_end, "on_a", small)]:
        w = rows[mid][side]
        fn = math.sqrt(sum(x * x for x in w["force_n"]))
        d.call("add_load", study=hid, type="remote", face=f, force_n=fn,
               direction=[x / fn for x in w["force_n"]],
               point_mm=w["point_mm"], moment_n_mm=w["moment_n_mm"])
    hand = d.call("run_study", id=hid)["max_von_mises_mpa"]["value"]
    expect(vm > 0 and abs(vm - hand) <= 1e-6 * hand,
           f"the worst case's stress is the one by hand: {vm} vs {hand}")

    # A renamed mate moves nothing the rod carries. (The motion run keys on
    # the mates as written, names too, so it is run again first.)
    d.call("set_active_part", part="crank rig")
    d.call("set_mate", id=big_end, name="crank pin")
    d.call("run_motion_study", study=study)
    d.call("set_active_part", part="rod")
    expect(not study_row(d, sid)["stale"], "a name is not a load")

    # Twice the speed: stale, and four times the inertia. The gas stays,
    # so the stress grows by less than w^2 and more than w.
    d.call("set_active_part", part="crank rig")
    for c in out["cases"]:
        d.call("set_reaction_case", id=c["id"], speed_rpm=6000.0)
    d.call("set_active_part", part="rod")
    expect(study_row(d, sid)["stale"], "a faster crank: stale")
    vm2, _ = worst_stress(d.call("run_study", id=sid), worst)
    expect(2.0 * vm < vm2 < 4.0 * vm, f"faster: {vm} -> {vm2}")
    # With the gas gone, all of it is inertia: exactly w^2.
    d.call("set_active_part", part="crank rig")
    for c in out["cases"]:
        d.call("set_reaction_case", id=c["id"], loads=[], speed_rpm=3000.0)
    d.call("set_active_part", part="rod")
    slow, _ = worst_stress(d.call("run_study", id=sid), worst)
    d.call("set_active_part", part="crank rig")
    for c in out["cases"]:
        d.call("set_reaction_case", id=c["id"], speed_rpm=6000.0)
    d.call("set_active_part", part="rod")
    fast, _ = worst_stress(d.call("run_study", id=sid), worst)
    expect(abs(fast / slow - 4.0) < 1e-6, f"w^2: {slow} -> {fast}")
    d.call("set_active_part", part="crank rig")
    for c in out["cases"]:
        d.call("set_reaction_case", id=c["id"], loads=gas, speed_rpm=3000.0)

    # A longer crank moves the worst instant: the gas against the inertia,
    # which grows with the crank.
    before = d.call("mate_reactions", case=force[small_end]["id"])
    d.call("set_active_part", part="crank")
    d.call("set_variable", name="crank_r", expression="60")
    d.call("set_active_part", part="crank rig")
    req = d.call("list_requirements")["requirements"]
    expect([r for r in req if r["id"] == rid][0]["state"] in
           ("stale", "unresolved"), f"the requirement moved: {req}")
    d.call("run_motion_study", study=study)
    after = d.call("mate_reactions", case=force[small_end]["id"])
    expect(after["poses"][0]["sample"] != before["poses"][0]["sample"],
           f"another instant: {before['poses'][0]['sample']} -> "
           f"{after['poses'][0]['sample']}")
    req = d.call("check_requirements", ids=[rid])["requirements"][0]
    rows = {m["mate"]: m for m in after["poses"][0]["mates"]}
    expect(abs(req["value"] - rows[small_end]["force_magnitude_n"]) <=
           1e-9 * req["value"], f"the requirement at the new instant: {req}")
    d.call("set_active_part", part="rod")
    expect(study_row(d, sid)["stale"], "a longer crank: stale")
    vm3, _ = worst_stress(d.call("run_study", id=sid), worst)
    expect(abs(vm3 - vm) > 1e-3 * vm, f"rerun at the new instant: {vm3}")


def two_axles(d):
    # The frame: a tube along X; the stand-in a kinematic model keeps
    # beside it; each axle's arm, hanging below its pickup.
    d.call("add_part", name="frame")
    path = d.call("add_feature", feature={
        "type": "Curve3D", "name": "CL", "kind": "bent_path", "radius": 50,
        "points": [[0, 0, 0], [500, 0, 0]]})["id"]
    pipe = d.call("add_feature", feature={
        "type": "Pipe", "name": "Tube", "path_id": path,
        "outer_diameter": 25.4, "wall_thickness": 1.65})["id"]
    d.call("set_material", feature_id=pipe, material="steel_4130_normalized")
    frame(d, "front pickup", [100, 0, 0])
    frame(d, "rear pickup", [400, 0, 0])
    d.call("add_part", name="chassis")
    frame(d, "pivot", [100, 0, 0])
    for name, x in (("front arm", 100), ("rear arm", 400)):
        d.call("add_part", name=name)
        frame(d, "pickup", [x, 0, 0])
    tyre = {"front arm": ([100, 0, -150], [200, 0, 300]),
            "rear arm": ([400, 0, -150], [-50, 0, 450])}
    rows = {}
    for axle, arm in (("front axle", "front arm"), ("rear axle", "rear arm")):
        d.call("add_assembly", name=axle)
        f = d.call("add_occurrence", part="frame", fixed=True)["id"]
        a = d.call("add_occurrence", part=arm)["id"]
        pickup = "front pickup" if arm == "front arm" else "rear pickup"
        bolt = d.call("add_mate", type="fastened", name="bolt",
                      a={"occurrence": f, "frame": pickup},
                      b={"occurrence": a, "frame": "pickup"},
                      flipped=False)["id"]
        req = {"loads": [{"occurrence": a, "point_mm": tyre[arm][0],
                          "force_n": tyre[arm][1]}]}
        if arm == "front arm":
            c = d.call("add_occurrence", part="chassis", fixed=True)["id"]
            kin = d.call("add_mate", type="revolute", name="kinematic",
                         a={"occurrence": c, "frame": "pivot"},
                         b={"occurrence": a, "frame": "pickup"},
                         flipped=False)["id"]
            path_cfg = d.call("add_configuration", name="load path")["id"]
            d.call("set_configuration", id=path_cfg, suppressed_mates=[kin])
            other = d.call("add_configuration", name="kinematic")["id"]
            # The base shares the load with the stand-in, by least norm.
            shared = d.call("mate_reactions", **req)["poses"][0]
            expect(not shared["determinate"],
                   f"braced twice, the statics share: {shared}")
            refused(d, "add_reaction_case", "0 = the base", name="x",
                    configuration=999, **req)
            case = d.call("add_reaction_case", name="brake",
                          configuration=path_cfg, **req)
            expect(case["case"]["configuration"] == path_cfg,
                   f"the case names its configuration: {case['case']}")
            # One that follows the active configuration, for the contrast.
            d.call("add_reaction_case", name="brake (active)", **req)
            pose = d.call("mate_reactions", case=case["case"]["id"])
            pose = pose["poses"][0]
            expect(pose["determinate"], f"the load path decides: {pose}")
            direct = d.call("mate_reactions", configuration=path_cfg, **req)
            expect(direct["poses"][0]["determinate"],
                   "mate_reactions takes the configuration too")
        else:
            pose = d.call("add_reaction_case", name="brake", **req)["pose"]
        row = [m for m in pose["mates"] if m["mate"] == bolt][0]
        # The bolt carries the whole tyre force onto the frame.
        expect(near(row["on_a"]["force_n"], tyre[arm][1], 1e-6),
               f"{axle}: the bolt carries it all: {row}")
        rows[axle] = row["on_a"]

    d.call("set_active_part", part="frame")
    sid = d.call("add_study", name="Both axles", model="beam")["id"]
    d.call("add_load", study=sid, type="fixed", point_mm=[0, 0, 0])
    made = d.call("load_cases_from_reactions", study=sid,
                  assembly="front axle", cases=["brake"])
    expect(made["cases"] == ["brake"] and made["joined"] == [],
           f"front: {made}")
    refused(d, "load_cases_from_reactions", "join: true", study=sid,
            assembly="rear axle")
    made = d.call("load_cases_from_reactions", study=sid,
                  assembly="rear axle", join=True)
    expect(made["joined"] == ["brake"], f"rear joins the case: {made}")
    refused(d, "load_cases_from_reactions", "already", study=sid,
            assembly="rear axle", join=True)
    hid = d.call("add_study", name="Both by hand", model="beam")["id"]
    d.call("add_load", study=hid, type="fixed", point_mm=[0, 0, 0])
    for r in rows.values():
        d.call("add_load", study=hid, type="force", point_mm=r["point_mm"],
               force_n=r["force_n"], link=True)
        d.call("add_load", study=hid, type="moment", point_mm=r["point_mm"],
               moment_nmm=r["moment_n_mm"], link=True)
    d.call("run_study", id=sid, recompute=True)
    d.call("run_study", id=hid, recompute=True)
    got = d.call("study_results", id=sid)["cases"][0]["reactions"][0]
    want = d.call("study_results", id=hid)["cases"][0]["reactions"][0]
    total = [-(a + b) for a, b in zip(tyre["front arm"][1],
                                      tyre["rear arm"][1])]
    expect(near(got["force_n"], total, 1e-6),
           f"the support carries both axles: {got} vs {total}")
    expect(near(got["force_n"], want["force_n"], 1e-9) and
           near(got["moment_nmm"], want["moment_nmm"], 1e-6),
           f"as by hand: {got} vs {want}")

    # The tab's configuration moves nothing the case reads: still current.
    d.call("set_active_part", part="front axle")
    d.call("set_active_configuration", id=other)
    d.call("set_active_part", part="frame")
    expect(not study_row(d, sid).get("stale"),
           f"another active configuration leaves it current: "
           f"{study_row(d, sid)}")
    # A case following the active configuration reads it, and goes stale.
    d.call("set_active_part", part="front axle")
    d.call("set_active_configuration", id=0)
    d.call("set_active_part", part="frame")
    fid = d.call("add_study", name="Follows the tab", model="beam")["id"]
    d.call("add_load", study=fid, type="fixed", point_mm=[0, 0, 0])
    d.call("load_cases_from_reactions", study=fid, assembly="front axle",
           cases=["brake (active)"])
    d.call("run_study", id=fid, recompute=True)
    d.call("set_active_part", part="front axle")
    d.call("set_active_configuration", id=path_cfg)
    d.call("set_active_part", part="frame")
    expect(study_row(d, fid).get("stale"),
           f"the active configuration moved what it reads: "
           f"{study_row(d, fid)}")


if __name__ == "__main__":
    sys.exit(main())
