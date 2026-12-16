#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: the FEM study CONTRACT, headless over JSON-RPC.

WHAT THIS DOES AND DOES NOT CHECK
---------------------------------
It checks the parts only a running server can show: the study CRUD RPCs,
that a solve returns the fields a caller reads, the staleness contract (an
edit invalidates results), and that an expression-driven load re-scales the
answer on re-run. That last one is the headless design loop in miniature —
set a variable, run, read stress, iterate.

It does NOT check the physics. `tests/test_fem.cpp` already does, against
analytic solutions and to tight tolerances: `Solver: uniaxial bar matches
sigma=F/A and u=FL/EA`, `cantilever tip deflection near Euler-Bernoulli`,
`Modal: cantilever first bending frequency`, `Solver: cantilever
self-weight tip deflection`. This file used to re-assert all four with
deliberately loose bounds ("generous headroom", "generous bound"), which is
duplication that costs four extra solves and catches nothing the unit tests
miss — a loose check next to an exact one only ever fires when the exact one
already has. What survives here is the RATIO, because scaling a variable and
getting twice the stress is about the RPC and the expression pass, not about
elasticity.

The async worker-thread path lives in `fem_async_smoke.py`: it is the slow
half, and keeping it separate means a failure there names itself instead of
taking this contract down with it.

Skips (exit 77) when the build has no Netgen — meshing is unavailable.

Usage: fem_smoke.py <path-to-designer-binary>
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402

import smoke_shapes as shapes  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.24, "dofs": 31000, "elements": 5500}

SKIP = 77  # ctest SKIP_RETURN_CODE: built without Netgen
PLANE_Z0 = {"origin": [0, 0, 0], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def build_bar(d):
    """A 100 x 10 x 10 mm steel bar, fixed at one end, pulled at the other.

    Returns (study_id, created_by, fixed_face, load_face)."""
    d.call("new_project")
    # Nothing analysed the part yet: no studies, in the shape the row says.
    expect(d.call("list_studies") == {"studies": []},
           "list_studies before any simulation")
    d.call("set_variable", name="load_n", expression="10000")
    fid = shapes.box(d, (0, 0, 0), (100, 10, 10), "Bar")["id"]
    d.call("set_material", feature_id=fid, material="steel")

    els = d.call("list_elements")["bodies"][0]
    created_by = els["created_by"]
    # The bar's two ends, x=0 and x=100, found by their normals. The physics
    # is test_fem.cpp's job; any opposite pair exercises the same RPCs.
    def end(sign):
        return [f["name"] for f in els["faces"]
                if abs(f["normal"][0] - sign) < 1e-6][0]
    fixed_face, load_face = end(-1.0), end(1.0)

    study = d.call("add_study", name="Pull")["id"]
    d.call("set_study", study=study, mesh_size=4.0)
    d.call("add_load", study=study, type="fixed",
           face={"feature_id": created_by, "element": fixed_face})
    d.call("add_load", study=study, type="force",
           face={"feature_id": created_by, "element": load_face},
           magnitude="load_n", direction=[1, 0, 0])
    return study, created_by, fixed_face, load_face


def assembly_study(d):
    """A study on an ASSEMBLY tab (docs/simulation/README.md#assembly-studies),
    over the same verbs. Two 100 x 100 x 16 steel blocks as parts, the
    upper placed on the lower; the upper meshed, the lower a rigid support
    clamped at their contact, a pressure on the upper's top."""
    d.call("new_project")
    parts = {}
    for name in ("Lower", "Upper"):
        slot = d.call("add_part", name=name)
        d.call("set_active_part", part=slot["id"])
        fid = shapes.box(d, (0, 0, 0), (100, 100, 16), name)["id"]
        d.call("set_material", feature_id=fid, material="steel")
        els = d.call("list_elements")["bodies"][0]
        top = [f["name"] for f in els["faces"]
               if abs(f["normal"][2] - 1.0) < 1e-6][0]
        bottom = [f["name"] for f in els["faces"]
                  if abs(f["normal"][2] + 1.0) < 1e-6][0]
        parts[name] = (slot["id"], top, bottom)
    asm = d.call("add_assembly", name="Stack")
    d.call("set_active_part", part=asm["id"])
    lower = d.call("add_occurrence", part=parts["Lower"][0], name="Lower",
                   fixed=True)["id"]
    upper = d.call("add_occurrence", part=parts["Upper"][0], name="Upper",
                   transform={"position": [0, 0, 16]})["id"]

    # A study verb on an assembly tab is NOT refused any more (the twenty
    # rows used to carry NeedsPart), and its participants are occurrences.
    study = d.call("add_study", name="Upper on lower")["id"]
    d.call("set_study", id=study, mesh_size=12.0,
           participants=[{"occurrence": "Upper", "role": "meshed"},
                         {"occurrence": lower, "role": "rigid"}])
    listed = d.call("list_studies")["studies"][0]
    roles = {p["name"]: p["role"] for p in listed["participants"]}
    expect(roles == {"Upper": "meshed", "Lower": "rigid"},
           f"participants by name with roles: {listed}")

    # A fixed support anchored on the CONTACT: no face to name.
    clamp = d.call("add_load", study=study, type="fixed", contact_with="Lower")
    expect("id" in clamp, "contact anchor accepted")
    # A pressure on a face, saying whose face.
    d.call("add_load", study=study, type="pressure", occurrence=upper,
           face=parts["Upper"][1], magnitude=0.5)
    loads = d.call("list_studies")["studies"][0]["loads"]
    expect(loads[0]["contact_with"] == lower
           and loads[0]["contact_with_name"] == "Lower", f"contact: {loads}")
    expect(loads[1]["occurrence_name"] == "Upper", f"whose face: {loads}")

    # Refusals name what they refuse.
    try:
        d.call("add_load", study=study, type="force", contact_with="Lower",
               magnitude=10)
        raise AssertionError("a force took a contact anchor")
    except RuntimeError as e:
        expect("fixed support" in str(e), f"names the rule: {e}")
    try:
        d.call("add_load", study=study, type="pressure",
               face=parts["Upper"][1], magnitude=0.5)
        raise AssertionError("an assembly load without an occurrence")
    except RuntimeError as e:
        expect("occurrence" in str(e), f"asks whose face: {e}")
    try:
        d.call("set_study", id=study, type="topology")
        raise AssertionError("topology on an assembly")
    except RuntimeError as e:
        expect("part study" in str(e), f"topology is a part study: {e}")

    mesh = d.call("mesh_study", study=study)
    expect(mesh["bodies"][0]["elements"] > 0
           and mesh["bodies"][0]["body"] == "Upper", f"meshed: {mesh}")
    res = d.call("run_study", study=study)
    expect(res["elements"] > 0 and res["max_displacement_mm"]["value"] > 0,
           f"solved: {res}")
    expect(res["stale"] is False, "fresh")
    got = {p["name"]: p["role"] for p in res["participants"]}
    expect(got == {"Upper": "meshed", "Lower": "rigid"},
           f"results carry the role table: {res['participants']}")
    expect("factor_of_safety" in res, "steel gives a FoS on the assembly too")
    # A static solve factors K directly; it used to be labelled CG-IC, the
    # topology solver's name (fem::CpuSolverName).
    solver = d.call("study_status", study=study).get("solver")
    expect(solver == "cpu (Eigen SimplicialLDLT)",
           f"the static solver is named for what ran ({solver})")

    # Stale against EVERY document the study read: the assembly (a moved
    # occurrence), and a part (regenerated behind the assembly).
    d.call("set_occurrence_transform", id=upper,
           transform={"position": [0, 0, 16.0]})
    expect(d.call("study_results", study=study)["stale"] is True,
           "an assembly edit staled the result")
    d.call("run_study", study=study)
    expect(d.call("study_results", study=study)["stale"] is False, "fresh")
    d.call("set_active_part", part=parts["Upper"][0])
    # The block's thickness is its Extrude's distance (16 -> 18).
    box = [f for f in d.call("get_state")["features"]
           if f["type"] == "Extrude"][0]
    spec = dict(box)
    spec["distance"] = 18
    d.call("modify_feature", feature_id=box["id"], feature=spec)
    d.call("set_active_part", part=asm["id"])
    expect(d.call("study_results", study=study)["stale"] is True,
           "a PART edit staled the assembly's result")

    # The pre-flight: lift the upper block clear, and the contact anchor
    # refuses by name instead of clamping nothing.
    d.call("set_occurrence_transform", id=upper,
           transform={"position": [0, 0, 40]})
    try:
        d.call("run_study", study=study)
        raise AssertionError("a support in mid-air clamped something")
    except RuntimeError as e:
        expect("does not touch" in str(e) and "Lower" in str(e),
               f"names the support: {e}")
    # And sink it into the part: interpenetration is refused, not fused.
    d.call("set_occurrence_transform", id=upper,
           transform={"position": [0, 0, 8]})
    try:
        d.call("run_study", study=study)
        raise AssertionError("an interpenetrating support was fused")
    except RuntimeError as e:
        expect("INTERPENETRATE" in str(e), f"names the overlap: {e}")

    # S2: the lower block BONDED instead of rigid — one mesh over both, the
    # lower's own bottom fixed, and a softer answer than the rigid support.
    # Every study of a simulation shares its role table, so a second table
    # is a second simulation of the same assembly (add_simulation), and the
    # rigid study keeps its own.
    d.call("set_occurrence_transform", id=upper,
           transform={"position": [0, 0, 16]})
    rigid_disp = d.call("run_study", study=study)["max_displacement_mm"]["value"]
    sims = d.call("list_simulations", subject=asm["id"])["simulations"]
    expect(len(sims) == 1 and sims[0]["subject"]["name"] == "Stack"
           and [s["id"] for s in sims[0]["studies"]] == [study]
           and sims[0]["stored"]["results"] == 1, f"one simulation: {sims}")
    rigid_sim = sims[0]["id"]
    tabs = len(d.call("list_parts")["parts"])
    made = d.call("add_simulation", subject="Stack", name="Bonded blocks",
                  mesh_size_mm=12.0,
                  participants=[{"occurrence": upper, "role": "meshed"},
                                {"occurrence": "Lower", "role": "bonded"}])
    expect(made["name"] == "Bonded blocks" and made["studies"] == []
           and made["mesh_size_mm"] == 12.0 and not made["active"]
           and {p["name"]: p["role"] for p in made["participants"]}
           == {"Upper": "meshed", "Lower": "bonded"}, f"made: {made}")
    expect(len(d.call("list_parts")["parts"]) == tabs + 1, "a tab of its own")
    # Two simulations of the tab in front: a study verb that names neither
    # is refused, naming both.
    try:
        d.call("list_studies")
        raise AssertionError("two simulations, and one was picked")
    except RuntimeError as e:
        expect("2 simulations" in str(e) and "Bonded blocks" in str(e)
               and sims[0]["name"] in str(e), f"names both: {e}")
    # A name another tab has, a configuration an assembly simulation cannot
    # take, an unknown role: refused, and no tab is made.
    for bad, words in (({"name": "Stack"}, "already exists"),
                       ({"configuration": "Long"}, "as it stands"),
                       ({"participants": [{"occurrence": upper,
                                           "role": "glued"}]}, "glued")):
        try:
            d.call("add_simulation", subject="Stack", **bad)
            raise AssertionError(f"add_simulation took {bad}")
        except RuntimeError as e:
            expect(words in str(e), f"names {words!r}: {e}")
    expect(len(d.call("list_parts")["parts"]) == tabs + 1,
           "a refused add_simulation made no tab")
    bonded = d.call("add_study", simulation="Bonded blocks",
                    name="Bonded")["id"]
    d.call("add_load", simulation="Bonded blocks", study=bonded, type="fixed",
           occurrence=lower, face=parts["Lower"][2])
    d.call("add_load", simulation="Bonded blocks", study=bonded,
           type="pressure", occurrence=upper, face=parts["Upper"][1],
           magnitude=0.5)
    res = d.call("run_study", simulation="Bonded blocks", study=bonded)
    expect(res["bodies"][0]["body"] == "Upper + Lower",
           f"one body for the group: {res['bodies']}")
    expect(res["max_displacement_mm"]["value"] > rigid_disp,
           f"bonded is softer than rigid: {res['max_displacement_mm']} vs "
           f"{rigid_disp}")
    roles = {p["name"]: p["role"] for p in res["participants"]}
    expect(roles == {"Upper": "meshed", "Lower": "bonded"}, f"roles: {roles}")
    # The rigid study kept its table and its result.
    kept = d.call("study_results", simulation=rigid_sim, study=study)
    expect(not kept["stale"] and {p["name"]: p["role"]
                                  for p in kept["participants"]}
           == {"Upper": "meshed", "Lower": "rigid"}, f"rigid kept: {kept}")

    # set_simulation: the shared mesh size is the simulation's, and the
    # result on it reads stale; one undo step on its tab.
    edited = d.call("set_simulation", simulation="Bonded blocks",
                    mesh_size_mm=10.0)
    expect(edited["mesh_size_mm"] == 10.0, f"set: {edited}")
    expect(d.call("study_results", simulation="Bonded blocks",
                  study=bonded)["stale"], "a new mesh size staled the result")
    try:
        d.call("set_simulation", simulation="Bonded blocks", mesh_size_mm=-1)
        raise AssertionError("a negative mesh size was taken")
    except RuntimeError as e:
        expect("millimetres" in str(e), f"names the unit: {e}")
    # clear_sim_storage drops what is stored, the studies stay.
    gone = d.call("clear_sim_storage", simulation="Bonded blocks")
    expect(gone["results"] == 1 and gone["meshes"] >= 1, f"cleared: {gone}")
    after = d.call("list_simulations", subject="Stack")["simulations"]
    held = {s["name"]: s for s in after}
    expect(held["Bonded blocks"]["stored"] == {"results": 0, "meshes": 0}
           and len(held["Bonded blocks"]["studies"]) == 1
           and held[sims[0]["name"]]["stored"]["results"] == 1,
           f"only that simulation's storage went: {after}")

    # The window: enter_simulation on the assembly tab opens its study
    # window rather than refusing.
    st = d.call("enter_simulation", simulation=rigid_sim, study=study)
    expect(st["active"] and st["study"] == study, f"entered: {st}")
    d.call("exit_simulation")
    print("fem_smoke: assembly study OK")


def torque_and_probe(d, study, created_by, fixed_face):
    """Torque and remote loads and a face's stress, over the RPCs
    (docs/simulation/README.md#torque-and-remote-loads, #probing-a-face).
    The physics is test_fem_loads.cpp's; this is the contract: refusals
    that change nothing, the keys each type takes, what list_studies and
    probe_study report, and a requirement on a face's stress."""
    els = d.call("list_elements")["bodies"][0]
    end = [f["name"] for f in els["faces"]
           if abs(f["normal"][0] - 1.0) < 1e-6][0]
    face = {"feature_id": created_by, "element": end}
    count = len(d.call("list_studies")["studies"][0]["loads"])

    def refused(params, words):
        try:
            d.call("add_load", study=study, face=face, **params)
        except RuntimeError as e:
            for w in words:
                expect(w in str(e), f"the refusal names {w!r}: {e}")
        else:
            raise AssertionError(f"accepted {params}")
        now = len(d.call("list_studies")["studies"][0]["loads"])
        expect(now == count, f"a refused add_load changed the study: {now}")

    # A flat end has no axis of its own; a remote load needs its point; a
    # torque's magnitude is not newtons, so `magnitude` is refused for it.
    refused({"type": "torque", "torque_nmm": 1000}, ["not cylindrical",
                                                     "axis_dir"])
    refused({"type": "remote", "force_n": 10}, ["point_mm"])
    refused({"type": "torque", "magnitude": 1000, "axis_dir": [1, 0, 0],
             "axis_origin_mm": [0, 5, 5]}, ["torque_nmm"])
    # A point is a remote load's, or a shell's force's
    # (docs/simulation/README.md#a-force-at-a-point): a pressure's is refused.
    refused({"type": "pressure", "magnitude": 1, "point_mm": [0, 0, 0]},
            ["point_mm"])
    refused({"type": "twist", "magnitude": 1}, ["torque", "remote"])

    twist = d.call("add_study", name="Twist")["id"]
    d.call("set_study", id=twist, mesh_size=4.0)
    d.call("add_load", study=twist, type="fixed",
           face={"feature_id": created_by, "element": fixed_face})
    d.call("add_load", study=twist, type="torque", face=face,
           torque_nmm=5000, axis_origin_mm=[100, 5, 5], axis_dir=[1, 0, 0])
    d.call("add_load", study=twist, type="remote", face=face, force_n=50,
           direction=[0, 0, -1], point_mm=[140, 5, 5])
    loads = [x for x in d.call("list_studies")["studies"]
             if x["id"] == twist][0]["loads"]
    expect(loads[1]["type"] == "torque" and loads[1]["torque_nmm"] == 5000
           and loads[1]["axis_dir"] == [1, 0, 0], f"the torque: {loads[1]}")
    expect(loads[2]["type"] == "remote" and loads[2]["force_n"] == 50
           and loads[2]["point_mm"] == [140, 5, 5], f"the remote: {loads[2]}")
    res = d.call("run_study", id=twist)
    peak = res["max_von_mises_mpa"]["value"]
    expect(peak > 0, f"solved: {res['max_von_mises_mpa']}")

    # The stress ON a face, beside its motion.
    probe = d.call("probe_study", id=twist,
                   face={"feature_id": created_by, "element": fixed_face})
    expect(0 < probe["von_mises_mean_mpa"] <= probe["von_mises_max_mpa"]
           <= peak + 1e-9, f"a face's stress under the peak: {probe}")
    expect(len(probe["von_mises_max_at_mm"]) == 3, "where its peak is")

    # ... held by a requirement on that face.
    doc = d.call("list_parts")["active_id"]
    req = d.call("add_requirement", name="root stress",
                 measure={"kind": "study_probe", "document": doc,
                          "study": twist,
                          "face": {"feature_id": created_by,
                                   "element": fixed_face},
                          "quantity": "von_mises_max"},
                 bound={"kind": "at_most", "value": 1e6})["id"]
    checked = d.call("check_requirements", ids=[req])
    row = [r for r in checked["requirements"] if r["id"] == req][0]
    expect(row["state"] == "pass"
           and abs(row["value"] - probe["von_mises_max_mpa"]) < 1e-9
           and row["unit"] == "MPa", f"the requirement reads the probe: {row}")
    d.call("remove_requirement", id=req)
    printed_layers(d, twist, created_by, fixed_face, res)
    d.call("remove_study", id=twist)


def pin_support(d):
    """A pin support over the RPCs (docs/simulation/README.md#pin-supports):
    a lever with two bores, a pin in each, pushed at its end. The physics is
    test_fem_pin.cpp's; this is the contract: refused on a flat face and
    with a key it does not take, changing nothing; a lever on one free pin
    refused as a mechanism; the reactions and fix_rotation as reported."""
    d.call("new_project")
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Outline", "plane": PLANE_Z0,
        "entities": [{"type": "rect", "c1": [0, 0], "c2": [60, 12]}]})
    lever = d.call("add_feature", feature={
        "type": "Extrude", "name": "Lever", "sketch_id": sk["id"],
        "distance": 6.0, "mode": "new_body"})["id"]
    d.call("set_material", feature_id=lever, material="pla")
    holes = d.call("add_feature", feature={
        "type": "Sketch", "name": "Bores", "plane": PLANE_Z0,
        "entities": [{"type": "circle", "center": [8, 6], "radius": 2.5},
                     {"type": "circle", "center": [30, 6], "radius": 2.5}]})
    d.call("add_feature", feature={
        "type": "Extrude", "name": "Bores", "sketch_id": holes["id"],
        "distance": 6.0, "mode": "cut"})
    els = d.call("list_elements")["bodies"][0]
    created_by = els["created_by"]
    bores = sorted((f for f in els["faces"] if f.get("kind") == "cylinder"),
                   key=lambda f: f["centroid"][0])
    expect(len(bores) == 2, f"two bores: {els['faces']}")
    bore = [{"feature_id": created_by, "element": f["name"]} for f in bores]
    end = [f["name"] for f in els["faces"]
           if abs(f["normal"][0] - 1.0) < 1e-6][0]
    study = d.call("add_study", name="Lever")["id"]
    # One solve, as test_fem_pin.cpp's: the reactions are the statics on any
    # mesh, and refining round the peak took a sanitized run past its timeout.
    d.call("set_study", id=study, mesh_size=2.0, converge="never")

    def loads():
        return [x for x in d.call("list_studies")["studies"]
                if x["id"] == study][0]["loads"]

    def refused(params, words):
        before = loads()
        try:
            d.call("add_load", study=study, **params)
        except RuntimeError as e:
            for w in words:
                expect(w in str(e), f"the refusal names {w!r}: {e}")
        else:
            raise AssertionError(f"accepted {params}")
        expect(loads() == before, "a refused add_load changed the study")

    refused({"type": "pin",
             "face": {"feature_id": created_by, "element": end}},
            ["not cylindrical", "bore"])
    refused({"type": "pin", "face": bore[0], "magnitude": 5}, ["magnitude"])
    refused({"type": "fixed", "face": bore[0], "fix_rotation": True},
            ["fix_rotation"])
    refused({"type": "pin", "face": bore[0], "fix_rotation": "yes"},
            ["true or false"])

    pin1 = d.call("add_load", study=study, type="pin", face=bore[0])["id"]
    d.call("add_load", study=study, type="force",
           face={"feature_id": created_by, "element": end},
           magnitude=20, direction=[0, -1, 0])
    try:
        d.call("run_study", id=study)
        raise AssertionError("a lever on one free pin solved")
    except RuntimeError as e:
        expect("free to turn" in str(e) and f"pin {pin1}" in str(e),
               f"names the mechanism and the pin: {e}")
    pin2 = d.call("add_load", study=study, type="pin", face=bore[1])["id"]
    listed = loads()
    expect(listed[0]["type"] == "pin" and listed[0]["fix_rotation"] is False
           and "magnitude" not in listed[0], f"the pin as listed: {listed}")
    # Past the client's 60 s once: this one solve is 39 s alone in the
    # sanitized (Debug) build and ran over in its loaded suite. A hang guard,
    # so room rather than a budget.
    res = d.request("run_study", {"id": study}, timeout=300)
    body = res["bodies"][0]
    by = {r["support"]: r for r in body["reactions"]}
    # Statics: about the first bore, R2 * 22 = 20 * 52.
    r2 = 20.0 * 52.0 / 22.0
    expect(abs(by[pin2]["force_n"][1] - r2) < 0.02 * r2
           and abs(by[pin1]["force_n"][1] + (r2 - 20.0)) < 0.02 * r2,
           f"the pins carry the lever's statics: {by}")
    expect(0 < by[pin1]["contact_area_mm2"] < by[pin1]["face_area_mm2"],
           f"a pin presses on part of its bore: {by[pin1]}")
    expect(by[pin1]["type"] == "pin", "the reaction names its support type")
    if "peak_at_support_edge" in res:
        flag = res["peak_at_support_edge"]
        expect(flag["max_von_mises_away_mpa"]
               <= res["max_von_mises_mpa"]["value"],
               f"the away value is under the peak: {flag}")
    print("fem_smoke: pin support OK")


def strain_on_a_face(d, study, face, res):
    """The strain a member meant to bend is judged on
    (docs/simulation/README.md#strain), over the RPCs: study_results,
    probe_study and a study_probe requirement held at its bound. `res` is the
    study's answer with a layer_normal; the physics is test_fem.cpp's."""
    top = res["max_principal_strain_pct"]
    expect(top["value"] > 0 and len(top["at"]) == 3 and top["body"],
           f"a static result's largest principal strain: {top}")
    # Never more than the largest stress over the modulus stretches a bar
    # with every other stress helping: (1 + nu) sigma_1 / E bounds it loosely.
    pla = d.call("describe", area="materials")["materials"]["pla"]
    bound = 100 * (1 + 2 * pla["poisson"]) * res["max_von_mises_mpa"]["value"] \
        * 3 / (pla["young_gpa"] * 1000)
    expect(top["value"] < bound, f"a strain of the stress's size: {top}")
    expect(res["max_across_layers_strain_pct"]["value"] <= top["value"] + 1e-9,
           f"a normal strain is under the principal one: {res}")
    probe = d.call("probe_study", id=study, face=face, layer_normal=[1, 0, 0])
    for k in ("principal_strain_max_pct", "principal_strain_mean_pct",
              "across_layers_strain_max_pct", "across_layers_strain_mean_pct"):
        expect(k in probe, f"probe_study reports {k}: {probe}")
    expect("strain_unavailable" not in probe, f"a linear result: {probe}")
    expect(len(probe["principal_strain_max_at_mm"]) == 3
           and probe["principal_strain_mean_pct"]
           <= probe["principal_strain_max_pct"] <= top["value"] + 1e-9,
           f"a face's strain under the peak: {probe}")

    doc = d.call("list_parts")["active_id"]

    def held(quantity, value, bound_at, unit, **more):
        req = d.call("add_requirement", name="flex",
                     measure={"kind": "study_probe", "document": doc,
                              "study": study, "face": face,
                              "quantity": quantity, **more},
                     bound={"kind": "at_most", "value": bound_at})["id"]
        row = [r for r in d.call("check_requirements", ids=[req])
               ["requirements"] if r["id"] == req][0]
        d.call("remove_requirement", id=req)
        expect(abs(row["value"] - value) < 1e-9 and row["unit"] == unit,
               f"{quantity} reads the probe: {row}")
        return row["state"]

    eps = probe["principal_strain_max_pct"]
    expect(held("principal_strain_max", eps, eps * 1.01, "%") == "pass"
           and held("principal_strain_max", eps, eps * 0.99, "%") == "fail",
           "a strain requirement passes and fails at its bound")
    expect(held("principal_max", probe["principal_max_mpa"], 1e6, "MPa")
           == "pass", "the principal stress on a face, as a requirement")
    al = probe["across_layers_max_mpa"]
    expect(held("across_layers_max", al, al * 0.99, "MPa",
                layer_normal=[1, 0, 0]) == "fail",
           "the stress across layers, as a requirement")
    for measure, words in (
            ({"quantity": "across_layers_max"}, ["layer_normal"]),
            ({"quantity": "principal_max", "layer_normal": [1, 0, 0]},
             ["layer_normal", "across_layers_max"]),
            ({"quantity": "strain"}, ["principal_strain_max"])):
        try:
            d.call("add_requirement", name="bad", bound={"kind": "pass"},
                   measure={"kind": "study_probe", "document": doc,
                            "study": study, "face": face, **measure})
        except RuntimeError as e:
            for w in words:
                expect(w in str(e), f"the refusal names {w!r}: {e}")
        else:
            raise AssertionError(f"add_requirement accepted {measure}")
    print("fem_smoke: strain on a face OK")


def printed_layers(d, study, created_by, fixed_face, res):
    """The largest principal stress and the stress across a printed part's
    layers (docs/simulation/README.md#printed-layers), over the RPCs: the
    fields, and the refusals. The physics is test_fem.cpp's."""
    face = {"feature_id": created_by, "element": fixed_face}
    expect(0 < res["max_principal_mpa"]["value"]
           and len(res["max_principal_mpa"]["at"]) == 3,
           f"a static result's largest principal stress: {res}")
    probe = d.call("probe_study", id=study, face=face, layer_normal=[2, 0, 0])
    expect(probe["layer_normal"] == [1.0, 0.0, 0.0], f"made unit: {probe}")
    for k in ("principal_max_mpa", "principal_mean_mpa",
              "across_layers_max_mpa", "across_layers_mean_mpa"):
        expect(k in probe, f"probe_study reports {k}: {probe}")
    expect(probe["principal_max_mpa"] <= res["max_principal_mpa"]["value"]
           + 1e-9, f"a face's principal stress under the peak: {probe}")

    def refused(method, params, words):
        try:
            d.call(method, id=study, **params)
        except RuntimeError as e:
            for w in words:
                expect(w in str(e), f"the refusal names {w!r}: {e}")
        else:
            raise AssertionError(f"{method} accepted {params}")

    refused("study_results", {"layer_normal": [0, 0, 0]}, ["build direction"])
    refused("probe_study", {"face": face, "layer_normal": "z"},
            ["'layer_normal' must be an array of 3"])
    # Steel has no layers: a question about them is refused, not answered
    # with a factor of safety against nothing.
    refused("study_results", {"layer_normal": [1, 0, 0]},
            ["interlayer", "pla"])
    d.call("set_material", feature_id=created_by, material="pla")
    d.call("run_study", id=study)
    r = d.call("study_results", id=study, layer_normal=[1, 0, 0])
    across = r["max_across_layers_mpa"]["value"]
    expect(r["layer_normal"] == [1.0, 0.0, 0.0] and across > 0,
           f"the stress across layers: {r}")
    expect(abs(r["interlayer_factor_of_safety"] - 17.0 / across) < 1e-6,
           f"against PLA's interlayer strength: {r}")
    strain_on_a_face(d, study, face, r)
    mats = d.call("describe", area="materials")["materials"]
    expect(mats["pla"]["yield_strain_pct"] == 2.9
           and "Prusament" in mats["pla"]["yield_strain_source"]
           and mats["petg"]["yield_strain_pct"] == 5.1
           and "yield_strain_pct" not in mats["tpu"]
           and "yield_strain_pct" not in mats["steel"]
           and "yield_strain_source" not in mats["steel"],
           f"a yield strain with its source, or neither: {mats['pla']}")
    expect(mats["pla"]["interlayer_mpa"] == 17.0
           and mats["pla"]["yield_mpa"] == 48.0
           and "interlayer_mpa" not in mats["steel"],
           f"describe's materials: {mats['pla']}, {mats['steel']}")
    d.call("set_material", feature_id=created_by, material="steel")
    print("fem_smoke: principal stress and printed layers OK")


def main():
    binary = sys.argv[1]
    try:
        with launch(binary, memory_ceiling=MEMORY_CEILING) as app:
            d = app.client
            expect(d.call("ping")["ok"], "ping")

            # The convergence check is test_fem_converge.cpp's: here every
            # static run stops it after the first solve (converge_auto_s 0;
            # this app's config is the smoke's own), which the first run
            # below says, and the surface is checked at one solve a run.
            d.call("set_settings", converge_auto_s=0.0)

            study, created_by, fixed_face, _ = build_bar(d)

            studies = d.call("list_studies")["studies"]
            expect(len(studies) == 1, f"one study: {studies}")

            # Meshing is its own RPC, and a no-Netgen build surfaces its error
            # here — which is what the skip below reads.
            mesh = d.call("mesh_study", study=study)
            expect(mesh["bodies"][0]["elements"] > 0, "meshed to elements")

            res = d.call("run_study", study=study)
            expect(res["elements"] > 0, "solved a mesh")
            expect(res["stale"] is False, "fresh results not stale")
            sigma = res["max_von_mises_mpa"]["value"]
            # A number came back and it is a stress, not a NaN or a zero. How
            # CLOSE it is to F/A is test_fem.cpp's assertion, not this one.
            expect(sigma > 0, f"a positive von Mises came back: {sigma}")
            expect("factor_of_safety" in res, "steel yield gives a FoS")
            at = res["factor_of_safety_at"]
            expect(at["at_mm"] == res["max_von_mises_mpa"]["at"] and
                   at["body"] == res["max_von_mises_mpa"]["body"] and
                   at["criterion"] == "von_mises",
                   f"the FoS is read where von Mises peaks: {at}")
            expect(res["bodies"][0]["factor_of_safety_at_mm"] == at["at_mm"],
                   f"and its body says so: {res['bodies'][0]}")
            conv = res["convergence"]
            expect(conv["status"] == "not converged"
                   and conv["stopped"] == "time"
                   and "converge_auto_s" in conv["reason"],
                   f"auto under a 0 s limit stops for time: {conv}")
            once = d.call("run_study", study=study, converge="never",
                          recompute=True)["convergence"]
            expect(once["status"] == "not checked", f"never: {once}")
            try:
                d.call("run_study", study=study, converge="sometimes")
                raise AssertionError("an unknown converge ran")
            except RuntimeError as e:
                expect("auto, always, never" in str(e),
                       f"refused naming the three: {e}")

            # study_results reads the cache without re-solving.
            again = d.call("study_results", study=study)
            expect(again["stale"] is False
                   and again["elements"] == res["elements"],
                   "study_results matches run_study")

            # The receipt (core/Receipt.h, peer-survey-plan W2). An FEM
            # factor of safety is a PREDICTION, and the number is quoted
            # downstream as though it were measured — so the basis travels
            # with it and a passing study can never roll up better than
            # provisional.
            rec = again["receipt"]
            expect(rec["standing"] == "provisional",
                   f"a solved study is provisional, not verified: {rec}")
            claim = rec["claims"][0]
            expect(claim["basis"] == "predicted",
                   f"FEM is a prediction: {claim}")
            expect(claim["verdict"] in ("pass", "fail"),
                   f"the solve ran, so it is not unverifiable: {claim}")
            expect(claim["oracle"]["id"] == "designer/fem-static",
                   f"the oracle names itself: {claim}")

            # The design loop: edit a driving variable, results go stale, and
            # re-running scales the answer with it. Doubling the load doubles
            # the stress in a linear static solve, so the RATIO is exact —
            # this is about the expression pass reaching the solver, which no
            # unit test covers.
            d.call("set_variable", name="load_n", expression="20000")
            stale = d.call("study_results", study=study)
            expect(stale["stale"] is True, "results stale after a variable edit")
            # And the receipt says so where a caller cannot miss it: numbers
            # about a part that no longer exists are UNVERIFIED, not a pass.
            expect(stale["receipt"]["standing"] == "unverified",
                   f"stale results are unverified: {stale['receipt']}")
            expect(stale["receipt"]["claims"][0]["verdict"] == "unverifiable",
                   "the claim itself, not just a flag beside it")
            res2 = d.call("run_study", study=study)
            ratio = res2["max_von_mises_mpa"]["value"] / sigma
            expect(abs(ratio - 2.0) < 0.05,
                   f"stress scales 2x with the load, got {ratio}")

            torque_and_probe(d, study, created_by, fixed_face)

            # --- one word per thing, and `id` means what it does elsewhere
            # This family used to ask for `kind` and report `type`, and name
            # its own subject `study` where a mate, a section, a relation, a
            # configuration and a CAM setup all answer to `id`.
            made = d.call("add_study", type="modal", name="Modes")
            expect(made["type"] == "modal",
                   f"add_study reports the word it was given: {made}")
            listed = [x for x in d.call("list_studies")["studies"]
                      if x["id"] == made["id"]][0]
            expect(listed["type"] == "modal",
                   f"list_studies says the same word: {listed}")
            expect(d.call("add_study", kind="modal", name="Legacy")["type"]
                   == "modal", "`kind` still works")

            # A verb that ACTS ON a study takes `id`...
            d.call("set_study", id=made["id"], num_modes=4)
            expect(d.call("study_status", id=made["id"]) is not None,
                   "study_status by id")
            # ...and `study` still means the same thing...
            d.call("set_study", study=made["id"], num_modes=4)
            # ...but two different studies in one call is a refusal, not a
            # silent pick.
            try:
                d.call("set_study", id=made["id"], study=study, num_modes=4)
                raise AssertionError("set_study took two different studies")
            except RuntimeError as e:
                expect("different studies" in str(e),
                       f"refusal names the problem: {e}")

            # A verb that only names a study for CONTEXT keeps `study`, and
            # its own `id` is the thing it acts on: the load.
            d.call("add_load", study=made["id"], type="fixed",
                   face={"feature_id": created_by, "element": fixed_face})
            loads = [x for x in d.call("list_studies")["studies"]
                     if x["id"] == made["id"]][0]["loads"]
            expect(len(loads) == 1, f"one load: {loads}")
            d.call("remove_load", study=made["id"], id=loads[0]["id"])
            loads = [x for x in d.call("list_studies")["studies"]
                     if x["id"] == made["id"]][0]["loads"]
            expect(not loads, f"remove_load by id took it away: {loads}")
            d.call("remove_study", id=made["id"])

            # num_modes is a modal study's: on a static one the save dropped
            # it (and the reader refuses it in a file), so the call refuses
            # it, naming the type that takes it -- and changes nothing. In
            # ONE call with type: modal it is accepted, type applied first.
            plain = d.call("add_study", type="static", name="Plain")["id"]

            def listed(sid):
                return [x for x in d.call("list_studies")["studies"]
                        if x["id"] == sid][0]
            was = listed(plain)
            try:
                d.call("set_study", id=plain, name="Renamed", num_modes=4)
                raise AssertionError("set_study took num_modes on a static "
                                     "study")
            except RuntimeError as e:
                expect("num_modes applies to a modal study" in str(e)
                       and "type: modal" in str(e),
                       f"the refusal names what makes it valid: {e}")
            expect(listed(plain) == was,
                   f"a refused set_study changed the study: {listed(plain)}")
            # The topology settings, the same way: a topology study's alone,
            # refused on another naming the type, and accepted in one call
            # that makes the study a topology one.
            was = listed(plain)
            for key, value in (("volume_fraction", 0.4),
                               ("filter_radius", 2.0),
                               ("max_iterations", 30)):
                try:
                    d.call("set_study", id=plain, name="Renamed",
                           **{key: value})
                    raise AssertionError(f"set_study took {key} on a static "
                                         "study")
                except RuntimeError as e:
                    expect(f"{key} applies to a topology study" in str(e)
                           and "type: topology" in str(e),
                           f"the refusal names what makes it valid: {e}")
                expect(listed(plain) == was,
                       f"a refused set_study changed the study: "
                       f"{listed(plain)}")
            d.call("set_study", id=plain, type="modal", num_modes=4)
            expect(listed(plain)["type"] == "modal",
                   f"type and num_modes in one call: {listed(plain)}")
            try:
                d.call("set_study", id=plain, volume_fraction=0.4)
                raise AssertionError("set_study took volume_fraction on a "
                                     "modal study")
            except RuntimeError as e:
                expect("is modal" in str(e), f"names the study's type: {e}")
            d.call("set_study", id=plain, type="topology",
                   volume_fraction=0.4, filter_radius=2.0, max_iterations=30)
            topo = listed(plain)
            expect(topo["type"] == "topology",
                   f"type and the topology settings in one call: {topo}")
            d.call("remove_study", id=plain)

            assembly_study(d)
            pin_support(d)

            print("fem_smoke: OK")
            return 0
    except Exception as e:
        if "FEM support" in str(e) or "Netgen" in str(e):
            print("fem_smoke: SKIP (built without Netgen)")
            return SKIP
        raise


if __name__ == "__main__":
    sys.exit(main())
