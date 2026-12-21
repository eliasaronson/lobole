#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: `input_hashes` (docs/scripting/rpc.md#input-hashes).

The hashes a stage runner keys its results on must read the MODEL, never the
session: a project saved and reopened answers every one of them unchanged,
where validation_revision (instance pointers, version counters) does not.
And they must move with what they hash, and only with it: a dimension edit
moves that part's hash and `project`, not an unrelated part's; a load added
to a study moves the study's. A study's hash is the one a run stores, so
`study_status` after a run reports the same. A name that resolves to nothing
is refused naming what exists, and the refusal changes nothing.

Usage: input_hashes_smoke.py <path-to-designer-binary>
"""
import os
import shutil
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402

from smoke_shapes import box  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.25, "dofs": 33000, "elements": 5900}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, needle, **params):
    try:
        r = d.call("input_hashes", **params)
    except Refused as e:
        expect(needle in str(e), f"refusal names {needle!r}: {e}")
        return str(e)
    raise AssertionError(f"input_hashes {params} answered {r}")


def everything(d, fem, motion):
    """Every hash the project has, as one comparable dict."""
    r = d.call("input_hashes", studies=fem, motion_studies=motion,
               variables=["load_n", "width"],
               documents=[p["id"] for p in d.call("list_parts")["parts"]])
    out = {"project": r["project"]}
    for row in r["documents"]:
        out[("doc", row["id"])] = row["input_hash"]
    for row in r["studies"]:
        out[("study", row["study"])] = row["input_hash"]
    for row in r["motion_studies"]:
        out[("motion", row["study"])] = row["input_hash"]
    for row in r["variables"]:
        out[("var", row["name"])] = row["input_hash"]
    return out


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_input_hashes_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env, memory_ceiling=MEMORY_CEILING)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("set_variable", name="load_n", expression="1000")
        d.call("set_variable", name="width", expression="10")

        # Part "Bar": a steel bar with a static study, fixed at one end and
        # pulled at the other.
        bar_id = d.call("list_parts")["parts"][0]["id"]
        d.call("rename_part", part=bar_id, new_name="Bar")
        bar_feature = box(d, (0, 0, 0), (100, 10, 10), "Bar")["id"]
        d.call("set_material", feature_id=bar_feature, material="steel")
        els = d.call("list_elements")["bodies"][0]
        made_by = els["created_by"]

        def end(sign):
            return [f["name"] for f in els["faces"]
                    if abs(f["normal"][0] - sign) < 1e-6][0]
        study = d.call("add_study", name="Pull")["id"]
        d.call("set_study", study=study, mesh_size=4.0)
        d.call("add_load", study=study, type="fixed",
               face={"feature_id": made_by, "element": end(-1.0)})
        d.call("add_load", study=study, type="force",
               face={"feature_id": made_by, "element": end(1.0)},
               magnitude="load_n", direction=[1, 0, 0])

        # Part "Block", unrelated to the bar, placed twice in an assembly
        # with a hinge and a motion study over it; a drawing of the bar.
        block_id = d.call("add_part", name="Block")["id"]
        d.call("set_active_part", part=block_id)
        box(d, (0, 0, 0), (20, 20, 20), "Blk")
        asm_id = d.call("add_assembly", name="Pair")["id"]
        d.call("set_active_part", part=asm_id)
        base = d.call("add_occurrence", part="Block", fixed=True)["id"]
        lid = d.call("add_occurrence", part="Block")["id"]
        hinge = d.call("add_mate", type="revolute", name="hinge",
                       a={"occurrence": base, "origin": True},
                       b={"occurrence": lid, "origin": True}, flipped=False,
                       offset=25.0)["id"]
        motion = d.call("add_motion_study", name="Swing", driver=hinge,
                        **{"from": 0.0}, to=90.0)["id"]
        drawing = d.call("create_drawing", name="Sheet")["id"]
        d.call("add_drawing_view", source="Bar", orientation="front",
               position=[100.0, 100.0])

        fem = [{"document": bar_id, "study": study}]
        motions = [{"document": asm_id, "study": motion}]

        # --- No argument: every document, and the project ---------------
        bare = d.call("input_hashes")
        listed = sorted(p["id"] for p in d.call("list_parts")["parts"])
        expect(sorted(r["id"] for r in bare["documents"]) == listed,
               f"every document answered: {bare}")
        types = {r["id"]: r["type"] for r in bare["documents"]}
        expect(types[bar_id] == "part" and types[asm_id] == "assembly" and
               types[drawing] == "drawing",
               f"each with its type: {types}")
        expect(bare["project"].startswith("0x") and bare["studies"] == [] and
               bare["motion_studies"] == [] and bare["variables"] == [],
               f"and nothing else: {bare}")
        # Asked twice, unchanged: a read is a read.
        expect(d.call("input_hashes") == bare, "answers again the same")

        # A study can be named by its name and by its part or simulation.
        by_name = d.call("input_hashes",
                         studies=[{"document": bar_id, "study": "Pull"}])
        sim_id = by_name["studies"][0]["simulation"]
        by_sim = d.call("input_hashes",
                        studies=[{"document": sim_id, "study": study}])
        expect(by_name["studies"][0]["input_hash"] ==
               by_sim["studies"][0]["input_hash"] is not None,
               f"one study however it is named: {by_name} {by_sim}")

        # --- Stable across save and reopen ------------------------------
        before = everything(d, fem, motions)
        path = os.path.join(tmp, "hashes.lob")
        d.call("save_project", path=path)
        expect(everything(d, fem, motions) == before, "a save moves nothing")
        d.call("new_project")
        d.call("open_project", path=path)
        after = everything(d, fem, motions)
        moved = {k: (before[k], after.get(k)) for k in before
                 if after.get(k) != before[k]}
        expect(not moved, f"reopened, every hash as it was: {moved}")

        # --- A dimension edit moves its part and the project, only ------
        d.call("set_active_part", part=bar_id)
        spec = next(f for f in d.call("get_state")["features"]
                    if f["id"] == bar_feature)
        spec["distance"] = 12.0  # the bar's height, 10 -> 12
        d.call("modify_feature", feature_id=bar_feature, feature=spec)
        edited = everything(d, fem, motions)
        expect(edited[("doc", bar_id)] != before[("doc", bar_id)],
               "the bar's hash moved with its dimension")
        expect(edited["project"] != before["project"], "and the project's")
        expect(edited[("doc", block_id)] == before[("doc", block_id)],
               "the unrelated block's did not")
        expect(edited[("doc", asm_id)] == before[("doc", asm_id)],
               "nor the assembly that places only the block")
        expect(edited[("motion", motion)] == before[("motion", motion)],
               "nor its motion study")
        expect(edited[("doc", drawing)] != before[("doc", drawing)],
               "the drawing of the bar moved with it")
        expect(edited[("study", study)] != before[("study", study)],
               "and the bar's study")
        d.call("undo")
        expect(everything(d, fem, motions) == before,
               "undone, every hash is back")

        # --- A study's hash moves with its load, and is the run's -------
        d.call("add_load", study=study, type="force",
               face={"feature_id": made_by, "element": end(1.0)},
               magnitude=50.0, direction=[0, 1, 0])
        loaded = everything(d, fem, motions)
        expect(loaded[("study", study)] != before[("study", study)],
               "a load added moved the study's hash")
        expect(loaded[("doc", bar_id)] == before[("doc", bar_id)],
               "and not the part's: the part did not change")
        expect(loaded[("doc", sim_id)] != before[("doc", sim_id)],
               "its simulation's did")
        feats = d.call("ping").get("features", {})
        if feats.get("fem") and feats.get("mesher"):
            d.call("run_study", study=study)
            status = d.call("study_status", study=study)
            expect(status.get("input_hash") == loaded[("study", study)],
                   f"the hash a run stores is the one answered: {status} vs "
                   f"{loaded[('study', study)]}")
        # A variable the load reads moves the study, the variable and the
        # project.
        d.call("set_variable", name="load_n", expression="2000")
        pulled = everything(d, fem, motions)
        for key in [("study", study), ("var", "load_n"), "project"]:
            expect(pulled[key] != loaded[key], f"{key} moved with load_n")
        expect(pulled[("var", "width")] == loaded[("var", "width")],
               "another variable did not")

        # --- Refusals name what exists and change nothing ---------------
        d.call("set_active_part", part=asm_id)
        state = d.call("validation_revision")
        hashes = everything(d, fem, motions)
        dirty = d.call("ping").get("dirty")
        msg = refused(d, "names no document", documents=[987654])
        expect("'Bar'" in msg and "'Block'" in msg,
               f"the refusal lists the documents: {msg}")
        msg = refused(d, "no study", studies=[{"document": bar_id,
                                               "study": 4242}])
        expect("'Pull'" in msg, f"the refusal names the studies: {msg}")
        refused(d, "no study", studies=[{"document": bar_id,
                                         "study": "Push"}])
        refused(d, "names no document",
                studies=[{"document": 987654, "study": study}])
        refused(d, "is a drawing",
                studies=[{"document": drawing, "study": study}])
        msg = refused(d, "no motion study",
                      motion_studies=[{"document": asm_id, "study": 4242}])
        expect("'Swing'" in msg, f"the refusal names the motion studies: {msg}")
        refused(d, "live on assemblies",
                motion_studies=[{"document": bar_id, "study": motion}])
        msg = refused(d, "no project variable", variables=["nope"])
        expect("load_n" in msg and "width" in msg,
               f"the refusal lists the variables: {msg}")
        refused(d, "unknown key", studies=[{"document": bar_id,
                                            "study": study, "x": 1}])
        refused(d, "study", studies=[{"document": bar_id}])
        # One bad name among good ones refuses the whole call.
        refused(d, "no project variable", variables=["load_n", "nope"],
                documents=[bar_id])
        expect(d.call("validation_revision") == state,
               "the refusals changed no document")
        expect(everything(d, fem, motions) == hashes,
               "nor any hash")
        expect(d.call("ping").get("dirty") == dirty, "nor the dirty flag")
        print("input_hashes_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()
            app.wait()
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
