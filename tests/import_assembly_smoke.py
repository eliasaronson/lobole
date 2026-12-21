#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: `import_assembly`
(docs/assemblies/README.md#importing-an-assembly).

A crank on a revolute, saved in a project of its own whose variable sizes it,
is imported twice into another: the second copy's names and variables get a
number, neither shares anything with the other, and a display pose turns each
by itself. The read runs off the frame, a cancel of it changes nothing, undo
is one step -- refused while a copy is placed -- and the project saved
afterwards opens without building a part.

Usage: import_assembly_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile
import threading
import time

import lobole.sdk as sdk  # noqa: E402
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(needle, fn):
    try:
        got = fn()
    except Exception as e:  # noqa: BLE001 - the refusal text is the test
        expect(needle in str(e), f"refused naming {needle!r}: {e}")
        return
    raise AssertionError(f"accepted: {got}")


def tabs(d):
    return {r["name"]: r["id"] for r in d.call("list_parts")["parts"]}


def save_source(app, path):
    """The crank unit; its spare part and unread variable stay behind."""
    app.new()
    app.call("set_variable", name="reach", expression="28")
    app.call("set_variable", name="unread", expression="1")
    housing = app.part("housing")
    housing.box(housing.datum_plane("xy", -5), width=8, depth=10, height=10,
                at=(-40, -5), centered=False)
    crank = app.part("crank")
    crank.box(crank.datum_plane("xy", -2), width="reach", depth=4, height=4,
              at=(2, -2), centered=False)
    spare = app.part("spare")
    spare.box(spare.datum_plane("xy", 0), width=1, depth=1, height=1)
    unit = app.assembly("crank unit")
    ho = unit.place(housing, fixed=True, name="housing")
    co = unit.place(crank, name="crank")
    mate = unit.revolute(ho, co, name="turn")
    app.call("save_project", path=path)
    return mate["id"], co.id


def cancel_import(d, port, src):
    """A cancel from another connection answers the waiting call, and nothing
    has changed; the instance answers meanwhile."""
    before = tabs(d)
    said = []

    def call():
        try:
            said.append(d.call("import_assembly", path=src,
                               assembly="crank unit"))
        except Exception as e:  # noqa: BLE001
            said.append(str(e))

    other = Client.wait_for(port)
    t = threading.Thread(target=call)
    t.start()
    deadline = time.time() + 60
    while time.time() < deadline:
        jobs = [j for j in other.call("background_jobs")["jobs"]
                if j["kind"] == "import_project"]
        if jobs:
            break
        time.sleep(0.01)
    expect(jobs and jobs[0]["cancellable"], f"the held read is a job: {jobs}")
    other.call("cancel_background_job", kind="import_project")
    t.join()
    other.close()
    expect(isinstance(said[0], str) and "cancelled" in said[0],
           f"the cancelled call says so: {said}")
    expect(tabs(d) == before, "a cancelled import changed nothing")


def launch(binary, tmp, **extra):
    env = dict(os.environ, **extra)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    env["LOBOLE_RENDERER"] = "none"
    return launch_app(binary, env=env)


def main():
    binary = sys.argv[1]
    tmp = tempfile.mkdtemp(prefix="lobole_import_assembly_")
    src = os.path.join(tmp, "crank.lob")
    scene_path = os.path.join(tmp, "scene.lob")
    proc = launch(binary, tmp)
    try:
        app = sdk.App(Client.wait_for(proc.port))
        d = app.client
        mate, crank = save_source(app, src)

        app.new()
        refused("its assemblies are 'crank unit'",
                lambda: d.call("import_assembly", path=src, assembly="nope"))
        first = d.call("import_assembly", path=src, assembly="crank unit")
        expect(first["assembly"]["name"] == "crank unit" and
               first["parts"] == 2 and first["assemblies"] == 1 and
               first["rebuilt"] == 0 and first["suffix"] == "",
               f"the unit and its two parts, read: {first}")
        expect(first["variables"] == ["reach"],
               f"the variable it reads came: {first['variables']}")
        left = {r["kind"]: r["names"] for r in first["left_behind"]}
        expect(left.get("variable") == ["unread"] and
               "spare" in left.get("part", []),
               f"what stayed is named: {left}")
        second = d.call("import_assembly", path=src, assembly="crank unit",
                        rows=True)
        expect(second["assembly"]["name"] == "crank unit 2" and
               second["variables"] == ["reach_2"],
               f"the second is another: {second}")
        rows = {r["from_name"]: r for r in second["documents"]}
        expect(rows["crank"]["name"] == "crank 2" and
               not rows["crank"]["rebuilt"], f"its rows: {rows}")
        ids = tabs(d)
        expect(len(set(ids.values())) == len(ids) == 7, f"the tabs: {ids}")

        # One copy's variable is that copy's.
        def reach(part):
            d.call("set_active_part", part=part)
            box = d.call("get_state")["bodies"][0]["bbox"]
            return box["max"][0] - box["min"][0]
        d.call("set_variable", name="reach_2", expression="40")
        expect(math.isclose(reach("crank"), 28, abs_tol=1e-6) and
               math.isclose(reach("crank 2"), 40, abs_tol=1e-6),
               "set_variable on the second leaves the first")

        # Placed side by side and posed apart.
        scene = app.assembly("scene")
        placed = [d.call("add_occurrence", part=a["assembly"]["id"],
                         name=f"unit {k}", fixed=True,
                         transform={"position": [0, 100.0 * k, 0]})["id"]
                  for k, a in enumerate((first, second))]
        shown = d.call("set_display_pose", mates=[
            {"path": [o], "mate": mate, "rotation_deg": 30.0 * (k + 1)}
            for k, o in enumerate(placed)])
        expect(shown["shown"] and all(
            r["errored_mates"] == 0 for r in shown["solved"]),
            f"both are posed: {shown}")
        d.call("set_display_pose", clear=True)
        del scene, crank

        # Undo from another tab: refused while the scene places it.
        d.call("set_variable", name="reach_2", expression="28")
        d.call("undo")  # the set
        d.call("undo")  # the one before it
        d.call("set_active_part", part="housing")
        refused("occurrence 'unit 1' in 'scene'", lambda: d.call("undo"))
        d.call("set_active_part", part="scene")
        d.call("remove_occurrence", id=placed[1])
        d.call("set_active_part", part="housing")
        d.call("undo")
        expect("crank unit 2" not in tabs(d) and "crank unit" in tabs(d) and
               [v["name"] for v in d.call("list_variables")["variables"]
                if v["name"].startswith("reach")] == ["reach"],
               "undo takes the second away whole")
        d.call("redo")
        expect(tabs(d) == dict(ids, scene=tabs(d)["scene"]),
               "redo brings it back under its ids")

        d.call("save_project", path=scene_path)
        opened = d.call("open_project", path=scene_path)
        expect(opened["rebuilt_parts"] == 0, "the reopen builds nothing")
    finally:
        proc.terminate()

    proc = launch(binary, tmp, LOBOLE_TEST_IMPORT_PROJECT_MS="400")
    try:
        cancel_import(Client.wait_for(proc.port), proc.port, src)
    finally:
        proc.terminate()
    print("import_assembly_smoke: ok")


if __name__ == "__main__":
    main()
