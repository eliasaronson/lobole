#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Display poses over RPC (docs/assemblies/README.md#display-poses).

A crank on a revolute inside its own assembly, placed FLEXIBLE in a
`machine`, which a `scene` places rigid beside a free block. A display pose
of the crank draws exactly what posing the document with set_mate draws,
quick still for quick still, from the machine's tab and from the scene's
(through the rigid machine into the flexible unit), and leaves the document
alone: placements, mate values, dirty flag and undo. An edit drops it; a
spin turns a part about its own axis, and what rides on it with it; the
refusals change nothing.

Usage: display_pose_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

import lobole.sdk as sdk  # noqa: E402
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(fn, needle, what):
    try:
        fn()
    except Exception as e:  # noqa: BLE001 - the refusal text is the test
        expect(needle in str(e), f"{what} refused naming '{needle}': {e}")
        return
    raise AssertionError(f"{what} was accepted")


def pixels(path):
    with open(path, "rb") as f:
        return f.read()


def main():
    binary = sys.argv[1]
    tmp = tempfile.mkdtemp(prefix="designer_display_pose_")
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    proc = launch_app(binary, env=env, renders=True)
    try:
        app = sdk.App(Client.wait_for(proc.port))
        app.new()
        housing = app.part("housing")
        housing.box(housing.datum_plane("xy", -5), width=8, depth=10,
                    height=10, at=(-40, -5), centered=False)
        crank = app.part("crank")
        crank.box(crank.datum_plane("xy", -2), width=28, depth=4, height=4,
                  at=(2, -2), centered=False)
        block = app.part("block")
        block.box(block.datum_plane("xy", 0), width=10, depth=10, height=10,
                  at=(-5, -5), centered=False)

        sub = app.assembly("crank unit")
        ho = sub.place(housing, fixed=True, name="housing")
        co = sub.place(crank, name="crank")
        crank_mate = sub.revolute(ho, co, name="crank")
        pin = sub.place(block, at=(25, 0, 2), name="pin")
        app.call("attach_occurrence", occurrence=pin.id, to=co.id)
        app.call("set_mate", id=crank_mate["id"],
                 rotation_range_deg=[-120.0, 120.0])

        machine = app.assembly("machine")
        unit = machine.place(sub, fixed=True, flexible=True, name="unit")

        scene = app.assembly("scene")
        mo = scene.place(machine, fixed=True, name="machine")
        bo = scene.place(block, at=(0, 60, 0), name="block")

        def still(name):
            path = os.path.join(tmp, name)
            r = app.call("render_still", mode="quick", width=160, height=120,
                         supersample=1, path=path)
            expect(r.get("ok"), f"{name} rendered")
            return pixels(path)

        def setup_camera():
            app.call("set_camera", eye=[60, -140, 90], target=[0, 10, 0],
                     up=[0, 0, 1])

        # ---- On the machine's tab: the crank by its placement's path -----
        machine.activate()
        setup_camera()
        plain = still("machine-plain.png")
        before = app.list_occurrences()["occurrences"]
        dirty = app.call("ping").get("dirty")
        shown = app.call("set_display_pose", mates=[
            {"path": [unit.id], "mate": crank_mate["id"],
             "rotation_deg": 60.0}])
        expect(shown["shown"] and shown["leaves"] == 3 and
               shown["solved"] and shown["solved"][0]["errored_mates"] == 0,
               f"the pose is solved and shown: {shown}")
        posed = still("machine-posed.png")
        expect(posed != plain, "the still shows the posed crank")
        expect(app.list_occurrences()["occurrences"] == before,
               "the document's placements and inner poses are untouched")
        expect(app.call("ping").get("dirty") == dirty,
               "the display pose does not dirty the document")
        app.call("set_display_pose", clear=True)
        expect(still("machine-cleared.png") == plain,
               "clear draws the document again")
        app.call("set_mate", id=crank_mate["id"], path=[unit.id],
                 rotation_deg=60.0)
        expect(still("machine-setmate.png") == posed,
               "the display pose draws what set_mate's pose draws, "
               "pixel for pixel")
        app.call("undo")
        expect(still("machine-undone.png") == plain,
               "the undo takes back the set_mate alone: the display pose "
               "left no step")

        # ---- From the scene: through the rigid machine into the unit -----
        scene.activate()
        setup_camera()
        scene_plain = still("scene-plain.png")
        shown = app.call("set_display_pose", mates=[
            {"path": [mo.id, unit.id], "mate": crank_mate["id"],
             "rotation_deg": 60.0}], occurrences=[
            {"path": [bo.id], "transform": {"position": [30, 60, 0]}}])
        expect([s["path"] for s in shown["solved"]] == [[mo.id]],
               "a value inside the rigid machine is solved in the machine")
        scene_posed = still("scene-posed.png")
        expect(scene_posed != scene_plain, "the scene shows the pose")
        # ...and `frame {displayed}` says where it is drawn, a part inside the
        # machine too, while `frame` alone answers the document's placement.
        crank_path = f"{mo.id}/{unit.id}/{co.id}"
        block = app.call("frame", occurrence=bo.id, displayed=True)
        expect(block["origin"] == [30, 60, 0] and block["displayed"],
               f"the block where the pose draws it: {block}")
        expect(app.call("frame", occurrence=bo.id)["origin"] != [30, 60, 0],
               "the document has the block where it was")
        still_x = app.call("frame", occurrence=crank_path)["x"]
        drawn_x = app.call("frame", occurrence=crank_path,
                           displayed=True)["x"]
        turn = sum(p * q for p, q in zip(still_x, drawn_x))
        expect(abs(turn - 0.5) < 1e-6, f"the crank drawn turned 60: {turn}")
        # An edit drops it: the document is drawn again.
        app.call("rename_occurrence", id=bo.id, name="block!")
        expect(still("scene-edited.png") == scene_plain,
               "an edit drops the display pose")

        refused(lambda: app.call("frame", occurrence=bo.id, displayed=True),
                "no display pose is shown", "where a pose that ended drew")

        # ---- A spin turns a part about its own axis ----------------------
        app.call("set_display_pose", spins=[
            {"path": [mo.id, unit.id, co.id], "angle_deg": 90.0,
             "axis": "z"}])
        expect(still("scene-spun.png") != scene_plain,
               "a spin turns the crank where it is drawn")
        refused(lambda: app.call("set_display_pose", spins=[
            {"path": [mo.id, unit.id, co.id], "angle_deg": 90.0,
             "axis": "z"},
            {"path": [mo.id, unit.id, pin.id], "angle_deg": 10.0,
             "axis": "z"}]), "rides on a spun part",
            "a spin of a part riding a spun part (it turns with it)")
        app.call("set_display_pose", clear=True)

        # ---- Routes: drawn at the pose, never written ---------------------
        # A hose from a fixed port to one on a part nothing mates, which a
        # pose places elsewhere (docs/assemblies/README.md
        # #routes-at-a-display-pose).
        for name, z in (("port a", [1, 0, 0]), ("port b", [-1, 0, 0])):
            app.call("add_part", name=name)
            app.call("set_active_part", name=name)
            app.call("add_feature", feature={
                "type": "Frame", "name": "p", "kind": "explicit",
                "origin": [0, 0, 0], "z_axis": z, "x_axis": [0, 0, 1],
                "route": {"bore_mm": 12.0}})
        app.call("add_assembly", name="hosed")
        app.call("set_active_part", name="hosed")
        pa = app.call("add_occurrence", part="port a", fixed=True)["id"]
        pb = app.call("add_occurrence", part="port b", transform={
            "position": [160, 40, 0]})["id"]
        app.call("add_route", kind="hose", name="Hose", od_mm=6.0,
                 wall_mm=1.0, min_bend_radius_mm=20.0,
                 nodes=[{"stop": {"occurrence": pa, "frame": "p"}},
                        {"stop": {"occurrence": pb, "frame": "p"}}])
        app.call("set_camera", eye=[60, -200, 120], target=[60, 20, 10],
                 up=[0, 0, 1])
        hose_before = app.call("list_routes")["routes"]
        dirty = app.call("ping").get("dirty")
        moved = {"path": [pb], "transform": {"position": [160, 80, 30]}}
        kept = app.call("set_display_pose", occurrences=[moved],
                        routes="kept")
        row = kept["stale_routes"][0]
        expect(row["drawn"] == "kept" and row["end_gap_mm"] > 49.0,
               f"kept: the last run, 50 mm off its moved stop: {row}")
        kept_still = still("hose-kept.png")
        carried = app.call("set_display_pose", occurrences=[moved])
        row = carried["stale_routes"][0]
        expect(row["drawn"] == "carried" and not row["solving"] and
               row["end_gap_mm"] < 1e-3,
               f"carried by default, its ends on their stops: {row}")
        expect(still("hose-carried.png") != kept_still,
               "the still draws the carried hose")
        solved = app.call("set_display_pose", occurrences=[moved],
                          routes="solved")
        row = solved["stale_routes"][0]
        expect(row["drawn"] == "solved" and not row["solving"] and
               row["end_gap_mm"] < 1e-3,
               f"solved: the call waits for the run at the pose: {row}")
        expect(still("hose-solved.png") != kept_still,
               "the still draws the solved hose")
        expect(app.call("list_routes")["routes"] == hose_before,
               "the route and its run are the document's still")
        expect(app.call("ping").get("dirty") == dirty,
               "drawing the routes does not dirty the document")
        refused(lambda: app.call("set_display_pose", occurrences=[moved],
                                 routes="exact"), "kept, carried",
                "an unknown routes value (the four named)")
        app.call("set_display_pose", clear=True)
        expect(still("hose-cleared.png") == kept_still,
               "clear draws the document's run again")
        setup_camera()

        # ---- Refused, changing nothing -----------------------------------
        machine.activate()
        refused(lambda: app.call("set_display_pose", mates=[
            {"path": [unit.id], "mate": crank_mate["id"],
             "rotation_deg": 170.0}]), "range", "a value outside the range")
        refused(lambda: app.call("set_display_pose", mates=[
            {"path": [unit.id], "mate": crank_mate["id"],
             "offset_mm": 3.0}]), "no offset", "a DOF the mate lacks")
        refused(lambda: app.call("set_display_pose", mates=[
            {"path": [unit.id], "mate": 99999, "rotation_deg": 3.0}]),
            "crank", "an unknown mate (its mates named)")
        refused(lambda: app.call("set_display_pose", mates=[
            {"path": [4242], "mate": crank_mate["id"],
             "rotation_deg": 3.0}]), "unit", "an unknown path")
        refused(lambda: app.call("set_display_pose", clear=True, mates=[]),
                "nothing beside", "clear with a pose")
        refused(lambda: app.call("set_display_pose", spins=[
            {"path": [unit.id, co.id], "angle_deg": 3.0, "axis": "w"}]),
            "x, y or z", "an unknown axis")
        refused(lambda: app.call("set_display_pose", mates=[
            {"path": [unit.id], "mate": crank_mate["id"],
             "rotation_deg": 3.0, "turns": 1}]), "takes", "an unknown key")
        expect(still("machine-after-refusals.png") == plain,
               "the refusals showed nothing")
        print("display pose smoke: passed")
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            proc.kill()


if __name__ == "__main__":
    main()
