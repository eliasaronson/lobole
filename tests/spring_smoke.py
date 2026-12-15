#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: springs and dampers over JSON-RPC, headless
(docs/assemblies/README.md#springs).

The law and the motion arithmetic are checked in test_spring.cpp; this holds
the wire: add_spring on a slide, its length and force where it stands and
after a pose, list_occurrences and the BOM naming it, a motion study refused
where it goes solid (run_motion_study's `springs`, spring_report), its force
held in mate_reactions, its rest (spring_equilibrium), the refusals, STEP export, undo, and save/reopen.

Usage: spring_smoke.py <path-to-designer-binary>
"""
import os
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def near(a, b, tol=1e-6):
    return abs(a - b) <= tol


def link_part(d, name, frames):
    """A part with Frames {name: (origin, z)}; returns each Frame's id."""
    d.call("add_part", name=name)
    ids = {}
    for fname, (origin, z) in frames.items():
        x = [0, 1, 0] if abs(z[0]) > 0.9 else [1, 0, 0]
        ids[fname] = d.call("add_feature", feature={
            "type": "Frame", "name": fname, "kind": "explicit",
            "origin": origin, "z_axis": z, "x_axis": x})["id"]
    return ids


def refused(d, method, contains, **params):
    try:
        d.call(method, **params)
    except Refused as e:
        expect(contains in str(e), f"{method} refused, saying {contains!r}: {e}")
        return
    raise AssertionError(f"{method} {params} should have been refused")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_springs_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        rail = link_part(d, "rail", {"way": ([0, 0, 0], [1, 0, 0]),
                                     "post": ([-60, 0, 0], [0, 0, 1])})
        cart = link_part(d, "carriage", {"way": ([0, 0, 0], [1, 0, 0])})
        d.call("add_assembly", name="slide rig")
        r = d.call("add_occurrence", part="rail", fixed=True)["id"]
        c = d.call("add_occurrence", part="carriage")["id"]
        slide = d.call("add_mate", type="slider", name="slide",
                       a={"occurrence": r, "frame": "way"},
                       b={"occurrence": c, "frame": "way"},
                       flipped=False)["id"]

        coil = {"free_length_mm": 80, "rate_n_per_mm": 2, "wire_d_mm": 3,
                "coil_d_mm": 20, "coils": 10}
        a_end = {"occurrence": r, "frame": rail["post"]}
        b_end = {"occurrence": c, "point_mm": [0, 0, 0]}

        # Refusals first: each changes nothing.
        refused(d, "add_spring", "not one of spring, damper", kind="coil",
                a=a_end, b=b_end, **coil)
        refused(d, "add_spring", "one of the two", kind="spring", a=a_end,
                b=b_end, table=[{"length_mm": 40, "force_n": 10},
                                {"length_mm": 80, "force_n": 0}], **coil)
        refused(d, "add_spring", "compressed to solid", kind="spring",
                a=a_end, b=b_end, **dict(coil, coils=25, free_length_mm=90))
        refused(d, "add_spring", "both ends are on", kind="spring",
                a=a_end, b={"occurrence": r, "point_mm": [0, 0, 0]}, **coil)
        expect(d.call("list_springs")["springs"] == [], "nothing was made")

        s = d.call("add_spring", kind="spring", name="Return", a=a_end,
                   b=b_end, **coil)
        sid = s["id"]
        expect(near(s["length_mm"], 60) and near(s["force_n"], 40) and
               s["state"] == "ok" and near(s["solid_length_mm"], 30),
               f"where it stands: {s}")
        expect(s["a"]["frame"] == rail["post"] and
               s["b"]["point_mm"] == [0, 0, 0], f"its ends: {s}")

        occs = d.call("list_occurrences")["occurrences"]
        mine = [o for o in occs if o.get("spring") == sid]
        expect(len(mine) == 1 and mine[0]["id"] == s["occurrence"],
               f"list_occurrences names the spring's: {occs}")
        refused(d, "remove_occurrence", "remove_spring", id=s["occurrence"])

        rows = d.call("bom")["rows"]
        row = [x for x in rows if x["part_id"] == s["part_id"]]
        expect(len(row) == 1 and row[0]["quantity"] == 1 and
               "coil spring" in (row[0].get("designation") or "") and
               "2 N/mm" in row[0]["designation"],
               f"a BOM row for the spring: {rows}")

        # Posed 20 mm along: 80 mm long, at its free length.
        d.call("set_mate", id=slide, offset=20)
        s = d.call("list_springs")["springs"][0]
        expect(near(s["length_mm"], 80, 1e-6) and near(s["force_n"], 0, 1e-6),
               f"after the pose: {s}")
        d.call("set_mate", id=slide, offset=0)

        # Held, the slide carries what the spring pushes with.
        rx = d.call("mate_reactions", hold=[{"mate": slide}])
        mates = {m["mate"]: m for m in rx["poses"][0]["mates"]}
        expect(near(abs(mates[slide]["held"]["force_n"][2]), 40, 1e-6),
               f"the slide holds the spring: {mates[slide]}")

        # Its rest: the carriage slides out until the spring is free, 20 mm
        # along. Asked, nothing moves; `leave` stands it there as one undo
        # step (docs/assemblies/README.md#the-rest-pose).
        eq = d.call("spring_equilibrium")
        rest = eq["rest"]
        coord = rest["coordinates"][0]
        expect(not eq["left"] and len(rest["coordinates"]) == 1 and
               coord["mate"] == slide and coord["unit"] == "mm" and
               near(coord["start"], 0, 1e-9) and
               near(coord["value"], 20, 1e-6) and
               near(coord["stiffness"], 2, 1e-3) and
               near(rest["springs"][0]["length_mm"], 80, 1e-6) and
               near(rest["springs"][0]["force_n"], 0, 1e-6) and
               [o["occurrence"] for o in rest["occurrences"]] == [c],
               f"the rest: {eq}")
        expect(near(d.call("list_springs")["springs"][0]["length_mm"], 60),
               "asking moved nothing")
        eq = d.call("spring_equilibrium", leave=True)
        expect(eq["left"] and near(
            d.call("list_springs")["springs"][0]["length_mm"], 80, 1e-6),
            f"left at rest: {eq}")
        d.call("undo")
        expect(near(d.call("list_springs")["springs"][0]["length_mm"], 60),
               "undo stands it where it was")
        refused(d, "spring_equilibrium", "no free degree of freedom",
                hold=[{"mate": slide}])

        # A run through solid: refused there, visibly.
        study = d.call("add_motion_study", driver=slide,
                       **{"from": -40, "to": 10}, samples=6,
                       check_clash=False)["id"]
        run = d.call("run_motion_study", study=study)
        springs = run.get("springs") or []
        expect(not run["clean"] and len(springs) == 1 and
               springs[0]["solid_at"] == [0, 1] and
               "compressed to solid" in springs[0]["refused"],
               f"the run says the spring went solid: {run}")
        rep = d.call("spring_report", study=study)
        rows = rep["springs"][0]["samples"]
        expect(not rep["clean"] and rep["driver_unit"] == "mm" and
               len(rows) == 6 and
               [x["state"] for x in rows][:3] == ["solid", "solid", "ok"],
               f"spring_report per sample: {rep}")
        for x in rows:
            want = 60 + x["driver"]
            expect(near(x["length_mm"], want, 1e-6) and
                   near(x["length_per_driver"], 1, 1e-6),
                   f"sample {x['sample']}: {x}")
        refused(d, "spring_report", "no motion study", study=999)
        # Over the study its driver is the slide itself: nothing is left
        # free at any sample, and each says so.
        eq = d.call("spring_equilibrium", study=study)
        expect(eq["study"] == study and eq["driver_unit"] == "mm" and
               eq["refused_samples"] == 6 and
               all("no free degree of freedom" in x["refused"]
                   for x in eq["samples"]),
               f"the rest over the study: {eq}")
        refused(d, "spring_equilibrium", "leave it out", study=study,
                leave=True)

        # A damper beside it: its force needs the driver's speed.
        dmp = d.call("add_spring", kind="damper", name="Buffer",
                     a={"occurrence": r, "point_mm": [-60, 10, 0]},
                     b={"occurrence": c, "point_mm": [0, 10, 0]},
                     damping_n_s_per_mm=0.5, body_d_mm=16,
                     body_length_mm=40, rod_d_mm=6)
        expect(dmp.get("force_n") is None and near(dmp["length_mm"], 60),
               f"a damper carries nothing standing: {dmp}")
        d.call("run_motion_study", study=study)
        rep = d.call("spring_report", study=study, driver_speed=4)
        damper = [x for x in rep["springs"] if x["spring"] == dmp["id"]][0]
        expect(all(x.get("force_n") is not None and near(x["force_n"], -2, 1e-6)
                   for x in damper["samples"]),
               f"0.5 N*s/mm at 4 mm/s: {damper}")

        # The force and length are edited, and refused as add_spring is.
        s = d.call("set_spring", spring="Return", preload_n=5)
        expect(near(s["force_n"], 45), f"with a preload: {s}")
        refused(d, "set_spring", "compressed to solid", spring=sid, coils=25,
                free_length_mm=90)

        # STEP carries the spring where it stands.
        step = os.path.join(tmp, "rig.step")
        d.call("export_step", path=step)
        with open(step, errors="replace") as f:
            text = f.read()
        expect("Return" in text and "Buffer" in text,
               "the STEP names the spring parts")

        # Undo brings a removed spring back; save and reopen keep it.
        d.call("remove_spring", spring=sid)
        expect(len(d.call("list_springs")["springs"]) == 1, "removed")
        d.call("undo")
        names = [x["name"] for x in d.call("list_springs")["springs"]]
        expect(sorted(names) == ["Buffer", "Return"], f"undone: {names}")
        path = os.path.join(tmp, "rig.lob")
        d.call("save_project", path=path)
        d.call("open_project", path=path)
        d.call("set_active_part", part="slide rig")
        back = {x["name"]: x for x in d.call("list_springs")["springs"]}
        expect(set(back) == {"Buffer", "Return"} and
               near(back["Return"]["force_n"], 45) and
               back["Return"]["preload_n"] == 5,
               f"reopened: {back}")
        print("spring_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
