#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: mate_reactions over JSON-RPC, headless
(docs/assemblies/README.md#mate-reactions).

The statics themselves are checked in test_mate_reactions.cpp; this holds
the wire to them: a lever on a pin and a strut against the closed form,
each side's wrench in its own part's coordinates, a hold, the refusals, and
the answer at a motion study's samples (with the worst sample per mate).

Usage: mate_reactions_smoke.py <path-to-designer-binary>
"""
import math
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
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def link_part(d, name, frames):
    d.call("add_part", name=name)
    for fname, origin in frames.items():
        d.call("add_feature", feature={
            "type": "Frame", "name": fname, "kind": "explicit",
            "origin": origin, "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]})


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
    tmp = tempfile.mkdtemp(prefix="designer_reactions_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        link_part(d, "ground", {"pin": [0, 0, 0], "foot": [100, -50, 0]})
        link_part(d, "lever", {"pin": [0, 0, 0], "end": [100, 0, 0]})
        link_part(d, "strut", {"top": [100, 0, 0], "bottom": [100, -50, 0]})
        d.call("add_assembly", name="lever rig")
        g = d.call("add_occurrence", part="ground", fixed=True)["id"]
        lv = d.call("add_occurrence", part="lever")["id"]
        st = d.call("add_occurrence", part="strut")["id"]

        def mate(name, kind, a, fa, b, fb):
            return d.call("add_mate", type=kind, name=name,
                          a={"occurrence": a, "frame": fa},
                          b={"occurrence": b, "frame": fb},
                          flipped=False)["id"]
        pin = mate("pin", "revolute", g, "pin", lv, "pin")
        end = mate("end", "ball", lv, "end", st, "top")
        foot = mate("foot", "ball", g, "foot", st, "bottom")

        load = {"occurrence": lv, "point_mm": [60, 0, 0],
                "force_n": [0, -100, 0], "name": "hand"}
        r = d.call("mate_reactions", loads=[load])
        expect(len(r["poses"]) == 1 and "study" not in r, f"one pose: {r}")
        pose = r["poses"][0]
        rows = {m["mate"]: m for m in pose["mates"]}
        expect(near(rows[pin]["force_n"], [0, 40, 0]), f"pin: {rows[pin]}")
        expect(near(rows[end]["force_n"], [0, -60, 0]), f"end: {rows[end]}")
        expect(near(rows[foot]["force_n"], [0, 60, 0]), f"foot: {rows[foot]}")
        expect(rows[pin]["type"] == "revolute" and
               abs(rows[pin]["shear_n"] - 40) < 1e-6, f"{rows[pin]}")
        # Each side in its own part's coordinates, opposite.
        expect(rows[end]["on_a"]["occurrence"] == lv and
               near(rows[end]["on_a"]["force_n"], [0, 60, 0]) and
               near(rows[end]["on_b"]["force_n"], [0, -60, 0]),
               f"sides: {rows[end]}")
        expect(pose["determinate"] and pose["shared_among"] == [],
               f"determinate: {pose}")
        expect(near([a + b for a, b in zip(pose["applied"]["force_n"],
                                           pose["ground"]["force_n"])],
                    [0, 0, 0], 1e-9), f"balance: {pose}")

        # The strut gone: the lever turns under the load, refused naming
        # the pin; held, the pin answers its torque.
        d.call("remove_mate", id=foot)
        refused(d, "mate_reactions", "mate 'pin'", loads=[load])
        r = d.call("mate_reactions", loads=[load], hold=[{"mate": pin}])
        rows = {m["mate"]: m for m in r["poses"][0]["mates"]}
        expect(abs(rows[pin]["held"]["moment_n_mm"][2] - 6000) < 1e-6,
               f"held: {rows[pin]}")

        # Refusals, each naming what is accepted.
        refused(d, "mate_reactions", "unknown key 'force'",
                loads=[{"occurrence": lv, "point_mm": [0, 0, 0],
                        "force": [1, 0, 0]}])
        refused(d, "mate_reactions", "fixed",
                loads=[{"occurrence": g, "point_mm": [0, 0, 0],
                        "force_n": [1, 0, 0]}])
        refused(d, "mate_reactions", "no mate with id",
                loads=[load], hold=[{"mate": 999}])
        refused(d, "mate_reactions", "name the `study`", sample=0)

        # Over a motion study: the held torque F * x cos(theta) at each.
        study = d.call("add_motion_study", driver=pin, **{"from": 0, "to": 60},
                       samples=7, check_clash=False)["id"]
        refused(d, "mate_reactions", "run_motion_study first",
                loads=[load], hold=[{"mate": pin}], study=study)
        d.call("run_motion_study", study=study)
        r = d.call("mate_reactions", loads=[load], hold=[{"mate": pin}],
                   study=study)
        expect(r["study"] == study and r["driver_unit"] == "deg" and
               len(r["poses"]) == 7, f"seven poses: {r['poses'][:1]}")
        for pose in r["poses"]:
            theta = math.radians(pose["driver"])
            rows = {m["mate"]: m for m in pose["mates"]}
            want = 100 * 60 * math.cos(theta)
            got = rows[pin]["held"]["moment_n_mm"][2]
            expect(abs(got - want) < 1e-6,
                   f"sample {pose['sample']}: {got} against {want}")
        worst = {w["mate"]: w for w in r["worst"]}
        expect(pin in worst, f"worst per mate: {r['worst']}")
        one = d.call("mate_reactions", loads=[load], hold=[{"mate": pin}],
                     study=study, sample=3)
        expect([p["sample"] for p in one["poses"]] == [3], f"{one}")
        refused(d, "mate_reactions", "outside the run", loads=[load],
                hold=[{"mate": pin}], study=study, samples=[1, 9])
        print("mate_reactions_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
