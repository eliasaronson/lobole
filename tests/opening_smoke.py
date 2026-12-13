#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Openings over the RPCs (docs/assemblies/routing.md#openings).

A hose through a plate: add_opening answers the crossing and the gap the
cut left; moving the plate moves the cut in its part; an edit of the
Opening feature from the plate's tab is refused naming the opening and
changes nothing; remove_opening takes the cut out; a call missing the
clearance everywhere is refused.

Usage: opening_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402

sys.path.insert(0, os.path.join(HERE, "..", "python"))
from lobole.errors import Refused  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refusal(d, method, **params):
    """The message `method` is refused with, or None when it answers."""
    try:
        d.call(method, **params)
    except Refused as e:
        return str(e)
    return None


def plate_features(d):
    d.call("set_active_part", name="Plate")
    fs = d.call("get_state")["features"]
    d.call("set_active_part", name="Run")
    return fs


def main():
    binary = sys.argv[1]
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        d.call("add_part", name="Ports")
        d.call("set_active_part", name="Ports")
        for name, o, z in (("a", [0, 0, 0], [1, 0, 0]),
                           ("b", [300, 0, 0], [-1, 0, 0])):
            d.call("add_feature", feature={
                "type": "Frame", "name": name, "kind": "explicit",
                "origin": o, "z_axis": z, "x_axis": [0, 0, 1],
                "route": {"bore_mm": 12.0}})
        d.call("add_part", name="Plate")
        d.call("set_active_part", name="Plate")
        d.call("add_feature", feature={
            "type": "Box", "name": "Sheet", "on": "Right",
            "width": 200.0, "depth": 200.0, "height": 3.0})
        d.call("add_assembly", name="Run")
        d.call("set_active_part", name="Run")
        po = d.call("add_occurrence", part="Ports", fixed=True)["id"]
        plate = d.call("add_occurrence", part="Plate", fixed=True,
                       transform={"position": [150, 0, 0]})["id"]
        d.call("add_route", kind="rigid", name="Line", od_mm=10.0,
               wall_mm=1.0, min_bend_radius_mm=30.0,
               nodes=[{"stop": {"occurrence": po, "frame": "a"}},
                      {"stop": {"occurrence": po, "frame": "b"}}])

        why = refusal(d, "add_opening", panel={"occurrence": plate},
                      through=[{"route": "Line"}])
        expect(why is not None and "no clearance" in why,
               f"no clearance anywhere is refused ({why})")
        expect(d.call("list_openings")["openings"] == [],
               "and nothing was added")

        a = d.call("add_opening", panel={"occurrence": "Plate"},
                   through=[{"route": "Line"}], clearance_mm=2.0,
                   name="Pass")
        o = a["opening"]
        expect(len(o["crossings"]) == 1, f"one crossing ({o['crossings']})")
        c = o["crossings"][0]
        expect(abs(c["at_mm"][1]) < 1e-6 and abs(c["at_mm"][2]) < 1e-6,
               f"where the line crosses ({c['at_mm']})")
        expect(abs(c["gap_mm"] - 2.0) < 1e-3, f"gap_mm {c['gap_mm']}")
        expect(o["feature"] == "Openings (Run)", f"its feature {o['feature']}")
        expect(a["errored_openings"] == [], "nothing errored")
        fs = plate_features(d)
        op = [f for f in fs if f["type"] == "Opening"]
        expect(len(op) == 1, "the plate holds one Opening feature")

        # The plate up 20 mm: the cut, in the plate's frame, 20 mm lower.
        before = op[0]["cuts"][0]["plane"]["origin"]
        d.call("set_occurrence_transform", id=plate,
               transform={"position": [150, 0, 20]})
        after = [f for f in plate_features(d)
                 if f["type"] == "Opening"][0]["cuts"][0]["plane"]["origin"]
        expect(abs((before[2] - after[2]) - 20.0) < 1e-6,
               f"the cut moved with the plate ({before} -> {after})")

        # An edit of the feature from the plate's tab: refused, unchanged.
        d.call("set_active_part", name="Plate")
        why = refusal(d, "delete_feature", feature_id=op[0]["id"])
        expect(why is not None and "set_opening" in why and
               "opening 'Pass'" in why,
               f"deleting the Opening feature is refused ({why})")
        still = [f for f in d.call("get_state")["features"]
                 if f["type"] == "Opening"]
        expect(len(still) == 1, "and it is still there")
        d.call("set_active_part", name="Run")

        d.call("remove_opening", opening="Pass")
        expect(not [f for f in plate_features(d) if f["type"] == "Opening"],
               "remove_opening takes the feature out")
    print("opening_smoke: ok")


if __name__ == "__main__":
    main()
