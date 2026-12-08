#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A re-solved route keeps its part's feature ids
(docs/assemblies/routing.md#the-route-part).

A route's part is rewritten whenever the run changes. It was rewritten by
deleting its features and adding new ones, so the pipe took a new id and
every reference to the hose's faces -- a clamp held to it by a joint mate,
a measurement -- stopped resolving after one `set_route`. On the FS car the
two coolant-tail clamps errored, and every sample of the motion study over
them failed.

A hose between two ports, a clip part held to the hose by a joint mate on
the hose's face; then `set_route` moves the run through a via point. The
pipe keeps its id, the run changed, and the joint still holds.

Usage: route_part_ids_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def route_row(d):
    return d.call("list_routes")["routes"][0]


def part_features(d, part_name):
    d.call("set_active_part", name=part_name)
    fs = d.call("get_state")["features"]
    d.call("set_active_part", name="Run")
    return [(f["id"], f["type"]) for f in fs]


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
        d.call("add_assembly", name="Run")
        d.call("set_active_part", name="Run")
        po = d.call("add_occurrence", part="Ports", fixed=True)["id"]
        d.call("add_route", kind="hose", name="Hose", od_mm=10.0,
               wall_mm=2.0, min_bend_radius_mm=30.0,
               nodes=[{"stop": {"occurrence": po, "frame": "a"}},
                      {"stop": {"occurrence": po, "frame": "b"}}])
        row = route_row(d)
        hose_occ, hose_part = row["occurrence"], row["part_id"]
        parts = {p["id"]: p["name"] for p in d.call("list_parts")["parts"]}
        before = part_features(d, parts[hose_part])
        pipe = [i for i, t in before if t == "Pipe"]
        expect(len(pipe) == 1, f"the route's part holds one pipe {before}")

        # A clip: a pad resting on the hose's top at its middle, held to it.
        d.call("add_part", name="Clip")
        d.call("set_active_part", name="Clip")
        seat = d.call("add_feature", feature={
            "type": "Frame", "name": "seat", "kind": "explicit",
            "origin": [150, 0, 5], "z_axis": [0, 0, 1],
            "x_axis": [1, 0, 0]})["id"]
        d.call("add_feature", feature={
            "type": "Cylinder", "name": "pad", "radius": 4.0,
            "height": 3.0, "on": {"feature_id": seat}})
        d.call("set_active_part", name="Run")
        clip = d.call("add_occurrence", part="Clip")["id"]
        j = d.call("add_mate", name="clip on the hose",
                   a={"occurrence": clip}, b={"occurrence": hose_occ},
                   joint={"kind": "clamp"}, all=True)
        ids = [x["id"] for x in j.get("joints") or [j]]

        def statuses():
            ms = {m["id"]: m for m in d.call("list_mates")["mates"]}
            return [(ms[i]["status"], ms[i].get("error", "")) for i in ids]
        expect(ids and all(s == "holding" for s, _ in statuses()),
               f"the clip holds to the hose before ({statuses()})")

        length0 = row["length_mm"]
        d.call("set_route", route="Hose", nodes=[
            {"stop": {"occurrence": po, "frame": "a"}},
            {"via": {"occurrence": po, "point_mm": [150, 0, -20]}},
            {"stop": {"occurrence": po, "frame": "b"}}])
        after = part_features(d, parts[hose_part])
        expect(route_row(d)["length_mm"] != length0,
               "set_route changed the run")
        expect([i for i, t in after if t == "Pipe"] == pipe,
               f"the pipe keeps its id {pipe} ({after})")
        expect(all(s != "error" for s, _ in statuses()),
               f"the joints on the hose's faces still resolve "
               f"({statuses()})")
    print("route_part_ids_smoke: ok")


if __name__ == "__main__":
    main()
