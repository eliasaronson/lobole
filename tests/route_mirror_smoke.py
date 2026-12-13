#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A route's other hand over the RPC
(docs/assemblies/routing.md#a-routes-other-hand).

- A hose from a frame part to a pump, mirrored across YZ after the pump's
  other hand is placed (add_occurrence {mirror_of}): it ends on the
  reflected port and on the frame's other-side Frame, its nodes the
  reflection of the source's, and route_report checks it.
- A change to the source's section moves both.
- A mirror with nothing on the other side is refused naming the stop, and
  changes nothing; an edit to the mirrored route is refused naming its
  source.
- Saved and opened again, it is still the source's other hand.

Usage: route_mirror_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "python"))
from smoke_app import launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(d, method, **params):
    try:
        d.call(method, **params)
    except Exception as e:  # noqa: BLE001 -- the message is the point
        return str(e)
    raise AssertionError(f"{method} was not refused")


def frame(d, name, origin, z, x):
    d.call("add_feature", feature={
        "type": "Frame", "name": name, "kind": "explicit", "origin": origin,
        "z_axis": list(z), "x_axis": list(x), "route": {"bore_mm": 12.0}})


def main(binary):
    with tempfile.TemporaryDirectory(prefix="lobole-routemirror-") as tmp:
        project = os.path.join(tmp, "mirror.lob")
        with launch(binary) as app:
            d = app.client
            d.call("new_project")
            d.call("add_part", name="Frame")
            d.call("set_active_part", name="Frame")
            frame(d, "left", [60, 0, 0], [0, 0, 1], [1, 0, 0])
            frame(d, "right", [-60, 0, 0], [0, 0, 1], [1, 0, 0])
            frame(d, "lonely", [30, 40, 0], [0, 0, 1], [1, 0, 0])
            d.call("add_part", name="Pump")
            d.call("set_active_part", name="Pump")
            frame(d, "out", [0, 0, 0], [0, 0, -1], [1, 0, 0])
            d.call("add_assembly", name="Car")
            d.call("set_active_part", name="Car")
            chassis = d.call("add_occurrence", part="Frame", fixed=True)["id"]
            pump = d.call("add_occurrence", part="Pump", fixed=True,
                          transform={"position": [150, 60, 200],
                                     "orientation": [0, 0, 0, 1]})["id"]
            hose = d.call("add_route", kind="hose", name="Hose L",
                          od_mm=10.0, wall_mm=2.0, min_bend_radius_mm=40.0,
                          slack_pct=5.0,
                          nodes=[{"stop": {"occurrence": chassis,
                                           "frame": "left"}},
                                 {"stop": {"occurrence": pump,
                                           "frame": "out"}}])

            why = refused(d, "add_route",
                          mirror_of={"route": hose["id"], "plane": "YZ"})
            expect("out" in why or "node 2" in why,
                   f"no pump on the other side: refused naming the stop "
                   f"({why})")
            expect(len(d.call("list_routes")["routes"]) == 1,
                   "and nothing was added")

            d.call("add_occurrence",
                   mirror_of={"occurrence": pump, "plane": "YZ"})
            right = d.call("add_route", name="Hose R",
                           mirror_of={"route": hose["id"], "plane": "YZ"})
            expect(right.get("mirror_of") == hose["id"],
                   "the route answers whose other hand it is")
            expect(not right.get("error"), f"it builds: {right.get('error')}")
            for a, b in zip(hose["nodes"], right["nodes"]):
                pa, pb = a["at_mm"], b["at_mm"]
                expect(abs(pa[0] + pb[0]) < 1e-6 and
                       abs(pa[1] - pb[1]) < 1e-6 and
                       abs(pa[2] - pb[2]) < 1e-6,
                       f"node {a['id']} is the reflection: {pa} -> {pb}")
            expect(abs(hose["length_mm"] - right["length_mm"]) < 0.05,
                   f"as long as the source: {hose['length_mm']} vs "
                   f"{right['length_mm']}")

            rep = d.call("route_report", route=right["id"])["routes"][0]
            names = {c["name"] for c in rep["checks"]}
            expect("bend_radius" in names and "fit" in names,
                   f"route_report checks it: {sorted(names)}")

            d.call("set_route", route=hose["id"], od_mm=14.0, wall_mm=2.0,
                   min_bend_radius_mm=50.0)
            routes = {r["id"]: r for r in d.call("list_routes")["routes"]}
            expect(abs(routes[right["id"]]["diameter_mm"] - 14.0) < 1e-9,
                   "a change to the source's section moves the other hand")

            why = refused(d, "set_route", route=right["id"], slack_pct=9.0)
            expect("Hose L" in why,
                   f"an edit to the other hand names its source: {why}")

            d.call("save_project", path=project)
        with launch(binary) as app:
            d = app.client
            d.call("open_project", path=project)
            d.call("set_active_part", name="Car")
            routes = {r["name"]: r for r in d.call("list_routes")["routes"]}
            r = routes["Hose R"]
            expect(r.get("mirror_of") == routes["Hose L"]["id"] and
                   not r.get("error"),
                   "saved and opened, still the other hand, and it builds")
            expect(abs(r["diameter_mm"] - 14.0) < 1e-9,
                   "with the source's section")


if __name__ == "__main__":
    main(sys.argv[1])
    print("route_mirror_smoke: PASS")
