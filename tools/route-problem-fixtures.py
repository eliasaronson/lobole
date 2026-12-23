#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Write the routing problems the performance harness solves
(tests/fixtures/route_problems/, docs/performance/README.md#the-workloads).

Each is a scene made here, exported by the app's own export_route_problem:

- pegs: eight hoses, each past a peg that stands in its straight way, and a
  ninth across the last of them, held off it.
- wall: a hose whose straight way a wall closes, with one hole off to the
  side: what propose_route is timed on (the solve alone does not clear it).

Run again after a change to the problem's file format, or to the scenes.

Usage: route-problem-fixtures.py [--binary build/lobole] [--out DIR]
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(ROOT, "python"), os.path.join(ROOT, "tests")]
from smoke_app import launch  # noqa: E402

OUT = os.path.join(ROOT, "tests", "fixtures", "route_problems")


def scene(d, ports, bodies, hoses):
    """A new project: a part of `ports` {name: (origin, z)}, one of `bodies`
    [(name, foot, primitive)] and the `hoses` [(name, port, port, ...)] between the ports."""
    d.call("new_project")
    d.call("add_part", name="Ports")
    d.call("set_active_part", name="Ports")
    for name, (origin, z) in ports.items():
        d.call("add_feature", feature={
            "type": "Frame", "name": name, "kind": "explicit",
            "origin": origin, "z_axis": z, "x_axis": [0, 0, 1],
            "route": {"bore_mm": 10.0}})
    d.call("add_part", name="Bodies")
    d.call("set_active_part", name="Bodies")
    for name, foot, shape in bodies:
        # each on a frame at its foot, upwards
        at = d.call("add_feature", feature={
            "type": "Frame", "name": f"{name} foot", "kind": "explicit",
            "origin": foot, "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]})["id"]
        d.call("add_feature", feature={
            "name": name, "on": {"feature_id": at}, **shape})
    d.call("add_assembly", name="Scene")
    d.call("set_active_part", name="Scene")
    at = d.call("add_occurrence", part="Ports", fixed=True)["id"]
    d.call("add_occurrence", part="Bodies", fixed=True)
    return [d.call("add_route", kind="hose", name=name, od_mm=10.0,
                   wall_mm=2.0, min_bend_radius_mm=30.0, clearance_mm=5.0,
                   nodes=[{"stop": {"occurrence": at, "frame": f}}
                          for f in frames])["id"]
            for name, *frames in hoses]


def pegs(d):
    ports, bodies, hoses = {}, [], []
    for k in range(8):
        y = 120 * k
        ports[f"A{k}"] = ([0, y, 0], [1, 0, 0])
        ports[f"B{k}"] = ([400, y, 0], [-1, 0, 0])
        hoses.append((f"Along {k + 1}", f"A{k}", f"B{k}"))
        bodies.append((f"Peg {k + 1}", [210, y + (3 if k % 2 else -3), -60],
                       {"type": "Cylinder", "radius": 12, "height": 120}))
    ports["A"] = ([90, 1030, 4], [0, -1, 0])
    ports["B"] = ([90, 675, 4], [0, 1, 0])
    return scene(d, ports, bodies, hoses + [("Across", "A", "B")])


def wall(d):
    # four slabs round a 40 mm square hole at y 90, z 60
    def slab(name, y, z):
        return (name, [200, sum(y) / 2, z[0]],
                {"type": "Box", "width": 6, "depth": y[1] - y[0],
                 "height": z[1] - z[0]})
    return scene(
        d, {"A1": ([0, 0, 0], [1, 0, 0]), "A2": ([400, 0, 0], [-1, 0, 0])},
        [slab("Low", (-900, 900), (-900, 40)),
         slab("High", (-900, 900), (80, 900)),
         slab("Left", (-900, 70), (40, 80)),
         slab("Right", (110, 900), (40, 80))],
        [("Through", "A1", "A2")])


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--binary", default=os.path.join(ROOT, "build", "lobole"))
    ap.add_argument("--out", default=OUT)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    with launch(args.binary) as app:
        for name, build, margin in (("pegs", pegs, 0.0),
                                    ("wall", wall, 600.0)):
            ids = build(app.client)
            folder = os.path.join(args.out, name)
            got = app.client.call("export_route_problem", routes=ids,
                                  path=folder, margin_mm=margin)
            size = sum(os.path.getsize(os.path.join(folder, f))
                       for f in os.listdir(folder))
            print(f"{name}: {len(ids)} routes, {got['bodies']} bodies, "
                  f"{size / 1024:.0f} kB")


if __name__ == "__main__":
    main()
