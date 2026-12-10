#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The routing answers are their structs, on the paths that broke
(docs/scripting/rpc.md#an-answer-is-a-struct).

`list_routes` was documented "each as add_route answers it" while its row
lacked `length_mode` and fifteen more of add_route's fields, so every
strict call on a flexible route broke. The routes' rows are now one struct
(remote::RouteRow, src/remote/results/RoutingResults.h). This drives a
flexible hose with slack, a node inserted on it, a cable loom, route_report
with its centreline, and the same calls inside a `batch` -- whose calls the
server checks against their rows too -- all under the strict client and the
server's own check (smoke_app sets both).

Usage: route_results_smoke.py <path-to-designer-binary>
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


def main():
    binary = sys.argv[1]
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        d.call("add_part", name="Ports")
        d.call("set_active_part", name="Ports")
        for name, o, z in (("a", [0, 0, 0], [1, 0, 0]),
                           ("b", [300, 0, 0], [-1, 0, 0]),
                           ("c", [0, 100, 0], [1, 0, 0]),
                           ("e", [300, 100, 0], [-1, 0, 0])):
            d.call("add_feature", feature={
                "type": "Frame", "name": name, "kind": "explicit",
                "origin": o, "z_axis": z, "x_axis": [0, 0, 1],
                "route": {"bore_mm": 12.0}})
        d.call("add_assembly", name="Run")
        d.call("set_active_part", name="Run")
        po = d.call("add_occurrence", part="Ports", fixed=True)["id"]

        hose = d.call("add_route", kind="hose", name="Hose", od_mm=10.0,
                      wall_mm=2.0, min_bend_radius_mm=30.0, slack_pct=5.0,
                      nodes=[{"stop": {"occurrence": po, "frame": "a"}},
                             {"via": {"occurrence": po,
                                      "point_mm": [150, 0, -40]}},
                             {"stop": {"occurrence": po, "frame": "b"}}])
        expect(hose["length_mode"] and hose["segments"],
               f"add_route answers a flexible route ({hose['length_mode']})")
        expect(hose["errored_routes"] == [], "with no errored routes")

        listed = d.call("list_routes")["routes"][0]
        expect(set(hose) - {"errored_routes"} == set(listed),
               "list_routes answers the route as add_route does")

        ins = d.call("insert_route_node", route="Hose", node={
            "via": {"occurrence": po, "point_mm": [230, 0, -30]},
            "name": "dip"})
        expect(ins["node"] and len(ins["nodes"]) == 4,
               "insert_route_node answers the route with its new node")

        cable = d.call("add_route", kind="cable", name="Loom",
                       nodes=[{"stop": {"occurrence": po, "frame": "c"}},
                              {"stop": {"occurrence": po, "frame": "e"}}],
                       wires=[{"name": "w1", "from": 1, "to": 2,
                               "od_mm": 2.0, "kg_per_m": 0.02},
                              {"name": "w2", "from": 1, "to": 2,
                               "od_mm": 2.0, "kg_per_m": 0.02}],
                       sleeve="dr25_tw_sleeve")
        wired = d.call("set_route_wires", route=cable["id"], wires=[
            {"name": "w1", "from": 1, "to": 2, "od_mm": 2.5,
             "kg_per_m": 0.03, "colour": "red"}])
        expect(wired["wires"][0].get("cut_length_mm"),
               "set_route_wires answers each wire's cut")
        expect("part_id" in wired and "diameter_mm" in wired,
               "set_route_wires answers the whole route (its row lacked "
               "part_id and diameter_mm)")

        rep = d.call("route_report", centreline=True)
        expect(len(rep["routes"]) == 2 and
               all(r["centreline"] for r in rep["routes"]),
               "route_report answers both routes with their centrelines")

        out = d.call("batch", calls=[
            {"method": "set_route", "params": {"route": "Hose",
                                               "slack_pct": 8.0}},
            {"method": "list_routes", "params": {}},
            {"method": "route_report", "params": {"route": "Hose"}},
            {"method": "list_route_types", "params": {"kind": "hose"}}])
        results = [r["result"] for r in out["results"]]
        expect(results[0]["slack_pct"] == 8.0 and results[1]["routes"],
               "inside a batch the routes answer their rows too")
        expect(results[3]["types"] and
               all("built_in" in t for t in results[3]["types"]),
               "list_route_types answers its rows")
    print("route_results_smoke: ok")


if __name__ == "__main__":
    main()
