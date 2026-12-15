#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Routes keeping clear of each other over the RPC
(docs/assemblies/routing.md#routes-keep-clear-of-each-other).

- Two hoses crossing, each keeping 3 mm: the later one's answer has a
  passing `route_clearance` row naming the earlier; route_report gives both
  routes the row and `least_route_gap` names the pair.
- `bundled_with` naming no route, the route itself, or a `priority` that
  is not a whole number: refused, changing nothing.
- Bundled by name with no stop shared, the pair is still measured along
  its whole length, and the row says the name exempted nothing; removing
  one route takes it out of the other's list.
- Two hoses held in one clip's bore are exempt there and measured where
  they part: the later one's row and `least_route_gap` give the gap
  outside the stretch they share, away from the clip.
- Held through a hard via on the other's run, the later hose cannot clear
  it: its own answer fails the row naming the other route, and
  solve_assembly lists it in `failing_routes`.
- Saved and opened again, priority and bundled_with are kept.

Usage: route_pair_smoke.py <path-to-designer-binary>
"""
import math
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


def frame(d, name, origin, z):
    d.call("add_feature", feature={
        "type": "Frame", "name": name, "kind": "explicit", "origin": origin,
        "z_axis": list(z), "x_axis": [0, 0, 1], "route": {"bore_mm": 6.0}})


def row(route, name):
    rows = [c for c in route.get("checks", []) if c["name"] == name]
    return rows[0] if rows else None


def main(binary):
    with tempfile.TemporaryDirectory(prefix="lobole-routepair-") as tmp:
        project = os.path.join(tmp, "pair.lob")
        with launch(binary) as app:
            d = app.client
            d.call("new_project")
            d.call("add_part", name="Ports")
            d.call("set_active_part", name="Ports")
            frame(d, "Out1", [0, -30, 0], [1, 0, 0])
            frame(d, "Out2", [0, 30, 3], [1, 0, 0])
            frame(d, "In1", [400, -30, 3], [-1, 0, 0])
            frame(d, "In2", [400, 30, 0], [-1, 0, 0])
            # the same again 100 up, through a clip between them
            frame(d, "Up1", [0, -30, 100], [1, 0, 0])
            frame(d, "Up2", [0, 30, 103], [1, 0, 0])
            frame(d, "Down1", [400, -30, 103], [-1, 0, 0])
            frame(d, "Down2", [400, 30, 100], [-1, 0, 0])
            frame(d, "Clip", [200, 0, 101.5], [1, 0, 0])
            d.call("add_assembly", name="Car")
            d.call("set_active_part", name="Car")
            occ = d.call("add_occurrence", part="Ports", fixed=True)["id"]

            def hose(name, a, b, **more):
                return d.call("add_route", kind="hose", name=name, od_mm=5.0,
                              wall_mm=1.0, min_bend_radius_mm=30.0,
                              clearance_mm=3.0,
                              nodes=[{"stop": {"occurrence": occ,
                                               "frame": a}},
                                     {"stop": {"occurrence": occ,
                                               "frame": b}}], **more)

            one = hose("Hose 1", "Out1", "In2")
            expect(row(one, "route_clearance") is None,
                   "the first route yields to nothing")
            two = hose("Hose 2", "Out2", "In1")
            rc = row(two, "route_clearance")
            expect(rc and rc["status"] == "pass" and rc["value"] >= 3.0 and
                   "Hose 1" in rc["note"],
                   f"the second keeps 3 mm off the first: {rc}")

            rep = d.call("route_report")
            lg = rep.get("least_route_gap")
            expect(lg and lg["routes"] == [one["id"], two["id"]] and
                   lg["status"] == "pass" and lg["limit_mm"] == 3.0,
                   f"route_report names the nearest pair: {lg}")
            for r in rep["routes"]:
                c = row(r, "route_clearance")
                expect(c and abs(c["value"] - lg["gap_mm"]) < 1e-9,
                       f"'{r['name']}' answers the pair's gap: {c}")

            version = d.call("ping").get("version")
            why = refused(d, "set_route", route=two["id"],
                          bundled_with=[9999])
            expect("no route 9999" in why, f"an unknown route: {why}")
            why = refused(d, "set_route", route=two["id"],
                          bundled_with=[two["id"]])
            expect("itself" in why, f"the route itself: {why}")
            why = refused(d, "set_route", route=two["id"], priority=1.5)
            expect("integer" in why, f"a priority of 1.5: {why}")
            listed = {r["id"]: r for r in d.call("list_routes")["routes"]}
            expect("bundled_with" not in listed[two["id"]] and
                   "priority" not in listed[two["id"]] and
                   d.call("ping").get("version") == version,
                   "and nothing changed")

            bundled = d.call("set_route", route=two["id"],
                             bundled_with=["Hose 1"])
            rc = row(bundled, "route_clearance")
            expect(bundled.get("bundled_with") == [one["id"]] and rc and
                   "`bundled_with` names the pair" in rc["note"] and
                   "whole length" in rc["note"],
                   f"named with no stop shared, still measured: {rc}")
            expect("least_route_gap" in d.call("route_report"),
                   "and reported")
            d.call("set_route", route=two["id"], bundled_with=[], priority=2)

            # Two more through the clip's one bore, parting after it.
            def clipped(name, a, b):
                return d.call("add_route", kind="hose", name=name, od_mm=5.0,
                              wall_mm=1.0, min_bend_radius_mm=30.0,
                              clearance_mm=3.0, nodes=[
                                  {"stop": {"occurrence": occ, "frame": a}},
                                  {"stop": {"occurrence": occ,
                                            "frame": "Clip"}},
                                  {"stop": {"occurrence": occ, "frame": b}}])
            ca = clipped("Clip A", "Up1", "Down2")
            cb = clipped("Clip B", "Up2", "Down1")
            rc = row(cb, "route_clearance")
            expect(rc and "outside the stretch" in rc["note"],
                   f"through one clip, measured outside the stretch: {rc}")
            # the stretch: a stub of 1.5 diameters, and the arc over which
            # a 30 mm bend moves 8 mm off: 30 acos(1 - 8/30)
            half = 7.5 + 30.0 * math.acos(1.0 - 8.0 / 30.0)
            at = rc.get("at_mm") or rc.get("where")
            expect(at and math.dist(at, [200, 0, 101.5]) > half - 2.0,
                   f"its worst place is past the stretch: {at}")
            rep = d.call("route_report", route=cb["id"])
            lg = rep.get("least_route_gap")
            pair = [r for r in rep["routes"] if r["id"] == cb["id"]][0]
            prc = row(pair, "route_clearance")
            expect(prc and abs(prc["value"] - rc["value"]) < 1e-9,
                   f"route_report gives the row's gap: {prc}")
            expect(lg and set(lg["routes"]) & {ca["id"], cb["id"]},
                   f"least_route_gap names a pair of it: {lg}")
            d.call("remove_route", route=cb["id"])
            d.call("remove_route", route=ca["id"])

            # A hard via on hose 1's run: hose 2 cannot clear it.
            line = d.call("route_report", route=one["id"],
                          centreline=True)["routes"][0]["centreline"][0]
            mid = line["points_mm"][len(line["points_mm"]) // 2]
            d.call("set_route", route=two["id"], priority=0)
            held = d.call("set_route", route=two["id"], nodes=[
                {"stop": {"occurrence": occ, "frame": "Out2"}},
                {"via": {"occurrence": occ, "point_mm": mid}},
                {"stop": {"occurrence": occ, "frame": "In1"}}])
            rc = row(held, "route_clearance")
            expect(rc and rc["status"] == "fail" and "Hose 1" in rc["note"],
                   f"held through hose 1, its own answer fails the row: {rc}")
            solved = d.call("solve_assembly")
            expect(two["id"] in [f["id"] for f in
                                 solved.get("failing_routes", [])],
                   "solve_assembly lists it as failing")

            d.call("set_route", route=two["id"], priority=3,
                   bundled_with=[one["id"]])
            d.call("save_project", path=project)
            third = hose("Hose 3", "Out1", "In1", bundled_with=[one["id"]])
            d.call("remove_route", route=one["id"])
            listed = {r["id"]: r for r in d.call("list_routes")["routes"]}
            expect("bundled_with" not in listed[third["id"]],
                   "a removed route leaves no list naming it")
        with launch(binary) as app:
            d = app.client
            d.call("open_project", path=project)
            d.call("set_active_part", name="Car")
            routes = {r["name"]: r for r in d.call("list_routes")["routes"]}
            r = routes["Hose 2"]
            expect(r.get("priority") == 3 and
                   r.get("bundled_with") == [routes["Hose 1"]["id"]],
                   f"saved and opened, priority and bundle kept: {r}")


if __name__ == "__main__":
    main(sys.argv[1])
    print("route_pair_smoke: PASS")
