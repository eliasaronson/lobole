#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A clear path proposed for a hose, and accepted, over the RPC
(docs/assemblies/routing.md#a-proposed-path).

- A wall with one hole to the side: the solve alone does not clear it,
  propose_route's vias do, and the document is as it was.
- Its nodes given to set_route give the run it judged, in one undo step; one
  undo takes them back.
- The SDK's Route.propose answers the same.
- A wall with no hole: no_path, with the wall named and where.
- Refused: no route, one twice, one unknown, one that states no clearance, a
  hard line, max_vias 0, budget_s 0. A budget met is said. Cancelled, it
  answers nothing.

Usage: route_propose_smoke.py <path-to-designer-binary>
"""
import contextlib
import importlib.util
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(ROOT, "python")]
from smoke_app import launch  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "route_problem_fixtures",
    os.path.join(ROOT, "tools", "route-problem-fixtures.py"))
fixtures = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(fixtures)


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


def revision(d):
    return d.call("list_occurrences")["revision"]


def clear(route):
    return all(c["status"] == "pass" for c in route["checks"]
               if c["name"] in ("clearance", "bend_radius",
                                "route_clearance"))


def accepted(d, port, hose):
    before = revision(d)
    was = d.call("list_routes")["routes"][0]
    expect(not clear(was), "the solve alone does not clear the wall")
    got = d.call("propose_route", routes=[hose])["routes"][0]
    expect(revision(d) == before
           and d.call("list_routes")["routes"][0] == was,
           "proposing changes nothing")
    expect(got["status"] == "clear" and got["run"]["clear"]
           and not got["run"]["tight"] and got["vias_now"] == 0
           and 1 <= len(got["vias_at_mm"]) <= 2,
           f"a clear path through {len(got['vias_at_mm'])} via point(s)")
    expect(not got["without_vias"]["clear"]
           and got["without_vias"]["tight"][0]["check"] == "clearance",
           "beside what the stops alone give, and where that is tight")
    now = d.call("set_route", route=hose, nodes=got["nodes"])
    expect(clear(now)
           and now["length_mm"] == got["run"]["length_mm"]
           and now["min_radius_mm"] == got["run"]["min_radius_mm"],
           "its nodes given to set_route give the run it judged")
    from lobole import connect
    from lobole.sdk import Route
    with contextlib.closing(connect(port=port)) as app:
        again = Route(app.assembly("Scene", create=False),
                      now).propose()["routes"][0]
        expect(again["vias_now"] == len(got["vias_at_mm"])
               and again["vias_at_mm"] == got["vias_at_mm"],
               "the SDK asks the same, whatever vias the route has now")
    d.call("undo")
    expect(d.call("list_routes")["routes"][0]["nodes"] == was["nodes"],
           "one undo takes them back")


def closed(d):
    hose = fixtures.scene(
        d, {"A1": ([0, 0, 0], [1, 0, 0]), "A2": ([400, 0, 0], [-1, 0, 0])},
        [("Wall", [200, 0, -900],
          {"type": "Box", "width": 6, "depth": 1800, "height": 1800})],
        [("Shut", "A1", "A2")])[0]
    got = d.call("propose_route", routes=["Shut"])["routes"][0]
    expect(got["status"] == "no_path" and not got["run"]["clear"],
           "a wall with no hole: no path")
    b = got["blocked"][0]
    expect("Bodies" in b["body"] and abs(b["at_mm"][0] - 200) < 40
           and b["need_mm"] > b["gap_mm"],
           f"closed by {b['body']} at {b['at_mm']}")
    return hose


def refusals(d, hose):
    before = revision(d)
    for params, says in (
            ({"routes": []}, "one route"),
            ({"routes": [hose, "Shut"]}, "named twice"),
            ({"routes": ["Nobody"]}, "Nobody"),
            ({"routes": [hose], "max_vias": 0}, "max_vias"),
            ({"routes": [hose], "budget_s": 0}, "budget_s")):
        why = refused(d, "propose_route", **params)
        expect(says in why, f"refused: {why}")
    expect(revision(d) == before, "and nothing changed")
    got = d.call("propose_route", routes=[hose], budget_s=1e-3)
    expect("s are spent" in got["routes"][0]["stopped"],
           f"a budget met is said: {got['routes'][0]['stopped']}")
    ends = [{"stop": {"occurrence": n["occurrence"], "frame": n["frame"]}}
            for n in d.call("list_routes")["routes"][0]["nodes"]]
    bare = d.call("add_route", kind="hose", name="Bare", od_mm=10.0,
                  wall_mm=2.0, min_bend_radius_mm=30.0, nodes=ends)["id"]
    why = refused(d, "propose_route", routes=[bare])
    expect("clearance_mm" in why, f"refused: {why}")
    ends[1:1] = [{"via": {"occurrence": ends[0]["stop"]["occurrence"],
                          "point_mm": [200, 0, 0]}}]
    hard = d.call("add_route", kind="rigid", name="Line", od_mm=10.0,
                  wall_mm=2.0, min_bend_radius_mm=20.0, clearance_mm=5.0,
                  nodes=ends)["id"]
    why = refused(d, "propose_route", routes=[hard])
    expect("hard line" in why, f"refused: {why}")


def cancelled(binary):
    # a hold longer than the test: only the cancel ends the job
    with launch(binary, env={"LOBOLE_TEST_ROUTE_MS": "0"}) as app:
        hose = fixtures.wall(app.client)[0]
        path = os.path.join(app.tmp, "held.lob")
        app.client.call("save_project", path=path)
        with launch(binary, env={"LOBOLE_TEST_ROUTE_MS": "600000"}) as held:
            d = held.client
            d.call("open_project", path=path)
            out = {}

            def ask():
                out["why"] = refused(d, "propose_route", routes=[hose])
            t = threading.Thread(target=ask)
            t.start()
            from lobole import Client
            with contextlib.closing(Client(port=held.port)) as other:
                while not any(j["kind"] == "route_propose" for j in
                              other.call("background_jobs")["jobs"]):
                    if not t.is_alive():
                        raise AssertionError("it answered before its job was "
                                             "seen")
                    time.sleep(0.01)
                other.call("cancel_background_job", kind="route_propose")
            t.join()
            expect("cancelled" in out["why"],
                   f"cancelled, it answers nothing: {out['why']}")


def main(binary):
    with launch(binary) as app:
        d = app.client
        accepted(d, app.port, fixtures.wall(d)[0])
        refusals(d, closed(d))
    cancelled(binary)
    print("route propose smoke: ok")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
