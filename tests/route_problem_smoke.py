#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A routing problem as a file over the RPC
(docs/assemblies/routing.md#a-problem-as-a-file).

- Two hoses past a post, the later off the earlier: export_route_problem
  writes each and both, and an instance with no project solves the folder to
  the digest the assembly's run has.
- Refused, writing nothing: no route, one named twice, one that is not
  there, a margin below 0, a folder that holds something else; solving a
  folder that is not there.
- Cancelled, neither answers and no folder is written.

Usage: route_problem_smoke.py <path-to-designer-binary>
"""
import contextlib
import os
import sys
import tempfile
import threading
import time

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
        "z_axis": list(z), "x_axis": [0, 0, 1],
        "route": {"bore_mm": 10.0}})


def build(d):
    """Two hoses that cross beside a post; answers their ids."""
    d.call("new_project")
    d.call("add_part", name="Ports")
    d.call("set_active_part", name="Ports")
    frame(d, "A1", [0, 0, 0], [1, 0, 0])
    frame(d, "A2", [400, 4, 0], [-1, 0, 0])
    frame(d, "B1", [60, -200, 6], [0, 1, 0])
    frame(d, "B2", [66, 200, 6], [0, -1, 0])
    d.call("add_part", name="Post")
    d.call("set_active_part", name="Post")
    base = d.call("add_feature", feature={
        "type": "Frame", "name": "Foot", "kind": "explicit",
        "origin": [210, 3, -60], "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]})
    d.call("add_feature", feature={
        "type": "Cylinder", "name": "Post", "on": {"feature_id": base["id"]},
        "radius": 12, "height": 120})
    d.call("add_assembly", name="Yard")
    d.call("set_active_part", name="Yard")
    ports = d.call("add_occurrence", part="Ports", fixed=True)["id"]
    d.call("add_occurrence", part="Post", fixed=True)
    ids = []
    for name, a, b in (("One", "A1", "A2"), ("Two", "B1", "B2")):
        r = d.call("add_route", kind="hose", name=name, od_mm=10.0,
                   wall_mm=2.0, min_bend_radius_mm=30.0, clearance_mm=5.0,
                   nodes=[{"stop": {"occurrence": ports, "frame": a}},
                          {"stop": {"occurrence": ports, "frame": b}}])
        ids.append(r["id"])
    return ids


def cancelled(d, port, method, **params):
    """`method` cancelled as its job runs: what it was refused with."""
    from lobole import Client
    out = {}

    def ask():
        out["why"] = refused(d, method, **params)
    t = threading.Thread(target=ask)
    t.start()
    with contextlib.closing(Client(port=port)) as other:
        while not any(j["kind"] == "route_problem"
                      for j in other.call("background_jobs")["jobs"]):
            if not t.is_alive():
                raise AssertionError(f"{method} answered before its job was "
                                     "seen")
            time.sleep(0.01)
        other.call("cancel_background_job", kind="route_problem")
    t.join()
    return out["why"]


def main(binary):
    with tempfile.TemporaryDirectory(prefix="lobole-routeproblem-") as tmp:
        both = os.path.join(tmp, "both")
        with launch(binary) as app:
            d = app.client
            one, two = build(d)
            got = d.call("export_route_problem", routes=[one, "Two"],
                         path=both)
            expect([r["id"] for r in got["routes"]] == [one, two]
                   and got["bodies"] == 1 and got["other_routes"] == 0,
                   "both hoses exported with the one body near them")
            alone = os.path.join(tmp, "alone")
            late = d.call("export_route_problem", routes=["Two"], path=alone)
            expect(late["other_routes"] == 1,
                   "the later hose alone carries the earlier one's run")
            digest = {r["id"]: r["digest"] for r in got["routes"]}
            expect(late["routes"][0]["digest"] == digest[two],
                   "a run has one digest whatever it is exported with")

            nowhere = os.path.join(tmp, "nowhere")
            for params, says in (
                    ({"routes": []}, "one route"),
                    ({"routes": [one, "One"]}, "named twice"),
                    ({"routes": ["Three"]}, "Three"),
                    ({"routes": [one], "margin_mm": -1}, "margin_mm")):
                why = refused(d, "export_route_problem", path=nowhere,
                              **params)
                expect(says in why, f"refused: {why}")
            expect(not os.path.exists(nowhere), "a refusal makes no folder")
            other = os.path.join(tmp, "other")
            os.mkdir(other)
            with open(os.path.join(other, "notes.txt"), "w") as f:
                f.write("mine\n")
            why = refused(d, "export_route_problem", routes=[one], path=other)
            expect("notes.txt" in why and os.listdir(other) == ["notes.txt"],
                   "a folder of something else is left as it is")
            project = os.path.join(tmp, "yard.lob")
            d.call("save_project", path=project)

        with launch(binary) as app:
            d = app.client
            for folder, ids in ((both, [one, two]), (alone, [two])):
                got = d.call("solve_route_problem", path=folder)
                expect([(r["id"], r["digest"]) for r in got["routes"]] ==
                       [(i, digest[i]) for i in ids],
                       "solved without the project to the same digests")
                expect(all(c["status"] == "pass" for r in got["routes"]
                           for c in r["checks"] if c["name"] == "clearance"),
                       "and clear")
            fixtures = os.path.join(HERE, "fixtures", "route_problems")
            for name in sorted(os.listdir(fixtures)):
                got = d.call("solve_route_problem",
                             path=os.path.join(fixtures, name))
                expect(all(r.get("digest") for r in got["routes"]),
                       f"the harness's {name} is of this build's form")
            expect("problem.json" in refused(d, "solve_route_problem",
                                             path=nowhere),
                   "a folder that is not there is refused")

        # a hold longer than the test: only the cancel ends the job
        with launch(binary, env={"LOBOLE_TEST_ROUTE_MS": "600000"}) as app:
            d = app.client
            why = cancelled(d, app.port, "solve_route_problem", path=both)
            expect("cancelled" in why, "a solve cancelled answers nothing")
            d.call("open_project", path=project)
            why = cancelled(d, app.port, "export_route_problem",
                            routes=[one, two], path=nowhere)
            expect("cancelled" in why and not os.path.exists(nowhere),
                   "an export cancelled writes nothing")
    print("route problem smoke: ok")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
