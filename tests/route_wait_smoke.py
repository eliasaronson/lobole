#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A call arriving while routes solve off the frame waits PARKED, not on the
frame (docs/architecture.md#requests-that-wait,
docs/assemblies/routing.md#solving-off-the-frame).

A person's open (here the windowed app's startup file) leaves the routes
whose saved runs are stale to a `route` job. Every RPC but four lands the
job first, and landing joined its worker on the main thread: on the FS car
a call that arrived after the open held the frame for the whole solve.

The job is held (LOBOLE_TEST_ROUTE_MS) and a `list_routes` sent while it
runs. A COST check, by count rather than by clock: the main thread answers
a second connection's pings while the call waits (a joined worker answered
none), and the call's answer is about the routes as the job solved them.

Usage: route_wait_smoke.py <path-to-designer-binary>
"""
import glob
import os
import shutil
import socket
import json
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402

HOLD_MS = 3000


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def build(d, path):
    """Two frames on a part, an assembly placing it, a hose between them."""
    d.call("new_project")
    d.call("add_part", name="Ports")
    d.call("set_active_part", name="Ports")
    for name, o, z in (("a", [0, 0, 0], [1, 0, 0]),
                       ("b", [300, 0, 0], [-1, 0, 0])):
        d.call("add_feature", feature={
            "type": "Frame", "name": name, "kind": "explicit", "origin": o,
            "z_axis": z, "x_axis": [0, 0, 1], "route": {"bore_mm": 12.0}})
    d.call("add_assembly", name="Run")
    d.call("set_active_part", name="Run")
    po = d.call("add_occurrence", part="Ports", fixed=True)["id"]
    d.call("add_route", kind="hose", name="Hose", od_mm=10.0, wall_mm=2.0,
           min_bend_radius_mm=30.0,
           nodes=[{"stop": {"occurrence": po, "frame": "a"}},
                  {"stop": {"occurrence": po, "frame": "b"}}])
    d.call("save_project", path=path)


def rpc(sock_file, sock, n, method, params=None):
    sock.sendall((json.dumps({"id": n, "method": method,
                              "params": params or {}}) + "\n").encode())
    return json.loads(sock_file.readline())


def main():
    binary = sys.argv[1]
    root = tempfile.mkdtemp(prefix="lobole_route_wait_")
    path = os.path.join(root, "routes.lob")
    try:
        with launch(binary) as app:
            build(app.client, path)
        # Every saved run forgotten: the open finds the route stale and
        # leaves it to the job.
        doomed = glob.glob(os.path.join(path, "**", "*.solution.*"),
                           recursive=True)
        expect(doomed, f"the project keeps its route's run ({len(doomed)} "
                       "files)")
        for f in doomed:
            os.remove(f)

        env = dict(os.environ, LOBOLE_TEST_ROUTE_MS=str(HOLD_MS))
        env.pop("WAYLAND_DISPLAY", None)
        with launch(binary, extra_args=["--hidden", path], env=env,
                    headless=False) as app:
            d = app.client
            deadline = time.time() + 60
            while time.time() < deadline:
                jobs = d.call("background_jobs").get("jobs", [])
                if any(j.get("kind") == "route" for j in jobs):
                    break
                time.sleep(0.05)
            else:
                raise AssertionError("no `route` job after the open: "
                                     + json.dumps(d.call("background_jobs")))
            print("  the route job runs, held", HOLD_MS, "ms", flush=True)

            answer = {}

            def waiter():
                s = socket.create_connection(("127.0.0.1", app.port), 30)
                s.settimeout(60)
                t0 = time.time()
                answer["reply"] = rpc(s.makefile("r"), s, 1, "list_routes")
                answer["seconds"] = time.time() - t0
                s.close()

            t = threading.Thread(target=waiter)
            t.start()
            pings = 0
            p = socket.create_connection(("127.0.0.1", app.port), 30)
            p.settimeout(60)
            pf = p.makefile("r")
            n = 0
            while t.is_alive():
                n += 1
                if "result" in rpc(pf, p, n, "ping") and t.is_alive():
                    pings += 1
                time.sleep(0.05)
            p.close()
            t.join()
            reply = answer["reply"]
            print(f"  list_routes answered after {answer['seconds']:.2f} s; "
                  f"{pings} pings answered meanwhile", flush=True)
            expect("result" in reply, f"list_routes answered: {reply}")
            routes = reply["result"]["routes"]
            expect(routes and not routes[0].get("error"),
                   f"about the route as the job solved it: {routes}")
            expect(pings >= 5,
                   f"the frame answered pings while the call waited "
                   f"({pings}; a call joining the job holds them all)")
    finally:
        shutil.rmtree(root, ignore_errors=True)
    print("route_wait_smoke: ok")


if __name__ == "__main__":
    main()
