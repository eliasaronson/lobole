#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A route's turned stops over a motion, its direction advice, and routes
waiting for heavy feature builds, over the RPC.

docs/assemblies/routing.md#over-a-motion, #checks, #solving-off-the-frame.

- A hose whose port may swivel, from the ground to an arm that swings:
  `route_report {study, directions}` answers each pose's turned stop
  (`poses[].nodes`), held at one direction over the whole swing, and the
  advice per failing sample, built as the motion builds it.
- `directions` on a hard line says why there is no row.
- With a part a route's stop sits on still building a heavy feature
  (LOBOLE_TEST_HEAVY_FORCE and a held worker), a route edit, a route read
  and get_state of the route's part wait for it and answer the routes
  solved after it -- not the run from before -- and a move that could not
  solve them says so in its own answer (`routes_pending`).
- The same build holds nothing that does not read those routes: list_routes
  of an assembly whose routes do not touch the building part, get_state of
  an ordinary part and of that assembly's route part answer while it
  builds.

Usage: route_spans_smoke.py <path-to-designer-binary>
"""
import os
import shutil
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "python"))
from smoke_app import launch  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402
from lobole.client import Client  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def wait_for(cond, what, timeout=60.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        got = cond()
        if got:
            return got
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


class Call:
    """One RPC on its own thread, so the test can watch while it waits."""

    def __init__(self, client, method, params):
        self.result = None
        self.error = None

        def go():
            try:
                self.result = client.request(method, params, timeout=600)
            except Exception as e:  # noqa: BLE001 -- the message is the point
                self.error = str(e)

        self.thread = threading.Thread(target=go)
        self.thread.start()

    def join(self):
        self.thread.join(timeout=600)
        expect(not self.thread.is_alive(), "the call answered")
        return self


def frame(d, name, origin, z, x=(0, 0, 1)):
    d.call("add_feature", feature={
        "type": "Frame", "name": name, "kind": "explicit", "origin": origin,
        "z_axis": list(z), "x_axis": list(x), "route": {"bore_mm": 12.0}})


def over_a_motion(binary):
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        d.call("add_part", name="Ground")
        d.call("set_active_part", name="Ground")
        frame(d, "port", [0, 0, 0], [0, 0, 1], x=[1, 0, 0])
        d.call("add_part", name="Arm")
        d.call("set_active_part", name="Arm")
        frame(d, "tip", [120, 0, 40], [-1, 0, 0])
        d.call("add_assembly", name="Rig")
        d.call("set_active_part", name="Rig")
        ground = d.call("add_occurrence", part="Ground", fixed=True)["id"]
        arm = d.call("add_occurrence", part="Arm")["id"]
        axle = d.call("add_mate", type="revolute", name="axle",
                      a={"occurrence": ground, "origin": True},
                      b={"occurrence": arm, "origin": True},
                      flipped=False)["id"]
        hose = d.call("add_route", kind="hose", name="Hose", od_mm=10.0,
                      wall_mm=2.0, min_bend_radius_mm=60.0, slack_pct=10.0,
                      nodes=[{"stop": {"occurrence": ground, "frame": "port",
                                       "swivel_deg": 30.0}},
                             {"stop": {"occurrence": arm, "frame": "tip"}}])
        turned = hose["nodes"][0]
        expect(turned.get("swivel_deg") == 30.0 and "turned_deg" in turned,
               f"the stop answers its swivel and its turn: {turned}")
        sid = d.call("add_motion_study", driver=axle, **{"from": 0}, to=120,
                     samples=7, name="swing")["id"]
        d.call("run_motion_study", study=sid)
        rep = d.call("route_report", route="Hose", study=sid,
                     directions=True)["routes"][0]
        poses = rep["poses"]
        expect(len(poses) == 7, f"a pose per sample: {len(poses)}")
        held = [p["nodes"][0] for p in poses if p.get("built")]
        expect(held and all(len(p.get("nodes", [])) == 1 for p in poses
                            if p.get("built")),
               "each pose answers the turned stop")
        z0, deg0 = held[0]["z"], held[0]["turned_deg"]
        expect(all(h["id"] == 1 and h["turned_deg"] == deg0 and
                   max(abs(a - b) for a, b in zip(h["z"], z0)) < 1e-9
                   for h in held),
               f"held at one direction over the swing ({deg0} degrees)")
        expect(deg0 <= 30.0 + 1e-6, f"within its cone: {deg0}")
        failing = {c["sample"] for c in rep["checks"]
                   if c["name"] in ("bend_radius", "builds") and
                   c["status"] == "fail" and "sample" in c}
        rows = rep.get("directions")
        expect(rows is not None, "directions answered over the motion")
        expect(all(r.get("sample") in failing for r in rows),
               f"each row at a sample that fails: {rows} vs {failing}")
        expect(rows or rep.get("directions_note"),
               f"no row says why: {rep.get('directions_note')}")
        for r in rows:
            expect(0.0 < r["angle_deg"] <= 90.0 + 1e-6,
                   f"a turn within 90 degrees: {r}")

        line = d.call("add_route", kind="rigid", name="Line", od_mm=6.0,
                      wall_mm=1.0, min_bend_radius_mm=12.0,
                      nodes=[{"stop": {"occurrence": ground,
                                       "frame": "port"}},
                             {"via": {"occurrence": ground,
                                      "point_mm": [0, 0, 80]}},
                             {"stop": {"occurrence": arm, "frame": "tip"}}])
        lr = d.call("route_report", route=line["id"],
                    directions=True)["routes"][0]
        expect(lr["directions"] == [] and
               "hard line" in lr.get("directions_note", ""),
               f"a hard line says why it is advised nothing: {lr}")


def feature_jobs(c):
    return [j for j in c.call("background_jobs")["jobs"]
            if j["kind"] == "feature"]


def waits_for_builds(binary):
    env = dict(os.environ)
    env["LOBOLE_TEST_HEAVY_FORCE"] = "1"
    with tempfile.TemporaryDirectory(prefix="lobole-routewait-") as tmp:
        project = os.path.join(tmp, "rig.lob")
        env["LOBOLE_TEST_HEAVY_DELAY_MS"] = "0"
        with launch(binary, env=env) as app:
            d = app.client
            d.call("new_project")
            d.call("add_part", name="Ports")
            d.call("set_active_part", name="Ports")
            frame(d, "a", [0, 0, 0], [1, 0, 0])
            frame(d, "b", [0, 0, 0], [-1, 0, 0])
            d.call("add_part", name="Heavy")
            d.call("set_active_part", name="Heavy")
            frame(d, "c", [0, 15, 10], [-1, 0, 0])
            blk = box(d, [0, 0, 0], [40, 30, 20], name="Block")["id"]
            cylinder(d, [20, 15, -1], "z", 5.0, 22.0, name="Bore",
                     mode="cut")
            m = d.call("query_geometry", element_type="face",
                       on_point=[25, 15, 10], max_distance=0.05,
                       max_results=5)["matches"]
            d.call("add_feature", feature={
                "type": "DeleteFace", "name": "Fill", "body_id": blk,
                "faces": [{"feature_id": blk, "element": m[0]["element"]}]})
            # Run: the hose's far stop sits on the part that builds.
            d.call("add_assembly", name="Run")
            d.call("set_active_part", name="Run")
            pa = d.call("add_occurrence", part="Ports", fixed=True)["id"]
            ph = d.call("add_occurrence", part="Heavy", fixed=True,
                        transform={"position": [300, 100, 0],
                                   "orientation": [0, 0, 0, 1]})["id"]
            d.call("add_route", kind="hose", name="Hose", od_mm=8.0,
                   wall_mm=1.5, min_bend_radius_mm=30.0, slack_pct=5.0,
                   nodes=[{"stop": {"occurrence": pa, "frame": "a"}},
                          {"stop": {"occurrence": ph, "frame": "c"}}])
            # Free: the part that builds is placed, but no route reads it.
            d.call("add_assembly", name="Free")
            d.call("set_active_part", name="Free")
            fa = d.call("add_occurrence", part="Ports", fixed=True)["id"]
            fb = d.call("add_occurrence", part="Ports", fixed=True,
                        transform={"position": [300, 100, 0],
                                   "orientation": [0, 0, 0, 1]})["id"]
            d.call("add_occurrence", part="Heavy", fixed=True,
                   transform={"position": [100, -200, 0],
                              "orientation": [0, 0, 0, 1]})
            d.call("add_route", kind="hose", name="Loose", od_mm=8.0,
                   wall_mm=1.5, min_bend_radius_mm=30.0, slack_pct=5.0,
                   nodes=[{"stop": {"occurrence": fa, "frame": "a"}},
                          {"stop": {"occurrence": fb, "frame": "b"}}])
            d.call("save_project", path=project)
        # the heavy feature rebuilt on open, its worker held
        for root, dirs, _ in os.walk(project):
            for name in dirs:
                if name == "geometry":
                    shutil.rmtree(os.path.join(root, name))
        env["LOBOLE_TEST_HEAVY_DELAY_MS"] = "4000"
        with launch(binary, env=env) as app:
            d = app.client
            other = Client.wait_for(app.port)
            opening = Call(d, "open_project", {"path": project})
            wait_for(lambda: feature_jobs(other), "the rebuild's job")
            other.call("set_active_part", name="Run")
            ph = [o for o in other.call("list_occurrences")["occurrences"]
                  if o["name"].startswith("Heavy")][0]["id"]
            moved = other.call("set_occurrence_transform", occurrence=ph,
                               transform={"position": [300, 160, 0],
                                          "orientation": [0, 0, 0, 1]})
            building = bool(feature_jobs(other))
            if building:
                expect("routes_pending" in moved.get("solve", moved) or
                       "routes_pending" in moved,
                       f"the move says its routes wait: {moved}")
            listed = other.call("list_routes")["routes"][0]
            expect(not feature_jobs(other),
                   "list_routes answered once the build landed")
            opening.join()
            expect(opening.error is None, f"open: {opening.error}")
            fresh = other.call("route_report", route="Hose")["routes"][0]
            expect(abs(listed["length_mm"] - fresh["length_mm"]) < 1e-9,
                   f"list_routes answered the run after the move "
                   f"({listed['length_mm']} vs {fresh['length_mm']})")
            other.close()

        # A route edit while it builds: waits, and answers the run it made.
        with launch(binary, env=env) as app:
            d = app.client
            other = Client.wait_for(app.port)
            opening = Call(d, "open_project", {"path": project})
            wait_for(lambda: feature_jobs(other), "the rebuild's job")
            other.call("set_active_part", name="Run")
            edited = other.call("set_route", route="Hose", slack_pct=15.0)
            expect(not feature_jobs(other),
                   "set_route answered once the build landed")
            expect(edited.get("length_mm") and not edited.get("error"),
                   f"with the run it made: {edited.get('length_mm')}")
            opening.join()
            expect(opening.error is None, f"open: {opening.error}")
            fresh = other.call("route_report", route="Hose")["routes"][0]
            expect(abs(edited["length_mm"] - fresh["length_mm"]) < 1e-9,
                   f"the edit's answer is the route as solved "
                   f"({edited['length_mm']} vs {fresh['length_mm']})")
            other.close()

        # Reads of routes the build does not touch answer while it builds;
        # get_state of the route part of one it does waits for it.
        with launch(binary, env=env) as app:
            d = app.client
            other = Client.wait_for(app.port)
            opening = Call(d, "open_project", {"path": project})
            wait_for(lambda: feature_jobs(other), "the rebuild's job")
            other.call("set_active_part", name="Free")
            loose = other.call("list_routes")["routes"][0]
            expect(feature_jobs(other) and loose.get("length_mm"),
                   "list_routes of routes the build does not touch answered "
                   "while it builds")
            other.call("get_state", part="Ports")
            other.call("get_state", part="Loose")
            expect(feature_jobs(other),
                   "get_state of a part and of an untouched route's part "
                   "answered while it builds")
            hose = other.call("get_state", part="Hose")
            expect(not feature_jobs(other) and hose["bodies"],
                   "get_state of the touched route's part answered once "
                   "the build landed")
            opening.join()
            expect(opening.error is None, f"open: {opening.error}")
            other.close()


def main():
    binary = sys.argv[1]
    over_a_motion(binary)
    waits_for_builds(binary)
    print("route_spans_smoke: ok")


if __name__ == "__main__":
    main()
