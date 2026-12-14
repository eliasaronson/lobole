#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Clearance over a motion through a flexible placement, over RPC
(docs/assemblies/README.md#nearest-approach-over-a-motion).

A wheel corner -- a knuckle and a wheel heaving on a slider -- placed
FLEXIBLE under a wall, beside a rack on a revolute: a study heaves the wheel
while it HOLDS the rack at 30 degrees; motion_clearance names the wheel and
the wall at the closed-form gap; a clearance requirement over two studies
reads the worst and names its study; a motion_clearance requirement fails
its bound; motion_value reads the wheel by path; a free part of the corner
fastened from the parent to the rack is lifted and turns with it; and what
must be refused is, naming why.

Usage: motion_clearance_flexible_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile
import threading
import time

import lobole.sdk as sdk  # noqa: E402
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(fn, needle, what):
    try:
        fn()
    except Exception as e:  # noqa: BLE001 - the refusal text is the test
        expect(needle in str(e), f"{what} refused naming '{needle}': {e}")
        return
    raise AssertionError(f"{what} was accepted")


def block(app, name, lo, size):
    p = app.part(name)
    p.box(p.datum_plane("xy", lo[2]), width=size[0], depth=size[1],
          height=size[2], at=(lo[0], lo[1]), centered=False)
    return p


def main():
    binary = sys.argv[1]
    tmp = tempfile.mkdtemp(prefix="designer_motion_clearance_")
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    # Every job lands no sooner than 300 ms after it starts, so the one the
    # cancel below reads is still there when it looks (as the GUI suite's
    # slow-job runs do: docs/ui/testing.md).
    proc = launch_app(binary, extra_args=("--gui-test-job-latency-ms", "300"),
                      env=env)
    try:
        app = sdk.App(Client.wait_for(proc.port))
        app.new()
        knuckle = block(app, "knuckle", (20, -5, -5), (10, 10, 10))
        wheel = block(app, "wheel", (-5, -5, -5), (10, 10, 10))
        wheel.cylinder(wheel.datum_plane("xy", -5), d=3.4, height=10,
                       at=(0, 0), mode="cut", name="bore")
        rack = block(app, "rack", (0, -1, -1), (20, 2, 2))
        wall = block(app, "wall", (-10, -10, 0), (20, 20, 4))
        clip = block(app, "clip", (-1, -1, -1), (2, 2, 2))
        frame = block(app, "frame", (-3, -3, -30), (6, 6, 6))

        corner = app.assembly("corner")
        ko = corner.place(knuckle, fixed=True, name="knuckle")
        wo = corner.place(wheel, name="wheel")
        co = corner.place(clip, at=(0, 40, 0), name="clip")
        heave = corner.slider(ko, wo, name="heave")

        car = app.assembly("car")
        fo = car.place(frame, fixed=True, name="frame")
        ro = car.place(rack, name="rack")
        steer = car.revolute(fo, ro, name="steer")
        wl = car.place(wall, at=(100, 0, 40), fixed=True, name="wall")
        unit = car.place(corner, at=(100, 0, 0), fixed=True, flexible=True,
                         name="corner")

        # A study that heaves the wheel and holds the rack at 30 degrees.
        s1 = car.motion(unit.mate(heave), dof="offset", **{"from": 0.0},
                        to=20.0, samples=5, check_clash=False,
                        holds=[{"mate": steer["id"], "value_deg": 30.0}])
        held = s1.get("holds") or [{}]
        expect(len(held) == 1 and held[0].get("mate") == steer["id"] and
               abs(held[0].get("value_deg", 0.0) - 30.0) < 1e-9,
               f"the study states its hold ({s1})")
        run = app.run_motion_study(study=s1["id"], include_poses=True)
        rack_pose = next(p for p in run["samples"][2]["poses"]
                         if p.get("occurrence") == ro.id)
        x = rack_pose["matrix"][0] if "matrix" in rack_pose else None
        steer_row = next(m for m in run["samples"][2]["mates"]
                         if m.get("mate", m.get("id")) == steer["id"])
        expect(abs(steer_row["rotation_deg"] - 30.0) < 1e-3,
               f"the rack is held at 30 degrees while the wheel heaves "
               f"({steer_row}, {x})")
        mates = {m["id"]: m for m in app.list_mates()["mates"]}
        expect(abs(mates[steer["id"]].get("rotation_deg", 0.0)) < 1e-6,
               "the document's rack is where it was")

        # The nearest approach over the motion: the wheel's top (5 + 20)
        # under the wall's underside (40).
        near = app.call("motion_clearance", study=s1["id"], within_mm=50.0,
                        of=[unit.id], against=[wl.id], mode="exact")
        first = near["pairs"][0]
        expect(abs(first["gap_mm"] - 15.0) < 1e-3 and first["sample"] == 4
               and abs(first["driver_mm"] - 20.0) < 1e-6,
               f"motion_clearance: the wheel comes within 15 mm at full "
               f"heave ({first})")
        expect(first["a_name"].endswith("wheel") or
               first["b_name"].endswith("wheel"),
               "and names the wheel inside the corner")
        expect(near["pairs_rigid"] >= 1,
               "the knuckle, rigid to the wall, is not measured")

        # A second study heaves further; a clearance over both reads the
        # worst and names it.
        s2 = car.motion(unit.mate(heave), dof="offset", **{"from": 0.0},
                        to=25.0, samples=6, check_clash=False)
        req = app.call("add_requirement", name="wheel under wall",
                       measure={"kind": "clearance", "document": car.id,
                                "a": f"{unit.id}/{wo.id}", "b": wl.id,
                                "mode": "exact",
                                "studies": [s1["id"], s2["id"]]},
                       bound={"kind": "at_least", "value": 5.0})["id"]
        row = app.call("check_requirements", ids=[req])["requirements"][0]
        expect(abs(row["value"] - 10.0) < 1e-3 and
               row["detail"].get("smallest_at_study") == s2["id"],
               f"a clearance over two studies is the worst, at its study "
               f"({row})")
        near_req = app.call(
            "add_requirement", name="nothing near the wheel",
            measure={"kind": "motion_clearance", "document": car.id,
                     "studies": [s1["id"], s2["id"]], "within_mm": 50.0,
                     "of": [f"{unit.id}/{wo.id}"]},
            bound={"kind": "at_least", "value": 12.0})["id"]
        row = app.call("check_requirements", ids=[near_req])["requirements"][0]
        expect(row["state"] == "fail" and abs(row.get("value", -1) - 10.0) < 0.5,
               f"a motion_clearance requirement fails its bound ({row})")

        # motion_value through the path.
        mv = app.call("motion_value", study=s1["id"],
                      reading={"quantity": "position", "along": [0, 0, 1],
                               "a": {"path": [unit.id, wo.id],
                                     "point_mm": [0, 0, 0]}},
                      take="max")
        expect(abs(mv["value"] - 20.0) < 1e-3,
               f"motion_value reads the wheel's centre by path ({mv})")

        # A free part of the corner, fastened from the parent to the rack,
        # is lifted out and placed there.
        car.activate()
        app.call("add_mate", type="fastened",
                 a={"occurrence": ro.id, "origin": True},
                 b={"occurrence": unit.id, "inner_path": [co.id],
                    "origin": True},
                 name="clip on rack")
        solved = car.solve()
        rows = solved.get("flexible", [])
        expect(rows and rows[0].get("lifted") == [co.id],
               f"solve_assembly lists the clip as lifted ({rows})")
        f = app.frame(occurrence=f"{unit.id}/{co.id}")
        expect(math.dist(f["origin"], [0, 0, 0]) < 1e-6,
               f"the clip sits on the rack, not in the corner ({f})")

        # A screw fitted from the car into the wheel's bore rides on the
        # wheel: it heaves with it at every sample.
        fit = app.call("fit_fastener", size="M3",
                       through={"occurrence": unit.id, "inner_path": [wo.id],
                                "at_mm": [100, 0, 5], "direction": [0, 0, -1]})
        screw = fit["fits"][0]["placed"][0] if "fits" in fit else \
            fit["placed"][0]
        run = app.run_motion_study(study=s1["id"], include_poses=True)
        zs = [next(p["position"][2] for p in sm["poses"]
                   if p.get("occurrence") == screw)
              for sm in run["samples"]]
        expect(abs((zs[-1] - zs[0]) - 20.0) < 1e-6,
               f"a screw seated in the moving wheel heaves with it ({zs})")

        # motion_clearance is a job: a study never run is run first, off
        # the frame, and the call answers when the measure lands.
        s3 = car.motion(unit.mate(heave), dof="offset", **{"from": 0.0},
                        to=10.0, samples=3, check_clash=False)
        near = app.call("motion_clearance", study=s3["id"], within_mm=50.0,
                        of=[unit.id], against=[wl.id], mode="exact")
        expect(abs(near["pairs"][0]["gap_mm"] - 25.0) < 1e-3,
               f"a study never run is run first and measured ({near})")
        status = app.call("motion_status", study=s3["id"])
        expect(status.get("has_result"),
               f"and its run is kept as the study's ({status})")

        # ...listed while the call waits, and cancelled: refused, saying so.
        slow = car.motion(unit.mate(heave), dof="offset", **{"from": 0.0},
                          to=20.0, samples=5, check_clash=False)
        other = Client.wait_for(proc.port)
        out = {}

        def go():
            try:
                out["answer"] = app.call("motion_clearance",
                                         study=slow["id"], within_mm=50.0,
                                         of=[unit.id])
            except Exception as e:  # noqa: BLE001 -- read for its words
                out["error"] = str(e)

        worker = threading.Thread(target=go)
        worker.start()
        job, deadline = None, time.time() + 60
        while job is None:
            job = next((x for x in other.call("background_jobs")["jobs"]
                        if x["kind"] == "motion_clearance"), None)
            if job is None:
                expect(worker.is_alive() and time.time() < deadline,
                       f"no motion_clearance job while the call waited: "
                       f"{out}")
                time.sleep(0.02)
        expect(job["cancellable"] is True, job)
        asked = other.call("cancel_background_job", kind="motion_clearance")
        expect(asked.get("asked", 0) >= 1, asked)
        worker.join(120)
        expect(not worker.is_alive(), "the cancelled call never answered")
        expect("cancelled" in out.get("error", ""), out)
        other.close()

        # Refusals.
        refused(lambda: app.call("set_motion_study", study=s1["id"],
                                 holds=[{"mate": heave["id"],
                                         "path": [unit.id],
                                         "value_mm": 1.0}]),
                "driver", "a hold on the driver")
        refused(lambda: app.call("set_motion_study", study=s1["id"],
                                 holds=[{"mate": steer["id"],
                                         "value_mm": 1.0}]),
                "no offset", "a hold of a DOF the mate does not have")
        refused(lambda: app.call("set_motion_study", study=s1["id"],
                                 holds=[{"mate": steer["id"],
                                         "value_deg": 1.0,
                                         "value_mm": 1.0}]),
                "ONE of", "a hold with two values")
        refused(lambda: app.call("motion_clearance", study=987654,
                                 within_mm=5.0),
                "987654", "motion_clearance over a study it does not have")
        refused(lambda: app.call("motion_clearance", study=s1["id"],
                                 within_mm=5.0, of=[f"{unit.id}/987654"]),
                "987654", "motion_clearance of a chain that does not resolve")
        refused(lambda: app.call(
            "add_requirement", name="both",
            measure={"kind": "clearance", "document": car.id,
                     "a": wl.id, "b": ro.id, "motion_study": s1["id"],
                     "studies": [s1["id"]]},
            bound={"kind": "at_least", "value": 1.0}),
            "studies", "motion_study and studies together")
        print("motion clearance flexible smoke: passed")
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            proc.kill()


if __name__ == "__main__":
    main()
