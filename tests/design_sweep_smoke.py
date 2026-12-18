#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The design sweep on a generator part, over the RPC
(docs/requirements/README.md#design-sweep).

The pan/tilt head's camera (generators/pantilt/build_tilt.py `camera`,
built alone over spec.py's variables) swept over `cam_d` from a quarter of
its value to its value. The grip stands `cam_d / 3` off the front and its
edges are filleted at `cam_grip_r`, which does not follow `cam_d`, so the
grip cannot take its fillet below cam_d = 6 * cam_grip_r: first_failure
brackets that value (read from the part, not written here) and names
"Grip edges"; refine narrows the bracket. The sweep changes nothing in the
document.

The async form is a job study_status follows; a second sweep while it runs
is refused naming it; cancel_study stops one between points and keeps the
points done; and a sweep whose client leaves is cancelled with it. An
optimize with `apply` whose project is edited while it searches keeps its
best point unapplied, saying the project changed. Each
point is held LOBOLE_TEST_SWEEP_MS so the job is still running when asked.

Usage: design_sweep_smoke.py <path-to-designer-binary>
"""
import os
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "generators", "pantilt"))
sys.path.insert(0, HERE)
from lobole.client import Client  # noqa: E402
from lobole.sdk import connect  # noqa: E402
from smoke_app import launch  # noqa: E402

HOLD_MS = 150
SCRATCH = tempfile.mkdtemp(prefix="design_sweep_smoke_")


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def build_camera(port):
    """spec.py's variables on a first part, then the camera, as
    build_tilt.py builds it."""
    # The generator makes its output directory on import; a test's goes in a
    # private one (as tests/generator_runs.py does), never the checkout's
    # scratch/, which a read-only source tree (CI's container mount) refuses.
    os.environ.setdefault("LOBOLE_SCRATCH", SCRATCH)
    import build_tilt
    import spec
    app = connect(port)
    app.new()
    first = app.part("spec")
    first.activate()
    S = spec.declare(app, first)
    part, _ = build_tilt.camera(app, S)
    return app, part.id


def wait_done(d, job, timeout=240.0):
    deadline = time.monotonic() + timeout
    while True:
        st = d.call("study_status", job=job)
        if not st.get("running"):
            return st
        expect(time.monotonic() < deadline, f"job {job} still running: {st}")
        time.sleep(0.1)


def test_optimize_cancel(d, cam_d):
    """Cancel an async optimize search while it runs (each point holds
    HOLD_MS): the answer is kept, marked cancelled, nothing applied, and
    nothing in the document moves."""
    first = d.call("optimize", **{
        "variables": [{"name": "cam_d", "min": 40.0, "max": cam_d}],
        "minimise": [{"expression": "cam_d"}],
        "max_evaluations": 30,
        "budget_s": 60.0,
        "apply": True,
        "async": True,
    })
    # The first answer is the plan: what it searches and how.
    expect(first["started"] is True and first["method"] == "lm" and
           [v["name"] for v in first["variables"]] == ["cam_d"], first)
    opt_job = first["job"]
    expect(d.call("optimize_result", job=opt_job).get("running") is True,
           "the search is running when it is asked about")
    d.call("cancel_study", job=opt_job)
    st = wait_done(d, opt_job)
    expect(st["outcome"] == "cancelled", st)
    kept = d.call("optimize_result", job=opt_job)
    expect(kept["cancelled"] is True and kept["stopped_by"] == "cancelled",
           kept)
    expect(kept.get("applied") is False and "cancelled" in
           kept.get("not_applied", ""), kept)


def test_optimize_overtaken(d, cam_d, low, req_id):
    """An optimize with apply searches copies: the model edited while it
    runs (another client, the GUI), the best point it found is for the
    model as it was, so it is kept unapplied, saying why, and nothing it
    searched is written."""
    first = d.call("optimize", **{
        "variables": [{"name": "cam_d", "min": low, "max": cam_d}],
        "satisfy": [req_id],
        "max_evaluations": 20,
        "budget_s": 60.0,
        "apply": True,
        "async": True,
    })
    opt_job = first["job"]
    expect(d.call("optimize_result", job=opt_job).get("running") is True,
           "the search is running when it is asked about")
    d.call("set_variable", name="overtaken_probe", expression="1",
           scope="project")
    expect(d.call("optimize_result", job=opt_job).get("running") is True,
           "the search ended before the edit: the test proves nothing")
    st = wait_done(d, opt_job)
    expect(st["outcome"] == "done", st)
    kept = d.call("optimize_result", job=opt_job)
    expect(kept.get("applied") is False and "changed" in
           kept.get("not_applied", ""), kept)
    now = {v["name"]: v["value"]
           for v in d.call("list_variables")["variables"]}
    expect(abs(now["cam_d"] - cam_d) < 1e-6, f"nothing written: {now}")
    d.call("undo")  # the probe


def main():
    binary = sys.argv[1]
    env = dict(os.environ, LOBOLE_TEST_SWEEP_MS=str(HOLD_MS))
    with launch(binary, env=env) as app:
        d = Client(app.port, timeout=600)
        sdk, camera = build_camera(app.port)
        values = {v["name"]: v for v in d.call("list_variables")["variables"]}
        cam_d = values["cam_d"]["value"]
        grip_r = values["cam_grip_r"]["value"]
        breaks = 6.0 * grip_r
        expect(cam_d / 4 < breaks < cam_d,
               f"the grip's fillet must break inside the range: cam_d "
               f"{cam_d}, 6 * cam_grip_r {breaks}")
        before = d.call("get_state")
        dirty = d.call("ping").get("dirty")
        doc_before = d.call("mass_properties", part=camera)["total"]

        # ---- Synchronous: parked on its job, answered with the table -----
        r = d.call("design_sweep",
                   variables=[{"name": "cam_d", "min": "cam_d / 4",
                               "max": "cam_d"}],
                   refine=3)
        expect(r["planned"] == 5 + 2 * 3 and r["cap"] == 64, r)
        expect([p["document"] for p in r["base"]["parts"]] == [camera],
               f"only the camera reads cam_d: {r['base']['parts']}")
        expect(r["base"]["ok"], f"the camera builds as it is: {r['base']}")
        below = r["first_failure"]["cam_d"]["below"]
        expect(below["failed"] < breaks <= below["last_ok"] + 1e-6,
               f"the bracket holds 6 * cam_grip_r = {breaks:.3f}: {below}")
        # Five samples over 56 mm, bisected three times: 14 mm / 8.
        expect(below["last_ok"] - below["failed"] <= (cam_d * 0.75) / 4 / 8
               + 1e-6, f"refine narrowed the bracket: {below}")
        expect("Grip edges" in below["why"], below)
        failing = [p for p in r["points"] if not p["ok"]]
        expect(failing and all(
            any(b["name"] == "Grip edges"
                for part in p["parts"] for b in part.get("broken", []))
            for p in failing), f"each failing point names the fillet: "
               f"{[p.get('why') for p in failing]}")
        expect("above" not in r["first_failure"]["cam_d"], r["first_failure"])
        res = d.call("design_sweep_result")
        expect(res["first_failure"] == r["first_failure"],
               "design_sweep_result answers the last sweep")
        # The document is as it was.
        after = d.call("get_state")
        expect(after.get("version") == before.get("version")
               and after["features"] == before["features"],
               "the sweep touched the document")
        now = {v["name"]: (v["expression"], v["value"])
               for v in d.call("list_variables")["variables"]}
        expect(now == {k: (v["expression"], v["value"])
                       for k, v in values.items()},
               "the sweep moved a variable")
        expect(d.call("mass_properties", part=camera)["total"]["volume_mm3"]
               == doc_before["volume_mm3"], "the camera's volume moved")
        expect(d.call("ping").get("dirty") == dirty,
               "the sweep made the project dirty")

        # ---- The SDK's form: a job, waited on, the same table ------------
        t = sdk.sweep({"cam_d": ("cam_d / 4", "cam_d")}, samples=3)
        expect(t["first_failure"]["cam_d"]["below"]["failed"] < breaks, t)

        # ---- Async: a job; a second is refused; cancel keeps the points --
        a = d.call("design_sweep", **{
            "variables": [{"name": "cam_d", "min": "cam_d / 4",
                           "max": "cam_d"}],
            "samples": 33, "max_points": 64, "async": True})
        job = a["job"]
        expect(a.get("started") and a["planned"] == 33, a)
        st = d.call("study_status", job=job)
        expect(st["running"] and st["kind"] == "design_sweep", st)
        try:
            d.call("design_sweep", variables=[{"name": "cam_d", "min": 50,
                                               "max": 60}])
            raise AssertionError("a second sweep was accepted")
        except RuntimeError as e:
            expect(f"already running (job {job})" in str(e), str(e))
        deadline = time.monotonic() + 120
        while d.call("design_sweep_result", job=job).get("fraction", 0) <= 0:
            expect(time.monotonic() < deadline, "no point was measured")
            time.sleep(0.05)
        d.call("cancel_study", job=job)
        st = wait_done(d, job)
        expect(st["outcome"] == "cancelled", st)
        kept = d.call("design_sweep_result", job=job)
        expect(kept["cancelled"] and 1 <= len(kept["points"]) < 33,
               f"cancel keeps the points done: {len(kept['points'])}")

        # ---- A sweep whose client leaves goes with it --------------------
        other = Client(app.port, timeout=60)
        gone = other.call("design_sweep", **{
            "variables": [{"name": "cam_d", "min": 50, "max": 75}],
            "samples": 20, "async": True})["job"]
        other.close()
        st = wait_done(d, gone)
        expect(st["outcome"] == "cancelled", f"the client left: {st}")
        # ...unless it asked to outlive it.
        other = Client(app.port, timeout=60)
        stays = other.call("design_sweep", **{
            "variables": [{"name": "cam_d", "min": 60, "max": 75}],
            "samples": 2, "async": True, "outlive_client": True})["job"]
        other.close()
        st = wait_done(d, stays)
        expect(st["outcome"] == "done", f"outlive_client: {st}")

        # ---- Optimize: RPC, SDK App.search, apply + undo, cancel ----------
        target_d = breaks + 8.0
        req_id = d.call("add_requirement", **{
            "name": "target cam diameter",
            "measure": {"kind": "expression", "expression": "cam_d"},
            "bound": {"kind": "within", "min": target_d - 0.5,
                      "max": target_d + 0.5},
        })["id"]
        opt_sdk = sdk.search(
            {"cam_d": (breaks + 1.0, cam_d)},
            satisfy=[req_id],
            max_evaluations=20,
            budget_s=60.0,
        )
        expect(opt_sdk["feasible"] is True, opt_sdk)
        expect(abs(opt_sdk["best"]["values"]["cam_d"] - target_d) <= 0.5,
               opt_sdk)
        # No mutation before apply:
        expect(d.call("list_variables")["variables"][0]["value"]
               == values[d.call("list_variables")["variables"][0]["name"]]["value"],
               "sdk.search mutated variables")

        applied = d.call("optimize", **{
            "variables": [{"name": "cam_d", "min": breaks + 1.0, "max": cam_d}],
            "satisfy": [req_id],
            "max_evaluations": 20,
            "budget_s": 60.0,
            "apply": True,
        })
        expect(applied["applied"] is True and applied["regen"]["ok"] is True,
               applied)
        cur_vars = {v["name"]: v["value"]
                    for v in d.call("list_variables")["variables"]}
        expect(abs(cur_vars["cam_d"] - target_d) <= 0.5, cur_vars)
        d.call("undo")
        restored = {v["name"]: v["value"]
                    for v in d.call("list_variables")["variables"]}
        expect(abs(restored["cam_d"] - cam_d) < 1e-6, restored)

        test_optimize_cancel(d, cam_d)
        test_optimize_overtaken(d, cam_d, breaks + 1.0, req_id)
        after_cancel = {v["name"]: v["value"]
                        for v in d.call("list_variables")["variables"]}
        expect(abs(after_cancel["cam_d"] - cam_d) < 1e-6, after_cancel)
    print("design_sweep_smoke: ok")
    return 0


if __name__ == "__main__":
    try:
        code = main()
    finally:
        shutil.rmtree(SCRATCH, ignore_errors=True)
    sys.exit(code)
