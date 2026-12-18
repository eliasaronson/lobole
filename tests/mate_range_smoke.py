#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A mate's range from where the parts first collide, over the RPC, headless
(docs/assemblies/README.md#finding-a-mates-range): a door on a hinge swung
both ways into a post; the found ends checked by `interference` (clear at
the limit, a clash just past it); the query changing nothing; `apply` with
a margin as one undo step; a cancel, which writes nothing; a second search
while one runs, refused (a batch's too); a search overtaken by an edit,
whose apply is refused writing nothing; and the refusals -- an unknown
mate, a fastened,
a ball and a planar mate, a cylindrical without its dof, a step or margin in
the other DOF's unit, a margin without apply.
"""
import os
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needles, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        for needle in needles:
            expect(needle in str(e), f"{method} refused, but not naming "
                   f"'{needle}': {e}")
        return str(e)
    raise AssertionError(f"{method} was accepted: {kw}")


def origin_mate(d, kind, a, b, **kw):
    return d.call("add_mate", type=kind,
                  a={"occurrence": a, "origin": True},
                  b={"occurrence": b, "origin": True},
                  flipped=False, **kw)["id"]


def mate(d, mid):
    return next(m for m in d.call("list_mates")["mates"] if m["id"] == mid)


def clash(d, a, b):
    return d.call("interference", a=a, b=b)["clash"]


def cancel_mate_range(d, port, h):
    """A search on a hair-fine step runs for minutes; cancelling its
    `mate_range` job stops it, the waiting call is refused saying so, the
    job is reaped, and its `apply` wrote nothing."""
    other = Client.wait_for(port)
    out = {}

    def go():
        try:
            out["answer"] = d.call("mate_range", mate=h, step_deg=0.0005,
                                   apply=True)
        except Exception as e:  # noqa: BLE001 -- the refusal is the point
            out["error"] = str(e)

    worker = threading.Thread(target=go)
    worker.start()
    job, deadline = None, time.time() + 30
    while job is None:
        job = next((j for j in other.call("background_jobs")["jobs"]
                    if j["kind"] == "mate_range"), None)
        if job is None:
            expect(worker.is_alive() and time.time() < deadline,
                   f"no mate_range job while the call waited: {out}")
            time.sleep(0.02)
    expect(job["cancellable"] is True, f"a mate_range job cancels: {job}")
    other.call("cancel_background_job", kind="mate_range")
    worker.join(60)
    expect(not worker.is_alive(), "the cancelled mate_range never answered")
    expect("cancelled" in out.get("error", ""),
           f"the waiting call is refused as cancelled: {out}")
    deadline = time.time() + 5
    while any(j["kind"] == "mate_range"
              for j in other.call("background_jobs")["jobs"]):
        expect(time.time() < deadline,
               "the mate_range job is still listed 5 s after it answered")
        time.sleep(0.05)
    expect("limits" not in mate(d, h), "a cancelled apply wrote nothing")
    other.close()


def slow_range(d, h, out, **kw):
    """A search on a step fine enough (0.002 degrees: seconds) that another
    client can ask something while it runs; its answer or refusal lands in
    `out`."""
    def go():
        try:
            out["answer"] = d.call("mate_range", mate=h, step_deg=0.002, **kw)
        except Exception as e:  # noqa: BLE001 -- the refusal is the point
            out["error"] = str(e)

    worker = threading.Thread(target=go)
    worker.start()
    return worker


def running_range(other, worker, out):
    """The `mate_range` job the waiting call started."""
    deadline = time.time() + 30
    while True:
        job = next((j for j in other.call("background_jobs")["jobs"]
                    if j["kind"] == "mate_range"), None)
        if job is not None:
            return job
        expect(worker.is_alive() and time.time() < deadline,
               f"no mate_range job while the call waited: {out}")
        time.sleep(0.02)


def second_mate_range(d, port, h):
    """A second mate_range while one runs is refused, saying so -- not run on
    the frame beside it -- and so is one inside a batch; the running one is
    not disturbed."""
    other = Client.wait_for(port)
    out = {}
    worker = slow_range(d, h, out)
    running_range(other, worker, out)
    refused(other, "mate_range", ["already running"], mate=h)
    refused(other, "batch", ["already running"],
            calls=[{"method": "mate_range", "params": {"mate": h}}])
    expect(worker.is_alive(), f"the first search still runs: {out}")
    other.call("cancel_background_job", kind="mate_range")
    worker.join(60)
    expect("cancelled" in out.get("error", ""), out)
    other.close()


def overtaken_mate_range(d, port, h):
    """The search runs on copies: the mate turned meanwhile (another client,
    the GUI), its `apply` is refused writing nothing, and an answer without
    apply says it is for the assembly as it was asked."""
    other = Client.wait_for(port)
    for apply in (True, False):
        out = {}
        kw = {"apply": True} if apply else {}
        worker = slow_range(d, h, out, **kw)
        running_range(other, worker, out)
        other.call("set_mate", id=h, rotation_deg=10)
        expect(any(j["kind"] == "mate_range"
                   for j in other.call("background_jobs")["jobs"]),
               "the search landed before the edit: the test proves nothing")
        worker.join(120)
        expect(not worker.is_alive(), "the overtaken mate_range never "
               "answered")
        if apply:
            err = out.get("error", "")
            expect("nothing written" in err and "changed" in err,
                   f"an overtaken apply is refused: {out}")
            expect("limits" not in mate(d, h), "an overtaken apply wrote "
                   "nothing")
        else:
            answer = out.get("answer")
            expect(answer is not None and "as it was asked" in
                   answer.get("overtaken", ""),
                   f"an overtaken answer says whose it is: {out}")
        other.call("set_mate", id=h, rotation_deg=0)
    # Not overtaken: answered as before, saying nothing of it.
    expect("overtaken" not in d.call("mate_range", mate=h),
           "a search nothing overtook says nothing of it")
    other.close()


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_range_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="frame")
        box(d, (-10, -10, -40), (20, 20, 10), "Base")  # under the swing
        d.call("add_part", name="door")
        box(d, (20, -2, 0), (30, 4, 10), "Leaf")
        d.call("add_part", name="post")
        box(d, (-3, -3, 0), (6, 6, 10), "Post")
        d.call("add_part", name="ball")
        box(d, (-1, -1, -1), (2, 2, 2), "Knob")
        d.call("add_assembly", name="hinged")
        frame = d.call("add_occurrence", part="frame", fixed=True)["id"]
        door = d.call("add_occurrence", part="door")["id"]
        # The post on the leaf's circle, 60 degrees round.
        post = d.call("add_occurrence", part="post", fixed=True,
                      transform={"position": [17.5, 30.3109, 0]})["id"]
        h = origin_mate(d, "revolute", frame, door, name="hinge")

        found = d.call("mate_range", mate=h)
        print("mate_range:", found["max"]["text"], "|", found["min"]["text"],
              f"| {found['solves']} solves, {found['exact_checks']} exact, "
              f"{found['seconds']:.3f} s")
        expect(found["dof"] == "rotation", found)
        for end in ("max", "min"):
            expect(found[end]["state"] == "collides",
                   f"the {end} end hits the post: {found[end]}")
            names = {found[end]["pair"]["a_name"],
                     found[end]["pair"]["b_name"]}
            expect(names == {"door", "post"} or
                   any("post" in n for n in names), found[end])
        hi = found["max"]["limit_deg"]
        lo = found["min"]["limit_deg"]
        expect(0 < hi < 60, f"the door meets the post before 60: {hi}")
        expect(-360 < lo < -180, f"the other way round: {lo}")
        expect(found["excluded"] == [], found)
        expect(not found["step_stated"] and found["step_deg"] > 0, found)
        # The query changed nothing.
        expect("limits" not in mate(d, h), "a query writes no limits")
        expect(abs(mate(d, h)["rotation_deg"]) < 1e-9, "nor moves the mate")

        # The outcome: clear at the limit, a clash a little past it.
        res = found["resolution_deg"]
        for at, past in ((hi, hi + 4 * res), (lo, lo - 4 * res)):
            d.call("set_mate", id=h, rotation_deg=at)
            expect(not clash(d, door, post), f"clear at {at}")
            d.call("set_mate", id=h, rotation_deg=past)
            expect(clash(d, door, post), f"a clash at {past}")
        d.call("set_mate", id=h, rotation_deg=0)

        # A stated step is used as stated.
        stepped = d.call("mate_range", mate=h, step_deg=5)
        expect(stepped["step_stated"] and abs(stepped["step_deg"] - 5) < 1e-9,
               stepped)
        expect(abs(stepped["max"]["limit_deg"] - hi) < 2 * res, stepped)

        cancel_mate_range(d, app.port, h)
        second_mate_range(d, app.port, h)
        overtaken_mate_range(d, app.port, h)

        # apply: the range found, pulled in by the margin, one undo step.
        applied = d.call("mate_range", mate=h, apply=True, margin_deg=1)
        expect(applied.get("applied") is True, applied)
        lim = mate(d, h)["limits"]["rotation_range_deg"]
        expect(abs(lim[0] - (lo + 1)) < 2 * res and
               abs(lim[1] - (hi - 1)) < 2 * res, f"written: {lim}")
        d.call("undo")
        expect("limits" not in mate(d, h), "one undo step takes it back")

        # Refusals, each naming what is accepted; nothing runs.
        refused(d, "mate_range", ["no mate 999", "hinge"], mate=999)
        fixed = origin_mate(d, "fastened", frame, post, name="bolted",
                            offset=-60)
        refused(d, "mate_range", ["fastened", "revolute", "slider",
                                  "cylindrical"], mate=fixed)
        d.call("remove_mate", id=fixed)
        knobs = [d.call("add_occurrence", part="ball",
                        transform={"position": [0, 0, 80 + 10 * k]})["id"]
                 for k in range(3)]
        ball = origin_mate(d, "ball", frame, knobs[0], name="knuckle")
        refused(d, "mate_range", ["ball", "revolute", "cone"], mate=ball)
        cyl = origin_mate(d, "cylindrical", frame, knobs[1], name="sleeve",
                          offset=90)
        refused(d, "mate_range", ["cylindrical", "dof"], mate=cyl)
        flat = origin_mate(d, "planar", frame, knobs[2], name="slide",
                           offset=100)
        refused(d, "mate_range", ["planar", "slider"], mate=flat)
        refused(d, "mate_range", ["no offset", "slider"], mate=h,
                dof="offset")
        refused(d, "mate_range", ["step_deg"], mate=h, step_mm=1)
        refused(d, "mate_range", ["margin_deg"], mate=h, margin_mm=1,
                apply=True)
        refused(d, "mate_range", ["apply"], mate=h, margin_deg=1)
        expect("limits" not in mate(d, h), "a refused call wrote nothing")
        d.close()
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    print("mate_range_smoke: found, checked, applied and refused")
    return 0


if __name__ == "__main__":
    sys.exit(main())
