#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A Wayland window that is not on screen keeps serving
(docs/rendering/frame-pacing.md#a-window-that-is-not-shown).

A compositor sends no frame callback to a window it is not showing, and a
FIFO present waits for one: the app in sway's scratchpad, or on a workspace
not on screen, answered nothing until it was shown again. Here the app runs
on a headless sway of the test's own (tests/nested_sway.py) and is hidden
both ways. While hidden it must answer every call, a screenshot and an edit
included, autosave, stall nothing and not spin; shown again it must draw what
changed meanwhile.

The times are printed, not judged: an answer that does not come is the
failure, and the call's timeout is its hang guard.

Skips (77) without sway or a Vulkan device that presents to it.
"""

import glob
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import host_load  # noqa: E402
from nested_sway import NestedSway, NoSway  # noqa: E402
from smoke_app import launch  # noqa: E402

FAILURES = []


def expect(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg, flush=True)
    if not cond:
        FAILURES.append(msg)


def timed(app, method, params=None, timeout=8.0):
    """(seconds, answer); the answer None when none came in `timeout`."""
    t0 = time.monotonic()
    try:
        answer = app.client.request(method, params or {}, timeout=timeout)
    except (TimeoutError, OSError) as e:
        print(f"  {method}: {type(e).__name__}", flush=True)
        return time.monotonic() - t0, None
    return time.monotonic() - t0, answer


def add_box(app, name, size):
    return timed(app, "add_feature", {"feature": {
        "type": "Box", "name": name, "on": "Top", "width": size,
        "depth": size, "height": size}})


def autosaved(app, name):
    for p in glob.glob(os.path.join(app.tmp, "state", "lobole",
                                    "unsaved-*.autosave.json")):
        with open(p, errors="replace") as f:
            if name in f.read():
                return True
    return False


def check_hidden(sway, app, tmp, where, hide, name, size):
    timed(app, "fit_view")
    time.sleep(1.5)  # at rest, and the last frame on screen
    before = sway.picture()
    hide()
    # Past the first frames nobody shows, which is where it used to stop.
    worst, calls = 0.0, 0
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        s, answer = timed(app, "ping")
        worst = max(worst, s)
        calls += 1
        if answer is None:
            break
        time.sleep(0.02)
    expect(answer is not None,
           f"{where}: {calls} pings answered, the slowest in "
           f"{worst * 1000:.0f} ms")
    if answer is None:
        return
    s, answer = add_box(app, name, size)
    expect(answer is not None, f"{where}: an edit took {s:.2f} s")
    s, _ = timed(app, "fit_view")
    shot = os.path.join(tmp, "hidden.png")
    s, answer = timed(app, "screenshot", {"path": shot})
    expect(answer is not None and os.path.getsize(shot) > 0,
           f"{where}: a screenshot took {s:.2f} s")
    if where == "scratchpad":
        # A new swapchain while nothing is shown, with a frame held.
        sway.resize(app.pid, 900, 700)
        time.sleep(0.5)
        pings = [timed(app, "ping") for _ in range(5)]
        expect(all(a is not None for _, a in pings),
               f"{where}: resized while hidden, the slowest of {len(pings)} "
               f"pings in {max(s for s, _ in pings) * 1000:.0f} ms")
    # The autosave runs on the same loop (--autosave 1).
    deadline = time.monotonic() + 10.0
    while not autosaved(app, name) and time.monotonic() < deadline:
        time.sleep(0.1)
    expect(autosaved(app, name), f"{where}: autosaved while hidden")
    # At rest: no spinning where a present no longer paces the loop.
    time.sleep(2.0)
    cpu0, t0 = host_load.proc_cpu_s(app.pid), time.monotonic()
    time.sleep(3.0)
    share = (host_load.proc_cpu_s(app.pid) - cpu0) / (time.monotonic() - t0)
    expect(share < 0.5, f"{where}: {share * 100:.0f} % of a core at rest")

    sway.show(app.pid)
    # Until the picture has settled: then when it first looked like that.
    shots, t0 = [], time.monotonic()
    while before is not None and time.monotonic() - t0 < 3.0:
        shot = sway.picture()
        shots.append((time.monotonic() - t0, shot))
    if shots:
        settled = shots[-1][1]
        s = next(t for t, shot in shots if shot == settled)
        expect(settled != before,
               f"{where}: shown again, the edit is on screen after "
               f"{s * 1000:.0f} ms")
    s, answer = timed(app, "ping")
    expect(answer is not None, f"{where}: answers once shown")


def main():
    binary = sys.argv[1]
    try:
        sway = NestedSway()
    except NoSway as e:
        print(f"SKIP: {e}", flush=True)
        sys.exit(77)
    with sway, tempfile.TemporaryDirectory() as tmp:
        with launch(binary, extra_args=("--autosave", "1"), env=sway.env,
                    headless=False) as app:
            sway.wait_visible(app.pid, True)
            if len(sys.argv) > 2:  # a device to run on, by substring
                app.client.request("set_settings", {"gpu_device": sys.argv[2]},
                                   timeout=60)
            print("on", app.client.call("ping")["renderer"]["device"],
                  flush=True)
            add_box(app, "First", 20.0)
            check_hidden(sway, app, tmp, "scratchpad",
                         lambda: sway.hide(app.pid), "InScratchpad", 37.0)
            if not FAILURES:
                check_hidden(sway, app, tmp, "another workspace",
                             lambda: sway.hide(app.pid, to_workspace="9"),
                             "Elsewhere", 61.0)
            log = app.log()
            expect("main thread stalled" not in log, "no stall was reported")
            if FAILURES:
                print(log[-6000:], file=sys.stderr)
    if FAILURES:
        sys.exit("hidden_window_smoke: " + "; ".join(FAILURES))


if __name__ == "__main__":
    main()
