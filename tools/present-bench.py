#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Frame pacing and idle cost of the windowed app on Wayland, on a headless
sway of its own (tests/nested_sway.py), never on the developer's session.

    tools/present-bench.py BINARY [--gpu Intel|NVIDIA] [--size 2560x1600]
                           [--spheres N] [--refresh 60] [--seconds 8]

Prints, as one JSON object: the frame times at full rate (the idle throttle
off), the CPU share at rest, and both again with the window hidden. `hidden`
is null when the app does not answer there
(docs/rendering/frame-pacing.md#a-window-that-is-not-shown). Compare two
binaries by running it on each, alternating.
"""

import argparse
import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tests"))
sys.path.insert(0, os.path.join(ROOT, "python"))
import host_load  # noqa: E402
from nested_sway import NestedSway  # noqa: E402
from smoke_app import launch  # noqa: E402

KEEP = ("fps", "avg_ms", "p50_ms", "p95_ms", "max_ms", "cpu_ms", "display_ms",
        "phases_ms", "swapchain", "drawn_frames", "frames", "idle_frames")


def cpu_share(pid, seconds):
    c0, t0 = host_load.proc_cpu_s(pid), time.monotonic()
    time.sleep(seconds)
    return round((host_load.proc_cpu_s(pid) - c0) /
                 (time.monotonic() - t0), 3)


def measure(app, seconds):
    c = app.client
    c.request("set_settings", {"idle_throttle": False},
              timeout=10)
    time.sleep(1.0)
    c.request("frame_stats", {"reset": True}, timeout=10)
    busy = cpu_share(app.pid, seconds)
    full = c.request("frame_stats", {"window": 120}, timeout=10)
    c.request("set_settings", {"idle_throttle": True},
              timeout=10)
    time.sleep(2.5)
    return {"full_rate": {k: full[k] for k in KEEP if k in full},
            "gpu_total_ms": full.get("gpu", {}).get("total_ms"),
            "full_rate_cpu_share": busy,
            "rest_cpu_share": cpu_share(app.pid, seconds)}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("binary")
    ap.add_argument("--gpu", default="")
    ap.add_argument("--size", default="2560x1600")
    ap.add_argument("--spheres", type=int, default=40)
    ap.add_argument("--refresh", type=int, default=60)
    ap.add_argument("--seconds", type=float, default=8.0)
    a = ap.parse_args()
    w, h = (int(v) for v in a.size.split("x"))
    with NestedSway(w, h, a.refresh) as sway:
        with launch(a.binary, env=sway.env, headless=False) as app:
            c = app.client
            sway.wait_visible(app.pid, True)
            if a.gpu:
                c.request("set_settings", {"gpu_device": a.gpu},
                          timeout=60)
                time.sleep(4.0)
            for i in range(a.spheres):
                c.request("add_feature", {"feature": {
                    "type": "Sphere", "name": f"S{i}", "on": "Top",
                    "offset": [(i % 8) * 20.0, (i // 8) * 20.0],
                    "radius": 9.0}}, timeout=30)
            c.request("fit_view", {}, timeout=10)
            time.sleep(1.5)
            out = {"renderer": c.request("ping", {}, timeout=10)
                   .get("renderer"), "visible": measure(app, a.seconds)}
            sway.hide(app.pid)
            try:
                out["hidden"] = measure(app, a.seconds)
            except (TimeoutError, OSError):
                out["hidden"] = None
            print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
