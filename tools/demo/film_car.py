#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The demo's `car` scene, frame by frame (tools/demo/README.md).

The Formula Student car (generators/fs_ev) path-traced: it turns, its body
panels lift away, it turns on bare, and a cut sweeps in to its centre plane.
Writes PNG frames; tools/demo/film.sh joins them. The project is opened from
a copy and never saved: the panels move in a display pose.

    film_car.py --port PORT --project CAR.lob --out DIR
        [--width W --height H --samples N --every K --from-frame I]
"""
import argparse
import math
import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "python"))

# Frames by shot, for 30 a second in the finished video. Its last frame, cut
# to the centre plane, is held by film.sh.
TURN, LIFT, BARE, CUT = 185, 40, 65, 45
FRAMES = TURN + LIFT + BARE + CUT + 1
# Round from the nose towards the car's left (+Y), degrees: from a front
# three-quarter view, once round and on to face the cut.
FROM_DEG, TO_DEG = -325.0, 75.0
# What the picture is of: the middle of the car, and its length with wings.
CENTRE, SIZE_MM = (770.0, 0.0, 360.0), 3150.0


def ease(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


def turned(x):
    """How far round at `x` of the way: a steady speed, taken up over the
    first tenth and shed over the last quarter."""
    up, down = 0.10, 0.25
    whole = 1.0 - 0.5 * (up + down)
    if x < up:
        return 0.5 * x * x / up / whole
    if x <= 1.0 - down:
        return (x - 0.5 * up) / whole
    left = 1.0 - x
    return 1.0 - 0.5 * left * left / down / whole


def camera(i):
    """The eye at frame `i`."""
    az = math.radians(FROM_DEG + (TO_DEG - FROM_DEG)
                      * turned(i / (FRAMES - 1)))
    dist = SIZE_MM * 1.45
    height = math.radians(
        19.0 - 7.0 * ease((i - TURN - LIFT) / (BARE + CUT)))
    return [CENTRE[0] - dist * math.cos(height) * math.cos(az),
            CENTRE[1] + dist * math.cos(height) * math.sin(az),
            CENTRE[2] + dist * math.sin(height)]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--project", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--width", type=int, default=3840)
    ap.add_argument("--height", type=int, default=2160)
    ap.add_argument("--samples", type=int, default=32)
    ap.add_argument("--every", type=int, default=1,
                    help="only every K-th frame: a look at the moves")
    ap.add_argument("--from-frame", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    from lobole import Client
    d = Client(port=a.port, timeout=900)
    d.request("open_project", {"path": os.path.abspath(a.project)},
              timeout=900)
    d.call("set_active_part", part="Car")
    top = d.call("list_occurrences")["occurrences"]
    ids = {o["name"]: o["id"] for o in top}
    d.call("set_active_part", part="Systems (car)")
    marks = next(o["id"] for o in d.call("list_occurrences")["occurrences"]
                 if o["name"] == "Markings")
    d.call("set_active_part", part="Car")
    # The panels, the films on them and the screws that hold them.
    lifted = [[ids["Bodywork (car)"]], [ids["Systems (car)"], marks]]
    screws = [[o["id"]] for o in top
              if o["name"] in ("ISO 7380 M5x8 - 10.9", "ISO 7380 M6x10 - 10.9")]
    at = {o["id"]: o["transform"] for o in top}

    def pose(mm):
        rows = [{"path": p, "transform": {"position": [0.0, 0.0, mm]}}
                for p in lifted]
        for p in screws:
            x, y, z = at[p[0]]["position"]
            rows.append({"path": p, "transform": {
                "position": [x, y, z + mm],
                "orientation": at[p[0]]["orientation"]}})
        d.call("set_display_pose", occurrences=rows, routes="kept")

    gone = False
    t0 = time.time()
    for i in range(a.from_frame, FRAMES, a.every):
        lift = (i - TURN) / LIFT
        if 0.0 < lift < 1.0:
            pose(SIZE_MM * 0.75 * lift * lift)  # picks up speed on its way out
        elif lift >= 1.0 and not gone:
            # out of the picture; hidden, so they cast no shadow into it
            d.call("set_display_pose", clear=True)
            for p in screws + lifted[:1]:
                d.call("set_occurrence_visible", id=p[0], visible=False)
            d.call("set_active_part", part="Systems (car)")
            d.call("set_occurrence_visible", id=marks, visible=False)
            d.call("set_active_part", part="Car")
            gone = True
        cut = (i - TURN - LIFT - BARE) / CUT
        if cut > 0.0:
            d.call("set_section", base_plane="xz", enabled=True,
                   offset=800.0 * (1.0 - ease(cut)))
        d.call("set_camera", eye=camera(i), target=list(CENTRE),
               up=[0.0, 0.0, 1.0])
        path = os.path.join(a.out, f"f{i // a.every:04d}.png")
        t = time.time()
        d.request("render_still", {
            "path": path, "width": a.width, "height": a.height, "fit": False,
            "mode": "path", "samples": a.samples}, timeout=900)
        print(f"{i}/{FRAMES} {time.time() - t:.1f} s "
              f"({time.time() - t0:.0f} s)", flush=True)


if __name__ == "__main__":
    main()
