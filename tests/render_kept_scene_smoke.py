#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A path-traced still keeps its scene's meshes, and is the still a fresh
build would make (docs/rendering/still-render.md#building-the-scene).

Every still used to build its whole scene again: a BLAS per placed body,
from vertices moved into place on the CPU, even when nothing had moved.
On the Formula Student car that was 0.7 s of a 1.2 s frame of a video.
Now a body's mesh and its BLAS are kept, keyed by the tessellation, and a
still places them with the TLAS alone; a BLAS is built again only for a
mesh that changed.

The test: one instance renders an assembly, renders it again, moves an
occurrence and renders, then edits a part and renders. Its log line per
still says how many BLAS each built: none for the second still and the
move, some for the edit. Fresh instances replay the same calls and render
once each; every still of the first is byte for byte the fresh one's.

Needs a GPU with ray tracing; skips (77) without one.

Usage: render_kept_scene_smoke.py <path-to-designer-binary>
"""
import os
import re
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402

STILL = {"width": 200, "height": 120, "samples": 4, "seed": 3,
         "ground": False}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def build(d):
    """Two parts, three placements of them, one turned off every axis."""
    d.request("new_project", {})
    d.request("add_part", {"name": "Block"})
    d.request("set_active_part", {"part": "Block"})
    box(d, (0, 0, 0), (40, 30, 20), "Block")
    d.request("add_part", {"name": "Bar"})
    d.request("set_active_part", {"part": "Bar"})
    box(d, (0, 0, 0), (80, 8, 8), "Bar")
    d.request("add_assembly", {"name": "Rig"})
    d.request("set_active_part", {"part": "Rig"})
    ids = [d.request("add_occurrence", {
        "part": part, "name": name, "fixed": True,
        "transform": {"position": pos, "orientation": q}})["id"]
        for part, name, pos, q in (
            ("Block", "A", [0, 0, 0], [0, 0, 0, 1]),
            ("Block", "B", [60, 10, 0], [0.2, 0.1, 0.3, 0.927]),
            ("Bar", "C", [-20, 50, 5], [0, 0, 0.383, 0.924]))]
    d.request("set_camera", {"eye": [150, -220, 160],
                             "target": [30, 20, 10], "up": [0, 0, 1]})
    return ids


def move(d, ids):
    d.request("set_occurrence_transform", {
        "id": ids[1], "transform": {"position": [70, -5, 12],
                                    "orientation": [0.3, -0.2, 0.1, 0.927]}})


def edit(d):
    d.request("set_active_part", {"part": "Block"})
    box(d, (10, 10, 20), (10, 10, 15), "Boss")
    d.request("set_active_part", {"part": "Rig"})


def still(d, path):
    r = d.request("render_still", dict(STILL, path=path))
    if not r.get("ok"):
        return None
    with open(path, "rb") as f:
        return f.read()


def built(app):
    """BLAS built by each still, in order, from the app's log."""
    return [int(n) for n in re.findall(r"Render: still .*?\((\d+) BLAS built",
                                       app.log())]


def fresh(binary, env, scratch, steps, name):
    """A new instance that replays `steps` and renders once."""
    app = launch_app(binary, env=env, renders=True)
    try:
        d = Client(app.port, timeout=600)
        ids = build(d)
        for step in steps:
            step(d, ids)
        return still(d, os.path.join(scratch, name))
    finally:
        app.terminate()


def main():
    binary = sys.argv[1]
    scratch = tempfile.mkdtemp(prefix="lobole_kept_scene_")
    env = dict(os.environ, XDG_STATE_HOME=os.path.join(scratch, "state"),
               XDG_CONFIG_HOME=os.path.join(scratch, "config"))

    app = launch_app(binary, env=env, renders=True)
    try:
        d = Client(app.port, timeout=600)
        ids = build(d)
        first = still(d, os.path.join(scratch, "first.png"))
        if first is None:
            print("render_kept_scene: no ray tracing here — skipping")
            return 77
        again = still(d, os.path.join(scratch, "again.png"))
        move(d, ids)
        moved = still(d, os.path.join(scratch, "moved.png"))
        edit(d)
        edited = still(d, os.path.join(scratch, "edited.png"))
        counts = built(app)
    finally:
        app.terminate()

    print(f"  BLAS built per still: {counts}", flush=True)
    expect(len(counts) == 4 and counts[0] > 0,
           f"the first still builds its meshes ({counts})")
    expect(counts[1] == 0, f"the same scene again builds none ({counts})")
    expect(counts[2] == 0, f"a moved occurrence builds none ({counts})")
    expect(counts[3] > 0, f"an edited part builds its new mesh ({counts})")

    expect(first == again, "the second still is the first, byte for byte")
    expect(moved != first, "the move shows")
    expect(moved == fresh(binary, env, scratch, [move], "fresh-moved.png"),
           "the moved still is a fresh instance's, byte for byte")
    expect(edited == fresh(binary, env, scratch,
                           [move, lambda d, ids: edit(d)],
                           "fresh-edited.png"),
           "the edited still is a fresh instance's, byte for byte")
    print("render_kept_scene_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
