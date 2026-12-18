#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An assembly tab keeps no more tessellations than its budget.

Every tab's sync ends by trimming the per-body tessellation cache to its
budget, least recently drawn first -- except an assembly tab's, which
returned before the trim. So on an assembly every body it ever drew stayed
meshed: posing the FS car's steering rack re-meshes its route parts, and a
video of the car climbed 85 MB a frame until its instance was killed at
8 GB (docs/rendering/README.md#the-tessellation-cache).

The shape of the test: a box placed in an assembly, made taller eight times
on its own tab, the assembly captured after each edit -- every edit a new
shape, the one before left idle. The budget is one byte
(LOBOLE_TEST_TESSELLATION_CACHE_BYTES), so each trim drops every body not
drawn in that sync, and logs what it dropped and how many are left. The
count left must stay at what one capture draws, not grow with the edits.

The second half is the other side of that trim: what is ON SCREEN is never
dropped. An assembly draws a part it has drawn before from the part render
cache, without looking its bodies' tessellations up, so the trim saw them as
idle and released buffers still drawn; the sync after that tore the last
instance down with them, and the parts vanished from the viewport while
nothing about them had changed. So: two parts placed, captured, then synced
again and again with nothing of theirs edited (a third occurrence hidden and
shown), and the last capture must still show both, as the first did.

Needs a renderer and pillow; skips (77) without either.

Usage: tessellation_trim_smoke.py <path-to-designer-binary>
"""
import os
import re
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402

try:
    from PIL import Image, ImageChops
except ImportError:  # pillow is not a hard dependency of the project
    print("tessellation_trim_smoke: pillow not installed — skipping")
    sys.exit(77)

EDITS = 8
RESYNCS = 4


def differing_fraction(a, b):
    """The share of pixels that differ by more than a little between two
    captures of the same view."""
    diff = ImageChops.difference(Image.open(a).convert("L"),
                                 Image.open(b).convert("L"))
    hist = diff.histogram()
    return sum(hist[24:]) / max(1, sum(hist))


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def main():
    binary = sys.argv[1]
    scratch = tempfile.mkdtemp(prefix="lobole_tess_trim_")
    env = dict(os.environ, XDG_STATE_HOME=os.path.join(scratch, "state"),
               XDG_CONFIG_HOME=os.path.join(scratch, "config"),
               LOBOLE_TEST_TESSELLATION_CACHE_BYTES="1")
    app = launch_app(binary, env=env, renders=True)
    try:
        d = Client(app.port, timeout=600)
        d.request("new_project", {})
        d.request("add_part", {"name": "Block"})
        d.request("set_active_part", {"part": "Block"})
        block = box(d, (0, 0, 0), (40, 30, 20), "Block")["id"]
        d.request("add_assembly", {"name": "Rig"})
        d.request("set_active_part", {"part": "Rig"})
        d.request("add_occurrence", {"part": "Block", "name": "A",
                                     "fixed": True})
        shot = os.path.join(scratch, "rig.png")
        r = d.request("screenshot", {"path": shot, "view": "iso"})
        if not os.path.exists(shot):
            print(f"tessellation_trim: no renderer here ({r}) — skipping")
            return 77
        for i in range(EDITS):
            d.request("set_active_part", {"part": "Block"})
            f = next(f for f in d.call("get_state")["features"]
                     if f["id"] == block)
            f["distance"] = 21.0 + i
            d.call("modify_feature", feature_id=block, feature=f)
            d.request("set_active_part", {"part": "Rig"})
            d.request("screenshot", {"path": shot, "view": "iso"})

        # What is drawn stays: nothing of these two parts changes, the
        # assembly syncs RESYNCS times over, the picture must not.
        d.request("add_part", {"name": "Peg"})
        d.request("set_active_part", {"part": "Peg"})
        box(d, (0, 0, 0), (10, 10, 50), "Peg")
        d.request("add_assembly", {"name": "Pair"})
        d.request("set_active_part", {"part": "Pair"})
        d.request("add_occurrence", {"part": "Block", "name": "B",
                                     "fixed": True})
        d.request("add_occurrence", {
            "part": "Peg", "name": "P", "fixed": True,
            "transform": {"position": [60.0, 0.0, 0.0]}})
        toggled = d.request("add_occurrence", {
            "part": "Peg", "name": "T", "fixed": True,
            "transform": {"position": [-200.0, 0.0, 0.0]}})["id"]
        d.request("set_occurrence_visible", {"id": toggled,
                                             "visible": False})
        first = os.path.join(scratch, "pair-first.png")
        d.request("screenshot", {"path": first, "view": "iso"})
        last = os.path.join(scratch, "pair-last.png")
        for _ in range(RESYNCS):
            d.request("set_occurrence_visible", {"id": toggled,
                                                 "visible": True})
            d.request("screenshot", {"path": last, "view": "iso"})
            d.request("set_occurrence_visible", {"id": toggled,
                                                 "visible": False})
            d.request("screenshot", {"path": last, "view": "iso"})
        log = app.log()
    finally:
        app.terminate()

    trims = [(int(a), int(b)) for a, b in re.findall(
        r"Tessellation cache over budget: dropped (\d+) bodies .*?, "
        r"(\d+) left", log)]
    print(f"  trims (dropped, left): {trims}", flush=True)
    expect(len(trims) >= EDITS // 2,
           f"the assembly tab's syncs trim the cache ({len(trims)} trims "
           f"over {EDITS} edits)")
    expect(max(left for _, left in trims) <= 2,
           f"and it keeps only what a capture draws, not every shape it "
           f"drew ({trims})")
    frac = differing_fraction(first, last)
    expect(frac < 0.002,
           f"parts that did not change are still drawn after {RESYNCS * 2} "
           f"syncs under the budget ({frac:.2%} of pixels differ from the "
           f"first capture)")
    print("tessellation_trim_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
