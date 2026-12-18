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

Needs a renderer; skips (77) without one.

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

EDITS = 8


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
    print("tessellation_trim_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
