#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A picked reference Frame is named by the id that edits it.

A reference part's Frame is drawn in the assembly as a triad and picked by
clicking it; get_state's `selection_items` then reports a `ref_frame` item
whose `id` is the occurrence placing it and whose `element.feature_id` is the
Frame feature -- the id `modify_feature` and the gizmo edit
(docs/variables/README.md). The pick needs the viewport, so this runs the
windowed app (--hidden) and clicks the triad through `viewport_click`; the
id it reads back is then USED, and the Frame must move where the edit said.

Usage: ref_frame_pick_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def close(a, b, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def main():
    binary = sys.argv[1]
    scratch = tempfile.mkdtemp(prefix="designer_refframe_")
    env = dict(os.environ, XDG_STATE_HOME=scratch,
               XDG_CONFIG_HOME=os.path.join(scratch, "config"))
    app = launch_app(binary, extra_args=["--hidden"], env=env,
                     headless=False)
    try:
        d = Client.wait_for(app.port)
        expect(d.call("ping")["ok"], "ping")
        d.call("new_project")

        # A Frame-only skeleton: a reference part whose one Frame stands off
        # the origin, so a pick that named the part or the placement instead
        # of the Frame could not read back the right place.
        d.call("add_part", name="Skeleton")
        pivot = d.call("add_feature", feature={
            "type": "Frame", "name": "Pivot", "kind": "explicit",
            "origin": [20, 10, 5]})
        expect(pivot["regen"]["ok"], f"the Frame builds: {pivot}")
        pivot_id = pivot["id"]
        d.call("set_part_reference", part="Skeleton", reference=True)

        d.call("add_assembly", name="Car")
        occ = d.call("add_occurrence", part="Skeleton",
                     transform={"position": [100, 0, 0]})
        occ_id = occ["id"]
        d.call("set_occurrence_fixed", id=occ_id, fixed=True)

        # Look at the Frame's origin in the world (the placement plus the
        # Frame's own offset) with Z up, so its Z arm stands straight up from
        # the viewport's centre. The arm's drawn length is the gizmo's, in
        # pixels rather than millimetres, so the click walks up the arm
        # (a miss only clears the selection) instead of assuming a length.
        at = [120, 10, 5]
        d.call("set_camera", target=at, up=[0, 0, 1],
               eye=[at[0] + 60, at[1] - 90, at[2] + 70])
        frames = []
        for up in (0.04, 0.08, 0.12, 0.16, 0.2):
            d.call("viewport_click", x=0.5, y=0.5 - up)
            state = d.call("get_state", part="Skeleton")
            frames = [it for it in state.get("selection_items", [])
                      if it["kind"] == "ref_frame"]
            if frames:
                break
        expect(len(frames) == 1,
               f"a click on the triad picked the reference Frame: "
               f"{state.get('selection_items')}")
        item = frames[0]
        expect(item.get("id") == occ_id,
               f"id is the occurrence placing the Frame ({occ_id}): {item}")
        expect(item.get("element", {}).get("feature_id") == pivot_id,
               f"element.feature_id is the Frame ({pivot_id}): {item}")
        expect("path" not in item,
               f"a top-level placement has no inner path: {item}")

        # The id is the one that edits it: modify_feature on it moves the
        # Frame, in its own part and so in the assembly.
        frame_id = item["element"]["feature_id"]
        d.call("set_active_part", part="Skeleton")
        spec = next(f for f in d.call("get_state")["features"]
                    if f["id"] == frame_id)
        spec = {k: v for k, v in spec.items()
                if k not in ("id", "report", "status", "error", "regen")}
        spec["origin"] = [30, 10, 5]
        d.call("modify_feature", feature_id=frame_id,
               feature=spec)
        moved = d.call("frame", frame="Pivot")
        expect(close(moved["origin"], [30, 10, 5]),
               f"the edit through the reported id moved the Frame: {moved}")
        print("ref_frame_pick_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
            app.wait()


if __name__ == "__main__":
    main()
