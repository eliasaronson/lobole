#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A copy of another part's hole pattern over the RPC, headless
(docs/modeling/holes-and-threads.md#a-copy-from-another-part): a tab's
pattern copied onto a panel's face; the refusals in words; a hole moved in
the tab carried over by the set_variable that moved it, answering
`links_updated` in the moving edit's own answer; the tab's origin moved is no change; a copy that does not
follow reads stale until update_derived; derive_pattern in an in-context
edit puts the copy's holes under the neighbour's, refuses a face off the
joint naming the gap, and is not moved by the assembly afterwards; the
project round-trips through disk.
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused, but not naming "
               f"'{needle}': {e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def part_id(d, name):
    return next(p["id"] for p in d.call("list_parts")["parts"]
                if p["name"] == name)


def face(d, part, normal):
    q = d.call("query_geometry", part=part, element_type="face",
               geometry_type="plane", normal=list(normal), angle_tol_deg=1.0)
    f = q["matches"][0]
    return {"feature_id": f["created_by"], "element": f["element"]}


def row(d, fid):
    return next(f for f in d.call("get_state")["features"] if f["id"] == fid)


def holes(r):
    return {h["id"]: h["position"] for h in r["holes"]}


def close(a, b, tol=1e-6):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def rot_z(deg, p):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_pattern_copy_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="tab")
        tab = part_id(d, "tab")
        box(d, (-30, -20, 0), (60, 40, 6), "Tab")
        d.call("set_variable", name="hole_u", expression="12", scope="part")
        pat = d.call("add_feature", feature={
            "type": "HolePattern", "name": "Tab holes",
            "anchor": {"face": face(d, "tab", (0, 0, 1))},
            "origin_mm": [5, -2], "rotation_deg": 30,
            "points_mm": [[-12, 4], [12, 4], [0, -9]],
            "points_mm_expr": [["", ""], ["hole_u", ""], ["", ""]],
            "thread": "M5"})["id"]
        d.call("add_feature", feature={
            "type": "Hole", "name": "Tab bores", "pattern": pat,
            "fit": {"kind": "normal"}, "through": True})

        d.call("add_part", name="panel")
        box(d, (-40, -30, 0), (80, 60, 2), "Panel")
        bottom = face(d, "panel", (0, 0, -1))
        copy_spec = {
            "type": "HolePattern", "name": "Panel holes",
            "anchor": {"face": bottom}, "origin_mm": [-7, 4],
            "rotation_deg": 70, "source": {"part": tab, "pattern": pat}}

        # Refusals first, each naming what would be accepted.
        for key in ("origin_mm", "rotation_deg"):
            bad = {k: v for k, v in copy_spec.items() if k != key}
            refused(d, "add_feature", f"needs {key}", feature=bad)
        refused(d, "add_feature", "refused beside source",
                feature={**copy_spec, "points_mm": [[0, 0]]})
        refused(d, "add_feature", "opposed, same",
                feature={**copy_spec, "facing": "sideways"})
        refused(d, "add_feature", "it has: Tab holes",
                feature={**copy_spec, "source": {"part": tab,
                                                 "pattern": 999}})
        refused(d, "add_feature", "itself", feature={
            **copy_spec, "source": {"part": part_id(d, "panel"),
                                    "pattern": pat}})

        r = d.call("add_feature", feature=copy_spec)
        expect(r["regen"]["ok"], r)
        copy = r["id"]
        d.call("add_feature", feature={
            "type": "Hole", "name": "Panel bores", "pattern": copy,
            "fit": {"kind": "normal"}, "through": True})
        c = row(d, copy)
        expect(c["stale"] is False and c["follow"] is True, c)
        expect(c["source_name"] == "tab" and c["facing"] == "opposed", c)
        expect(c["snapshot"]["thread"] == "M5"
               and len(c["snapshot"]["holes"]) == 3, c)
        before = holes(c)
        vol = sum(b["volume_mm3"] for b in d.call("get_state")["bodies"])
        expect(abs(vol - (9600 - 3 * math.pi * 2.75 ** 2 * 2)) < 1e-3,
               f"three M5 normal bores through the panel: {vol}")

        # A hole moved in the tab: the edit, being the cause, takes the
        # copy and says so; the next call that reads the panel has nothing
        # left to take. Hole 1 moves 3 mm along the copy's u.
        d.call("set_active_part", part="tab")
        out = d.call("set_variable", name="hole_u", expression="15",
                     scope="part")
        took = out.get("links_updated", [])
        expect([u["part"] for u in took] == ["panel"]
               and took[0]["features"] == [copy] and took[0]["broken"] == [],
               f"set_variable did not take the copy: {out}")
        out = d.call("export_step", part="panel",
                     path=os.path.join(tmp, "panel.step"))
        expect(not out.get("links_updated"), out)
        d.call("set_active_part", part="panel")
        c = row(d, copy)
        after = holes(c)
        x = c["joint_frame"]["x"]
        moved = [before[1][i] + 3 * x[i] for i in range(3)]
        expect(close(after[1], moved), f"hole 1: {before[1]} -> {after[1]}")
        expect(close(after[0], before[0]) and close(after[2], before[2]),
               "the other holes moved")

        # The tab's origin moved is its joint frame, not the points in it:
        # no change to the panel.
        d.call("set_active_part", part="tab")
        t = row(d, pat)
        for k in ("holes", "joint_frame", "index"):
            t.pop(k, None)  # what get_state says of it, not its fields
        t["origin_mm"] = [11, -2]
        d.call("modify_feature", feature_id=pat, feature=t)
        d.call("set_active_part", part="panel")
        c = row(d, copy)
        expect(c["stale"] is False and close(holes(c)[1], after[1]), c)

        # Follow off: stale with a reason, in get_state and check_geometry,
        # until update_derived.
        d.call("set_derived_follow", feature_id=copy, follow=False)
        d.call("set_active_part", part="tab")
        d.call("set_variable", name="hole_u", expression="16", scope="part")
        d.call("set_active_part", part="panel")
        c = row(d, copy)
        expect(c["stale"] is True and "changed" in c["stale_reason"], c)
        chk = d.call("check_geometry")
        expect([s["id"] for s in chk.get("stale_derived", [])] == [copy], chk)
        r = d.call("update_derived", feature_id=copy)
        expect(r["updated"] == [copy] and r["regen"]["ok"], r)
        expect(row(d, copy)["stale"] is False, row(d, copy))
        d.call("set_derived_follow", feature_id=copy, follow=True)
        refused(d, "derive_pattern", "edit_in_context", occurrence=1,
                pattern=pat, face=bottom)

        # In context: the panel stands on the tab, turned 30 degrees and
        # moved, its bottom on the tab's top (z = 6).
        d.call("add_assembly", name="joint")
        q = [0, 0, math.sin(math.radians(15)), math.cos(math.radians(15))]
        tab_occ = d.call("add_occurrence", part="tab", fixed=True)["id"]
        at = [4, -3, 6]
        panel_occ = d.call("add_occurrence", part="panel", transform={
            "position": at, "orientation": q})["id"]
        d.call("edit_in_context", occurrence=panel_occ)
        refused(d, "derive_pattern", "has no hole pattern 999",
                occurrence=tab_occ, pattern=999, face=bottom)
        top = face(d, "panel", (0, 0, 1))
        refused(d, "derive_pattern", "does not face", occurrence=tab_occ,
                pattern=pat, face=top)
        r = d.call("derive_pattern", occurrence=tab_occ, pattern=pat,
                   face=bottom, name="From the tab")
        expect(r["regen"]["ok"], r)
        here = row(d, r["id"])
        expect(here["stale"] is False and here["facing"] == "opposed", here)
        # Each of its holes, placed where the panel stands, is under its
        # hole of the tab (which stands at the origin).
        d.call("set_active_part", part="tab")
        tab_holes = holes(row(d, pat))
        d.call("set_active_part", part="panel")
        for hid, p in holes(here).items():
            w = rot_z(30, p)
            w = [w[i] + at[i] for i in range(3)]
            expect(close(w, tab_holes[hid], 1e-6),
                   f"hole {hid}: {w} is not under {tab_holes[hid]}")
        mine = holes(row(d, r["id"]))

        # A face 1 mm off the joint is refused naming the gap; and moving the
        # panel in the assembly does not move the copy in the panel.
        d.call("set_active_part", part="joint")
        d.call("set_occurrence_transform", id=panel_occ, transform={
            "position": [4, -3, 7], "orientation": q})
        d.call("edit_in_context", occurrence=panel_occ)
        refused(d, "derive_pattern", "1.000 mm", occurrence=tab_occ,
                pattern=pat, face=bottom)
        d.call("set_active_part", part="panel")
        expect(holes(row(d, r["id"])) == mine, "the assembly moved the copy")

        # Through disk.
        path = os.path.join(tmp, "joint.lob")
        d.call("save_project", path=path)
        d.call("new_project")
        d.call("open_project", path=path)
        d.call("set_active_part", part="panel")
        c = row(d, copy)
        expect(c["stale"] is False and len(c["holes"]) == 3, c)
    finally:
        app.terminate()


if __name__ == "__main__":
    main()
