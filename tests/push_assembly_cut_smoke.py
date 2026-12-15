#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Pushing an assembly cut into its parts over the RPC
(docs/assemblies/README.md#pushing-a-cut-into-the-parts).

A lid on a base, and a second base aside: a hole drilled down through the
lid and the base. Each refusal leaves the world as it found it (smoke_world's
World/changed, as refused_calls_smoke reads it): an unknown cut, a target it
does not cut, the base's other placement it would drill too. Pushed into
the lid only, then into the base and every placement of it, every pushed
placement weighs and sits as the assembly cut made it (mass_properties'
occurrence rows); the cut is gone; one undo puts the cut and the parts back.

Usage: push_assembly_cut_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402
from smoke_world import World, changed  # noqa: E402

sys.path.insert(0, os.path.join(HERE, "..", "python"))
from lobole.errors import Refused  # noqa: E402

BASE = 40.0 * 40.0 * 10.0
LID = 40.0 * 40.0 * 5.0


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def near(a, b, rel=1e-6):
    return abs(a - b) <= rel * max(abs(a), abs(b), 1.0)


def placed(d):
    """{occurrence: (volume, centre)} as mass_properties weighs them."""
    rows = d.call("mass_properties")["occurrences"]
    return {r["occurrence"]: (r["volume_mm3"], r["center_of_mass_mm"])
            for r in rows}


def same(a, b, which):
    for occ in which:
        va, ca = a[occ]
        vb, cb = b[occ]
        if not near(va, vb) or math.dist(ca, cb) > 1e-5:
            return False
    return True


def main():
    binary = sys.argv[1]
    with launch(binary) as app, tempfile.TemporaryDirectory() as work:
        d = app.client
        world = World(d, app, work)
        d.call("new_project")
        for name, h in (("Base", 10.0), ("Lid", 5.0)):
            d.call("add_part", name=name)
            d.call("set_active_part", name=name)
            d.call("add_feature", feature={
                "type": "Box", "name": "Block", "on": "Top",
                "width": 40.0, "depth": 40.0, "height": h})
        d.call("add_assembly", name="Box")
        d.call("set_active_part", name="Box")
        base = d.call("add_occurrence", part="Base", name="Base",
                      fixed=True)["id"]
        lid = d.call("add_occurrence", part="Lid", name="Lid",
                     transform={"position": [0, 0, 10]})["id"]
        spare = d.call("add_occurrence", part="Base", name="Spare",
                       transform={"position": [200, 0, 0]})["id"]
        boxes = {o["id"]: o for o in
                 d.call("list_occurrences", bounds=True)["occurrences"]}
        lo, hi = boxes[lid]["bbox_min"], boxes[lid]["bbox_max"]
        top = [lo[0] + 12.0, lo[1] + 25.0, hi[2]]
        cut = d.call("add_assembly_cut", kind="hole", name="Bolt",
                     diameter_mm=6.0,
                     face={"occurrence": lid, "point_mm": top})["cut"]
        expect({c["occurrence"] for c in cut["cuts"]} == {base, lid},
               "the hole goes through the lid and the base")
        before = placed(d)
        bore = math.pi * 9.0
        expect(near(before[lid][0], LID - bore * 5.0)
               and near(before[base][0], BASE - bore * 10.0),
               f"each is cut by the bore ({before})")

        # --- refusals change nothing -----------------------------------------
        def refused(params, words):
            world.settle()
            was = world.cheap()
            try:
                d.call("push_assembly_cut", **params)
            except Refused as e:
                why = str(e)
            else:
                raise AssertionError(f"{params} was not refused")
            moved = changed(was, world.cheap())
            expect(all(w in why for w in words) and not moved,
                   f"{params} is refused naming {words}, nothing changed "
                   f"({why}; {moved})")

        refused({"id": 9999}, ["not a cut"])
        refused({"id": cut["id"], "targets": [spare]},
                ["does not cut", "'Spare'"])
        refused({"id": cut["id"]}, ["'Spare'", "all_placements"])
        refused({"id": cut["id"], "targets": [base]}, ["'Spare'"])

        # --- the lid only: its own Hole, the cut keeps the base --------------
        ans = d.call("push_assembly_cut", id=cut["id"], targets=[lid])
        expect(not ans["removed"] and ans["cut"]["targets"] == [base],
               f"the cut keeps the base ({ans['cut']['targets']})")
        expect(len(ans["parts"]) == 1 and ans["parts"][0]["part"] == "Lid"
               and len(ans["parts"][0]["features"]) == 2,
               f"the lid got a sketch and its hole ({ans['parts']})")
        expect(same(before, placed(d), [base, lid, spare]),
               "every placement weighs and sits as before")
        d.call("set_active_part", name="Lid")
        feats = d.call("get_state")["features"]
        expect(feats[-1]["type"] == "Hole" and feats[-1]["name"] == "Bolt",
               f"the lid's last feature is the hole ({feats[-1]})")
        d.call("set_active_part", name="Box")

        # --- the base, everywhere it is placed -------------------------------
        ans = d.call("push_assembly_cut", id=cut["id"], all_placements=True)
        expect(ans["removed"] and "cut" not in ans,
               "with nothing left to cut, the cut is gone")
        after = placed(d)
        expect(same(before, after, [base, lid]),
               "the pushed placements weigh and sit as the cut made them")
        expect(near(after[spare][0], BASE - bore * 10.0),
               f"and the spare base has the hole too ({after[spare]})")
        expect(d.call("list_assembly_cuts")["cuts"] == [], "no cut is left")

        # --- one undo step ---------------------------------------------------
        d.call("undo")
        expect(len(d.call("list_assembly_cuts")["cuts"]) == 1,
               "undo brings the cut back")
        back = placed(d)
        expect(same(before, back, [base, lid])
               and near(back[spare][0], BASE),
               f"and the base as designed ({back[spare]})")
        d.call("redo")
        expect(same(after, placed(d), [base, lid, spare])
               and d.call("list_assembly_cuts")["cuts"] == [],
               "redo pushes it again")
        print("push_assembly_cut_smoke: OK")


if __name__ == "__main__":
    main()
