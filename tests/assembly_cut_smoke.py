#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Assembly cuts over the RPCs (docs/assemblies/README.md#assembly-cuts).

Two plates stacked and a third beside them: a hole drilled down through
the stack from a face of the top plate answers both plates cut by the
bore's volume and leaves the part as designed; mass and the BOM read the
cut; the cut follows the plate it is drawn on; the exported STEP, read
back, carries the holes; the refusals change nothing.

Usage: assembly_cut_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402

sys.path.insert(0, os.path.join(HERE, "..", "python"))
from lobole.errors import Refused  # noqa: E402

PLATE = 40.0 * 40.0 * 10.0


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refusal(d, method, **params):
    """The message `method` is refused with, or None when it answers."""
    try:
        d.call(method, **params)
    except Refused as e:
        return str(e)
    return None


def near(a, b, rel=1e-5):
    return abs(a - b) <= rel * max(abs(a), abs(b), 1.0)


def main():
    binary = sys.argv[1]
    with launch(binary) as app, tempfile.TemporaryDirectory() as tmp:
        d = app.client
        d.call("new_project")
        d.call("add_part", name="Plate")
        d.call("set_active_part", name="Plate")
        d.call("add_feature", feature={
            "type": "Box", "name": "Block", "on": "Top",
            "width": 40.0, "depth": 40.0, "height": 10.0})
        d.call("add_assembly", name="Stack")
        d.call("set_active_part", name="Stack")
        a = d.call("add_occurrence", part="Plate", name="Lower", fixed=True)["id"]
        b = d.call("add_occurrence", part="Plate", name="Upper",
                   transform={"position": [0, 0, 10]})["id"]
        c = d.call("add_occurrence", part="Plate", name="Aside",
                   transform={"position": [200, 0, 0]})["id"]
        boxes = {o["id"]: o for o in
                 d.call("list_occurrences", bounds=True)["occurrences"]}
        lo, hi = boxes[b]["bbox_min"], boxes[b]["bbox_max"]
        top = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2]]
        expect(abs(boxes[b]["bbox_min"][2] - boxes[a]["bbox_max"][2]) < 1e-6,
               f"the upper plate sits on the lower ({lo}..{hi})")
        mass0 = d.call("mass_properties")["total"]["volume_mm3"]

        # --- refusals change nothing ----------------------------------------
        why = refusal(d, "add_assembly_cut", kind="hole", diameter_mm=6.0,
                      plane={"origin_mm": [top[0] + 500, top[1], top[2]],
                             "normal": [0, 0, 1]})
        expect(why is not None and "removes nothing" in why,
               f"a cut through air is refused ({why})")
        why = refusal(d, "add_assembly_cut", kind="hole", diameter_mm=6.0,
                      face={"occurrence": b, "point_mm": top},
                      targets=[c])
        expect(why is not None and "Aside" in why,
               f"a cut that misses its named target is refused ({why})")
        why = refusal(d, "add_assembly_cut", kind="pocket", diameter_mm=6.0,
                      face={"occurrence": b, "point_mm": top})
        expect(why is not None and "hole" in why and "extrude" in why,
               f"an unknown kind is refused naming the kinds ({why})")
        why = refusal(d, "add_assembly_cut", kind="hole",
                      fit={"thread": "M6", "kind": "tapped"},
                      face={"occurrence": b, "point_mm": top})
        expect(why is not None and "clearance" in why,
               f"a tapped fit is refused ({why})")
        why = refusal(d, "add_assembly_cut", kind="hole", diameter_mm=6.0,
                      fit={"thread": "M6"},
                      face={"occurrence": b, "point_mm": top})
        expect(why is not None and "one of them" in why,
               f"a diameter and a fit together are refused ({why})")
        expect(d.call("list_assembly_cuts")["cuts"] == [],
               "and nothing was added")

        # --- a hole through the stack ----------------------------------------
        ans = d.call("add_assembly_cut", kind="hole", name="Bolt hole",
                     fit={"thread": "M6", "kind": "normal"},
                     face={"occurrence": b, "point_mm": top})["cut"]
        dia = ans["diameter_mm"]
        expect(6.0 < dia < 7.0, f"the M6 normal clearance hole ({dia} mm)")
        expect(ans["on"] == b, "drawn on the upper plate, it rides it")
        bore = math.pi * dia * dia / 4 * 10.0
        cut = {row["occurrence"]: row["removed_mm3"] for row in ans["cuts"]}
        expect(set(cut) == {a, b},
               f"both plates of the stack are cut, not the one aside ({cut})")
        expect(all(near(v, bore) for v in cut.values()),
               f"each loses the bore: {cut} vs {bore:.3f}")
        mass = d.call("mass_properties")["total"]["volume_mm3"]
        expect(near(mass, mass0 - 2 * bore),
               f"mass_properties reads the cut ({mass} vs {mass0})")
        d.call("set_active_part", name="Plate")
        part = d.call("get_state")["bodies"][0]["volume_mm3"]
        expect(near(part, PLATE), f"the part stays as designed ({part})")
        d.call("set_active_part", name="Stack")

        rows = d.call("bom")["rows"]
        cut_rows = [r for r in rows if r.get("cut_in_assembly")]
        expect(len(rows) == 2 and len(cut_rows) == 1
               and cut_rows[0]["quantity"] == 2
               and cut_rows[0]["cut_in_assembly"] == ["Bolt hole"]
               and "(cut in assembly)" in cut_rows[0]["part"],
               f"the BOM gives the cut plates a row of their own ({rows})")

        # --- it follows the plate it is drawn on -----------------------------
        d.call("set_occurrence_transform", id=b,
               transform={"position": [300, 0, 10]})
        listed = d.call("list_assembly_cuts")["cuts"][0]
        moved = {row["occurrence"] for row in listed["cuts"]}
        expect(moved == {b}, f"moved off the stack, it cuts only that plate "
               f"({listed['cuts']})")
        expect(abs(listed["plane"]["origin_mm"][0] - (top[0] + 300)) < 1e-6,
               f"its plane went with it ({listed['plane']})")
        d.call("set_occurrence_transform", id=b,
               transform={"position": [0, 0, 10]})

        # --- a slot, blind, through the upper plate only ---------------------
        slot = d.call("add_assembly_cut", kind="extrude", name="Slot",
                      plane={"origin_mm": [top[0], top[1] + 10, top[2]],
                             "normal": [0, 0, 1]},
                      profile=[{"rect": {"width_mm": 20.0,
                                         "height_mm": 4.0}}],
                      depth_mm=5.0)["cut"]
        expect(len(slot["cuts"]) == 1 and near(slot["cuts"][0]["removed_mm3"],
                                               20 * 4 * 5),
               f"a blind slot takes 20 x 4 x 5 from the top plate "
               f"({slot['cuts']})")
        changed = d.call("set_assembly_cut", id=slot["id"],
                         through_all=True)["cut"]
        expect(len(changed["cuts"]) == 2,
               "set through all, it cuts both plates")

        # --- the STEP read back ----------------------------------------------
        step = os.path.join(tmp, "stack.step")
        d.call("export_step", path=step)
        text = open(step, errors="replace").read()
        expect("(cut in assembly)" in text,
               "the cut plates are products of their own in the STEP")
        expected = d.call("mass_properties")["total"]["volume_mm3"]
        d.call("new_project")
        d.call("import_step", path=step, as_assembly=True, keep_origin=True,
               up_axis="none")
        back = d.call("mass_properties")["total"]["volume_mm3"]
        expect(near(back, expected, 1e-4),
               f"the STEP read back carries the cuts ({back} vs {expected})")
        print("assembly_cut_smoke: OK")


if __name__ == "__main__":
    main()
