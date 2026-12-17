#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An answer kept for its inputs is not handed out when one of them changed
(docs/simulation/README.md#studies-as-jobs,
docs/requirements/README.md#evidence).

- A motion study rerun after an assembly cut is added, changed or deleted,
  in the assembly or in a sub-assembly it places, is computed again; a cut
  put back answers the run stored for it.
- So is one whose mates stand on Frames moved alike in both parts, which
  moves no body and no placement and turns the hinge about another axis.
- A clearance and a mass requirement go stale when a cut changes, and a
  clearance between two parts the cut does not name stays current.

Usage: stale_answers_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "python"))
from smoke_app import launch  # noqa: E402
from smoke_shapes import box  # noqa: E402

FAILED = []


def expect(condition, message):
    print(f"  {'ok' if condition else 'WRONG'}: {message}", flush=True)
    if not condition:
        FAILED.append(message)


def part(d, name, lo, size, pin=None):
    d.call("add_part", name=name)
    d.call("set_active_part", name=name)
    solid = box(d, lo, size)["id"]
    d.call("set_material", feature_id=solid, material="steel")
    return pin and d.call("add_feature", feature=frame(pin))["id"]



def frame(origin):
    return {"type": "Frame", "name": "pin", "kind": "explicit",
            "origin": origin, "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]}



def main():
    with launch(sys.argv[1]) as app:
        d = app.client
        d.call("new_project")
        base_pin = part(d, "Base", [0, 0, 0], [100, 60, 10], [50, 30, 10])
        arm_pin = part(d, "Arm", [0, 0, 0], [80, 10, 8], [5, 5, 0])
        part(d, "Post", [0, 0, 0], [10, 10, 40])
        d.call("add_assembly", name="Sub")
        d.call("set_active_part", name="Sub")
        d.call("add_occurrence", part="Post", fixed=True)
        d.call("add_assembly", name="Rig")
        d.call("set_active_part", name="Rig")
        base = d.call("add_occurrence", part="Base", fixed=True)["id"]
        arm = d.call("add_occurrence", part="Arm")["id"]
        # the arm swings through the post
        post = d.call("add_occurrence", part="Sub", fixed=True,
                      transform={"position": [110, 25, 5]})["id"]
        far = d.call("add_occurrence", part="Post", name="Far", fixed=True,
                     transform={"position": [300, 0, 0]})["id"]
        hinge = d.call("add_mate", type="revolute", flipped=False,
                       a={"occurrence": base, "frame": "pin"},
                       b={"occurrence": arm, "frame": "pin"})["id"]
        study = d.call("add_motion_study", driver=hinge, samples=5,
                       clash_mode="exact", **{"from": -40, "to": 40})["id"]

        def run(**kw):
            d.call("set_active_part", name="Rig")
            return d.call("run_motion_study", study=study,
                          include_poses=True, **kw)

        def what(r):
            """What the run found: each sample's clashes and placements."""
            return [([(c["a"], c["b"], round(c["volume_mm3"], 2))
                      for c in s["clashes"]],
                     [[round(v, 6) for v in q["position"]]
                      for q in s["poses"]]) for s in r["samples"]]

        def reruns(message):
            got = run()
            now = run(recompute=True)
            expect(not got.get("reused") and what(got) == what(now), message)
            return now

        first = run()
        expect(run().get("reused"), "nothing changed: the stored run answers")

        # --- a cut in the assembly -------------------------------------------
        away = {"kind": "extrude", "targets": [post],
                "plane": {"origin_mm": [115, 30, 60], "normal": [0, 0, 1]},
                "profile": [{"rect": {"width_mm": 40, "height_mm": 40}}]}
        cut = d.call("add_assembly_cut", **away)["cut"]["id"]
        free = reruns("a cut added to the post is in the next run")
        expect(what(free) != what(first), "and it changes what is found")
        d.call("set_assembly_cut", id=cut, through_all=False, depth_mm=20)
        reruns("the cut made shallower")
        d.call("set_assembly_cut", id=cut, through_all=True)
        back = run()
        expect(back.get("reused") and what(back) == what(free),
               "cut through again, the run stored for it answers")
        d.call("delete_assembly_cut", id=cut)
        back = run()
        expect(back.get("reused") and what(back) == what(first),
               "the cut deleted, the first run answers")

        # --- a cut in a sub-assembly -----------------------------------------
        d.call("set_active_part", name="Sub")
        d.call("add_assembly_cut", kind="extrude", through_all=False,
               depth_mm=55, profile=away["profile"],
               plane={"origin_mm": [5, 5, 60], "normal": [0, 0, 1]})
        expect(what(reruns("a cut in the sub-assembly that holds the post"))
               != what(first), "and it changes what is found")

        # --- the frames the hinge stands on ----------------------------------
        before = run()
        for name, pin, at in (("Base", base_pin, [60, 30, 10]),
                              ("Arm", arm_pin, [15, 5, 0])):
            d.call("set_active_part", name=name)
            d.call("modify_feature", feature_id=pin, feature=frame(at))
        expect(what(reruns("both frames of the hinge moved alike"))
               != what(before), "and the arm turns about another axis")

        # --- evidence ---------------------------------------------------------
        rig = next(p["id"] for p in d.call("list_parts")["parts"]
                   if p["name"] == "Rig")
        for name, measure in (
                ("gap", {"kind": "clearance", "a": base, "b": post}),
                ("other gap", {"kind": "clearance", "a": base, "b": far}),
                ("mass", {"kind": "mass"})):
            d.call("add_requirement", name=name, source="test",
                   measure={"document": rig, **measure},
                   bound={"kind": "at_least", "value": -1000})

        def states():
            return {r["name"]: r["state"]
                    for r in d.call("list_requirements")["requirements"]}

        d.call("check_requirements")
        expect(set(states().values()) == {"pass"}, f"checked: {states()}")
        cut = d.call("add_assembly_cut", kind="extrude", targets=[post],
                     through_all=False, depth_mm=20,
                     profile=[{"rect": {"width_mm": 5, "height_mm": 40}}],
                     plane={"origin_mm": [112, 30, 20],
                            "normal": [0, 0, 1]})["cut"]["id"]
        now = states()
        expect(now["gap"] == "stale", f"the post is cut nearer the base: {now}")
        expect(now["mass"] == "stale", f"and weighs less: {now}")
        expect(now["other gap"] == "pass", f"the far post is as it was: {now}")
        d.call("delete_assembly_cut", id=cut)
        expect(set(states().values()) == {"pass"},
               f"the cut deleted, the evidence stands: {states()}")
    if FAILED:
        raise AssertionError(f"{len(FAILED)} wrong: {FAILED}")
    print("stale_answers_smoke: OK")


if __name__ == "__main__":
    main()
