#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Reading an envelope over the RPC, headless
(docs/assemblies/README.md#swept-volumes, #reading-an-envelope).

A pin 4 x 4 on an arm, 18..22 from a revolute axle, turned 0..90 degrees
by a study. Then:

- the pin-in-a-slotted-link case: a block placed in the rig, its part
  holding the pin's sweep in the block occurrence's own frame grown by a
  clearance and cut from its box (a mesh Boolean). Before the cut the pin
  clashes with the block over the run; after it, `motion_clearance` reads
  at least 0 and the requirement holding it passes;
- an envelope part (nothing but the sweep, a reference body) placed in the
  rig: a `clearance` requirement between a probe and it reads the gap
  `measure` reads between the two bodies; in exact mode it is refused
  naming the mesh; `contained_in` reads the arm inside it over the run;
  and `motion_clearance` by default leaves it out, so the arm does not
  clash with its own envelope;
- a drawing view of the envelope: its outline's extents are the body's box.

Usage: swept_clearance_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
import smoke_shapes as shapes  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def body(d, name):
    rows = [b for b in d.call("get_state")["bodies"] if b["name"] == name]
    expect(len(rows) == 1, f"one body '{name}'")
    return rows[0]


def requirement(d, name, measure, bound):
    rid = d.call("add_requirement", name=name, measure=measure,
                 bound=bound)["id"]
    return d.call("check_requirements", ids=[rid])["requirements"][0]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_swept_clear_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="arm")
        shapes.box(d, (18, -2, -6), (4, 4, 12), "Pin")
        d.call("add_part", name="base")
        shapes.box(d, (-1, -1, -10), (2, 2, 2), "Foot")
        d.call("add_part", name="block")
        plate = shapes.box(d, (-6, -6, -3), (36, 36, 6), "Plate")["id"]
        d.call("add_part", name="envelope")
        d.call("add_part", name="probe")
        # 2 mm off the pin's reach at the start, along +X.
        probe = shapes.box(d, (24, -2, -2), (4, 4, 4), "Probe")["id"]

        rig = d.call("add_assembly", name="rig")["id"]
        base = d.call("add_occurrence", part="base", fixed=True)["id"]
        arm = d.call("add_occurrence", part="arm")["id"]
        block = d.call("add_occurrence", part="block", fixed=True)["id"]
        env_occ = d.call("add_occurrence", part="envelope", fixed=True)["id"]
        probe_occ = d.call("add_occurrence", part="probe", fixed=True)["id"]
        axle = d.call("add_mate", type="revolute", name="axle",
                      a={"occurrence": base, "origin": True},
                      b={"occurrence": arm, "origin": True},
                      flipped=False)["id"]
        sid = d.call("add_motion_study", driver=axle, **{"from": 0}, to=90,
                     samples=7, name="quarter", check_clash=False)["id"]

        # ---- The pin in a slotted block ---------------------------------
        clash = d.call("motion_clearance", studies=[sid], within_mm=5,
                       of=[arm], against=[block])
        expect(clash["pairs"] and clash["pairs"][0].get("clash"),
               f"the pin goes through the whole block: {clash}")
        d.call("set_active_part", part="block")
        slot = d.call("add_feature", feature={
            "type": "SweptVolume", "name": "Slot", "assembly": rig,
            "studies": [sid], "of": [arm], "frame": block,
            "clearance_mm": 0.5, "reference": False})
        expect(slot["regen"]["ok"], f"the slot sweeps: {slot}")
        dev = slot["report"]["deviation_mm"]
        cut = d.call("add_feature", feature={
            "type": "Boolean", "name": "Slotted", "target_id": plate,
            "tool_id": slot["id"], "op": "subtract"})
        expect(cut["regen"]["ok"], f"the slot is cut: {cut}")
        d.call("set_active_part", part="rig")
        clear = d.call("motion_clearance", studies=[sid], within_mm=5,
                       of=[arm], against=[block])
        pairs = clear["pairs"]
        expect(pairs and not pairs[0].get("clash")
               and pairs[0]["gap_mm"] >= 0.0
               and pairs[0]["gap_mm"] <= 0.5 + dev,
               f"the slot clears the pin over the run, by about its "
               f"clearance (0.5, deviation {dev}): {clear}")
        print(f"slot: gap {pairs[0]['gap_mm']:.4f} mm over the run "
              f"(clearance 0.5, deviation {dev:.4f})")
        row = requirement(d, "the pin clears its slot",
                          {"kind": "motion_clearance", "document": rig,
                           "study": sid, "within_mm": 5, "of": [arm],
                           "against": [block]},
                          {"kind": "at_least", "value": 0})
        expect(row["state"] == "pass", f"held as a requirement: {row}")
        try:
            d.call("motion_clearance", studies=[sid], within_mm=5,
                   of=[arm], against=[block], mode="exact")
            raise AssertionError("exact mode measured a mesh body")
        except RuntimeError as e:
            expect("is a mesh" in str(e) and "Slotted" in str(e),
                   f"exact mode names the mesh body: {e}")

        # ---- An envelope part -------------------------------------------
        d.call("set_active_part", part="envelope")
        env_feat = d.call("add_feature", feature={
            "type": "SweptVolume", "name": "Reach", "assembly": rig,
            "studies": [sid], "of": [arm]})
        expect(env_feat["regen"]["ok"], f"the envelope sweeps: {env_feat}")
        env_dev = env_feat["report"]["deviation_mm"]
        expect(body(d, "Reach").get("reference") is True,
               "the envelope is a reference body")
        m = d.call("measure", a={"part": "envelope",
                                 "feature_id": env_feat["id"]},
                   b={"part": "probe", "feature_id": probe})
        gap = m["distance"]
        expect(1.0 < gap < 3.0, f"measure reads the probe's gap: {m}")
        d.call("set_active_part", part="rig")
        row = requirement(d, "the probe clears the reach",
                          {"kind": "clearance", "document": rig,
                           "a": probe_occ, "b": env_occ},
                          {"kind": "at_least", "value": 0})
        expect(row["state"] == "pass"
               and abs(row["value"] - gap) <= 0.05,
               f"the requirement reads measure's gap {gap}: {row}")
        print(f"probe: measure {gap:.4f} mm, requirement {row['value']:.4f}")
        row = requirement(d, "exactly",
                          {"kind": "clearance", "document": rig,
                           "a": probe_occ, "b": env_occ, "mode": "exact"},
                          {"kind": "at_least", "value": 0})
        expect(row["state"] != "pass"
               and "is a mesh" in str(row),
               f"exact mode refuses the envelope by name: {row}")
        row = requirement(d, "the arm stays in its reach",
                          {"kind": "contained_in", "document": rig,
                           "a": arm, "b": env_occ, "motion_study": sid},
                          {"kind": "at_most", "value": env_dev})
        expect(row["state"] == "pass",
               f"the arm is inside its envelope at every sample: {row}")
        alone = d.call("motion_clearance", studies=[sid], within_mm=5)
        named = [p for p in alone["pairs"]
                 if env_occ in (p["a"], p["b"])
                 or "envelope" in (p.get("a_name", "") + p.get("b_name", ""))]
        expect(not named,
               f"no default measures the envelope: {alone['pairs']}")

        # ---- The envelope on a sheet ------------------------------------
        d.call("set_active_part", part="envelope")
        box = body(d, "Reach")
        d.call("create_drawing", name="reach sheet",
               sheet={"size": "a3", "landscape": True})
        view = d.call("add_drawing_view", source="envelope",
                      orientation="top", scale=1.0,
                      position=[200, 150])["id"]
        d.call("update_drawing")
        views = d.call("list_drawing_views")["views"]
        v = [x for x in views if x["id"] == view][0]
        expect(v.get("bbox"), f"the view draws the envelope: {v}")
        (x0, y0), (x1, y1) = v["bbox"]
        lo, hi = box["bbox_min"], box["bbox_max"]
        for got, want, what in ((x1 - x0, hi[0] - lo[0], "width"),
                                (y1 - y0, hi[1] - lo[1], "height")):
            expect(abs(got - want) <= 1e-3,
                   f"the outline's {what} is the body's box: {got} vs {want}")
        print(f"sheet: outline {x1 - x0:.4f} x {y1 - y0:.4f}, body "
              f"{hi[0] - lo[0]:.4f} x {hi[1] - lo[1]:.4f}")
        print("swept_clearance_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
