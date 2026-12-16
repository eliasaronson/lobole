#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: what a vehicle-scale dogfood had to work around over
the RPC, each now answered by the call itself.

  - mass_properties {part} names an assembly and weighs it from a part tab;
  - interference in mesh mode gives a named pair's distance when apart;
  - export_visual takes deflection_mm (refusing `deflection`, naming it)
    and says which document it wrote;
  - add_requirement takes a verdict's `pass` bound when none is given, and
    still refuses a number's missing bound;
  - set_material with no body sets every body of the part, one undo step;
  - mesh_study meshes a part study that has no loads yet;
  - run_motion_study's poses say which occurrence is mirrored;
  - a stale motion run's refusal says what moved since it ran.

Usage: friction_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402

from smoke_shapes import box  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.015, "dofs": 1000, "elements": 5200}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, needle, method, **params):
    try:
        d.call(method, **params)
    except Exception as e:  # noqa: BLE001 -- any refusal, checked by text
        expect(needle in str(e), f"{method} refused, naming {needle!r}: {e}")
        return
    raise AssertionError(f"{method} accepted {params}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_friction_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env, memory_ceiling=MEMORY_CEILING)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")

        # ---- set_material with no body: the whole part, one undo step ----
        d.call("add_part", name="pair")
        a = box(d, (0, 0, 0), (10, 10, 10), "A")
        b = box(d, (20, 0, 0), (10, 10, 10), "B")
        out = d.call("set_material", material="steel")
        expect(out.get("features") == 2, f"both creating features: {out}")
        mp = d.call("mass_properties")
        mats = sorted(r["material"] for r in mp["bodies"])
        expect(mats == ["steel", "steel"], f"every body steel: {mp['bodies']}")
        d.call("undo")
        mp = d.call("mass_properties")
        expect(all(r["material"] != "steel" for r in mp["bodies"]),
               f"one undo step takes both back: {mp['bodies']}")
        refused(d, "unknown material slug", "set_material", material="unobtanium")
        mp = d.call("mass_properties")
        expect(all(r["material"] != "steel" for r in mp["bodies"]),
               "a refused slug wrote nothing")
        d.call("set_material", material="steel")
        del a, b

        # ---- mesh_study with no loads yet --------------------------------
        study = d.call("add_study", name="Try the mesh")["id"]
        try:
            mesh = d.call("mesh_study", id=study)
            expect(mesh.get("bodies"), f"both bodies meshed: {mesh}")
        except RuntimeError as e:
            if "without FEM support" not in str(e):
                raise
            print(f"  mesh_study skipped: {e}")

        # ---- an assembly: weighed by name from a part tab ---------------
        d.call("add_part", name="arm")
        box(d, (2, -2, -2), (28, 4, 4), "Arm")
        d.call("set_material", material="aluminum_6061_t6")
        d.call("add_assembly", name="rig")
        left = d.call("add_occurrence", part="pair", fixed=True)["id"]
        right = d.call("add_occurrence", name="pair R", fixed=True,
                       mirror_of={"occurrence": left, "plane": "XZ"})["id"]
        arm = d.call("add_occurrence", part="arm", transform={
            "position": [0, 60, 0], "orientation": [0, 0, 0, 1]})["id"]
        from_tab = d.call("mass_properties")
        d.call("set_active_part", part="arm")
        named = d.call("mass_properties", part="rig")
        expect(abs(named["total"]["mass_g"] - from_tab["total"]["mass_g"])
               < 1e-6, f"the assembly by name weighs as its tab: "
               f"{named['total']} vs {from_tab['total']}")
        expect(len(named["occurrences"]) == 3, f"its occurrences: {named}")
        d.call("set_active_part", part="rig")

        # ---- interference, mesh mode: a distance when apart --------------
        r = d.call("interference", a=left, b=arm, mode="mesh")
        expect(r["state"] == "clear", f"apart: {r}")
        expect("distance_mm" in r and "tolerance_mm" in r, f"distance: {r}")
        # the arm's near face is at y 58, the pair's far one at y 10
        expect(abs(r["distance_mm"] - 48.0) <= r["tolerance_mm"] + 1e-6,
               f"48 mm within its tolerance: {r}")

        # ---- export_visual: deflection_mm, and which document -----------
        refused(d, "deflection_mm", "export_visual",
                path=os.path.join(tmp, "x.obj"), deflection=0.2)
        out = d.call("export_visual", path=os.path.join(tmp, "rig.obj"),
                     deflection_mm=0.2)
        expect(out.get("document") == "rig" and out.get("kind") == "assembly",
               f"the reply names what it wrote: {out}")

        # ---- a verdict's bound need not be spelled -----------------------
        asm = d.call("list_parts")
        rig_id = [p for p in asm["parts"] if p["name"] == "rig"][0]["id"]
        req = d.call("add_requirement", name="arm clear of the pair",
                     measure={"kind": "contact", "document": rig_id,
                              "a": arm, "b": left, "expect": "clear"})
        expect(req["requirement"]["bound"]["kind"] == "pass",
               f"a verdict is bounded pass: {req}")
        refused(d, "bound", "add_requirement", name="no bound",
                measure={"kind": "clearance", "document": rig_id,
                         "a": arm, "b": left})

        # ---- motion: the mirror flag in poses, and why a run is stale ----
        axle = d.call("add_mate", type="revolute", name="axle",
                      a={"occurrence": left, "origin": True},
                      b={"occurrence": arm, "origin": True},
                      flipped=False)["id"]
        sid = d.call("add_motion_study", driver=axle, **{"from": 0}, to=90,
                     samples=3, name="swing")["id"]
        run = d.call("run_motion_study", study=sid, include_poses=True)
        poses = run["samples"][0]["poses"]
        by = {p.get("occurrence"): p for p in poses}
        expect(by[right].get("mirrored") is True, f"the mirror says so: "
               f"{by[right]}")
        expect("mirrored" not in by[left], f"the source does not: {by[left]}")
        d.call("set_occurrence_transform", occurrence=right, transform={
            "position": [0, -100, 0], "orientation": [0, 0, 0, 1]})
        refused(d, "the assembly changed", "route_report", study=sid)
    finally:
        app.terminate()
    print("friction_smoke: ok")


if __name__ == "__main__":
    main()
