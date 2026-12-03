#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""mass_properties weighs a laid-up body as the BOM does
(docs/simulation/README.md#laid-up-mass).

A 100 x 100 x 10 mm CFRP panel whose top face a part simulation lays up as
a sandwich (two 0.5 mm skins at 1550 kg/m^3 on a 9 mm core at 48): it is
built as 19.82 g, its solid 155 g. The BOM always weighed the first;
mass_properties weighed the second, so the two disagreed by eight times on
the one part. Every reading must now say 19.82 g: the part's
mass_properties (from its own tab and from the assembly's, by `part`), the
assembly's mass_properties total, the BOM row and a mass requirement.

Usage: laid_up_mass_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "fem_reference"))
from lobole import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
import common as c  # noqa: E402

LAID = 100 * 100 * (2 * 0.5 * 1550.0 + 9.0 * 48.0) * 1e-6  # g
SOLID = 100 * 100 * 10 * 1550.0 * 1e-6  # g


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def near(a, b, message):
    expect(a is not None and abs(a - b) <= 1e-3 * b,
           "%s: %r, want %.6g" % (message, a, b))


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_laidup_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="panel")
        part = c.Part(d, c.box(d, (0, 0, 0), (100, 100, 10), "Panel"),
                      "carbon_fibre")
        top = part.flat(2, 10.0)
        before = d.call("mass_properties")["total"]["mass_g"]
        near(before, SOLID, "the solid, before a simulation lays it up")

        ply = {"e1_gpa": 60, "e2_gpa": 60, "g12_gpa": 24, "g13_gpa": 24,
               "g23_gpa": 24, "nu12": 0.1}
        layup = {"reference_direction": [1, 0, 0],
                 "materials": {
                     "skin": dict(ply, density_kg_m3=1550.0),
                     "core": dict(ply, e1_gpa=0.1, e2_gpa=0.1, g12_gpa=0.04,
                                  g13_gpa=0.04, g23_gpa=0.04,
                                  density_kg_m3=48.0)},
                 "plies": [{"material": "skin", "thickness_mm": 0.5,
                            "angle_deg": 0},
                           {"material": "core", "thickness_mm": 9.0,
                            "angle_deg": 0, "core": True},
                           {"material": "skin", "thickness_mm": 0.5,
                            "angle_deg": 0}]}
        d.call("add_study", name="skin")
        d.call("set_sim_geometry", shells=[{"faces": [top], "layup": layup}])
        d.call("set_active_part", part="panel")

        mp = d.call("mass_properties")
        near(mp["total"]["mass_g"], LAID, "mass_properties' total")
        body = mp["bodies"][0]
        expect(body["mass_source"] == "laid_up", body)
        near(body["mass_g"], LAID, "the body's row")
        near(body["laid_up"]["solid_mass_g"], SOLID, "the solid beside it")
        expect(body["laid_up"]["simulation"], body)
        expect(mp["total"]["laid_up"] == [body["name"]], mp["total"])
        # Only the body: the same.
        near(d.call("mass_properties", body=0)["total"]["mass_g"], LAID,
             "mass_properties of body 0")

        d.call("add_assembly", name="rig")
        d.call("add_occurrence", part="panel", fixed=True)
        d.call("add_occurrence", part="panel",
               transform={"position": [200, 0, 0]})
        near(d.call("mass_properties", part="panel")["total"]["mass_g"], LAID,
             "mass_properties by part from the assembly tab")
        asm = d.call("mass_properties")
        near(asm["total"]["mass_g"], 2 * LAID, "the assembly's total")
        expect(len(asm["total"]["laid_up"]) == 2, asm["total"])
        bom = d.call("bom")
        rows = [r for r in bom["rows"] if r["part"] == "panel"]
        expect(len(rows) == 1, bom)
        near(rows[0]["unit_mass_g"], LAID, "the BOM row")
        print("laid_up_mass_smoke: OK (%.4g g laid up, %.4g g solid)" %
              (LAID, SOLID))
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()


if __name__ == "__main__":
    main()
