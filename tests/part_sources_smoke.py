#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: part sources over JSON-RPC, headless
(docs/assemblies/README.md#part-sources).

A printed bracket, a motor envelope and a standard screw in one assembly.
Checks: the BOM's source columns and by_source counts; check_sources failing
the unsourced rows by name and saying what each looks like; the refusals
(an unknown source or process naming the accepted ones, a key of the other
kind, a bought part without its part number) changing nothing; a catalogue
mass held to the model; a `sourced` requirement failing, then passing; undo.

Usage: part_sources_smoke.py <path-to-designer-binary>
"""
import os
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} {params}: refused, but {e}")
        return str(e)
    raise AssertionError(f"{method} {params} was accepted")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_sources_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="bracket")
        box(d, (0, 0, 0), (20, 20, 10), "Bracket")
        d.call("set_print_process", process="fdm", material="petg")
        d.call("add_part", name="motor")
        motor = box(d, (0, 0, 0), (10, 10, 10), "Motor")
        d.call("set_mass_override", feature_id=motor["id"], mass_g=50.0)
        d.call("add_assembly", name="rig")
        d.call("add_occurrence", part="bracket", fixed=True)
        d.call("add_occurrence", part="motor",
               transform={"position": [40, 0, 0], "orientation": [0, 0, 0, 1]})
        d.call("add_fastener", standard="iso4762", size="M6", length=20,
               position=[80, 0, 0])
        rig = next(p["id"] for p in d.call("list_parts")["parts"]
                   if p["name"] == "rig")

        # --- the BOM says where each comes from -------------------------
        bom = d.call("bom")
        rows = {r["part"]: r for r in bom["rows"]}
        expect(bom["by_source"] == {"bought": 1, "made": 0, "unsourced": 2},
               f"by_source: {bom['by_source']}")
        screw = [r for r in bom["rows"] if r["standard"]][0]
        expect(screw["source"] == "bought"
               and screw["part_number"] == screw["designation"],
               f"a standard part is bought as its designation: {screw}")
        expect(rows["bracket"]["source"] == "unsourced",
               f"never defaulted from the print process: {rows['bracket']}")

        # --- check_sources fails the unsourced rows by name -------------
        r = d.call("check_sources")
        expect(not r["ok"] and sorted(r["failing"]) == ["bracket", "motor"],
               f"failing: {r['failing']}")
        bracket = next(x for x in r["rows"] if x["part"] == "bracket")
        expect("printed" in bracket.get("suggest", ""),
               f"what it looks like: {bracket}")

        # --- refusals change nothing ------------------------------------
        refused(d, "set_part_source", "tube, sheet, machined", part="bracket",
                source="made", process="milled")
        refused(d, "set_part_source", "bought, made, unsourced",
                part="bracket", source="boughten")
        refused(d, "set_part_source", "a bought part's", part="bracket",
                source="made", process="printed", vendor="Acme")
        refused(d, "set_part_source", "part_number", part="motor",
                source="bought", vendor="Acme")
        refused(d, "set_part_source", "over 0", part="motor",
                source="bought", vendor="Acme", part_number="M-100",
                catalogue_mass_g=-1)
        for part in ("bracket", "motor"):
            got = d.call("get_part_source", part=part)
            expect(got["source"] is None and got["effective"] == "unsourced",
                   f"a refusal changed nothing: {got}")

        # --- declared ---------------------------------------------------
        got = d.call("set_part_source", part="bracket", source="made",
                     process="printed")
        expect("print process" in got.get("output", ""),
               f"the output found: {got}")
        d.call("set_part_source", part="motor", source="bought",
               vendor="Acme", part_number="M-100", catalogue_mass_g=60)
        r = d.call("check_sources", assembly="rig")
        motor_row = next(x for x in r["rows"] if x["part"] == "motor")
        expect(not r["ok"] and r["failing"] == ["motor"]
               and "catalogue" in motor_row["why"],
               f"a catalogue mass is held to the model: {r}")

        # --- the sourced requirement -----------------------------------
        d.call("add_requirement", name="sourced",
               measure={"kind": "sourced", "document": rig},
               bound={"kind": "pass"})
        d.call("check_requirements")
        req = {x["name"]: x for x in
               d.call("list_requirements")["requirements"]}["sourced"]
        expect(req["state"] == "fail"
               and req["detail"]["failing"][0]["part"] == "motor",
               f"sourced fails naming the row: {req}")
        d.call("set_part_source", part="motor", source="bought",
               vendor="Acme", part_number="M-100", catalogue_mass_g=50)
        req = {x["name"]: x for x in
               d.call("list_requirements")["requirements"]}["sourced"]
        expect(req["state"] == "stale", f"a source edit stales it: {req}")
        d.call("check_requirements")
        req = {x["name"]: x for x in
               d.call("list_requirements")["requirements"]}["sourced"]
        expect(req["state"] == "pass", f"sourced passes: {req}")
        expect(d.call("check_sources")["ok"], "every row sourced")

        # --- CSV ---------------------------------------------------------
        csv = os.path.join(tmp, "rig-bom.csv")
        d.call("export_bom", path=csv)
        lines = open(csv).read().strip().splitlines()
        expect("source,vendor,part_number,process,output" in lines[0],
               f"csv header: {lines[0]}")
        motor_line = [ln for ln in lines if ln.startswith("motor,")][0]
        expect(",bought,Acme,M-100,," in motor_line, f"motor: {motor_line}")

        # --- undo, in the part's own history ----------------------------
        d.call("set_active_part", part="motor")
        d.call("undo")
        got = d.call("get_part_source")
        expect(got["source"]["catalogue_mass_g"] == 60,
               f"undo takes the last source back: {got}")

        print("part_sources_smoke: OK")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
