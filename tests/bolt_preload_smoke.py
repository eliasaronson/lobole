#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A screw's preload as a load on an assembly study, over the wire
(docs/simulation/README.md#bolt-preload).

Two steel plates, an M8 8.8 through them with a nut. `add_load type:
preload` tightens it in a study where the plates are bonded and the screw
takes no part; `list_studies` shows the load, `study_results` the screw's
tension, and `check_fasteners` reads the study's own tension
and clamp. What the solver cannot honour is refused and changes nothing.

Usage: bolt_preload_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402

import smoke_shapes as shapes  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.19, "dofs": 1000, "elements": 22000}

SKIP = 77  # ctest SKIP_RETURN_CODE: built without Netgen


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, words, method, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(words in str(e), f"{method} names {words!r}: {e}")
        return
    raise AssertionError(f"{method} took {params}")


def run(d):
    d.call("set_settings", converge_auto_s=0.0)
    d.call("new_project")
    faces = {}
    for name in ("Lower", "Upper"):
        slot = d.call("add_part", name=name)
        d.call("set_active_part", part=slot["id"])
        # Small plates, the clamp's whole interface under its cone: a wide
        # bonded one carries a pull far from the screw as glue, where the
        # real joint would open.
        fid = shapes.box(d, (0, 0, 0), (20, 20, 10), name)["id"]
        d.call("set_material", feature_id=fid, material="steel")
        els = d.call("list_elements")["bodies"][0]["faces"]
        top = [f["name"] for f in els if abs(f["normal"][2] - 1) < 1e-6]
        side = [f["name"] for f in els if abs(f["normal"][0] - 1) < 1e-6]
        faces[name] = (slot["id"], top[0], side[0])
    asm = d.call("add_assembly", name="Stack")
    d.call("set_active_part", part=asm["id"])
    lower = d.call("add_occurrence", part=faces["Lower"][0], name="Lower",
                   fixed=True)["id"]
    upper = d.call("add_occurrence", part=faces["Upper"][0], name="Upper",
                   transform={"position": [0, 0, 10]})["id"]
    fit = d.call("fit_fastener", standard="iso4762", size="M8",
                 nut="iso4032", property_class="8.8", holes="drill",
                 through={"occurrence": upper, "at_mm": [10, 10, 20]})
    screw = fit["occurrence"]
    # The drilled plates' faces, named again after the holes.
    for name in ("Lower", "Upper"):
        d.call("set_active_part", part=faces[name][0])
        els = d.call("list_elements")["bodies"][0]["faces"]
        top = [f["name"] for f in els if abs(f["normal"][2] - 1) < 1e-6]
        bottom = [f["name"] for f in els if abs(f["normal"][2] + 1) < 1e-6]
        side = [f["name"] for f in els if abs(f["normal"][0] - 1) < 1e-6]
        faces[name] = (faces[name][0], top[0], side[0], bottom[0])
    d.call("set_active_part", part=asm["id"])

    made = d.call("add_simulation", subject="Stack", name="Bolted",
                  mesh_size_mm=1.5,
                  participants=[{"occurrence": upper, "role": "meshed"},
                                {"occurrence": lower, "role": "bonded"}])
    sim = made["name"]
    study = d.call("add_study", simulation=sim, name="Clamped")["id"]
    d.call("add_load", simulation=sim, study=study, type="fixed",
           occurrence=lower, face=faces["Lower"][2])

    # Refused, and nothing changes: a face on a preload, a preload of
    # 0 N, a part for a screw, a force carrying preload_n.
    before = d.call("list_studies", simulation=sim)["studies"][0]["loads"]
    refused(d, "does not take `face`", "add_load", simulation=sim,
            study=study, type="preload", fastener=screw,
            face=faces["Upper"][1])
    refused(d, "over 0 N", "add_load", simulation=sim, study=study,
            type="preload", fastener=screw, preload_n=0)
    refused(d, "not a placed screw", "add_load", simulation=sim,
            study=study, type="preload", fastener=upper)
    refused(d, "is a preload's", "add_load", simulation=sim, study=study,
            type="force", occurrence=upper, face=faces["Upper"][1],
            magnitude=10, preload_n=100)
    after = d.call("list_studies", simulation=sim)["studies"][0]["loads"]
    expect(after == before, f"a refused call changed nothing: {after}")

    # From its own tightening: 0.75 of an M8 8.8's proof load.
    added = d.call("add_load", simulation=sim, study=study,
                   type="preload", fastener=screw)
    loads = d.call("list_studies", simulation=sim)["studies"][0]["loads"]
    row = [x for x in loads if x["id"] == added["id"]][0]
    expect(row["type"] == "preload" and row["fastener"] == screw
           and row["preload_from"] == "tightening"
           and "face" not in row and "preload_n" not in row,
           f"listed as its screw's: {row}")
    refused(d, "preloaded twice", "add_load", simulation=sim,
            study=study, type="preload", fastener=screw, preload_n=9000)

    res = d.call("run_study", simulation=sim, study=study)
    bolts = res["bolts"]
    expect(len(bolts) == 1 and bolts[0]["fastener"] == screw,
           f"the screw's row: {bolts}")
    b = bolts[0]
    expect(abs(b["preload_n"] - 15921.0) < 1.0
           and abs(b["force_n"] - b["preload_n"]) < 1e-3 * b["preload_n"],
           f"preload alone: the screw holds F_i: {b}")
    expect(0.0 < b["joint_constant"] < 1.0
           and b["member_stiffness_n_mm"] > b["stiffness_n_mm"],
           f"the plates are stiffer than the screw: {b}")

    # The plates pulled apart along the axis (the support reacts nothing):
    # the screw takes part of it.
    d.call("add_load", simulation=sim, study=study, type="force",
           occurrence=upper, face=faces["Upper"][1], magnitude=4000,
           direction=[0, 0, 1])
    d.call("add_load", simulation=sim, study=study, type="force",
           occurrence=lower, face=faces["Lower"][3], magnitude=4000,
           direction=[0, 0, -1])
    res = d.call("run_study", simulation=sim, study=study)
    cb = res["bolts"][0]
    share = (cb["force_n"] - cb["preload_n"]) / 4000.0
    expect(0.0 < share < cb["joint_constant"],
           f"the screw's share of the pull: {cb}")

    # The bolt check reads the study's tension and clamp.
    d.call("set_active_part", part=asm["id"])
    check = d.call("check_fasteners", slip_friction=0.2,
                   loads={"study": study})
    bc = check["bolts"][0]
    expect(abs(bc["bolt_n"] - cb["force_n"]) < 1e-6 * cb["force_n"]
           and bc["clamp_n"] > 0
           and abs(bc["axial_n"] - 4000.0) < 0.02 * 4000.0
           and abs(bc["study_joint_constant"]
                   - (bc["bolt_n"] - bc["preload_n"]) / bc["axial_n"]) < 1e-9
           and abs(bc["study_joint_constant"] - share) < 0.02 * share,
           f"check_fasteners off the study: {bc}")
    rows = {r["check"]: r for r in bc["rows"]}
    expect(rows["separation"]["verdict"] == "pass"
           and abs(rows["tension"]["value"] - cb["force_n"]) < 1e-3,
           f"rows: {rows}")
    print("bolt_preload_smoke: OK")


def main():
    try:
        with launch(sys.argv[1], memory_ceiling=MEMORY_CEILING) as app:
            run(app.client)
            return 0
    except Exception as e:
        if "FEM support" in str(e) or "Netgen" in str(e):
            print("bolt_preload_smoke: SKIP (built without Netgen)")
            return SKIP
        raise


if __name__ == "__main__":
    sys.exit(main())
