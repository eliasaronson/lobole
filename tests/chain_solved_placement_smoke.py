#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A side named by id chain is placed where the solve put it.

A crank unit (housing + crank on a revolute) is placed FLEXIBLE in a machine
whose drive turns the crank to 90 deg; the machine is placed in a plant
beside a block standing where the turned crank reaches. In the unit's own
document the crank still lies at 0 deg, clear of the block.

`interference` named the unit by its chain ("machine/unit") by flattening
the unit's own document, so its crank was read at 0 deg -- clear -- while
the crank by its own chain, and a clearance requirement over the unit,
clashed. A contact requirement asks through the same path and inherited it.
Every way of naming the pair now reads the solved crank: interference
(exact and mesh), contact and clearance.

Usage: chain_solved_placement_smoke.py <path-to-designer-binary>
"""
import sys

import lobole.sdk as sdk  # noqa: E402
from smoke_app import launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def main():
    with launch(sys.argv[1]) as launched:
        app = sdk.App(launched.client)
        app.new()
        housing = app.part("housing")
        housing.box(housing.datum_plane("xy", -5), width=8, depth=10,
                    height=10, at=(-40, -5), centered=False)
        crank = app.part("crank")
        crank.box(crank.datum_plane("xy", -2), width=28, depth=4, height=4,
                  at=(2, -2), centered=False)
        frame = app.part("frame")
        frame.box(frame.datum_plane("xy", -30), width=10, depth=10,
                  height=10, at=(-5, -5), centered=False)
        # Where the crank reaches at 90 deg (x 98..102, y 2..30 in the
        # plant), far from where it lies at 0 deg (y -2..2).
        block = app.part("block")
        block.box(block.datum_plane("xy", -10), width=10, depth=10,
                  height=20, at=(95, 15), centered=False)

        sub = app.assembly("crank unit")
        ho = sub.place(housing, fixed=True, name="housing")
        co = sub.place(crank, name="crank")
        crank_mate = sub.revolute(ho, co, name="crank")

        machine = app.assembly("machine")
        fo = machine.place(frame, fixed=True, name="frame")
        do = machine.place(crank, name="drive")
        drive = machine.revolute(fo, do, name="drive")
        unit = machine.place(sub, at=(100, 0, 0), fixed=True, flexible=True,
                             name="unit")
        machine.chain(drive, unit.mate(crank_mate), 1, 1,
                      name="drive to crank")
        app.set_mate(id=drive["id"], rotation_deg=90.0)

        plant = app.assembly("plant")
        mo = plant.place(machine, fixed=True, name="machine")
        bo = plant.place(block, fixed=True, name="block")
        plant.activate()

        unit_chain = f"{mo.id}/{unit.id}"
        crank_chain = f"{unit_chain}/{co.id}"
        for side in (unit_chain, crank_chain, "machine/unit"):
            for mode in ("exact", "mesh"):
                r = app.call("interference", a=bo.id, b=side, mode=mode)
                expect(r["state"] == "clash",
                       f"interference ({mode}) reads {side} at its solved "
                       f"pose: {r['state']}")

        for name, side in (("unit", unit_chain), ("crank", crank_chain)):
            app.call("add_requirement", name=f"contact {name}", measure={
                "kind": "contact", "document": plant.id, "a": bo.id,
                "b": side, "expect": "not_clashing"})
            app.call("add_requirement", name=f"clearance {name}", measure={
                "kind": "clearance", "document": plant.id, "a": bo.id,
                "b": side}, bound={"kind": "at_least", "value": 0.0})
        rows = {r["name"]: r for r in
                app.call("check_requirements",
                         recompute=True)["requirements"]}
        for name in ("contact unit", "contact crank", "clearance unit",
                     "clearance crank"):
            expect(rows[name]["state"] == "fail",
                   f"{name} sees the turned crank in the block: "
                   f"{rows[name]['state']}")
        expect(rows["contact unit"]["detail"]["state"] == "clash",
               "the contact's finding says clash")
    print("chain_solved_placement_smoke: OK")


if __name__ == "__main__":
    main()
