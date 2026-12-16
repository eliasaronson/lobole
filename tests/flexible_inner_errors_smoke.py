#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Errors inside a flexible placement, named over RPC
(docs/assemblies/README.md#errors-inside-a-flexible-placement).

A pump: a table over its camshaft and rack lifts its valve; its
configuration holds the rack at a variable. Placed flexibly in an engine
whose drive turns the camshaft by path, with the rack held past the table's
grid: solve_assembly, the call that chose the configuration, a motion
study's samples, list_relations by path and set_variable's
regen all name the pump's relation by path and its own id, with its
message. The rack back on the grid, every one of them is clean. An inner
mate in error is named the same way.

Usage: flexible_inner_errors_smoke.py <path-to-designer-binary>
"""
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
    print(f"  ok: {message.split(':')[0]}", flush=True)


def origin_mate(d, kind, a, b, **kw):
    return d.call("add_mate", type=kind,
                  a={"occurrence": a, "origin": True},
                  b={"occurrence": b, "origin": True},
                  flipped=False, **kw)["id"]


def names(rows, kind, ident, path):
    """The row of `rows` naming that mate or relation by that path."""
    return next((r for r in rows or [] if r["kind"] == kind and
                 r["id"] == ident and r.get("path") == path), None)


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_flexerr_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("set_variable", name="rack_mm", expression="12")
        d.call("add_part", name="block")
        box(d, (-5, -5, -5), (10, 10, 10), "Blk")

        d.call("add_assembly", name="pump")
        housing = d.call("add_occurrence", part="block", fixed=True,
                         name="housing")["id"]
        occ = {k: d.call("add_occurrence", part="block", name=k)["id"]
               for k in ("cam", "rack", "valve")}
        cam = origin_mate(d, "revolute", housing, occ["cam"], name="camshaft")
        rack = origin_mate(d, "slider", housing, occ["rack"], name="rack")
        valve = origin_mate(d, "slider", housing, occ["valve"], name="valve")
        gx, gy = [0.0, 90.0, 180.0, 270.0], [0.0, 9.0]
        lift = d.call("add_relation", type="table_2d", name="lift",
                      inputs=[{"mate": cam, "grid_deg": gx, "periodic": True},
                              {"mate": rack, "grid_mm": gy}],
                      b=valve,
                      values_mm=[[x / 90.0 + y / 3.0 for y in gy]
                                 for x in gx])["id"]
        held = d.call("add_configuration", name="held")["id"]
        d.call("set_configuration", id=held, mate_overrides=[
            {"mate": rack, "offset_expr": "rack_mm"}])

        d.call("add_assembly", name="engine")
        frame = d.call("add_occurrence", part="block", fixed=True,
                       name="frame")["id"]
        crank = d.call("add_occurrence", part="block", name="crank")["id"]
        drive = origin_mate(d, "revolute", frame, crank, name="drive")
        unit = d.call("add_occurrence", part="pump", fixed=True,
                      flexible=True, name="Pump",
                      transform={"position": [100, 0, 0]})["id"]
        d.call("add_relation", type="chain", a=drive, b=cam, b_path=[unit],
               ratio=1.0, name="timing")

        # The call that holds the rack off the grid says so in its own
        # answer, by path and the pump's own relation id.
        cfg = d.call("set_occurrence_configuration", id=unit,
                     configuration="held")
        solve = cfg["solve"]
        row = names(solve.get("errors"), "relation", lift, [unit])
        expect(solve["errored_mates"] > 0 and row is not None and
               "outside the table's 0..9" in row["error"] and
               row["name"] == "lift",
               f"set_occurrence_configuration names the inner relation: "
               f"{solve}")
        expect(f"(mate {rack})" in row["error"],
               f"the message names the pump's rack by its own id: {row}")

        solved = d.call("solve_assembly")
        expect(names(solved.get("errors"), "relation", lift, [unit])
               is not None,
               f"solve_assembly names it beside errored_mates: {solved}")
        listed = d.call("list_relations", path=[unit])["relations"]
        mine = next(r for r in listed if r["id"] == lift)
        expect("outside the table's" in mine.get("error", ""),
               f"list_relations by path carries the placement's error: "
               f"{mine}")
        top_rels = d.call("list_relations")["relations"]
        expect(all("error" not in r for r in top_rels),
               f"the engine's own relation is clean: {top_rels}")
        mates = d.call("list_mates", path=[unit])["mates"]
        rack_row = next(m for m in mates if m["id"] == rack)
        expect(abs(rack_row["held"]["offset"] - 12.0) < 1e-9,
               f"list_mates by path shows the placement's hold: {rack_row}")

        # A motion study's unsolved samples name it (the panel's verdict too).
        study = d.call("add_motion_study", driver=drive, **{"from": 0.0},
                       to=90.0, samples=3, check_clash=False)["id"]
        res = d.call("run_motion_study", study=study)
        first = res["samples"][0]
        expect(not first["solved"] and
               names(first.get("errors"), "relation", lift, [unit]),
               f"an unsolved sample names the inner relation: {first}")

        # Fixed by the variable the hold reads: the variable's answer says
        # it is clean, and so is everything else.
        ok = d.call("set_variable", name="rack_mm", expression="5")
        expect(ok.get("regen") is None or not ok["regen"].get("assemblies"),
               f"set_variable back on the grid is clean: {ok.get('regen')}")
        solved = d.call("solve_assembly")
        expect(solved["errored_mates"] == 0 and "errors" not in solved,
               f"solve_assembly is clean: {solved}")
        listed = d.call("list_relations", path=[unit])["relations"]
        expect(all("error" not in r for r in listed),
               f"list_relations by path is clean: {listed}")
        res = d.call("run_motion_study", study=study)
        expect(all(s["solved"] and "errors" not in s for s in res["samples"]),
               "every sample solves")

        # ...and broken by it again, the variable's own answer names it.
        bad = d.call("set_variable", name="rack_mm", expression="12")
        regen = bad.get("regen") or {}
        failed = [f for a in regen.get("assemblies", [])
                  if a["assembly"] == "engine" for f in a["failed"]]
        hit = next((f for f in failed if f["id"] == lift and
                    f.get("path") == [unit]), None)
        expect(regen.get("ok") is False and hit is not None and
               "relation 'lift' in 'Pump'" in hit["owner"] and
               "outside the table's" in hit["error"],
               f"set_variable's regen names the inner relation by path: "
               f"{regen}")
        d.call("set_variable", name="rack_mm", expression="5")

        # An inner mate in error, the same way.
        d.call("set_active_part", part="pump")
        # The valve limited below the lift the table gives it at that rack:
        # driven past its range, its mate is in error.
        d.call("set_mate", id=valve, offset_range_mm=[0.0, 0.1])
        d.call("set_active_part", part="engine")
        solved = d.call("solve_assembly")
        row = names(solved.get("errors"), "mate", valve, [unit])
        expect(row is not None and row["name"] == "valve",
               f"an inner mate in error is named by path: {solved}")
        flex = solved["flexible"][0]
        expect(any(m["id"] == valve and m["status"] == "error"
                   for m in flex["mates"]),
               "and in its flexible row")
        mates = d.call("list_mates", path=[unit])["mates"]
        expect(next(m for m in mates if m["id"] == valve)["status"] == "error",
               "list_mates by path says it is in error")

        # A path that names no flexible placement is refused, naming why.
        try:
            d.call("list_relations", path=[frame])
        except RuntimeError as e:
            expect("not flexible" in str(e) or "places" in str(e),
                   f"a path to a part is refused: {e}")
        else:
            raise AssertionError("list_relations took a path to a part")
        print("flexible_inner_errors_smoke: PASS", flush=True)
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:  # noqa: BLE001 - it is going either way
            app.kill()


if __name__ == "__main__":
    main()
