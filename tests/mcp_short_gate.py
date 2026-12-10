#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Gate: the MCP server's answers are short, and a read handed back moves
nothing (docs/scripting/mcp.md#shorter-answers).

A tool answers compact JSON text with its floats rounded (`_short` in
python/lobole/mcp.py): 6 significant figures, never fewer than 4 decimals,
noise snapped to 0. Two things can go wrong, and this holds both:

- the rounding itself: fixed cases, an int above 2^53, a bool and a string
  untouched, a 4.3e-16 beside a 50 snapped, a coordinate past a metre
  keeping four decimals, a unit vector six figures;
- a value handed back to be edited. A feature read with get_state and sent
  back unedited to modify_feature, or an occurrence's transform read and
  set back, must leave the document as it was: if the rounding reached
  them, a read-modify-write through the tools would move the model.

Headless. The cases need no SDK; the transport half (a real stdio session
against a headless app) skips where the mcp SDK is not installed.

Usage: mcp_short_gate.py <path-to-designer-binary>
"""
import asyncio
import json
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch_app  # noqa: E402
from mcp_formats_gate import load_mcp_constants  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def cases(m):
    s = m._short
    big = 2 ** 53 + 1
    expect(s(7) == 7 and s(big) == big and s(True) is True
           and s("100/3") == "100/3" and s(None) is None,
           "ints, an id above 2^53, bools and strings are untouched")
    expect(s([4.3e-16, 50.0]) == [0.0, 50.0], f"noise beside 50: "
           f"{s([4.3e-16, 50.0])}")
    expect(s(4.306876728862143e-16) == 0.0, "below 1e-12 is 0")
    expect(s(1500.123456) == 1500.1235, f"four decimals past a metre: "
           f"{s(1500.123456)}")
    expect(s(59824.93712) == 59824.9371, f"{s(59824.93712)}")
    expect(s([0.70710678118, 0.70710678118, 0.0]) ==
           [0.707107, 0.707107, 0.0], "a unit vector keeps six figures")
    expect(s([[1.0, 1e-17], [2e-10, 3.0]]) == [[1.0, 0.0], [0.0, 3.0]],
           "a matrix snaps entries below 1e-9 of its largest")
    expect(s(-1e-13) == 0.0 and str(s(-1e-13)) == "0.0", "no -0.0")
    expect(s({"features": [{"distance": 100 / 3}], "volume_mm3": 100 / 3})
           == {"features": [{"distance": 100 / 3}], "volume_mm3": 33.3333},
           "an exact key keeps its value whole; the rest is rounded")
    expect(s({"bodies": [{"transform": {"position": [1 / 3, 0, 0]}}]})
           ["bodies"][0]["transform"]["position"][0] == 1 / 3,
           "an exact key keeps its value whole at any depth")
    expect(m._answer({"a": [1, 2]}) == '{"a":[1,2]}', "compact text")
    expect(json.loads(m._answer({"x": 1 / 3}, precise=True))["x"] == 1 / 3,
           "precise keeps every digit")


def close(a, b):
    """Within six figures, or 1e-4 absolute."""
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(close(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(close(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        return abs(a - b) <= max(1e-4, 1e-6 * abs(b))
    return a == b


async def transport(port):
    try:
        from mcp import ClientSession, StdioServerParameters
        from mcp.client.stdio import stdio_client
    except ImportError:
        print("mcp short gate: the mcp SDK is not installed; the transport "
              "half is not run")
        return
    from lobole.client import Client
    app = Client(port)
    server = StdioServerParameters(
        command=sys.executable,
        args=["-m", "lobole.mcp", "--port", str(port), "--no-autostart"],
        env=dict(os.environ))
    async with stdio_client(server) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            async def text(tool, **args):
                r = await session.call_tool(tool, args)
                expect(not r.is_error, f"{tool}: {r.content}")
                expect(r.structured_content is None,
                       f"{tool} answers text, unstructured")
                return r.content[0].text

            async def call(tool, **args):
                return json.loads(await text(tool, **args))

            await call("new_project")
            sk = await call("add_feature", feature={
                "type": "Sketch", "name": "S",
                "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]},
                "entities": [{"type": "circle", "center": [1 / 3, 2 / 7],
                              "radius": 100 / 7}]})
            await call("add_feature", feature={
                "type": "Extrude", "name": "E", "sketch_id": sk["id"],
                "distance": 100 / 3, "mode": "new_body"})
            await call("rpc", method="set_material", params={
                "material": "aluminum_6061_t6", "body": 0})

            # mass_properties: shorter, and the same numbers to six
            # figures as the precise answer.
            short = await text("mass_properties")
            full = await text("rpc", method="mass_properties",
                              params={}, precise=True)
            expect(len(short) < len(full),
                   f"rounded {len(short)} is shorter than {len(full)}")
            expect(close(json.loads(short), json.loads(full)),
                   "the rounded answer is the precise one to six figures")
            expect(json.loads(full) == app.call("mass_properties"),
                   "precise=True is the app's answer, every digit")
            print(f"mcp short gate: mass_properties {len(short)} characters "
                  f"rounded, {len(full)} precise")

            # A feature read through the tool and sent back unedited.
            before = app.call("get_state")
            state = await call("get_state")
            expect(state["features"][1]["distance"] == 100 / 3,
                   "get_state's features are exact")
            await call("modify_feature", feature=state["features"][1],
                       feature_id=state["features"][1]["id"])
            after = app.call("get_state")
            expect(after["features"] == before["features"],
                   "the round trip leaves every stored value as it was")
            expect([(b["volume_mm3"], b["bbox_min"], b["bbox_max"])
                    for b in after["bodies"]] ==
                   [(b["volume_mm3"], b["bbox_min"], b["bbox_max"])
                    for b in before["bodies"]],
                   "and the bodies to the last digit")

            # An occurrence's transform read through rpc and set back.
            part = app.call("list_parts")["active_id"]
            app.call("add_assembly", name="A")
            occ = app.call("add_occurrence", part=part, transform={
                    "position": [100 / 3, -200 / 7, 1000 / 9],
                    "rotate": {"axis": [1, 2, 3], "angle_deg": 100 / 3}})
            listed = await call("rpc", method="list_occurrences")
            row = next(o for o in listed["occurrences"]
                       if o["id"] == occ["id"])
            exact = next(o for o in app.call("list_occurrences")
                         ["occurrences"] if o["id"] == occ["id"])
            expect(row["transform"] == exact["transform"],
                   "list_occurrences' transform is exact through the tool")
            await call("rpc", method="set_occurrence_transform", params={
                "id": occ["id"], "transform": {
                    k: row["transform"][k] for k in ("position",
                                                     "orientation")}})
            again = next(o for o in app.call("list_occurrences")
                         ["occurrences"] if o["id"] == occ["id"])
            expect(again["transform"] == exact["transform"],
                   f"setting it back moves nothing ({again['transform']} "
                   f"!= {exact['transform']})")


def main():
    m = load_mcp_constants()
    cases(m)
    print("mcp short gate: the rounding cases hold")
    state = tempfile.mkdtemp(prefix="lobole-mcp-short-")
    env = dict(os.environ, XDG_STATE_HOME=state,
               XDG_CONFIG_HOME=os.path.join(state, "config"))
    app = launch_app(sys.argv[1], env=env)  # headless
    try:
        from lobole.client import Client
        Client.wait_for(app.port).close()
        asyncio.run(transport(app.port))
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    print("mcp short gate: answers are short and a read handed back moves "
          "nothing")
    return 0


if __name__ == "__main__":
    sys.exit(main())
