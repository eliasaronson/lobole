#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: model a dimensioned bracket through the MCP server.

Exercises the MCP layer itself (stdio transport, tool schemas, image
content), not just the RPC underneath: lobole --remote <- lobole/mcp.py
<- the SDK's stdio client.

Usage: mcp_smoke.py <path-to-designer-binary>
Exits 77 (ctest SKIP_RETURN_CODE) if the mcp SDK is unavailable.
"""
import asyncio
import base64
import json
import math
import os
import socket
import subprocess
import tempfile
import sys

try:
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
except ImportError:
    print("mcp_smoke: python mcp SDK not installed, skipping")
    sys.exit(77)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch_app  # noqa: E402
import agent_prose  # noqa: E402
import lobole.client  # noqa: E402
import lobole.mcp  # noqa: E402



# describe() through the tool, as compact text (docs/scripting/rpc.md#describe).
# One cap on the whole surface (123000 at the last raise, for the index form
# that carried every method's first sentence and every table) was hit by
# every few new verbs, so the surface is an index and its areas, each capped.
# The index is the areas' lines and the method names, ~30 characters a
# method: measured 13025 with 418 methods, and the cap leaves room for about
# 60 more. An area's rows were measured largest in `assembly` at 12487
# (feature_types 10299, the rest under 8100); the cap is that plus ~12 %, so
# an area that outgrows it is one to split, not a number to raise: at 12904
# `assembly` gave its bought parts to `standard_parts` and its BOM to `bom`.
DESCRIBE_INDEX_LIMIT = 15000
DESCRIBE_AREA_LIMIT = 14000


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def result(r):
    """Unwrap a CallToolResult into plain data."""
    if r.is_error:
        raise RuntimeError(r.content[0].text if r.content else "tool error")
    sc = r.structured_content
    if isinstance(sc, dict):
        return sc.get("result", sc)
    if r.content and r.content[0].type == "text":
        try:
            return json.loads(r.content[0].text)
        except (ValueError, TypeError):
            return r.content[0].text
    return r.content


def content(r):
    """(the answer's JSON, its image blocks) of a tool's result."""
    expect(not r.is_error, f"the call succeeds ({r.content})")
    return (json.loads(r.content[0].text),
            [c for c in r.content if c.type == "image"])


def png_of(block):
    png = base64.b64decode(block.data)
    expect(png[:8] == b"\x89PNG\r\n\x1a\n" and len(png) > 1000,
           "the sheet is a real PNG")
    return png


def footer_cm3(sheet):
    """The VOL the sheet's footer burns in, in cm3."""
    import re
    for line in sheet["footer"]:
        m = re.search(r"VOL (\d+) CM3", line)
        if m:
            return int(m.group(1))
    raise AssertionError(f"no VOL in the footer {sheet}")


def box_call(name, x, size):
    return {"method": "add_feature", "params": {"feature": {
        "type": "Box", "name": name, "on": "Top", "centered": False,
        "offset": [x, 200], "width": size, "depth": size,
        "height": size}}}


async def build_and_see(session, call):
    """sheet=True: one image of the result after the whole call
    (docs/scripting/mcp.md#build-and-see)."""
    # A batch of two: the footer's volume is the final digest's, which
    # the first call's (8 cm3 less) is not.
    r, images = content(await session.call_tool("rpc", {
        "method": "batch", "sheet": True, "params": {"calls": [
            box_call("see a", 0, 20), box_call("see b", 30, 20)]}}))
    total = sum(b["volume_mm3"] for b in r["digest"]["bodies"])
    expect(len(images) == 1 and png_of(images[0])
           and footer_cm3(r["sheet"]) == round(total / 1000)
           and r["sheet"]["views"] == ["iso", "front", "right", "top"],
           f"a batch with sheet=True: one image, the batch's volume "
           f"{total} ({r['sheet']}, {len(images)} images)")
    # execute_script, likewise.
    r, images = content(await session.call_tool("execute_script", {
        "sheet": True, "script": (
            "d.call('add_feature', feature={'type': 'Box', 'name': 'see c',"
            " 'on': 'Top', 'centered': False, 'offset': [60, 200],"
            " 'width': 20, 'depth': 20, 'height': 20})\n")}))
    state = await call("get_state")
    total = sum(b["volume_mm3"] for b in state["bodies"])
    expect(r["exit"] == 0 and len(images) == 1 and png_of(images[0])
           and footer_cm3(r["sheet"]) == round(total / 1000),
           f"execute_script with sheet=True: one image of the result "
           f"({r.get('sheet')}, {len(images)} images)")
    # A batch whose second call throws: rolled back, no image, and says so.
    before = len(state["features"])
    bad = await session.call_tool("rpc", {
        "method": "batch", "sheet": True, "params": {"calls": [
            box_call("see d", 90, 20),
            {"method": "add_feature",
             "params": {"feature": {"type": "NoSuchType"}}}]}})
    text = bad.content[0].text if bad.content else ""
    expect(bad.is_error and "rolled back" in text
           and text.endswith("No sheet: nothing was changed.")
           and not [c for c in bad.content if c.type == "image"]
           and len((await call("get_state"))["features"]) == before,
           f"a rolled-back batch has no sheet and says so ({text[-200:]})")
    # A batch whose RESULT misses its expect, sent with rollback_on: undone
    # as the throwing one is, so the same "nothing was changed" ends it
    # (docs/scripting/rpc.md#a-batch-that-undoes-itself).
    bad = await session.call_tool("rpc", {
        "method": "batch", "sheet": True, "params": {
            "calls": [box_call("see e", 90, 20)],
            "expect": {"volume_mm3": 1.0, "tolerance_pct": 1},
            "rollback_on": "expect"}})
    text = bad.content[0].text if bad.content else ""
    expect(bad.is_error and "batch rolled back" in text
           and "volume_mm3: measured" in text
           and "nothing was changed, so it is safe to send again" in text
           and text.endswith("No sheet: nothing was changed.")
           and not [c for c in bad.content if c.type == "image"]
           and len((await call("get_state"))["features"]) == before,
           f"a batch undone by rollback_on has no sheet and says nothing "
           f"changed ({text[-300:]})")
    # rpc('render_sheet') returns the image itself.
    r, images = content(await session.call_tool(
        "rpc", {"method": "render_sheet"}))
    expect(len(images) == 1 and png_of(images[0]) and r["footer"]
           and "path" not in r,
           f"rpc('render_sheet') returns its image ({r})")


async def no_renderer(port):
    """On an instance that renders nothing, sheet=True is not an error: the
    edit lands and the answer says why there is no sheet."""
    server = StdioServerParameters(
        command=sys.executable,
        args=["-m", "lobole.mcp", "--port", str(port)], env=dict(os.environ))
    async with stdio_client(server) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            r, images = content(await session.call_tool("rpc", {
                "method": "batch", "sheet": True,
                "params": {"calls": [box_call("blind", 0, 10)]}}))
            skipped = r.get("sheet", {}).get("skipped", "")
            expect(not images and "no_renderer" in skipped
                   and "LOBOLE_RENDERER=none" in skipped
                   and len(r["digest"]["bodies"]) == 1,
                f"no renderer: applied, sheet skipped saying why ({r})")


async def run(port):
    server = StdioServerParameters(
        command=sys.executable,
        args=["-m", "lobole.mcp", "--port", str(port)],
        # stdio_client passes only a few named variables by default, and
        # PYTHONPATH (where the lobole package is found) is not one of them.
        env=dict(os.environ))
    async with stdio_client(server) as (read, write):
        async with ClientSession(read, write) as session:
            instructions = (await session.initialize()).instructions or ""

            tools = (await session.list_tools()).tools
            names = {t.name for t in tools}
            # The surface is deliberately SMALL — a couple of dozen
            # conversational tools plus rpc/help, not one tool per RPC (the
            # 118-tool version cost ~8.5k tokens of descriptions before a
            # client asked anything). Both bounds matter: too many means the
            # diet regressed, too few means something failed to register.
            expect(15 <= len(tools) <= 40, f"tool count ({len(tools)})")
            expect({"rpc", "help", "describe", "get_state", "add_feature"}
                   <= names, f"core tools present ({sorted(names)})")

            # Everything else is still reachable, and still documented.
            index = result(await session.call_tool("help", {}))
            # help()'s list of exposed tools is kept by hand; every tool the
            # server announces must be on it, or help('<tool>') answers "no
            # such method" about a tool the client can see.
            expect(names <= set(index["exposed_as_tools"]),
                   "help() lists every announced tool "
                   f"({sorted(names - set(index['exposed_as_tools']))})")
            # help('<tool>') is the tool's whole prose: its description
            # and what moved out of it (_TOOL_HELP), for every tool.
            for t in tools:
                prose = result(await session.call_tool("help",
                                                       {"method": t.name}))
                expect(prose["doc"].startswith(t.description)
                       and len(prose["doc"]) >= len(t.description),
                       f"help('{t.name}') carries its description")
                if t.name in lobole.mcp._TOOL_HELP:
                    expect(lobole.mcp._TOOL_HELP[t.name] in prose["doc"],
                           f"help('{t.name}') carries what moved out of "
                           "the description")
            expect("add_mate" in index["methods"], "help indexes add_mate")
            doc = result(await session.call_tool("help", {"method":
                                                          "add_mate"}))
            expect(len(doc["doc"]) > 200 and "type" in doc["params"]
                   and "rotation_deg" in doc["param_types"],
                   "help('add_mate') carries the prose and the app's own "
                   "parameters, typed")
            try:
                result(await session.call_tool("help", {"method": "add_mat"}))
                raise RuntimeError("a typo should not resolve")
            except RuntimeError as e:
                expect("add_mate" in str(e), f"typo suggests a match ({e})")
            prompts = (await session.list_prompts()).prompts
            expect(any(p.name == "modeling-workflow" for p in prompts),
                   "workflow prompt registered")

            async def call(tool, /, **args):
                return result(await session.call_tool(tool, args))

            # The formats are fetched, not preloaded
            # (docs/scripting/mcp.md#format-documentation): add_feature's
            # description is the index, and help('feature/<Type>') answers
            # the row holding the type exactly.
            fillet_row = lobole.mcp.feature_row("Fillet")
            add_desc = next(t.description for t in tools
                            if t.name == "add_feature")
            expect(fillet_row not in add_desc
                   and "help('feature/<Type>')" in add_desc,
                   "add_feature's description is the index, not the formats")
            fh = await call("help", method="feature/Fillet")
            expect(fh["format"] == fillet_row and fh["type"] == "Fillet"
                   and "radius" in fh["contract"] and fh["params"]
                   and lobole.mcp.AXIS_REF in fh["shared"],
                   f"help('feature/Fillet') is its row ({list(fh)})")
            try:
                await call("help", method="feature/Filet")
                raise AssertionError("help('feature/Filet') answered")
            except RuntimeError as e:
                expect("Fillet" in str(e), f"a typo names the type ({e})")
            index = await call("help", method="features")
            expect(index["index"] == lobole.mcp.FEATURE_INDEX,
                   "help('features') is the index")
            # Every type the app accepts, in one call: each answers the
            # one row holding it, and that row is part of the whole text.
            app_types = [ft["type"] for ft in
                         lobole.client.Client(port).call(
                             "describe", area="feature_types")[
                                 "feature_types"]]
            many = await call("help", method="feature/" + ",".join(app_types))
            expect([e["type"] for e in many["types"]] == app_types,
                   "help('feature/A,B,...') answers each type")
            for e in many["types"]:
                expect(e["format"] in lobole.mcp.FEATURE_FORMATS
                       and f'"{e["type"]}"' in e["format"],
                       f"{e['type']}'s row is its own and in the whole text")
            # A refused add_feature points at the format of what it sent.
            bad = await session.call_tool("add_feature", {"feature": {
                "type": "Extrude", "name": "x", "sketch_id": 9999,
                "distnace": 3}})
            expect(bad.is_error and "help('feature/Extrude')"
                   in bad.content[0].text,
                   f"a refusal names the format ({bad.content[0].text})")

            # Drift gate: every feature type the app accepts must be
            # documented in FEATURE_FORMATS (the standing rule from
            # docs/scripting/mcp.md#format-documentation, enforced). `describe` is the app-side
            # truth; the module constant is the MCP-side prose.
            # describe() through the tool is the index: the areas, each with
            # a line and its method names, and a size an agent can afford.
            # describe(area) is one area's rows, each doc one sentence and no
            # schemas; describe(method) keeps the whole row.
            listed_desc = await session.call_tool("describe", {})
            size = sum(len(c.text) for c in listed_desc.content
                       if c.type == "text")
            expect(size < DESCRIBE_INDEX_LIMIT,
                   f"describe() is {size} characters (limit "
                   f"{DESCRIBE_INDEX_LIMIT})")
            idx = result(listed_desc)
            expect("methods" not in idx and idx["areas"],
                   "describe() is the index of areas")
            for area in idx["areas"]:
                got = await session.call_tool("describe",
                                              {"area": area["name"]})
                size = sum(len(c.text) for c in got.content
                           if c.type == "text")
                expect(size < DESCRIBE_AREA_LIMIT,
                       f"describe(area='{area['name']}') is {size} "
                       f"characters (limit {DESCRIBE_AREA_LIMIT})")
                rows = result(got).get("methods", [])
                expect(not any("request_schema" in r or "returns" in r
                               for r in rows),
                       "describe(area) leaves the schemas to describe(method)")
            refused = await session.call_tool("describe", {"area": "sketchs"})
            expect(refused.is_error and "sketch" in refused.content[0].text,
                   "an unknown area is refused naming the areas")
            found = await call("describe", query="mate")
            ranked = [r.get("name") for r in found["matches"]]
            expect("add_mate" in ranked[:3] and len(ranked) <= 8
                   and found["total"] >= len(ranked),
                   f"describe(query) ranks the methods: {ranked}")
            # A plain word finds the row the docs spell another way, with
            # what the next call takes (docs/scripting/rpc.md#how-a-query-ranks).
            com = await call("describe", query="center of mass")
            mp = [r for r in com["matches"][:3]
                  if r.get("name") == "mass_properties"]
            expect(mp and "signature" in mp[0],
                   f"'center of mass' finds mass_properties with its "
                   f"signature: {com['matches'][:3]}")
            ch = await call("describe", query="chamfer", limit=3)
            expect(len(ch["matches"]) <= 3 and any(
                r.get("feature_type") == "Chamfer"
                and r.get("via") == "add_feature" for r in ch["matches"]),
                   f"a feature type is in the one list: {ch['matches']}")
            sc = await call("describe", query="run a python script")
            expect("execute_script" in sc.get("tools", []),
                   f"a tool that is not an RPC is named: {sc.get('tools')}")
            size = len(json.dumps(found, separators=(",", ":")))
            expect(size < 4000, f"an eight-row query answer is {size} "
                   "characters")
            mate = (await call("describe", method="add_mate"))["methods"][0]
            expect("request_schema" in mate,
                   "describe('add_mate') carries its schemas")
            # The prose checks need every name the app publishes: the whole
            # answer, from the app.
            desc = lobole.client.Client(port).call("describe", all=True)
            # Narrowed describe: its RPC parameter is named `method`, which
            # collided with _call's own first argument the first time an
            # agent used it (positional-only `/` is the fix). Pin it.
            one = await call("describe", method="add_feature")
            expect(len(one["methods"]) == 1
                   and one["methods"][0]["name"] == "add_feature",
                   f"describe narrows to one method ({one['methods'][:2]})")
            for ft in desc["feature_types"]:
                expect(ft["type"] in lobole.mcp.FEATURE_FORMATS,
                       f"feature type {ft['type']} missing from "
                       "FEATURE_FORMATS")
            for ent in desc["sketch_entity_types"]:
                expect(f'"{ent["type"]}"' in lobole.mcp.FEATURE_FORMATS,
                       f"entity type {ent['type']} missing from "
                       "FEATURE_FORMATS")
            # Same drift gate for the material-slug prose: the hand-written
            # MATERIAL_SLUGS literal must list exactly the app's slugs.
            prose = {s.strip() for s in
                     lobole.mcp.MATERIAL_SLUGS.split(",")}
            expect(prose == set(desc["material_slugs"]),
                   "MATERIAL_SLUGS drifted from describe.material_slugs: "
                   f"prose-only {prose - set(desc['material_slugs'])}, "
                   f"app-only {set(desc['material_slugs']) - prose}")

            # The text the client is served is WORKFLOW, which
            # mcp_formats_gate holds to the method tables with every other
            # agent-facing text (tests/agent_prose.py). What only the
            # transport can show: that the prompt served IS that text, and
            # that it names nothing these tools and this app do not have.
            served = await session.get_prompt("modeling-workflow")
            text = served.messages[0].content.text if served.messages else ""
            expect(lobole.mcp.WORKFLOW.strip()[:60] in text,
                   "the served prompt is WORKFLOW")
            unknown = agent_prose.unknown_names(
                text, desc, names, agent_prose.VOCABULARY["WORKFLOW"],
                topics=set(lobole.mcp.DOC_TOPICS)
                | {"examples", lobole.mcp.WORKFLOW_TOPIC,
                   lobole.mcp.FEATURES_TOPIC})
            expect(not unknown,
                   f"the served prompt names no such tool or RPC: {unknown}")

            # The documents and examples help() serves, over the transport.
            checklist = await call("help", method="review-checklist")
            expect(checklist["text"].startswith("# Design review checklist"),
                   f"help serves the checklist: {checklist['text'][:60]}")
            # The workflow through help(), for a model that cannot fetch a
            # prompt itself, and the instructions sending it there.
            workflow = await call("help", method="modeling-workflow")
            expect(workflow["text"] == lobole.mcp.WORKFLOW,
                   "help('modeling-workflow') serves WORKFLOW")
            expect("help('modeling-workflow')" in instructions,
                   "the instructions point at help('modeling-workflow')")
            expect("rollback_on" in instructions,
                   "the instructions say a batch can undo a bad result")
            guide = await call("help", method="design-guide")
            expect(guide["text"].startswith("# Designing a real thing"),
                   f"help serves the design guide: {guide['text'][:60]}")
            listed = await call("help", method="examples")
            one = await call("help", example=listed["examples"][0]["name"])
            expect(one["calls"] and one["expect"],
                   f"help(example=...) hands one out: {one.keys()}")

            # The bracket, parameters-first (the workflow the prompt teaches)
            await call("new_project")
            v = await call("set_variable", name="width", expression="40",
                           comment="plate width")
            expect(abs(v["value"] - 40.0) < 1e-9, "set_variable evaluates")
            await call("set_variable", name="height", expression="width / 2")
            await call("set_variable", name="thickness", expression="5")
            await call("set_variable", name="corner_r", expression="4")
            # A refused argument answers the method's whole signature,
            # types and all (docs/scripting/mcp.md#a-failed-call).
            bad = await session.call_tool("rpc", {
                "method": "set_variable",
                "params": {"name": "w", "expresion": "1"}})
            text = bad.content[0].text if bad.content else ""
            sig = text.find("set_variable takes {name:string")
            expect(bad.is_error and 0 < sig < text.find("nothing was changed")
                   and "expression:" in text[sig:],
                   f"a refused key answers the signature ({text})")
            # A failed batch call is named, and so is its method.
            bad = await session.call_tool("rpc", {
                "method": "batch", "params": {"calls": [
                    {"method": "set_variable",
                     "params": {"name": "w", "expression": "1"}},
                    {"method": "delete_feature",
                     "params": {"feature_id": 999999}}]}})
            text = bad.content[0].text if bad.content else ""
            expect(bad.is_error and "batch call 2 (delete_feature)" in text
                   and "nothing was changed" in text,
                   f"a failed batch names its call ({text})")
            expect("w" not in {v["name"] for v in
                               (await call("list_variables"))["variables"]},
                   "and the batch was rolled back")

            # Rectangle from four free lines (unconstrained, deliberately off
            # their final positions — the constraints must do the work)
            sk = await call("add_feature", feature={
                "type": "Sketch", "name": "Base",
                "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]},
                "entities": [
                    {"type": "line", "a": [1, 1], "b": [30, 2]},      # bottom
                    {"type": "line", "a": [30, 2], "b": [31, 15]},    # right
                    {"type": "line", "a": [31, 15], "b": [2, 16]},    # top
                    {"type": "line", "a": [2, 16], "b": [1, 1]},      # left
                ]})
            sk_id, (bot, right, top, left) = sk["id"], sk["entity_ids"]

            # Through rpc(), the door every non-exposed RPC uses, straight
            # to the app.
            async def constrain(kind, refs, **kw):
                await call("rpc", method="add_constraint",
                           params=dict(sketch_id=sk_id, kind=kind, refs=refs,
                                       **kw))

            await constrain("coincident", [[bot, 1], [right, 0]])
            await constrain("coincident", [[right, 1], [top, 0]])
            await constrain("coincident", [[top, 1], [left, 0]])
            await constrain("coincident", [[left, 1], [bot, 0]])
            await constrain("horizontal", [[bot, 0]])
            await constrain("horizontal", [[top, 0]])
            await constrain("vertical", [[right, 0]])
            await constrain("vertical", [[left, 0]])
            await constrain("coincident", [[bot, 0], [0xFFFFFF00, 0]])
            await constrain("distance", [[bot, 0], [bot, 1]], expr="width")
            await constrain("distance", [[right, 0], [right, 1]],
                            expr="height")

            # The solve happened app-side: verify the rectangle really is
            # width x height at the origin before building on it.
            state = await call("get_state")
            ents = state["features"][0]["entities"]
            xs = [p for e in ents for p in (e["a"][0], e["b"][0])]
            ys = [p for e in ents for p in (e["a"][1], e["b"][1])]
            expect(abs(max(xs) - min(xs) - 40.0) < 1e-4, "solved width 40")
            expect(abs(max(ys) - min(ys) - 20.0) < 1e-4, "solved height 20")

            # Answers are compact JSON text, unstructured, numbers rounded
            # (docs/scripting/mcp.md#shorter-answers); precise=True is the
            # app's answer whole.
            raw = await session.call_tool("get_state", {})
            expect(raw.structured_content is None and "\n" not in
                   raw.content[0].text and '":' in raw.content[0].text,
                   f"get_state answers compact text ({raw.content[0].text[:80]})")
            whole = await call("rpc", method="get_state", params={},
                               precise=True)
            expect(whole["features"] == json.loads(
                raw.content[0].text)["features"],
                "the features get_state hands back are exact")

            pad = await call("add_feature", feature={
                "type": "Extrude", "name": "Pad", "sketch_id": sk_id,
                "distance": 1.0, "distance_expr": "thickness",
                "mode": "new_body"})
            state = await call("get_state")
            expect(abs(state["bodies"][0]["volume_mm3"] - 40 * 20 * 5) < 1e-3,
                   "pad volume 4000")

            # A key the app accepts that the hand-kept wrapper does not
            # know (set_material's signature has no body_name) reaches the
            # app instead of dying as a Python TypeError in the wrapper.
            await call("rpc", method="set_material",
                       params=dict(material="aluminum_6061_t6",
                                   body_name=state["bodies"][0]["name"]))

            # Round one corner; the volume drop pins the arc really extruded
            await call("rpc", method="fillet",
                       params=dict(sketch_id=sk_id, entity1=top, entity2=left,
                                   radius=4.0))
            state = await call("get_state")
            expected = 40 * 20 * 5 - (16 - math.pi * 4) * 5
            expect(abs(state["bodies"][0]["volume_mm3"] - expected) < 1e-2,
                   f"filleted volume {expected:.2f}, "
                   f"got {state['bodies'][0]['volume_mm3']:.2f}")

            # Variables drive the model end-to-end
            await call("set_variable", name="thickness", expression="8")
            state = await call("get_state")
            expect(abs(state["bodies"][0]["volume_mm3"] - expected * 8 / 5) < 1e-2,
                   "thickness edit rebuilds the pad")
            await call("undo")

            # The agent's eyes: screenshot returns inline image content
            shot = await session.call_tool("screenshot", {"view": "iso"})
            expect(not shot.is_error, "screenshot tool ok")
            imgs = [c for c in shot.content if c.type == "image"]
            expect(len(imgs) == 1, "screenshot returns one image block")
            png = base64.b64decode(imgs[0].data)
            expect(png[:8] == b"\x89PNG\r\n\x1a\n" and len(png) > 1000,
                   "screenshot is a real PNG")

            # Errors surface as tool errors, not hangs or crashes
            bad = await session.call_tool("view", {"name": "sideways"})
            expect(bad.is_error, "bad view name reports a tool error")
            # Refused by view's contract, naming the views it takes.
            expect("'name' must be one of: front" in bad.content[0].text,
                   f"error is passed on: {bad.content[0].text}")

            # modify_feature closes the loop on the pad
            state = await call("get_state")
            pad_json = state["features"][1]
            pad_json["reversed"] = True
            await call("modify_feature", index=1, feature=pad_json)
            expect(abs((await call("get_state"))["bodies"][0]["volume_mm3"]
                       - expected) < 1e-2, "reversed pad keeps its volume")

            # execute_script (R11): the loop-and-computed-args path for
            # MCP-only agents — `d` arrives pre-bound to the attached
            # instance, prints come back, and the work LANDS in the model.
            # A Box stands `on` something and is stored as a sketch plus an
            # extrude (docs/modeling/README.md#primitives): two features each.
            before = len((await call("get_state"))["features"])
            run_out = await call("execute_script", script=(
                "for k in range(3):\n"
                "    r = d.request('add_feature', {'feature': {\n"
                "        'type': 'Box', 'name': f'grid {k}', 'on': 'Top',\n"
                "        'centered': False, 'offset': [50 + 12 * k, 0],\n"
                "        'width': 8, 'depth': 8, 'height': 4 + k}})\n"
                "    assert r['regen']['ok']\n"
                "print('made', 3)\n"))
            expect(run_out["exit"] == 0, f"script exit 0 ({run_out})")
            expect("made 3" in run_out["stdout"], f"stdout ({run_out})")
            after = (await call("get_state"))["features"]
            expect(len(after) == before + 6,
                   f"the scripted boxes landed ({before}->{len(after)})")
            grid = [b for b in (await call("get_state"))["bodies"]
                    if b["name"].startswith("grid ")]
            expect(sorted(round(b["volume_mm3"], 6) for b in grid)
                   == [256.0, 320.0, 384.0],
                   f"8 x 8 x (4 + k) each: {grid}")

            await build_and_see(session, call)

            # A real object from photos (docs/interchange/photos.md): not a
            # tool of its own, the surface being kept small, but the script
            # that page gives, run with execute_script. The server's
            # instructions say where it is.
            expect("docs/interchange/photos.md" in instructions,
                   "the instructions point at the photo page")
            page = await call("help", method="docs/interchange/photos.md")
            expect("photo.carve(" in json.dumps(page),
                   "help() serves the page with its script")
            from lobole import photo
            shots = tempfile.mkdtemp(prefix="mcp_smoke_photo_")
            stl = os.path.join(shots, "block.stl")
            if not photo.available():
                out = await call("execute_script", script=(
                    "from lobole import photo\n"
                    f"photo.write_sheet({os.path.join(shots, 's.pdf')!r})\n"))
                expect(out["exit"] != 0 and "lobole[photo]" in out["stderr"],
                       f"without the extra, the install is named ({out})")
                print("mcp_smoke: OpenCV not installed, the carve not run")
            else:
                # The block photo_carve_smoke renders, where it stands.
                import photo_carve_smoke as synth
                lay = synth.sheet.layout("a4")
                photos = synth.shoot(shots, "p", lay)
                await call("new_project")
                out = await call("execute_script", timeout=300, script=(
                    "import json\n"
                    "from lobole import photo\n"
                    f"r = photo.carve({photos!r}, {stl!r})\n"
                    "r['import'] = d.call('import_step', "
                    "path=r['mesh']['path'], keep_origin=True)\n"
                    "print(json.dumps(r))\n"))
                expect(out["exit"] == 0, f"the page's script runs ({out})")
                ref = json.loads(out["stdout"])
                # The import's digest says what the body is; get_state's
                # `mesh` is the renderer's handle.
                bodies = ref["import"]["digest"]["bodies"]
                expect(len(bodies) == 1 and bodies[0]["mesh"]["closed"] and
                       len((await call("get_state"))["bodies"]) == 1,
                       f"one closed mesh body ({bodies})")
                centre = [(a + b) / 2 for a, b in zip(
                    bodies[0]["bbox_min"], bodies[0]["bbox_max"])]
                expect(abs(centre[0] - synth.AT[0]) < 1.5 and
                       abs(centre[1] - (lay.height - synth.AT[1])) < 1.5 and
                       abs(bodies[0]["bbox_min"][2]) < 1e-3,
                       f"imported where it was carved, on Z = 0 ({centre})")
                expect(not ref["warnings"] and "never smaller" in ref["reading"],
                       "the reply says how to read the mesh")
                out = await call("execute_script", script=(
                    "from lobole import photo\n"
                    f"photo.carve({photos[:1]!r}, {stl!r})\n"))
                expect(out["exit"] != 0 and "at least 3" in out["stderr"],
                       f"a refusal keeps its text ({out})")

    print("mcp_smoke: all assertions passed")


def main():
    binary = sys.argv[1]
    # A scratch state dir: the app announces itself there (instance
    # discovery), and a test must never write into the developer's real
    # ~/.local/state/lobole or see the instances they have open.
    state = tempfile.mkdtemp(prefix="lobole-mcp-smoke-")
    # CONFIG too: set_settings persists immediately, so a run that touched
    # preferences would edit the developer's real settings.json.
    env = dict(os.environ, XDG_STATE_HOME=state,
               XDG_CONFIG_HOME=os.path.join(state, "config"))
    env.pop("LOBOLE_RENDERER", None)
    app = launch_app(binary, env=env, renders=True)
    blind = None
    try:
        # The MCP server fails fast when the app is unreachable (that is the
        # behavior an agent should see), so wait for startup here instead.
        from lobole.client import Client
        Client.wait_for(app.port).close()

        # Discovery: the running app announced itself, so a client can find
        # it without being told the port (the failure this replaced was
        # "Designer is not reachable" while the app was running happily).
        os.environ["XDG_STATE_HOME"] = state
        found = Client.instances()
        expect([i for i in found if i["port"] == app.port],
               f"the running instance announced itself ({found})")

        asyncio.run(run(app.port))

        blind = launch_app(binary, env=dict(env, LOBOLE_RENDERER="none"))
        Client.wait_for(blind.port).close()
        asyncio.run(no_renderer(blind.port))
    finally:
        for a in (app, blind):
            if a is None:
                continue
            a.terminate()
            try:
                a.wait(timeout=10)
            except subprocess.TimeoutExpired:
                a.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
