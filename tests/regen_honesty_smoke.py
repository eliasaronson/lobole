#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: a mutating RPC that BREAKS the model says so.

RemoteHelpers.h states the contract: the regeneration summary is "appended as
'regen' to every mutating RPC's response ... so clients learn about failures
from the call that caused them instead of having to poll".

Several handlers did not honour it, and the failure mode was worse than a
missing field. Activating a configuration whose override broke a fillet
returned:

    {"active": 3, "bodies": 1, "volumes": [7999.999999999998]}

A success, one body, a plausible volume — and 7999.999... is exactly 20^3,
i.e. the UNFILLETED box. Nothing in the response said the fillet had failed, so
a script would build its next edit on a broken model. `undo` had the same hole.

This pins the contract for the handlers that can leave a FEATURE broken.
Studies are deliberately excluded: a study edit cannot break a feature, so
regen there would always report ok and tell a caller nothing.

Usage: regen_honesty_smoke.py <path-to-designer-binary>
"""
import math
import os
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused, RegenFailed, raise_for_regen  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402




def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def broken(response, label):
    """The response must carry regen AND name the failure."""
    expect("regen" in response, f"{label}: response carries no 'regen': {response}")
    reg = response["regen"]
    expect(reg["ok"] is False, f"{label}: regen.ok should be False: {reg}")
    expect(len(reg["failed"]) >= 1, f"{label}: regen.failed is empty: {reg}")
    names = [f["name"] for f in reg["failed"]]
    expect("F" in names, f"{label}: the broken fillet is not named: {reg}")
    # Decision-complete: the error says what went wrong, not just that it did.
    err = next(f["error"] for f in reg["failed"] if f["name"] == "F")
    expect(len(err) > 10, f"{label}: error is not explanatory: {err}")


def healthy(response, label):
    expect("regen" in response, f"{label}: response carries no 'regen': {response}")
    expect(response["regen"]["ok"] is True,
           f"{label}: regen.ok should be True: {response['regen']}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_regen_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")

        # A 20 mm box with a variable-driven fillet: small enough to build,
        # and an override can make the radius impossible for the geometry.
        d.call("set_variable", name="r", expression="2")
        blk = box(d, (0, 0, 0), (20, 20, 20), "B")["id"]
        edges = d.call("list_elements", body=0)["bodies"][0]["edges"]
        r = d.call("add_feature", feature={
            "type": "Fillet", "name": "F", "radius": 2, "radius_expr": "r",
            "edges": [{"feature_id": blk, "element": edges[0]["name"]}]})
        healthy(r, "the fillet builds to start with")

        cfg = d.call("add_configuration", name="huge")["id"]
        d.call("set_configuration", id=cfg,
               parameter_overrides=[{"name": "r", "expression": "50"}])

        # --- the reproduction ---------------------------------------------
        act = d.call("set_active_configuration", id=cfg)
        broken(act, "set_active_configuration")
        # ...and raise_for_regen turns it into an error a caller can catch
        # (a generator's check raised SystemExit), naming the feature.
        try:
            raise_for_regen(act, "the huge configuration")
            raise AssertionError("raise_for_regen let a failed regen by")
        except RegenFailed as e:
            expect("F:" in str(e) and e.failed, f"names the fillet: {e}")
        expect(raise_for_regen({"regen": {"ok": True}}) == {
            "regen": {"ok": True}}, "a healthy answer is returned")
        # The legacy hand-rolled keys stay (configuration_smoke reads them),
        # but they are exactly what made this look healthy: one body, and a
        # volume equal to the unfilleted box.
        expect(act["bodies"] == 1, f"legacy 'bodies' key kept: {act}")
        expect(abs(sum(act["volumes"]) - 8000.0) < 1e-3,
               f"the misleading volume is still 20^3: {act}")
        expect("digest" in act, f"and a digest is now carried too: {act}")

        # --- undo/redo had the same hole ----------------------------------
        healthy(d.call("undo"), "undo back to the working configuration")
        broken(d.call("redo"), "redo into the broken one")
        healthy(d.call("set_active_configuration", id=0), "back to default")

        # --- a variable edit that breaks a feature -------------------------
        grown = d.call("set_variable", name="r", expression="50")
        broken(grown, "set_variable driving the radius impossible")
        # ...and says, in its own response, the size that does fit
        # (docs/modeling/README.md#the-size-that-fits).
        row = next(f for f in grown["regen"]["failed"] if f["name"] == "F")
        fits = row.get("fits")
        expect(fits is not None, f"the failed row carries no 'fits': {row}")
        expect(fits["param"] == "radius" and fits["asked_mm"] == 50,
               f"fits names the field and the size asked: {fits}")
        expect(fits["fits_mm"] is not None and 0 < fits["fits_mm"] < 50,
               f"fits holds a size under the one asked: {fits}")
        expect(f"{fits['fits_mm']:g} mm" in row["error"],
               f"the sentence says the same size: {row}")
        healthy(d.call("set_variable", name="r",
                       expression=repr(fits["fits_mm"])),
                "the variable set to the size that fits")
        healthy(d.call("set_variable", name="r", expression="2"),
                "and back")

        # --- loading is where a broken model most often ARRIVES ------------
        proj = os.path.join(tmp, "broken.lob")
        d.call("set_variable", name="r", expression="50")
        d.call("save_project", path=proj)
        d.call("new_project")
        opened = d.call("open_project", path=proj)
        broken(opened, "open_project on a project whose feature does not build")

        # --- a boolean whose result is not a well-formed solid -------------
        # `CADShape::IsValid` is a null check, so a boolean could return a
        # shape with a plausible volume that OpenCASCADE calls invalid, and
        # say nothing. Everything measured on it afterwards was then
        # confidently wrong: this configuration — a bicycle's rear dropouts
        # with two bowed stays landing on each of them, bored for the axle in
        # ONE pass through both plates and the 130 mm of air between — gives
        # "bad wire nesting", and the assembly sweep went on to report
        # 17,297 mm3 of a rear cog buried in a frame whose bounding box does
        # not reach it.
        #
        # The geometry is faithful on purpose. The same test written with
        # straight cylinders builds cleanly and asserts nothing, which is the
        # kind of check that passes for years while the thing it was written
        # for goes unguarded.
        d.call("new_project")

        def bowed(name, a, b, bulge, sag, od):
            """A solid pipe bowing `sag` toward `bulge`, as a frame's stays
            are bent. Mirrors generators/bike/bike_shop.bowed_tube."""
            u = [b[i] - a[i] for i in range(3)]
            length = math.dist(a, b)
            u = [c / length for c in u]
            dot = sum(u[i] * bulge[i] for i in range(3))
            v = [bulge[i] - u[i] * dot for i in range(3)]
            vlen = math.dist(v, [0, 0, 0])
            v = [c / vlen for c in v]
            normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                      u[0] * v[1] - u[1] * v[0]]
            # The arc through (0,0), (L/2, sag), (L,0), as the app's entity:
            # a centre, a radius and a counter-clockwise angular span.
            yc = (sag * sag - length * length / 4.0) / (2.0 * sag)
            radius = math.hypot(length / 2.0, yc)
            first = math.atan2(-yc, -length / 2.0)
            last = math.atan2(-yc, length / 2.0)
            mid = math.atan2(sag - yc, 0.0)
            tau = 2 * math.pi
            if (mid - first) % tau > (last - first) % tau:
                first, last = last, first
            sk = d.call("add_feature", feature={
                "type": "Sketch", "name": f"{name} path",
                "plane": {"origin": list(a), "normal": normal, "uAxis": u},
                "entities": [{"type": "arc", "center": [length / 2.0, yc],
                              "radius": radius, "start_angle": first,
                              "end_angle": last}]})["id"]
            return d.call("add_feature", feature={
                "type": "Pipe", "name": name, "path_id": sk,
                "outer_diameter": od, "wall_thickness": 0.0})["id"]

        axle_x, axle_z, dy = -460.43, 65.0, 65.5
        ids = []
        for side in (1, -1):
            drop = [axle_x, side * dy, axle_z]
            ids.append(cylinder(d, [axle_x, side * dy - 2.5, axle_z], "y",
                                26.0, 5.0, f"Dropout {side}")["id"])
            ids.append(bowed(f"Chainstay {side}", [0.0, side * 22.0, 12.0],
                             drop, [0, side, 0], 5.0, 16.0))
            ids.append(bowed(f"Seatstay {side}", [-168.7, side * 11.0, 519.3],
                             drop, [0, side, 0], 4.0, 16.0))
        weld = ids[0]
        for k, tool in enumerate(ids[1:], 1):
            weld = d.call("add_feature", feature={
                "type": "Boolean", "name": f"Weld {k}", "target_id": weld,
                "tool_id": tool, "op": "union"})["id"]
        bore = cylinder(d, [axle_x, -70.0, axle_z], "y", 4.55, 140.0,
                        "Axle bore")["id"]
        reg = d.call("add_feature", feature={
            "type": "Boolean", "name": "One-pass bore", "target_id": weld,
            "tool_id": bore, "op": "subtract"})["regen"]
        expect(not reg["ok"],
               "this is the configuration that produced a badly nested "
               f"solid; if the kernel has changed, find another: {reg}")
        failed = [f for f in reg["failed"] if f["name"] == "One-pass bore"]
        expect(failed, f"the bore is the feature that failed: {reg}")
        expect("INVALID" in failed[0]["error"],
               f"and it says the solid is invalid: {failed[0]['error']}")

        # --- a cut the kernel got wrong while BRepCheck calls it valid ----
        # The PES-on-OM615 intake flange, reduced (tests/test_boolean_volume
        # .cpp builds the same document): a slot whose round ends are two
        # swept bores' own cylinders. The kernel kept the bores' floors
        # inside the slot; in the full manifold the bores came out inside
        # out. The refusal belongs in the response of the call that made
        # the cut, naming the feature and both volumes.
        d.call("new_project")
        plane_x = {"normal": [-1, 0, 0], "uAxis": [0, 1, 0]}
        blk = d.call("add_feature", feature={
            "type": "Sketch", "name": "Block",
            "plane": dict(plane_x, origin=[-100, -97, 283.3999938964844]),
            "entities": [
                {"type": "line", "a": [-40, -25], "b": [40, -25]},
                {"type": "line", "a": [40, -25], "b": [40, 25]},
                {"type": "line", "a": [40, 25], "b": [-40, 25]},
                {"type": "line", "a": [-40, 25], "b": [-40, -25]}]})["id"]
        d.call("add_feature", feature={
            "type": "Extrude", "name": "Block", "sketch_id": blk,
            "distance": 20.0, "mode": "new_body"})
        for y in (-112.0, -82.0):
            arc = d.call("add_feature", feature={
                "type": "Sketch", "name": "Bore arc",
                "plane": {"normal": [0, -1, 0], "origin": [0, y, 0],
                          "uAxis": [1, 0, 0]},
                "entities": [{"type": "arc",
                              "center": [-100, 341.9468688964844],
                              "radius": 58.546875,
                              "start_angle": 2.4474694465108136,
                              "end_angle": -1.5707963267948986}]})["id"]
            d.call("add_feature", feature={
                "type": "Pipe", "name": "Bore", "path_id": arc,
                "outer_diameter": 26.0, "mode": "cut"})
        half = math.pi / 2
        slot = d.call("add_feature", feature={
            "type": "Sketch", "name": "Slot",
            "plane": dict(plane_x, origin=[-99, -97, 283.3999938964844]),
            "entities": [
                {"type": "line", "a": [-15, 13], "b": [15, 13]},
                {"type": "line", "a": [-15, -13], "b": [15, -13]},
                {"type": "arc", "center": [15, 0], "radius": 13.0,
                 "start_angle": -half, "end_angle": half},
                {"type": "arc", "center": [-15, 0], "radius": 13.0,
                 "start_angle": half, "end_angle": 3 * half}]})["id"]
        reg = d.call("add_feature", feature={
            "type": "Extrude", "name": "Slot", "sketch_id": slot,
            "distance": 14.0, "mode": "cut"})["regen"]
        failed = [f for f in reg["failed"] if f["name"] == "Slot"]
        expect(not reg["ok"] and failed,
               f"the slot the kernel got wrong is refused in its own call: {reg}")
        why = failed[0]["error"]
        expect("cut 'Slot'" in why and "mm3 before" in why
               and "mm3 after" in why and "INSIDE the tool" in why,
               f"naming the feature, the operation, both volumes and why: {why}")

        # --- a dimension edit the sketch cannot take ----------------------
        # docs/sketching/README.md#solving: an arc whose ends are fixed at
        # (0,0) and (100,0), radius 58.31, a 118 degree arc below its chord.
        # A variable driving the radius to 49 (under half the chord) cannot
        # be met: the sketch keeps its geometry and the regen of the call
        # that did it says so, naming the sketch and the dimension -- it used
        # to answer ok, with a dimension reading 49 on an arc of 58.31.
        d.call("new_project")
        rad0 = math.hypot(50.0, 30.0)

        def fixed_ends_arc(name, expr=None):
            sk = d.call("add_feature", feature={
                "type": "Sketch", "name": name,
                "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]},
                "entities": [{"type": "arc", "center": [50, -30],
                              "radius": rad0,
                              "start_angle": math.atan2(30, 50),
                              "end_angle": math.atan2(30, -50)}]})
            arc = sk["entity_ids"][0]
            radius = {"kind": "radius", "refs": [[arc, 0]]}
            radius.update({"expr": expr} if expr else {"value": rad0})
            d.call("add_constraints", sketch_id=sk["id"], constraints=[
                {"kind": "fixed", "refs": [[arc, 1]]},
                {"kind": "fixed", "refs": [[arc, 2]]}, radius])
            return sk["id"]

        def arc_of(sketch_id):
            f = next(f for f in d.call("get_state")["features"]
                     if f["id"] == sketch_id)
            return f, next(e for e in f["entities"] if e["type"] == "arc")

        d.call("set_variable", name="arc_r", expression=str(rad0))
        driven = fixed_ends_arc("Driven arc", expr="arc_r")
        reg = d.call("set_variable", name="arc_r", expression="49")["regen"]
        warned = [w for w in reg.get("warnings", [])
                  if w["name"] == "Driven arc"]
        expect(warned, f"an unreachable radius names the sketch: {reg}")
        expect("radius (constraint 2) = 49 cannot be met" in
               warned[0]["warning"] and "previous geometry" in
               warned[0]["warning"],
               f"... and the dimension, and what was kept: {warned[0]}")
        expect(abs(arc_of(driven)[1]["radius"] - rad0) < 1e-6,
               "the geometry it kept is the previous one")
        reg = d.call("set_variable", name="arc_r", expression=str(rad0))["regen"]
        expect(not [w for w in reg.get("warnings", [])
                    if w["name"] == "Driven arc"],
               f"and the warning goes when the value is reachable: {reg}")

        # modify_feature: radius 5000 keeps the minor arc (one solver jump
        # landed on the complement, its centre above the chord); 49 is
        # refused naming the radius, and the document is unchanged.
        literal = fixed_ends_arc("Literal arc")
        spec, _ = arc_of(literal)
        spec["constraints"][2]["value"] = 5000.0
        healthy(d.call("modify_feature", feature_id=literal, feature=spec),
                "radius 5000")
        _, arc = arc_of(literal)
        sweep = (arc["end_angle"] - arc["start_angle"]) % (2 * math.pi)
        expect(abs(arc["radius"] - 5000.0) < 1e-6 and sweep < math.pi
               and arc["center"][1] < 0,
               f"radius 5000 keeps the minor arc below its chord: {arc}")
        before, _ = arc_of(literal)
        spec = dict(before)
        spec["constraints"] = [dict(c) for c in before["constraints"]]
        spec["constraints"][2]["value"] = 49.0
        try:
            d.call("modify_feature", feature_id=literal, feature=spec)
            raise AssertionError("radius 49 on a 100 chord was accepted")
        except Refused as e:
            expect("radius (constraint 2) = 49 cannot be met" in str(e),
                   f"the refusal names the dimension: {e}")
        expect(arc_of(literal)[0] == before, "and the document is unchanged")

        # --- a modelled thread is cut, or its call says it was not ------
        # The clock's pillar: a 45-degree thread whose relief beside it
        # stands at EXACTLY the thread's root radius, so the groove's cutter
        # runs along a surface the body already has. A modelled thread that
        # cannot be cut is no thread at all -- nothing prints -- and the
        # clock only learned it from check_geometry: its script read no
        # regen, and the SDK's thread() handed back a Thread either way.
        d.call("new_project")
        r_ext, depth, pitch = 3.95, 0.625, 2.0
        r_root = r_ext - depth
        zt0, zt1, top = -13.2, -4.075, 20.0
        prof = [(0.0, -36.4), (r_root - 0.8, -36.4),
                (r_root - 0.8, zt0 - 0.8 - depth), (r_ext, zt0),
                (r_ext, zt1), (r_root, zt1), (r_root, -2.0), (6.0, 0.0),
                (6.0, top), (0.0, top)]
        sk = d.call("add_feature", feature={
            "type": "Sketch", "name": "Pillar profile",
            "plane": {"origin": [0, 0, 0], "normal": [0, -1, 0],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "line", "a": list(prof[i]),
                          "b": list(prof[(i + 1) % len(prof)])}
                         for i in range(len(prof))]})["id"]
        pillar = d.call("add_feature", feature={
            "type": "Revolve", "name": "Pillar", "sketch_id": sk,
            "axis": {"kind": "z"}, "angle_deg": 360.0,
            "mode": "new_body"})["id"]
        v0 = d.call("get_state")["bodies"][0]["volume_mm3"]
        face = next(f["name"] for f in
                    d.call("list_elements")["bodies"][0]["faces"]
                    if f["kind"] == "cylinder" and
                    abs(f["radius"] - r_ext) < 1e-6)
        r = d.call("add_feature", feature={
            "type": "Thread", "name": "Pillar thread",
            "designation": "pillar thread", "pitch": pitch,
            "flank_angle_deg": 45.0, "modeled": True,
            "face": {"feature_id": pillar, "element": face}})
        healthy(r, "the pillar's thread beside a relief at its root")
        cut = v0 - d.call("get_state")["bodies"][0]["volume_mm3"]
        # A turn of the groove is about depth * pitch / 2 of section round
        # the mean radius; the span is (zt1 - zt0) / pitch turns.
        turns = (zt1 - zt0) / pitch
        want = depth * pitch / 2 * 2 * math.pi * (r_ext - depth / 2) * turns
        expect(cut > 0.5 * want,
               f"and the groove IS cut: {cut:.1f} mm3 removed, a groove is "
               f"about {want:.1f}")

        # One that cannot be cut: a groove deeper than the boss. Its call
        # names it, and the SDK's thread() refuses it and undoes it.
        boss = cylinder(d, (30, 0, 0), "z", 1.0, 10.0, "Thin boss")["id"]
        thin = next(f["name"] for f in
                    d.call("list_elements", body=1)["bodies"][0]["faces"]
                    if f["kind"] == "cylinder")
        bad = d.call("add_feature", feature={
            "type": "Thread", "name": "Too deep", "designation": "coarse",
            "pitch": 10.0, "flank_angle_deg": 45.0, "modeled": True,
            "face": {"feature_id": boss, "element": thin}})
        reg = bad["regen"]
        expect(not reg["ok"] and [f for f in reg["failed"]
                                  if f["name"] == "Too deep"],
               f"an uncut modelled thread fails its own call: {reg}")
        d.call("undo")
        from lobole.sdk import App, SdkError
        tabs = d.call("list_parts")
        active = next(t["name"] for t in tabs["parts"]
                      if t["index"] == tabs["active"])
        part = App(d).part(active, create=False)
        count = len(d.call("get_state")["features"])
        face = next(f for f in part.body(index=1).faces(kind="cylinder"))
        try:
            part.thread(face, "coarse", modeled=True, pitch=10.0,
                        flank_angle_deg=45.0)
            raise AssertionError("the SDK handed back a modelled thread "
                                 "whose groove was not cut")
        except SdkError as e:
            expect("not cut" in str(e) and "undone" in str(e),
                   f"the SDK says why, and that it undid it: {e}")
        expect(len(d.call("get_state")["features"]) == count,
               "and the part is as it was")

        # --- a drawing imported into a sketch something is built on ------
        # import_sketch is one undo step of baked entities; when they break
        # the extrude on that sketch (a rectangle overlapping its outline),
        # its own reply says which feature and why.
        fx = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "fixtures", "import")
        d.call("new_project")
        sk = d.call("import_sketch", path=os.path.join(fx, "unitless.dxf"))
        healthy(sk, "a closed outline imported")
        healthy(d.call("add_feature", feature={
            "type": "Extrude", "name": "E", "sketch_id": sk["sketch_id"],
            "distance": 5, "mode": "new_body"}), "and extruded")
        over = d.call("import_sketch", path=os.path.join(fx, "px-default.svg"),
                      sketch_id=sk["sketch_id"], keep_origin=True)
        reg = over["regen"]
        expect(reg["ok"] is False and
               [f for f in reg["failed"] if f["name"] == "E"],
               f"import_sketch names the extrude it broke: {reg}")
        healthy(d.call("undo"), "one undo takes the drawing back out")

        # A blend that builds more than was picked says so in its own
        # answer: a round of one piece of an edge whose bottom creases 3
        # degrees, which OpenCASCADE's tangent walk runs on across
        # (docs/modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so).
        d.call("new_project")
        rise = 5.2 * math.tan(math.radians(3.0))
        pts = [(0, 0), (0.8, 0), (6, rise), (6, 8), (0, 8)]
        sk = d.call("add_feature", feature={
            "type": "Sketch", "name": "Section",
            "plane": {"origin": [0, 0, 0], "normal": [0, -1, 0],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "line", "id": i + 1, "a": list(pts[i]),
                          "b": list(pts[(i + 1) % len(pts)])}
                         for i in range(len(pts))]})
        healthy(d.call("add_feature", feature={
            "type": "Extrude", "name": "Block", "sketch_id": sk["id"],
            "distance": 12, "mode": "new_body"}), "the creased block")
        body = d.call("list_elements")["bodies"][0]
        long_piece = [e for e in body["edges"]
                      if abs(e["midpoint"][1]) < 1e-6 and
                      0.8 < e["midpoint"][0] < 6 and e["midpoint"][2] < 0.3]
        expect(len(long_piece) == 1, f"one long piece: {long_piece}")
        r = d.call("add_feature", feature={
            "type": "Fillet", "name": "Round", "radius": 0.4,
            "edges": [{"feature_id": body["created_by"],
                       "element": long_piece[0]["name"]}]})
        healthy(r, "the round past the crease builds")
        said = [w for w in r["regen"].get("warnings", [])
                if w.get("name") == "Round"]
        expect(said and "runs on across a crease of 3 degrees" in
               said[0].get("warning", "") and
               "which is not picked" in said[0]["warning"],
               f"the round's own answer warns of its run-on: {r['regen']}")

        # --- a part edit that breaks a route's stop ------------------------
        # Deleting the Frame a hard line leaves from errors the route, and
        # the delete's own answer says so: a route is an output of the
        # assembly, and the edit is on another tab
        # (docs/assemblies/routing.md#errors).
        d.call("new_project")
        box(d, (0, 0, 0), (20, 20, 20), "Fitting")
        port = d.call("add_feature", feature={
            "type": "Frame", "name": "Port", "kind": "explicit",
            "origin": [20, 10, 10], "z_axis": [1, 0, 0],
            "x_axis": [0, 0, 1], "route": {"bore_mm": 6.0}})["id"]
        tabs = d.call("list_parts")
        fitting = next(t["name"] for t in tabs["parts"]
                       if t["index"] == tabs["active"])
        d.call("add_assembly", name="Lines")
        occ = d.call("add_occurrence", part=fitting, fixed=True)["id"]
        line = d.call("add_route", kind="rigid", name="Feed",
                      type="brake_tube_4_75_cunifer", nodes=[
                          {"stop": {"occurrence": occ, "frame": "Port"},
                           "name": "Port"},
                          {"via": {"occurrence": occ,
                                   "point_mm": [80, 10, 10]}},
                          {"via": {"occurrence": occ,
                                   "point_mm": [80, 60, 10]}}])
        expect(line["errored_routes"] == [] and "error" not in line,
               f"the line builds: {line}")
        d.call("set_active_part", part=fitting)
        gone = d.call("delete_feature", feature_id=port)
        reg = gone.get("regen", {})
        rows = [f for a in reg.get("assemblies", [])
                if a.get("assembly") == "Lines" for f in a["failed"]]
        expect(reg.get("ok") is False and rows and
               rows[0]["owner"] == "route 'Feed'" and
               "'Port' (node 1)" in rows[0]["error"],
               f"the delete names the route it broke: {reg}")
        # ...and the route itself is errored when its assembly solves.
        d.call("set_active_part", part="Lines")
        solved = d.call("solve_assembly")
        expect([r["id"] for r in solved.get("errored_routes", [])] ==
               [line["id"]], f"solve_assembly names it: {solved}")

        # --- a move that puts a body in a hose's way ------------------------
        # A hose keeping 4 mm clear of its neighbours, and a wall moved
        # across its run, too wide to go round: the move's own answer says
        # the route's clearance fails, naming the wall -- the run is built,
        # and nobody has to ask route_report
        # (docs/assemblies/routing.md#clearance).
        d.call("new_project")
        d.call("add_feature", feature={
            "type": "Frame", "name": "Out", "kind": "explicit",
            "origin": [0, 10, 10], "z_axis": [1, 0, 0], "x_axis": [0, 0, 1]})
        d.call("add_feature", feature={
            "type": "Frame", "name": "In", "kind": "explicit",
            "origin": [300, 10, 10], "z_axis": [-1, 0, 0],
            "x_axis": [0, 0, 1]})
        tabs = d.call("list_parts")
        ports = next(t["name"] for t in tabs["parts"]
                     if t["index"] == tabs["active"])
        d.call("add_part", name="Wall")
        box(d, (0, 0, 0), (20, 400, 400), "Wall")
        d.call("add_assembly", name="Cooling")
        pocc = d.call("add_occurrence", part=ports, fixed=True)["id"]
        wall = d.call("add_occurrence", part="Wall", fixed=True)["id"]
        d.call("set_occurrence_transform", id=wall,
               transform={"position": [140, 1000, -190]})
        hose = d.call("add_route", kind="hose", name="Supply", od_mm=10,
                      wall_mm=2, min_bend_radius_mm=30, clearance_mm=4,
                      nodes=[{"stop": {"occurrence": pocc, "frame": "Out"}},
                             {"stop": {"occurrence": pocc, "frame": "In"}}])
        row = [c for c in hose["checks"] if c["name"] == "clearance"]
        expect(row and row[0]["status"] == "pass" and
               "steered" not in hose,
               f"the hose clears the wall where it stands: {hose}")
        moved = d.call("set_occurrence_transform", id=wall,
                       transform={"position": [140, -190, -190]})
        failing = moved.get("solve", {}).get("failing_routes", [])
        expect([f["failing"] for f in failing if f["id"] == hose["id"]] ==
               [["clearance"]],
               f"the move names the hose its wall blocks: {moved}")
        # the row itself, with what blocks it, is the route's own listing
        rows = [c for r in d.call("list_routes")["routes"]
                if r["id"] == hose["id"]
                for c in r["checks"] if c["name"] == "clearance"]
        expect(rows and rows[0]["status"] == "fail" and
               "'Wall'" in rows[0]["note"],
               f"list_routes says the wall blocks it: {rows}")
        # And solve_assembly, whose answer is closed-typed, carries the
        # same `failing_routes` inside its contract: a strict client took
        # the key as a broken contract (docs/scripting/rpc.md#typed-results).
        d.strict = True
        solved = d.call("solve_assembly")
        expect([f["id"] for f in solved.get("failing_routes", [])] ==
               [hose["id"]],
               f"solve_assembly names the failing hose: {solved}")

        # --- Stage 2: assembly regen honesty in set_variable + set_mate {a?, b?} ---
        d.call("new_project")
        d.call("set_variable", name="gap", expression="0")
        d.call("set_variable", name="seat_x", expression="20")
        box_base = box(d, (0, 0, 0), (40, 40, 10), "BaseBox")["id"]
        base_faces = d.call("list_elements")["bodies"][0]["faces"]
        top_base = next(f for f in base_faces if f["normal"][2] > 0.9)
        z_top = top_base["centroid"][2]
        seat_a = d.call("add_feature", feature={
            "type": "Frame", "name": "SeatA", "kind": "explicit",
            "origin": [0, 0, z_top]})["id"]
        seat_b = d.call("add_feature", feature={
            "type": "Frame", "name": "SeatB", "kind": "explicit",
            "origin": [20, 0, z_top],
            "origin_expr": ["seat_x", "0", str(z_top)]})["id"]

        d.call("add_part", name="Tab")
        box_tab = box(d, (0, 0, 0), (10, 10, 5), "TabBox")["id"]
        tab_faces = d.call("list_elements")["bodies"][0]["faces"]
        bot_tab = next(f for f in tab_faces if f["normal"][2] < -0.9)
        tab_end = d.call("add_feature", feature={
            "type": "Frame", "name": "TabEnd", "kind": "explicit",
            "origin": [20, 0, 0]})["id"]

        d.call("add_part", name="Follower")
        box(d, (0, 0, 0), (8, 8, 4), "FolBox")

        d.call("add_assembly", name="Rig")
        d.call("add_occurrence", part="Part 1", name="Base", fixed=True)
        occ_tab = d.call("add_occurrence", part="Tab", name="Tab")["id"]
        d.call("add_occurrence", part="Follower", name="Follower")

        # 1. set_variable pushing a weld joint apart reports held_apart in regen.assemblies.
        lift = d.call("add_mate", type="fastened", name="Lift",
                      a={"occurrence": "Base",
                         "face": {"feature_id": box_base,
                                  "element": top_base["name"]}},
                      b={"occurrence": "Tab",
                         "face": {"feature_id": box_tab,
                                  "element": bot_tab["name"]}},
                      offset_expr="gap")["id"]
        weld = d.call("add_mate", name="Weld",
                      a={"occurrence": "Base",
                         "face": {"feature_id": box_base,
                                  "element": top_base["name"]}},
                      b={"occurrence": "Tab",
                         "face": {"feature_id": box_tab,
                                  "element": bot_tab["name"]}},
                      joint={"kind": "weld"})["id"]
        moved_gap = d.call("set_variable", name="gap", expression="5")
        expect(moved_gap["regen"]["ok"] is False,
               f"set_variable opening a weld gap must report regen.ok=False: {moved_gap}")
        rig_failed = [f for a in moved_gap["regen"].get("assemblies", [])
                      if a["assembly"] == "Rig" for f in a["failed"]]
        expect(any(f["id"] == weld and "held apart" in f["error"].lower()
                   for f in rig_failed),
               f"set_variable regen.assemblies must name held_apart weld: {moved_gap}")
        closed_gap = d.call("set_variable", name="gap", expression="0")
        reg = closed_gap.get("regen")
        expect(reg is None or (reg["ok"] is True and not reg.get("assemblies")),
               f"closing the weld gap clears regen.assemblies: {closed_gap}")

        # 2. set_mate {a?, b?}: refusal before mutation, in-place re-anchor keeping
        # mate id across a relation, and single undo reverting connectors + edits.
        d.call("remove_mate", id=weld)
        d.call("remove_mate", id=lift)
        hinge = d.call("add_mate", type="revolute", name="Hinge",
                       a={"occurrence": "Base",
                          "face": {"feature_id": box_base,
                                   "element": top_base["name"]}},
                       b={"occurrence": "Tab", "origin": True},
                       flipped=False)["id"]
        driven = d.call("add_mate", type="revolute", name="Driven",
                        a={"occurrence": "Base", "origin": True},
                        b={"occurrence": "Follower", "origin": True},
                        flipped=False)["id"]
        rel_id = d.call("add_relation", type="gear", a=hinge, b=driven, ratio=2.0)["id"]

        refused_msg = None
        try:
            d.call("set_mate", id=hinge,
                   a={"occurrence": "Base", "frame": "MissingFrame"},
                   name="ShouldNotStick")
        except Refused as e:
            refused_msg = str(e)
        expect(refused_msg is not None and
               "SeatA" in refused_msg and "SeatB" in refused_msg and
               "origin: true" in refused_msg and
               f"feature_id {box_base}" in refused_msg,
               f"set_mate refusal must name available connectors: {refused_msg}")
        hinge_before = next(
            m for m in d.call("list_mates")["mates"] if m["id"] == hinge)
        expect(hinge_before["name"] == "Hinge" and
               "face" in hinge_before["a"]["anchor"],
               f"refused set_mate must not mutate mate: {hinge_before}")

        reanchored = d.call("set_mate", id=hinge,
                            a={"occurrence": "Base", "frame": "SeatB"},
                            b={"occurrence": "Tab", "frame": "TabEnd"},
                            rotation_deg=30.0, name="Reanchored")
        expect(reanchored["id"] == hinge and
               reanchored["name"] == "Reanchored" and
               reanchored["a"]["anchor"].get("frame") == seat_b and
               reanchored["b"]["anchor"].get("frame") == tab_end and
               abs(reanchored["rotation_deg"] - 30.0) < 1e-6,
               f"set_mate did not re-anchor cleanly: {reanchored}")
        driven_row = next(
            m for m in d.call("list_mates")["mates"] if m["id"] == driven)
        expect(abs(driven_row["rotation_deg"] - 60.0) < 1e-5,
               f"relation should still drive Follower via mate id {hinge}: {driven_row}")
        tab_occ = next(
            o for o in d.call("list_occurrences")["occurrences"]
            if o["id"] == occ_tab)
        expect(abs(tab_occ["transform"]["position"][2] - z_top) < 1e-5,
               f"Tab did not move to SeatB height: {tab_occ}")

        d.call("undo")
        hinge_undone = next(
            m for m in d.call("list_mates")["mates"] if m["id"] == hinge)
        expect(hinge_undone["name"] == "Hinge" and
               "face" in hinge_undone["a"]["anchor"] and
               hinge_undone["b"]["anchor"].get("origin") is True and
               abs(hinge_undone["rotation_deg"]) < 1e-6,
               f"single undo should revert connectors + parameter edits: {hinge_undone}")

        # 3. set_variable moving a part Frame so a closed loop no longer closes
        # reports the errored mate in set_variable's own regen.assemblies.
        d.call("remove_relation", id=rel_id)
        d.call("remove_mate", id=hinge)
        d.call("add_mate", type="fastened", name="LoopPin",
               a={"occurrence": "Base", "frame": seat_a},
               b={"occurrence": "Tab", "origin": True}, flipped=False)
        loop_close = d.call("add_mate", type="fastened", name="LoopClose",
                            a={"occurrence": "Base", "frame": seat_b},
                            b={"occurrence": "Tab", "frame": tab_end},
                            flipped=False)["id"]
        broke_loop = d.call("set_variable", name="seat_x", expression="32")
        expect(broke_loop["regen"]["ok"] is False,
               f"set_variable breaking a closed loop must report regen.ok=False: {broke_loop}")
        loop_failed = [f for a in broke_loop["regen"].get("assemblies", [])
                       if a["assembly"] == "Rig" for f in a["failed"]]
        expect(any(f["id"] == loop_close and "12 mm" in f["error"]
                   for f in loop_failed),
               f"set_variable regen.assemblies must name errored loop mate: {broke_loop}")
        healed_loop = d.call("set_variable", name="seat_x", expression="20")
        reg2 = healed_loop.get("regen")
        expect(reg2 is None or
               (reg2["ok"] is True and not reg2.get("assemblies")),
               f"restoring seat_x clears regen.assemblies: {healed_loop}")
        # Also when invoked from the part tab, set_variable reports Rig's
        # loop error in regen.assemblies beside the part's own regen.
        d.call("set_active_part", name="Part 1")
        broke_from_part = d.call("set_variable", name="seat_x", expression="32")
        expect(broke_from_part["regen"]["ok"] is False and any(
            f["id"] == loop_close
            for a in broke_from_part["regen"].get("assemblies", [])
            if a["assembly"] == "Rig" for f in a["failed"]),
            f"set_variable on Part 1 must report Rig's loop error: {broke_from_part}")
        healed_from_part = d.call("set_variable", name="seat_x", expression="20")
        expect(healed_from_part["regen"]["ok"] is True and
               not healed_from_part["regen"].get("assemblies"),
               f"restoring seat_x on Part 1 heals Rig: {healed_from_part}")

        # 4. A cut moved so that the piece of an edge a Fillet picked is the
        # whole edge again: the Fillet is refused -- never rounded over the
        # half nobody picked -- in the modify_feature's own regen
        # (docs/modeling/toponaming.md#pick-counts).
        d.call("new_project")
        box(d, (0, 0, 0), (40, 20, 10), "Block")
        slot = d.call("add_feature", feature={
            "type": "Sketch", "name": "SlotSketch",
            "plane": {"origin": [0, 0, 6], "normal": [0, 0, 1],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "rect", "c1": [12, -1], "c2": [16, 21]}]})
        d.call("add_feature", feature={
            "type": "Extrude", "name": "Slot", "sketch_id": slot["id"],
            "distance": 4.0, "mode": "cut"})
        rounded = d.call("add_feature", feature={
            "type": "Fillet", "name": "Round", "radius": 1.0,
            "edges": {"on_point": [28, 0, 10], "expected_count": 1}})
        healthy(rounded, "a round on the right piece builds")
        spec = next(f for f in d.call("get_state")["features"]
                    if f["id"] == slot["id"])
        spec["plane"]["origin"] = [25, 0, 6]  # the slot at x = 37..41
        moved = d.call("modify_feature", feature_id=slot["id"], feature=spec)
        reg = moved.get("regen", {})
        expect(reg.get("ok") is False,
               f"moving the slot must report the Fillet: {moved}")
        err = next((f["error"] for f in reg.get("failed", [])
                    if f["name"] == "Round"), "")
        expect("was 1 of 2 pieces when picked and is the whole edge" in err
               and "Slot (" in err and "no longer splits it" in err,
               f"the Fillet's error names the change: {reg}")

        print("regen_honesty_smoke: OK")
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
