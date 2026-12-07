#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: C1 visual-mesh export (glTF/OBJ/PLY), headless.

Exports a part and an assembly to .glb and parses the binary-glTF container
directly (no external deps): magic/version header + the JSON chunk, then
asserts meshes/nodes/materials are present and that a body's assigned
material carried through as PBR (metallic + baseColorFactor). Also exports
.obj and .ply and checks the files are non-empty and well-formed at the head;
an assembly's OBJ groups carry their occurrence paths, and the assembly's
STL holds every placed body at its place.

Usage: visual_export_smoke.py <path-to-designer-binary>
"""
import os
import struct
import subprocess
import sys
import tempfile
import json as jsonlib

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402




def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def parse_glb(path):
    """Return the glTF JSON dict from a binary .glb (validates the header)."""
    with open(path, "rb") as f:
        data = f.read()
    expect(len(data) >= 12, f"{path}: too short to be a glb")
    magic, version, length = struct.unpack_from("<III", data, 0)
    expect(magic == 0x46546C67, f"{path}: bad glTF magic {magic:#x}")
    expect(version == 2, f"{path}: glTF version {version} != 2")
    expect(length == len(data), f"{path}: header length {length} != file "
           f"{len(data)}")
    # First chunk must be JSON (type 0x4E4F534A).
    clen, ctype = struct.unpack_from("<II", data, 12)
    expect(ctype == 0x4E4F534A, f"{path}: first chunk is not JSON")
    return jsonlib.loads(data[20:20 + clen])


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_visual_")
    env["XDG_STATE_HOME"] = tmp
    # ...and its own CONFIG dir, or the run edits the developer's real
    # preferences: set_settings persists immediately (headless runs no GUI
    # loop to debounce it), so a suite reset their font size to 120%.
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        expect(d.call("ping")["ok"], "ping")

        # --- a part with a real material -----------------------------------
        d.call("new_project")
        d.call("add_part", name="widget")
        blk = box(d, (0, 0, 0), (10, 6, 4), "Blk")
        d.call("set_material", feature_id=blk["id"], material="steel")

        glb = os.path.join(tmp, "widget.glb")
        out = d.call("export_visual", path=glb)
        expect(out["items"] == 1, f"one item exported: {out}")
        gltf = parse_glb(glb)
        expect(len(gltf.get("meshes", [])) >= 1, f"glb has a mesh: {gltf.keys()}")
        expect(len(gltf.get("materials", [])) >= 1, "glb has a material")
        # A triangle mesh must have a positions accessor.
        prim = gltf["meshes"][0]["primitives"][0]
        expect("POSITION" in prim["attributes"], "primitive has POSITION")
        # glTF's unit is the metre: the 10 x 6 x 4 mm block spans 0.010 x
        # 0.006 x 0.004, not 10 x 6 x 4 (a part 1000x too large in every
        # viewer). Sorted, because the Z-up -> Y-up swap reorders the axes.
        lo = [min(gltf["accessors"][p["attributes"]["POSITION"]]["min"][k]
                  for m in gltf["meshes"] for p in m["primitives"])
              for k in range(3)]
        hi = [max(gltf["accessors"][p["attributes"]["POSITION"]]["max"][k]
                  for m in gltf["meshes"] for p in m["primitives"])
              for k in range(3)]
        spans = sorted(h - l for l, h in zip(lo, hi))
        expect(all(abs(s - w) < 1e-6
                   for s, w in zip(spans, [0.004, 0.006, 0.010])),
               f"glTF is in metres: spans {spans}")
        # Steel is metallic — the material carried through as PBR, not a flat
        # color guess.
        pbr = gltf["materials"][0].get("pbrMetallicRoughness", {})
        expect(pbr.get("metallicFactor", 0) > 0.5,
               f"steel exported metallic: {gltf['materials'][0]}")

        # --- OBJ + PLY are non-empty and well-formed at the head -----------
        obj = os.path.join(tmp, "widget.obj")
        d.call("export_visual", path=obj)
        obj_text = open(obj).read()
        expect(obj_text.count("\nv ") + obj_text.startswith("v ") > 0,
               "OBJ has vertices")
        expect("f " in obj_text, "OBJ has faces")

        # RWPly_CafWriter arrived in OpenCASCADE 7.7; on an older kernel
        # (Ubuntu 24.04 ships 7.6.3) the app refuses by design, naming the
        # version. Skip only THIS assertion — the rest of the suite is
        # kernel-version independent.
        ply = os.path.join(tmp, "widget.ply")
        try:
            d.call("export_visual", path=ply)
            expect(open(ply, "rb").read(3) == b"ply", "PLY magic")
        except RuntimeError as e:
            if "7.7" not in str(e):
                raise
            print(f"  PLY skipped: {e}")

        # --- an assembly: two occurrences of one part (instanced) + a second
        d.call("add_part", name="pin")
        box(d, (0, 0, 0), (2, 2, 8), "P")
        d.call("add_assembly", name="rig")
        d.call("add_occurrence", part="widget", fixed=True)
        d.call("add_occurrence", part="pin",
               transform={"position": [20, 0, 0], "orientation": [0, 0, 0, 1]})
        d.call("add_occurrence", part="pin",
               transform={"position": [30, 0, 0], "orientation": [0, 0, 0, 1]})

        asm_glb = os.path.join(tmp, "rig.glb")
        out = d.call("export_visual", path=asm_glb)
        expect(out["items"] == 3, f"three occurrence-items exported: {out}")
        gltf = parse_glb(asm_glb)
        # Three placed nodes; the two pin occurrences share one mesh
        # (instancing), so meshes < nodes.
        nodes = gltf.get("nodes", [])
        placed = [n for n in nodes if "mesh" in n]
        expect(len(placed) >= 3, f"three placed nodes: {len(placed)}")
        expect(len(gltf["meshes"]) <= len(placed),
               f"shared part instanced (meshes {len(gltf['meshes'])} <= placed "
               f"{len(placed)})")

        # --- the assembly's OBJ: each group named by its occurrence path
        # (docs/interchange/README.md#exporting-visual-meshes), not only its
        # usemtl -- the two pins are two groups a reader can tell apart.
        asm_obj = os.path.join(tmp, "rig.obj")
        d.call("export_visual", path=asm_obj)
        groups = [line[2:].strip() for line in open(asm_obj)
                  if line.startswith("g ")]
        occs = d.call("list_occurrences")["occurrences"]
        expect(len(groups) == 3 and len(set(groups)) == 3,
               f"three distinct OBJ groups: {groups}")
        # Both pins are called "pin": the id is what tells them apart.
        for o in occs:
            own = f"{o['name']} [{o['id']}]"
            expect(sum(1 for g in groups if g.split("/")[-2] == own) == 1,
                   f"occurrence {own!r} names one OBJ group: {groups}")

        # --- the assembly as STL: every placed body in its frame
        # (docs/interchange/README.md#an-assembly-as-stl).
        asm_stl = os.path.join(tmp, "rig.stl")
        out = d.call("export_stl", path=asm_stl)
        expect(out["bodies"] == 3 and out["deflection_from"] == "default"
               and abs(out["deflection_mm"] - 0.1) < 1e-12,
               f"three placed bodies at the default chords: {out}")
        with open(asm_stl, "rb") as f:
            data = f.read()
        (count,) = struct.unpack_from("<I", data, 80)
        expect(len(data) == 84 + 50 * count, f"binary STL of {count} facets")
        # Three boxes, twelve triangles each.
        expect(count == 36, f"36 triangles: {count}")
        lo, hi = [float("inf")] * 3, [float("-inf")] * 3
        for i in range(count):
            vals = struct.unpack_from("<12f", data, 84 + 50 * i)
            for v in range(3):
                for k in range(3):
                    c = vals[3 + 3 * v + k]
                    lo[k], hi[k] = min(lo[k], c), max(hi[k], c)
        # The widget at the origin, the pins at x 20 and 30, 8 tall.
        for got, want in zip(lo + hi, [0, 0, 0, 32, 6, 8]):
            expect(abs(got - want) < 1e-4, f"STL bounds {lo} {hi}")
        try:
            d.call("export_stl", path=asm_stl, body=0)
            raise AssertionError("export_stl took `body` on an assembly")
        except RuntimeError as e:
            expect("PART's bodies" in str(e), f"body refused by name: {e}")

        print("visual_export_smoke: OK")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    sys.exit(main())
