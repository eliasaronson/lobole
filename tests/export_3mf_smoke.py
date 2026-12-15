#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: export_3mf, read back (docs/interchange/README.md#exporting-3mf).

Headless. The file is read with python's zipfile and xml only:
 - a part of three bodies is one object of three components, each mesh's
   volume (divergence theorem) within the chords of that body's
   mass_properties volume, and closed with every edge used twice;
 - a face appearance is its own base material on that face's triangles,
   and a body's material names its base material;
 - an assembly with a part placed twice and a sub-assembly writes the
   repeated part's mesh once, each placement's mesh centroid where
   mass_properties puts that occurrence;
 - a mesh body is written as its own triangles, and an open one is
   written and named, not mended;
 - the refusals change nothing on disk.

Then, when Bambu Studio's CLI is installed (found as print_job_smoke finds
it), it slices the part's 3MF and the G-code's one object is the part's
size. PrusaSlicer's CLI the same when installed. Skipped, saying so, when
neither is.

Usage: export_3mf_smoke.py <path-to-designer-binary>
"""
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, cylinder, mesh_sphere  # noqa: E402
from print_job_smoke import find_bambu  # noqa: E402

NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def read_model(path):
    with zipfile.ZipFile(path) as z:
        expect(z.testzip() is None, "every entry's CRC holds")
        names = set(z.namelist())
        expect({"[Content_Types].xml", "_rels/.rels",
                "3D/3dmodel.model"} <= names, f"the core parts: {names}")
        expect(not any(n.startswith("Metadata/") for n in names),
               f"no vendor metadata: {names}")
        root = ET.fromstring(z.read("3D/3dmodel.model"))
    expect(root.get("unit") == "millimeter", "millimetres stated")
    res = root.find("m:resources", NS)
    mats = {}
    for group in res.findall("m:basematerials", NS):
        mats[group.get("id")] = [(b.get("name"), b.get("displaycolor"))
                                 for b in group.findall("m:base", NS)]
    objects = {}
    for o in res.findall("m:object", NS):
        mesh = o.find("m:mesh", NS)
        entry = {"name": o.get("name"), "pid": o.get("pid"),
                 "pindex": o.get("pindex")}
        if mesh is not None:
            entry["vertices"] = [
                (float(v.get("x")), float(v.get("y")), float(v.get("z")))
                for v in mesh.find("m:vertices", NS)]
            entry["triangles"] = [
                (int(t.get("v1")), int(t.get("v2")), int(t.get("v3")),
                 t.get("p1"))
                for t in mesh.find("m:triangles", NS)]
        else:
            entry["components"] = [
                (c.get("objectid"), matrix(c.get("transform")))
                for c in o.find("m:components", NS)]
        objects[o.get("id")] = entry
    items = [(i.get("objectid"), matrix(i.get("transform")),
              i.get("partnumber"))
             for i in root.find("m:build", NS)]
    meta = {m.get("name"): m.text for m in root.findall("m:metadata", NS)}
    return objects, items, mats, meta


def matrix(text):
    """A 3MF transform (row-vector 4x3) as a function of a point."""
    v = [float(x) for x in (text or "1 0 0 0 1 0 0 0 1 0 0 0").split()]
    expect(len(v) == 12, f"a transform of 12 numbers: {text}")
    return v


def apply(m, p):
    x, y, z = p
    return (x * m[0] + y * m[3] + z * m[6] + m[9],
            x * m[1] + y * m[4] + z * m[7] + m[10],
            x * m[2] + y * m[5] + z * m[8] + m[11])


def compose(outer, inner):
    """inner, then outer."""
    out = []
    for r in range(3):
        row = inner[3 * r:3 * r + 3]
        out += [row[0] * outer[0] + row[1] * outer[3] + row[2] * outer[6],
                row[0] * outer[1] + row[1] * outer[4] + row[2] * outer[7],
                row[0] * outer[2] + row[1] * outer[5] + row[2] * outer[8]]
    out += list(apply(outer, inner[9:12]))
    return out


def volume_centroid(o):
    vol, c = 0.0, [0.0, 0.0, 0.0]
    vs = o["vertices"]
    for a, b, cc, _ in o["triangles"]:
        p, q, r = vs[a], vs[b], vs[cc]
        v = (p[0] * (q[1] * r[2] - q[2] * r[1]) -
             p[1] * (q[0] * r[2] - q[2] * r[0]) +
             p[2] * (q[0] * r[1] - q[1] * r[0])) / 6.0
        vol += v
        for k in range(3):
            c[k] += v * (p[k] + q[k] + r[k]) / 4.0
    return vol, [x / vol for x in c] if vol else c


def closed(o):
    """Every edge used by exactly two triangles, once each way."""
    edges = {}
    for a, b, c, _ in o["triangles"]:
        for e in ((a, b), (b, c), (c, a)):
            edges[e] = edges.get(e, 0) + 1
    return all(n == 1 and edges.get((e[1], e[0])) == 1
               for e, n in edges.items())


def leaves(objects, oid, m, out):
    """Every mesh an object places, with its world transform."""
    o = objects[oid]
    if "components" not in o:
        out.append((oid, m))
        return
    for cid, cm in o["components"]:
        leaves(objects, cid, compose(m, cm), out)


def snapshot(path):
    if os.path.isdir(path):
        return sorted(os.listdir(path))
    return open(path, "rb").read() if os.path.exists(path) else None


def refused(d, path, needle, **kw):
    before = snapshot(path)
    try:
        d.call("export_3mf", path=path, **kw)
    except RuntimeError as e:
        expect(needle in str(e), f"refused, but not naming '{needle}': {e}")
        after = snapshot(path)
        expect(before == after, f"a refused export_3mf changed {path}")
        return
    raise AssertionError(f"export_3mf accepted {kw}")


def part_half(d, tmp):
    d.call("add_part", name="trio")
    box(d, (0, 0, 0), (20, 10, 5), name="Plate", mode="new_body")
    box(d, (30, 0, 0), (8, 8, 8), name="Cube", mode="new_body")
    cylinder(d, (60, 0, 0), "z", 6.0, 12.0, name="Post", mode="new_body")
    st = d.call("get_state")
    bodies = st["bodies"]
    expect(len(bodies) == 3, f"three bodies: {bodies}")
    plate = next(f for f in st["features"] if f["name"] == "Plate")
    d.call("set_material", feature_id=plate["id"], material="steel")
    cube = next(i for i, b in enumerate(bodies) if b["name"] == "Cube")
    face = d.call("list_elements", body=cube)["bodies"][0]["faces"][0]["name"]
    d.call("set_appearance", body=cube, element=face, color=[0.0, 0.0, 1.0])

    path = os.path.join(tmp, "trio.3mf")
    r = d.call("export_3mf", path=path)
    expect(r["objects"] == 4 and r["meshes"] == 3 and r["components"] == 3
           and r["items"] == 1, f"one object of three: {r}")
    expect(r["deflection_from"] == "default" and r["deflection_mm"] == 0.1,
           r)
    expect(r["watertight"] and not r["not_watertight"], r)
    objects, items, mats, meta = read_model(path)
    expect(meta.get("Title") == "trio", meta)
    expect(len(items) == 1, f"one build item: {items}")
    holder = objects[items[0][0]]
    expect(holder["name"] == "trio" and len(holder["components"]) == 3,
           f"the part holds its bodies: {holder}")
    group = next(iter(mats.values()))

    mp = d.call("mass_properties")["bodies"]
    total_tris = 0
    for cid, _ in holder["components"]:
        o = objects[cid]
        row = next(b for b in mp if b["name"] == o["name"])
        vol, _ = volume_centroid(o)
        # A chord sits at most its deviation inside the surface: the deficit
        # is under deviation x area.
        area = row["surface_area_mm2"]
        expect(abs(vol - row["volume_mm3"]) <= 0.1 * area,
               f"{o['name']}: mesh {vol:.3f} against {row['volume_mm3']:.3f}")
        if o["name"] != "Post":
            expect(abs(vol - row["volume_mm3"]) < 1e-3,
                   f"a box's mesh is the box: {vol} {row['volume_mm3']}")
        expect(closed(o), f"{o['name']} closed, every edge used twice")
        total_tris += len(o["triangles"])
        base = group[int(o["pindex"])]
        if o["name"] == "Plate":
            expect("Steel" in base[0] or "steel" in base[0].lower(),
                   f"the material names the base: {base}")
        if o["name"] == "Cube":
            own = {t[3] for t in o["triangles"] if t[3] is not None}
            expect(len(own) == 1, f"one face's own material: {own}")
            painted = group[int(own.pop())]
            expect(painted[1] == "#0000FF" and "(face" in painted[0],
                   f"the face is blue: {painted}")
            n = sum(1 for t in o["triangles"] if t[3] is not None)
            expect(n == 2, f"a box face is two triangles: {n}")
    expect(total_tris == r["triangles"], f"{total_tris} vs {r}")

    # One body; a finer chord; a body refused past the list.
    one = os.path.join(tmp, "post.3mf")
    r1 = d.call("export_3mf", path=one, body=2, deflection_mm=0.01)
    expect(r1["objects"] == 1 and r1["items"] == 1, r1)
    expect(r1["deflection_from"] == "asked", r1)
    expect(r1["triangles"] > next(
        len(objects[c]["triangles"]) for c, _ in holder["components"]
        if objects[c]["name"] == "Post"), "finer chords, more triangles")

    refused(d, path, "out of range", body=7)
    refused(d, path, "deflection_mm", deflection=0.1)
    refused(d, path, "deflection_mm", deflection_mm=0)
    refused(d, os.path.join(tmp, "nowhere", "x.3mf"), "")
    refused(d, tmp, "")
    print(f"  part: {r['objects']} objects, {r['components']} components, "
          f"{r['triangles']} triangles, {r['materials']} materials; "
          f"volumes and closure hold; refusals write nothing")
    return path


def mesh_half(d, tmp):
    """A mesh body's own triangles; an open one written and named."""
    ball = os.path.join(tmp, "ball.stl")
    n = mesh_sphere(ball, center=(0.0, 0.0, 15.0), r=15.0)
    d.call("add_part", name="scan")
    d.call("import_step", path=ball, representation="mesh", keep_origin=True)
    path = os.path.join(tmp, "scan.3mf")
    r = d.call("export_3mf", path=path, deflection_mm=0.5)
    expect(r.get("mesh_bodies") == 1 and "mesh_note" in r, r)
    expect(r["triangles"] == n and r["watertight"],
           f"the mesh's own {n} triangles, closed: {r}")
    objects, _, _, _ = read_model(path)
    (o,) = objects.values()
    expect(len(o["triangles"]) == n and closed(o), "written as it was")

    cut = os.path.join(tmp, "cut.stl")
    m = mesh_sphere(cut, center=(0.0, 0.0, 15.0), r=15.0, cut_z=2.0)
    d.call("add_part", name="open scan")
    d.call("import_step", path=cut, representation="mesh", keep_origin=True)
    path = os.path.join(tmp, "open.3mf")
    r = d.call("export_3mf", path=path)
    expect(not r["watertight"] and len(r["not_watertight"]) == 1,
           f"the open scan named: {r}")
    objects, _, _, _ = read_model(path)
    (o,) = objects.values()
    expect(len(o["triangles"]) == m and not closed(o),
           "written as it is, not mended")
    print(f"  mesh bodies: {n} triangles as they were; the open scan "
          f"written and named ({r['not_watertight'][0]})")


def assembly_half(d, tmp):
    d.call("add_part", name="pin")
    cylinder(d, (0, 0, 0), "z", 3.0, 20.0, name="Pin")
    d.call("add_part", name="block")
    box(d, (0, 0, 0), (10, 10, 10), name="Block")
    d.call("add_assembly", name="sub")
    d.call("add_occurrence", part="block", fixed=True)
    d.call("add_occurrence", part="pin", fixed=True, transform={
        "position": [5, 5, 10], "orientation": [0, 0, 0, 1]})
    d.call("add_assembly", name="top")
    s = math.sin(math.pi / 4)
    d.call("add_occurrence", part="pin", fixed=True, name="pin A",
           transform={"position": [100, 0, 0], "orientation": [0, 0, 0, 1]})
    d.call("add_occurrence", part="pin", fixed=True, name="pin B",
           transform={"position": [0, 100, 0],
                      "orientation": [s, 0, 0, s]})
    d.call("add_occurrence", part="sub", fixed=True, name="the sub",
           transform={"position": [0, 0, 50], "orientation": [0, 0, 0, 1]})

    path = os.path.join(tmp, "top.3mf")
    refused(d, path, "body", body=0)
    r = d.call("export_3mf", path=path)
    objects, items, mats, meta = read_model(path)
    expect(len(items) == 3, f"a build item per placement: {items}")
    expect({i[2] for i in items} == {"pin A", "pin B", "the sub"},
           f"named as the occurrences: {items}")
    meshes = [o for o in objects.values() if "vertices" in o]
    pins = [o for o in meshes if o["name"].startswith("pin")]
    expect(len(pins) == 1, f"the pin's mesh is written once: "
                           f"{[o['name'] for o in meshes]}")
    sub = objects[next(i[0] for i in items if i[2] == "the sub")]
    expect(len(sub.get("components", [])) == 2,
           f"the sub-assembly nests: {sub}")
    expect(r["items"] == 3 and r["meshes"] == len(meshes), r)

    # Each placed mesh's centroid where mass_properties puts its occurrence.
    placed = []
    for oid, m, _ in items:
        leaves(objects, oid, m, placed)
    expect(len(placed) == 4, f"four placed meshes: {placed}")
    rows = d.call("mass_properties")["occurrences"]
    centres = [r_["center_of_mass_mm"] for r_ in rows]
    for oid, m in placed:
        _, c = volume_centroid(objects[oid])
        w = apply(m, c)
        best = min(math.dist(w, cc) for cc in centres)
        expect(best < 0.05, f"{objects[oid]['name']} placed at {w}, "
                            f"nearest occurrence centre {best:.3f} off")
    print(f"  assembly: {r['objects']} objects, {r['components']} "
          f"components, {r['items']} items, {r['triangles']} triangles; "
          f"the pin once, every centroid where mass_properties has it")


def on_the_bed(tmp, path, lo):
    """The same 3MF, its build item moved so the part's corner stands at
    (50, 50): a slicer told not to arrange then keeps it where it is."""
    moved = os.path.join(tmp, "on_bed.3mf")
    with zipfile.ZipFile(path) as a, \
            zipfile.ZipFile(moved, "w", zipfile.ZIP_DEFLATED) as b:
        for n in a.namelist():
            data = a.read(n)
            if n == "3D/3dmodel.model":
                text = data.decode()
                text, k = re.subn(
                    r'(<item objectid="\d+" transform=")1 0 0 0 1 0 0 0 1 '
                    r'0 0 0"',
                    lambda m: f'{m.group(1)}1 0 0 0 1 0 0 0 1 '
                              f'{50 - lo[0]} {50 - lo[1]} {-lo[2]}"', text)
                expect(k == 1, "one build item at the origin to move")
                data = text.encode()
            b.writestr(n, data)
    return moved


def slicers(tmp, path, lo, size):
    ran = []
    moved = on_the_bed(tmp, path, lo)
    bambu = find_bambu()
    if bambu:
        out = os.path.join(tmp, "bambu")
        os.makedirs(out, exist_ok=True)
        r = subprocess.run([bambu, "--orient", "0", "--arrange", "0",
                            "--slice", "0", "--outputdir", out, moved],
                           capture_output=True, text=True, timeout=600)
        gcode = os.path.join(out, "plate_1.gcode")
        expect(os.path.exists(gcode),
               f"Bambu sliced the 3MF ({r.returncode}): {r.stderr[-800:]}")
        check_gcode(gcode, size, "Bambu Studio")
        ran.append("Bambu Studio")
    prusa = shutil.which("prusa-slicer") or shutil.which("PrusaSlicer")
    if prusa:
        info = subprocess.run([prusa, "--info", path], capture_output=True,
                              text=True, timeout=300)
        sizes = re.findall(r"size_[xyz] = ([\d.]+)", info.stdout)
        expect(len(sizes) >= 3, f"PrusaSlicer read it: {info.stdout[-800:]}")
        got = [float(s) for s in sizes[:3]]
        expect(all(abs(g - e) < 0.05 for g, e in zip(got, size)),
               f"PrusaSlicer's size {got} against {size}")
        ran.append("PrusaSlicer")
    if not ran:
        print("  slicers: none installed (bambu-studio, prusa-slicer): the "
              "slicer half is SKIPPED")
    return ran


def check_gcode(gcode, size, who):
    """One object, its outer walls the part's footprint less a line's
    width, its last layer the part's height."""
    text = open(gcode).read()
    labels = set(re.findall(r"; start printing object, unique label id: "
                            r"(\d+)", text))
    expect(len(labels) <= 1, f"{who}: one object: {labels}")
    xs, ys, zs = [], [], []
    z, feature = 0.0, ""
    for line in text.splitlines():
        if line.startswith("; Z_HEIGHT:"):
            z = float(line.split(":")[1])
        elif line.startswith("; FEATURE:"):
            feature = line
        elif line[:3] in ("G1 ", "G2 ", "G3 ") and " E" in line:
            zs.append(z)
            mx = re.search(r" X(-?[\d.]+)", line)
            my = re.search(r" Y(-?[\d.]+)", line)
            if mx and my and "Outer wall" in feature:
                xs.append(float(mx.group(1)))
                ys.append(float(my.group(1)))
    expect(xs and ys, f"{who}: no outer walls in the G-code")
    span = (max(xs) - min(xs), max(ys) - min(ys))
    expect(abs(min(xs) - 50.2) < 0.3 and abs(min(ys) - 50.2) < 0.3,
           f"{who}: the part where it was put: {min(xs)}, {min(ys)}")
    for got, want in zip(span, size[:2]):
        # The outer wall's centre line runs half a line inside the edge.
        expect(want - 0.6 < got <= want + 0.05,
               f"{who}: footprint {span} against the part's {size[:2]}")
    expect(abs(max(zs) - size[2]) < 0.25,
           f"{who}: the part's height {size[2]}, sliced to {max(zs)}")
    print(f"  {who}: sliced, one object, footprint {span[0]:.2f} x "
          f"{span[1]:.2f} mm (the part's {size[0]:g} x {size[1]:g}), "
          f"{max(zs):.2f} mm tall")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_export_3mf_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        part = part_half(d, tmp)
        bbox = d.call("mass_properties")["bbox_mm"]
        mesh_half(d, tmp)
        assembly_half(d, tmp)
        slicers(tmp, part, bbox["min"], bbox["size"])
        print("export_3mf_smoke: PASS")
    finally:
        app.terminate()
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
