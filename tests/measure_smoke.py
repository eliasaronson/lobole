#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: C3 measure + mass-properties surface, headless over RPC.

The GUI Measure tool sits on the `measure` RPC and Measure:: core; this
exercises that core headlessly: a face area, an edge length, a circular
edge's radius (the C3 addition), the distance between two elements, and the
mass_properties center-of-mass the CoG marker draws. A slab and a mesh of
it lying at 30 degrees read their own sizes from mass_properties' oriented
box and section's extents, and section refuses a plane it cannot read.

Usage: measure_smoke.py <path-to-designer-binary>
"""
import json
import math
import os
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import check_cost, launch_app  # noqa: E402
from smoke_shapes import box, sphere  # noqa: E402
import host_load  # noqa: E402




def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, want, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(want in str(e), f"{method} {params}: the refusal says "
               f"'{want}': {e}")
        return
    raise AssertionError(f"{method} {params} was accepted")


def turned_box_stl(path, size, deg, at):
    """An 80 x 30 x 20 box turned `deg` about Z and moved to `at`, as a
    binary STL: twelve triangles, outward."""
    import struct
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    hx, hy, hz = (v / 2.0 for v in size)

    def p(x, y, z):
        return (at[0] + c * x - s * y, at[1] + s * x + c * y, at[2] + z)
    v = [p(x, y, z) for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)]
    # corner index = 4*ix + 2*iy + iz; each face counter-clockwise outside
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6),
             (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for a, b, cc, dd in quads:
        tris += [(a, b, cc), (a, cc, dd)]
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", 0, 0, 0))
            for i in t:
                f.write(struct.pack("<3f", *v[i]))
            f.write(b"\0\0")


def own_axes(d, tmp):
    """A part lying at 30 degrees reads its own sizes: section's extents and
    mass_properties' oriented box, on a B-Rep box and on a mesh of it
    (docs/inspect/README.md#extents, #the-oriented-box)."""
    size, deg, at = (80.0, 30.0, 20.0), 30.0, (40.0, -25.0, 10.0)
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    d.call("new_project")
    hx, hy = size[0] / 2, size[1] / 2
    corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Turned",
        "plane": {"origin": [at[0], at[1], 0], "normal": [0, 0, 1],
                  "uAxis": [c, s, 0]},
        "entities": [{"type": "line", "a": list(corners[i]),
                      "b": list(corners[(i + 1) % 4])} for i in range(4)]})
    d.call("add_feature", feature={
        "type": "Extrude", "name": "Slab", "sketch_id": sk["id"],
        "distance": size[2], "mode": "new_body"})
    stl = os.path.join(tmp, "turned.stl")
    turned_box_stl(stl, size, deg, (at[0] + 200.0, at[1], at[2]))
    d.call("import_step", path=stl, representation="mesh", keep_origin=True)

    mp = d.call("mass_properties")
    expect(len(mp["bodies"]) == 2, f"a slab and a mesh: {mp['bodies']}")
    for row in mp["bodies"]:
        ob = row["obox_mm"]
        for got, want in zip(ob["size"], size):
            expect(abs(got - want) < 1e-4,
                   f"{row['name']} reads its own sizes {size}: {ob}")
        expect(abs(abs(ob["axes"][0][0] * c + ob["axes"][0][1] * s) - 1)
               < 1e-6, f"{row['name']}'s long axis lies at 30 deg: {ob}")
        expect(ob["axes_from"] == "inertia" and "note" not in ob, ob)
        wx = row["bbox_max"][0] - row["bbox_min"][0]
        expect(wx > size[0] + 1, f"the world box is the larger: {row}")
    both = mp["obox_mm"]
    expect(both["size"][0] > 200.0, f"together, one box round both: {both}")

    # The section through the slab's middle, with and without a direction.
    sec = d.call("section", base_plane="xy", offset=at[2],
                 bodies=["Slab"], direction=[1, 0, 0])
    e = sec["extents"]
    expect(abs(e["length_mm"] - 80) < 1e-6 and abs(e["width_mm"] - 30) < 1e-6,
           f"the cut reads 80 x 30: {e}")
    # `loops` alone is the islands with their outlines: read only under
    # `regions`, it was refused as an unknown parameter.
    outlined = d.call("section", base_plane="xy", offset=at[2],
                      bodies=["Slab"], loops=True)
    expect(outlined["region_count"] == 1 and
           len(outlined["regions"][0]["loops"]) >= 1,
           f"loops without regions answers the outline: {list(outlined)}")
    expect(abs(e["angle_deg"] - 30) < 1e-6, f"at 30 deg: {e}")
    expect(abs(e["center_mm"][0] - at[0]) < 1e-6 and
           abs(e["center_mm"][1] - at[1]) < 1e-6, f"centred: {e}")
    expect(e["u_axis"] == [1.0, 0.0, 0.0] and e["v_axis"] == [0.0, 1.0, 0.0],
           f"the xy plane's own axes: {e}")
    expect(abs(e["along"]["extent_mm"] - (80 * c + 30 * s)) < 1e-6 and
           abs(e["along"]["across_mm"] - (80 * s + 30 * c)) < 1e-6,
           f"along x and across it: {e}")
    # The mesh, cut by `normal` + `offset` -- the form the row promises.
    msec = d.call("section", normal=[0, 0, 2], offset=at[2],
                  direction=[c, s, 0])
    me = msec["extents"]
    expect(me["chord_mm"] > 0, f"a B-Rep in the cut states its chord: {me}")
    expect(abs(msec["area_mm2"] - 2 * 80 * 30) < 1e-3,
           f"normal + offset cuts both at z = {at[2]}: {msec}")
    expect(abs(me["along"]["extent_mm"] - (200.0 * c + 80)) < 1e-3,
           f"along the slabs' axis, both: {me}")
    # The plane's refusals, each naming what is accepted.
    refused(d, "section", "give `origin`", normal=[0, 0, 1])
    refused(d, "section", "not both", normal=[0, 0, 1], offset=1,
            origin=[0, 0, 1])
    refused(d, "section", "non-zero", normal=[0, 0, 0], offset=1)
    refused(d, "section", "ONE way", base_plane="xy", normal=[0, 0, 1])
    refused(d, "section", "name the plane", offset=3)
    refused(d, "section", "along the plane's normal", base_plane="xy",
            offset=at[2], direction=[0, 0, 1])
    refused(d, "section", "is zero", base_plane="xy", offset=at[2],
            direction=[0, 0, 0])
    refused(d, "section", "'direction' must be an array of 3",
            base_plane="xy", offset=at[2], direction=[1, 0])
    miss = d.call("section", base_plane="xy", offset=500)
    expect(miss["extents"] is None, f"a plane past it cuts nothing: {miss}")


def open_surfaces(d, tmp):
    """A section through a surfaces-only STEP has a size and no area: `null`
    and the body's name, where a 0 read as a plane that misses it and passed
    an at_most requirement (docs/inspect/README.md)."""
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "fixtures", "import", "box-open.step")) as f:
        text = f.read()
    # The fixture's five faces as a surface model, not as a solid.
    for old, new in (
            ("ADVANCED_BREP_SHAPE_REPRESENTATION",
             "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"),
            ("MANIFOLD_SOLID_BREP('',#16)",
             "SHELL_BASED_SURFACE_MODEL('',(#16))"),
            ("CLOSED_SHELL", "OPEN_SHELL")):
        expect(text.count(old) == 1, f"the fixture has one {old}")
        text = text.replace(old, new)
    path = os.path.join(tmp, "surfaces.step")
    with open(path, "w") as f:
        f.write(text)
    d.call("new_project")
    d.call("import_step", path=path, keep_origin=True)
    row, = d.call("get_state")["bodies"]
    refused(d, "mass_properties", "is open")
    mid = 0.5 * (row["bbox_min"][2] + row["bbox_max"][2])
    at = {"base_plane": "xy", "offset": mid}
    cut = d.call("section", regions=True, enclosed=True, **at)
    expect(cut["area_mm2"] is None and cut["open_bodies"] == [row["name"]] and
           "has no area" in cut["open_bodies_note"],
           f"open surfaces have no area, not 0: {cut}")
    expect(cut["extents"]["length_mm"] > 1 and cut["regions"] == [],
           f"a size, and no island: {cut}")
    expect("enclosed_area_mm2" not in cut and
           "not measured" in cut["enclosed_note"],
           f"nor an enclosed area of 0: {cut}")
    part = d.call("list_parts")["parts"][0]["id"]
    d.call("add_requirement", name="thin",
           measure={"kind": "section_area", "document": part,
                    "of": "material", **at},
           bound={"kind": "at_most", "value": 10})
    d.call("check_requirements")
    thin, = d.call("list_requirements")["requirements"]
    expect(thin["state"] == "unresolved" and row["name"] in json.dumps(thin),
           f"no area holds no bound, and says which body: {thin}")
    # Beside a solid, the solid's own area, saying what is left out.
    box(d, (500, 0, 0), (10, 10, 2 * mid), "Block")
    both = d.call("section", **at)
    expect(abs(both["area_mm2"] - 100.0) < 1e-6 and
           both["open_bodies"] == [row["name"]] and
           "alone" in both["open_bodies_note"], f"the block's alone: {both}")
    alone = d.call("section", bodies=["Block"], **at)
    expect(abs(alone["area_mm2"] - 100.0) < 1e-6 and
           "open_bodies" not in alone, f"nothing to say of it: {alone}")
    miss = d.call("section", base_plane="xy", offset=10 * mid + 100)
    expect(miss["area_mm2"] == 0 and "open_bodies" not in miss,
           f"a plane past them all does cut 0: {miss}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_measure_")
    env["XDG_STATE_HOME"] = tmp
    # ...and its own CONFIG dir, or the run edits the developer's real
    # preferences: set_settings persists immediately (headless runs no GUI
    # loop to debounce it), so a suite reset their font size to 120%.
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        expect(d.call("ping")["ok"], "ping")

        # A cylinder (r=5, h=10) via a circle extrude: circular edges + caps.
        d.call("new_project")
        sk = d.call("add_feature", feature={
            "type": "Sketch", "name": "S",
            "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "circle", "center": [0, 0], "radius": 5}]})
        d.call("add_feature", feature={
            "type": "Extrude", "name": "Pad", "sketch_id": sk["id"],
            "distance": 10, "mode": "new_body"})

        els = d.call("list_elements")["bodies"][0]
        fid = els["created_by"]

        # A circular edge reports its radius (the C3 Describe addition).
        radius_seen = None
        length_seen = None
        for e in els["edges"]:
            r = d.call("measure", a={"feature_id": fid, "element": e["name"]})
            expect(r["kind"] == "edge", f"edge kind: {r}")
            if "radius" in r:
                radius_seen = r["radius"]
                expect(abs(r["length_mm"] - 2 * math.pi * 5) < 1e-3,
                       f"circumference: {r}")
            else:
                length_seen = r["length_mm"]
        expect(radius_seen is not None and abs(radius_seen - 5.0) < 1e-6,
               f"a circular edge reported radius 5: {radius_seen}")

        # A cap face area = pi r^2, and the CYLINDRICAL WALL reports the bore
        # it is. That second half is the regression: this loop measured every
        # face and only ever asserted area, so a wall came back as 314 mm^2 of
        # surface and no diameter — the number every CAD system gives you for
        # a hole — while query_geometry had the radius all along.
        cap = None
        wall = None
        for f in els["faces"]:
            a = d.call("measure", a={"feature_id": fid, "element": f["name"]})
            if a["shape"] == "cylinder":
                wall = a
            elif abs(a["area_mm2"] - math.pi * 25) < 1e-2:
                cap = a
        expect(cap is not None, "a cap face reports pi*r^2 area")
        expect(cap["shape"] == "plane", f"a cap is a plane: {cap}")
        expect("radius" not in cap, f"a flat cap has no radius: {cap}")
        expect(wall is not None, "the cylindrical wall was measured")
        expect(abs(wall["radius"] - 5.0) < 1e-6, f"wall radius 5: {wall}")
        expect(abs(wall["diameter"] - 10.0) < 1e-6, f"wall diameter 10: {wall}")
        expect("axis" in wall, f"a cylinder reports its axis: {wall}")

        # list_elements carries the same radius. It read it off DescribeFaceAt
        # and dropped it on the floor, so the obvious listing did not carry
        # the obvious number.
        listed = [f for f in els["faces"] if f["kind"] == "cylinder"]
        expect(len(listed) == 1, f"one cylindrical face listed: {listed}")
        expect(abs(listed[0]["radius"] - 5.0) < 1e-6,
               f"list_elements keeps the face radius: {listed[0]}")


        # Distance between the two cap faces = the height (10).
        cap_names = []
        for f in els["faces"]:
            a = d.call("measure", a={"feature_id": fid, "element": f["name"]})
            if abs(a["area_mm2"] - math.pi * 25) < 1e-2:
                cap_names.append(f["name"])
        expect(len(cap_names) == 2, f"two caps: {cap_names}")
        dist = d.call("measure",
                      a={"feature_id": fid, "element": cap_names[0]},
                      b={"feature_id": fid, "element": cap_names[1]})
        expect(abs(dist["distance"] - 10.0) < 1e-3,
               f"cap-to-cap distance is the height: {dist}")

        # `describe` must name what the handler DOES, and this row advertised
        # "point/distance/angle/radius" for a year while only distance was
        # implemented. Introspection is what an agent trusts INSTEAD of
        # guessing, so a row promising an unwritten branch is worse than no
        # row at all. Asserted in BOTH directions, against the live handler,
        # so it cannot drift again either way: a claim with no branch fails,
        # and a branch nobody documented fails too.
        row = None
        for mrow in d.call("describe", area="measure")["methods"]:
            if mrow["name"] == "measure":
                row = mrow["doc"].lower()
        expect(row is not None, "describe has a measure row")

        pair = dict(a={"feature_id": fid, "element": cap_names[0]},
                    b={"feature_id": fid, "element": cap_names[1]})

        def works(**kw):
            try:
                d.call("measure", **kw)
                return True
            except RuntimeError:
                return False

        # An unrecognised kind is REFUSED naming what IS accepted, never
        # quietly measured as a distance — a substituted answer is always
        # plausible (CLAUDE.md, "refuse, don't substitute"). That refusal is
        # also the machine-readable vocabulary the drift check below needs.
        try:
            d.call("measure", kind="nonesuch", **pair)
            expect(False, "an unknown measure kind was accepted")
            accepted = []
        except RuntimeError as e:
            expect("nonesuch" in str(e), f"the refusal names the bad kind: {e}")
            # The contract's structured refusal lists them
            # (docs/scripting/rpc.md#structured-errors).
            accepted = e.diagnostic["accepted"]
        expect(len(accepted) >= 2, f"the refusal listed the alternatives: {accepted}")

        # Every kind the refusal advertises must WORK, and must be named in
        # the describe row. Driven off the refusal rather than off a literal
        # list here, so adding a kind and forgetting to document it fails.
        for k in accepted:
            expect(works(kind=k, **pair), f"advertised kind {k!r} does not work")
            expect(k in row, f"describe does not name the {k!r} kind: {row}")
        expect(not works(kind="point", **pair),
               "an unlisted kind was accepted anyway")

        # The two caps of a cylinder face opposite ways: 180 degrees between
        # their outward normals, and PARALLEL — the planes are parallel, and
        # it is the angle that is degenerate, which is what the flag marks.
        caps = d.call("measure", kind="both", **pair)
        expect(abs(caps["angle"] - 180.0) < 1e-6, f"caps are 180 apart: {caps}")
        expect(abs(caps["acute"]) < 1e-6, f"acute folds to 0: {caps}")
        expect(caps["parallel"], f"caps are parallel: {caps}")
        expect(caps["basis"] == "between the face normals", f"basis: {caps}")
        # kind=both keeps the distance half intact, with a SIGNED delta.
        expect(abs(caps["distance"] - 10.0) < 1e-3, f"both keeps distance: {caps}")
        expect(len(caps["delta"]) == 3, f"a signed delta: {caps}")

        # A cap against the cylindrical WALL: the plane normal vs the cylinder
        # axis, so the sign is arbitrary and the answer folds into 0-90. An
        # end cap is perpendicular to the wall it caps.
        wall_ref = None
        for f in els["faces"]:
            if f["kind"] == "cylinder":
                wall_ref = {"feature_id": fid, "element": f["name"]}
        mixed = d.call("measure", a={"feature_id": fid, "element": cap_names[0]},
                       b=wall_ref, kind="angle")
        expect(abs(mixed["angle"]) < 1e-6 or abs(mixed["angle"] - 90.0) < 1e-6,
               f"cap vs wall axis is 0 or 90: {mixed}")
        expect("unsigned" in mixed["basis"], f"mixed pair says unsigned: {mixed}")


        # Mass properties: CoM on the axis at half height (the CoG marker).
        mp = d.call("mass_properties")
        total = mp["total"]
        box_ = mp["bbox_mm"]
        expect(all(abs(a - b) < 1e-6 for a, b in
                   zip(box_["min"] + box_["max"], [-5, -5, 0, 5, 5, 10])),
               f"one box for everything measured, off the surfaces: {box_}")
        com = total["center_of_mass_mm"]
        expect(abs(com[0]) < 1e-3 and abs(com[1]) < 1e-3
               and abs(com[2] - 5.0) < 1e-3, f"CoM at axis mid-height: {com}")
        expect(abs(total["volume_mm3"] - math.pi * 25 * 10) < 1e-1,
               f"volume pi*r^2*h: {total['volume_mm3']}")

        # A SPHERE defines no direction, and an angle against one is REFUSED
        # naming which element and what would work — not answered with a
        # plausible zero.
        sphere(d, (0, 0, 100), 3, "Ball")
        ball = None
        for b in d.call("list_elements")["bodies"]:
            if b["name"] == "Ball":
                ball = {"feature_id": b["created_by"],
                        "element": b["faces"][0]["name"]}
        expect(ball is not None, "the sphere listed a face")
        try:
            d.call("measure", a=ball, b=wall_ref, kind="angle")
            expect(False, "an angle against a sphere was answered")
        except RuntimeError as e:
            expect("element a" in str(e), f"the refusal names which one: {e}")

        # mode=mesh: the same minimum distance, off the triangles, with the
        # deflection it was decided to. It exists because the exact one is
        # pathological when two solids' faces are all about equally far
        # apart — two lofted propellers 151 mm apart took 55 s, and the same
        # answer off the tessellations takes 40 ms.
        d.call("new_project")
        box(d, (0, 0, 0), (10, 10, 10), "A")
        d.call("add_part", name="second")
        box(d, (0, 0, 0), (10, 10, 10), "B")
        asm = d.call("add_assembly", name="pair")
        first = d.call("add_occurrence", part="Part 1",
                       transform={"position": [0, 0, 0],
                                  "orientation": [0, 0, 0, 1]})
        second = d.call("add_occurrence", part="second",
                        transform={"position": [40, 0, 0],
                                   "orientation": [0, 0, 0, 1]})
        exact = d.call("measure", a={"occurrence": first["id"]},
                       b={"occurrence": second["id"]},
                       distance_kind="minimum")
        mesh = d.call("measure", a={"occurrence": first["id"]},
                      b={"occurrence": second["id"]},
                      distance_kind="minimum", mode="mesh")
        expect(abs(exact["distance"] - 30.0) < 1e-6,
               f"the exact distance is the gap: {exact}")
        expect(mesh["mode"] == "mesh" and mesh["deflection_mm"] > 0,
               f"mesh mode says how coarsely it decided: {mesh}")
        expect(mesh["tolerance_mm"] >= mesh["deflection_mm"],
               f"the bound is the SUM of both deflections: {mesh}")
        expect(abs(mesh["distance"] - exact["distance"])
               <= mesh["tolerance_mm"],
               f"mesh agrees with exact to its tolerance: {mesh} {exact}")
        # It answers a DISTANCE between whole shapes, and refuses the rest
        # rather than inventing a number off a tessellation.
        for kw, want in ((dict(kind="angle"), "angle is exact"),
                         (dict(distance_kind="maximum"), "MINIMUM")):
            try:
                d.call("measure", a={"occurrence": first["id"]},
                       b={"occurrence": second["id"]}, mode="mesh", **kw)
                raise AssertionError(f"mesh mode answered {kw}")
            except RuntimeError as e:
                expect(want in str(e), f"the refusal explains: {e}")

        # within_mm: only WHETHER they may come within it, the walk stopping
        # at the first triangle pair that does -- a joint finder asking "may
        # these touch?" of every pair does not need the minimum. 30 mm
        # apart: within 31, not within 29, and a "no" is a proof.
        pair = dict(a={"occurrence": first["id"]},
                    b={"occurrence": second["id"]}, mode="mesh")
        for w, want in ((31.0, True), (29.0, False),
                        (30.0 - mesh["tolerance_mm"] - 1e-6, False)):
            r = d.call("measure", within_mm=w, **pair)
            expect(r["within"] is want and r["within_mm"] == w
                   and "distance" not in r
                   and r["tolerance_mm"] == mesh["tolerance_mm"],
                   f"within {w}: {r}")
            # the same verdict the minimum gives, to its tolerance
            expect(want == (mesh["distance"] - mesh["tolerance_mm"] <= w),
                   f"within {w} agrees with the distance: {r} {mesh}")
        # Refused, never answered with something else.
        for kw, want in ((dict(within_mm=-1.0), "0 or more"),
                         (dict(within_mm="1"), "must be a number"),
                         (dict(within_mm=1.0, mode="exact"), "mode: mesh")):
            refused(d, "measure", want, **dict(pair, **kw))
        refused(d, "measure", "mode: mesh", a={"occurrence": first["id"]},
                b={"occurrence": second["id"]}, within_mm=1.0)
        refused(d, "measure", "pass b", a={"occurrence": first["id"]},
                mode="mesh", within_mm=1.0)

        # get_state's box, and the digest's, are the MEASURED box, not a
        # bound: a helical spring's swept face, bounded by its B-spline's
        # control points, read -24.8..15.3 across where it is +-12.6 (and a
        # STEP bracket's B-spline faces five times its size).
        d.call("new_project")
        helix = d.call("add_feature", feature={
            "type": "Curve3D", "name": "Helix", "kind": "helix",
            "origin": [0, 0, 0], "axis": [0, 0, 1], "radius": 11,
            "pitch": 7, "turns": 4})
        made = d.call("add_feature", feature={
            "type": "Pipe", "name": "Spring", "path_id": helix["id"],
            "outer_diameter": 3.2})
        mp = d.call("mass_properties")["bodies"][0]
        state = d.call("get_state")["bodies"][0]
        digest = made["digest"]["bodies"][0]
        for name, got in (("get_state", state), ("digest", digest)):
            for key in ("bbox_min", "bbox_max"):
                for i in range(3):
                    expect(abs(got[key][i] - mp[key][i]) < 1e-6,
                           f"{name}'s {key} is the measured one: "
                           f"{got[key]} vs {mp[key]}")
        expect(state["bbox_max"][0] < 12.7 and state["bbox_min"][0] > -12.7,
               f"the spring's box is its size, +-12.6: {state}")
        total_box = d.call("mass_properties")["bbox_mm"]
        expect(abs(total_box["max"][0] - mp["bbox_max"][0]) < 1e-9 and
               abs(total_box["min"][0] - mp["bbox_min"][0]) < 1e-9,
               f"the total's box is the body's measured one: {total_box}")

        # COST (docs/ui/testing.md#tests-that-time-things): a repeat
        # mass_properties on an unchanged part is answered from the memos --
        # the volume cache and the tight box on the shape. Its total box was
        # bounded afresh every call (BRepBndLib::AddOptimal), half a second
        # of the app's CPU on this twelve-turn spring and five on a worm
        # wheel, for an answer only a regen changes. Now a millisecond.
        d.call("new_project")
        helix = d.call("add_feature", feature={
            "type": "Curve3D", "name": "Helix", "kind": "helix",
            "origin": [0, 0, 0], "axis": [0, 0, 1], "radius": 11,
            "pitch": 7, "turns": 12})
        d.call("add_feature", feature={
            "type": "Pipe", "name": "Spring", "path_id": helix["id"],
            "outer_diameter": 3.2})
        first = d.call("mass_properties")
        before = host_load.proc_cpu_s(app.pid)
        again = d.call("mass_properties")
        repeat_cpu = host_load.proc_cpu_s(app.pid) - before
        expect(again["bbox_mm"] == first["bbox_mm"] and
               again["total"] == first["total"], "the same answer again")
        check_cost(binary, repeat_cpu < 0.1,
                   f"a repeat mass_properties costs {repeat_cpu:.2f} s of "
                   f"the app's CPU (under 0.1 s: the answer is memoized)",
                   expect)

        own_axes(d, tmp)
        open_surfaces(d, tmp)
        print("measure_smoke: OK")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    sys.exit(main())
