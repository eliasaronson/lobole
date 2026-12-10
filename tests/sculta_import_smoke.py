#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Files a mesh modeller wrote import as the recipe page says.

docs/interchange/sculta.md, served as help('organic-shapes'). The fixtures
in tests/fixtures/import/sculta/ were written by Sculta from the scripts
beside them (make.sh), so this needs no Sculta. Checked, HEADLESS:

- the STEP lands at the coordinates its script gives with keep_origin, and
  a Fillet on its four top hole rims builds; without keep_origin the answer
  carries recentred_by;
- the glTF has the STEP's box: metres read as mm, Y up stood on Z;
- the organic STL arrives as a closed mesh body with the script's box, a
  Fillet on it is refused naming the body, a Boolean subtracts a bore from
  it, and as facets a bore feature cuts it;
- help('organic-shapes') serves the page.

Usage: sculta_import_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "python"))
from smoke_app import launch  # noqa: E402
from lobole.client import Client  # noqa: E402

FIXTURES = os.path.join(HERE, "fixtures", "import", "sculta")


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def close(a, b, tol=1e-3):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def box(reply):
    (body,) = reply["digest"]["bodies"]
    return body, body["bbox_min"], body["bbox_max"]


def run(d):
    # The STEP: exact faces, at the script's coordinates (move(100, 0, 5)
    # of an 80 x 50 x 10 plate centred on the origin).
    d.call("new_project")
    r = d.call("import_step", path=os.path.join(FIXTURES, "flange.step"),
               keep_origin=True)
    body, lo, hi = box(r)
    expect("recentred_by" not in r and body["solids"] == 1
           and close(lo, [60, -25, 0]) and close(hi, [140, 25, 10]),
           f"flange.step where its script put it: {lo} {hi} {r}")
    rims = [m for m in d.call("query_geometry", element_type="edge",
                              geometry_type="circle", radius=3.3,
                              radius_tol=0.01)["matches"]
            if abs(m["midpoint"][2] - 10) < 1e-3]
    expect(len(rims) == 4, f"four top hole rims: {rims}")
    f = d.call("add_feature", feature={
        "type": "Fillet", "name": "rims", "radius": 0.5,
        "edges": [{"feature_id": m["created_by"], "element": m["element"]}
                  for m in rims]})
    expect(f["regen"]["ok"] and f["digest"]["delta"]["volume_mm3"] < -1,
           f"a Fillet on the hole rims builds: {f}")

    d.call("new_project")
    r = d.call("import_step", path=os.path.join(FIXTURES, "flange.step"))
    expect(close(r.get("recentred_by", []), [-100, 0, -5]),
           f"without keep_origin the shift is said: {r}")

    # The glTF: the same box, metres read as mm, stood on Z.
    d.call("new_project")
    r = d.call("import_step", path=os.path.join(FIXTURES, "flange.glb"),
               keep_origin=True)
    body, lo, hi = box(r)
    expect(r["up_axis"]["applied"] == "+y" and close(lo, [60, -25, 0])
           and close(hi, [140, 25, 10]), f"flange.glb's box: {lo} {hi}")

    # The organic STL: a closed mesh body, the box Sculta printed for it.
    d.call("new_project")
    r = d.call("import_step", path=os.path.join(FIXTURES, "grip.stl"),
               keep_origin=True)
    body, lo, hi = box(r)
    size = [b - a for a, b in zip(lo, hi)]
    expect(r["representation"]["chosen"] == "mesh"
           and "organic" in r["representation"]["why"]
           and body["mesh"] == {"closed": True, "triangles": 1536}
           and close(size, [33.21, 29.86, 67.02], 0.01),
           f"grip.stl a closed mesh body of its size: {size} {r}")
    (face,) = d.call("list_elements")["bodies"][0]["faces"]
    try:
        d.call("add_feature", feature={
            "type": "Fillet", "name": "f", "radius": 1,
            "edges": [{"feature_id": body["created_by"],
                       "element": face["name"]}]})
        raise AssertionError("a Fillet on a mesh body built")
    except RuntimeError as e:
        expect("'grip' is a mesh" in str(e),
               f"the refusal names the mesh body: {e}")

    # A cutter body subtracted by a Boolean: on triangles, a mesh again.
    tool = d.call("add_feature", feature={
        "type": "Cylinder", "name": "bore tool", "on": "Top", "radius": 4,
        "height": 30, "mode": "new_body"})
    b = d.call("add_feature", feature={
        "type": "Boolean", "name": "bore", "target_id": body["created_by"],
        "tool_id": tool["id"], "op": "subtract"})
    (cut,) = b["digest"]["bodies"]
    removed = body["volume_mm3"] - cut["volume_mm3"]
    expect(b["regen"]["ok"] and cut["mesh"]["closed"]
           and abs(removed - 3.14159 * 16 * 30) < 15,
           f"a Boolean subtracts a bore from the mesh body: {b}")

    # As facets, a solid that a feature cuts.
    d.call("new_project")
    d.call("import_step", path=os.path.join(FIXTURES, "grip.stl"),
           keep_origin=True, representation="facets")
    c = d.call("add_feature", feature={
        "type": "Cylinder", "name": "bore", "on": "Top", "radius": 4,
        "height": 30, "mode": "cut"})
    expect(c["regen"]["ok"]
           and abs(c["digest"]["delta"]["volume_mm3"] + 3.14159 * 16 * 30)
           < 5, f"as facets a bore cuts it: {c}")


def served_page():
    import mcp_formats_gate
    m = mcp_formats_gate.load_mcp_constants()
    page = m.help("organic-shapes")
    expect(page["document"] == "docs/interchange/sculta.md"
           and "keep_origin" in page["text"],
           f"help('organic-shapes') is the page: {page['document']}")


def main():
    binary = sys.argv[1]
    with launch(binary) as app:
        d = Client(app.port)
        run(d)
    served_page()
    print("sculta_import_smoke: all assertions passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
