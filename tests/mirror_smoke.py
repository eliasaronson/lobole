#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: mirrored occurrences over JSON-RPC, headless
(docs/assemblies/README.md#mirrored-occurrences).

An L-bracket nothing reflects onto itself, placed as modelled and as its
mirror copy about the assembly's XZ plane. Checks, through the real RPCs:
`add_occurrence {mirror_of}` places the other hand where the reflection
stands (its world box the source's, y negated); the BOM lists the two hands
apart, paired, named by `set_hand_names`, with the CSV's `hand` column;
mass is equal and the centre reflected; a standard part
is refused, changing nothing; a sub-assembly placed mirrored is
counted as the other hand; in-context editing of the mirrored one is
refused; STEP export writes two products, and the mirrored one re-imports
as a valid solid of the same volume, its box reflected; a part drawing of
the bracket carries the opposite-hand note; and a mirrored occurrence's
`list_occurrences {bounds}` box is the part's exact box reflected and
placed, turned square or not.

Usage: mirror_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except Refused as e:
        expect(needle in str(e), f"{method} refused, naming {needle}: {e}")
        return
    raise AssertionError(f"{method} accepted {params}")


def close(a, b, tol=1e-6):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def occurrence(d, oid):
    for o in d.call("list_occurrences", bounds=True)["occurrences"]:
        if o["id"] == oid:
            return o
    raise AssertionError(f"no occurrence {oid}")


def qrot(q, v):
    """`v` turned by the unit quaternion q = [x, y, z, w]."""
    x, y, z, w = q
    u = (x, y, z)
    uv = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
          u[0] * v[1] - u[1] * v[0])
    uuv = (u[1] * uv[2] - u[2] * uv[1], u[2] * uv[0] - u[0] * uv[2],
           u[0] * uv[1] - u[1] * uv[0])
    return [v[i] + 2.0 * (w * uv[i] + uuv[i]) for i in range(3)]


def exact_mirrored_box(d):
    """A lever with a round boss and a lofted horn -- curved faces, which a
    conservative box bounds loosely (0.023 mm here) -- placed a quarter turn
    round, and its mirror copy. The copy's
    box is the part's exact box (get_state's, measured off the surfaces)
    reflected about the part's XZ plane, turned and moved; turned 30
    degrees, it is what mass_properties measures of it alone."""
    d.call("new_project")
    d.call("add_part", name="lever")
    box(d, (0, -4, 0), (40, 8, 6), "Arm")
    cylinder(d, (40, 0, 0), "z", 9, 6, "Boss")
    cylinder(d, (0, 3, 0), "z", 5, 14, "Pin")
    # A lofted horn: a B-spline face, which a conservative box bounds by its
    # control points.
    up = d.call("add_feature", feature={
        "type": "DatumPlane", "name": "up", "kind": "offset",
        "base_plane": "xy", "offset": 20.0})["id"]
    s1 = d.call("add_feature", feature={
        "type": "Sketch", "name": "horn foot",
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "circle", "center": [20, 0], "radius": 6.0}]})
    s2 = d.call("add_feature", feature={
        "type": "Sketch", "name": "horn tip", "plane_ref": up,
        "plane": {"origin": [0, 0, 20], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "circle", "center": [28, 5], "radius": 3.0}]})
    d.call("add_feature", feature={"type": "Loft", "name": "Horn",
                                   "sketch_ids": [s1["id"], s2["id"]]})
    st = d.call("get_state")
    lo = [min(b["bbox_min"][i] for b in st["bodies"]) for i in range(3)]
    hi = [max(b["bbox_max"][i] for b in st["bodies"]) for i in range(3)]
    d.call("add_assembly", name="pair")
    q = [0.0, 0.0, 0.7071067811865476, 0.7071067811865476]  # 90 deg about Z
    left = d.call("add_occurrence", part="lever", fixed=True,
                  transform={"position": [5, 60, 2], "orientation": q})["id"]
    right = d.call("add_occurrence", name="lever R", fixed=True,
                   mirror_of={"occurrence": left, "plane": "XZ"})["id"]
    ro = occurrence(d, right)
    t = ro["transform"]
    corners = [qrot(t["orientation"], [x, -y, z])
               for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
               for z in (lo[2], hi[2])]
    want_lo = [min(c[i] for c in corners) + t["position"][i]
               for i in range(3)]
    want_hi = [max(c[i] for c in corners) + t["position"][i]
               for i in range(3)]
    expect(close(ro["bbox_min"], want_lo) and close(ro["bbox_max"], want_hi),
           f"the mirrored lever's box {ro['bbox_min']}..{ro['bbox_max']}, "
           f"the part's exact box reflected and placed "
           f"{want_lo}..{want_hi}")
    # Turned 30 degrees: the box mass_properties measures of it alone.
    d.call("set_occurrence_transform", id=right,
           transform={"rotate": {"axis": [0, 0, 1], "angle_deg": 30}})
    d.call("set_occurrence_visible", id=left, visible=False)
    ro = occurrence(d, right)
    mp = d.call("mass_properties")["bbox_mm"]
    expect(close(ro["bbox_min"], mp["min"]) and
           close(ro["bbox_max"], mp["max"]),
           f"turned 30 degrees, {ro['bbox_min']}..{ro['bbox_max']} is the "
           f"measured {mp}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_mirror_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="bracket")
        plate = box(d, (0, 0, 0), (10, 20, 5), "Plate")
        post = box(d, (3, 7, 5), (2, 3, 8), "Post")
        for f in (plate, post):
            d.call("set_material", feature_id=f["id"], material="steel")

        d.call("add_assembly", name="car")
        left = d.call("add_occurrence", part="bracket", fixed=True,
                      transform={"position": [0, 40, 0],
                                 "orientation": [0, 0, 0, 1]})["id"]
        right = d.call("add_occurrence", name="bracket R",
                       mirror_of={"occurrence": left, "plane": "XZ"},
                       fixed=True)
        expect(right["mirror"] is True, f"the copy is mirrored: {right}")
        rid = right["id"]
        lo, ro = occurrence(d, left), occurrence(d, rid)
        expect(ro["transform"].get("mirror") is True,
               f"list_occurrences reports the hand: {ro}")
        expect("mirror" not in lo["transform"], f"the source is not: {lo}")
        # Where the reflection stands: the source's box, y negated.
        want_min = [lo["bbox_min"][0], -lo["bbox_max"][1], lo["bbox_min"][2]]
        want_max = [lo["bbox_max"][0], -lo["bbox_min"][1], lo["bbox_max"][2]]
        expect(close(ro["bbox_min"], want_min) and
               close(ro["bbox_max"], want_max),
               f"mirror copy's box {ro['bbox_min']}..{ro['bbox_max']}, "
               f"expected {want_min}..{want_max}")

        # --- mass: equal, the centre reflected --------------------------------
        mp = d.call("mass_properties")
        per = {o["occurrence"]: o for o in mp["occurrences"]}
        expect(left in per and rid in per, f"both weighed: {mp}")
        if True:
            cl, cr = per[left]["center_of_mass_mm"], per[rid]["center_of_mass_mm"]
            expect(abs(per[left]["mass_g"] - per[rid]["mass_g"]) < 1e-9,
                   f"the two hands weigh the same: {per}")
            expect(close(cr, [cl[0], -cl[1], cl[2]], 1e-6),
                   f"centre reflected: {cl} vs {cr}")

        # --- the BOM: the pair -------------------------------------------------
        rows = d.call("bom")["rows"]
        expect(len(rows) == 2, f"two rows, one per hand: {rows}")
        by_hand = {r["hand"]: (i, r) for i, r in enumerate(rows)}
        expect(set(by_hand) == {"as_modelled", "mirrored"}, f"hands: {rows}")
        (li, lr), (ri, rr) = by_hand["as_modelled"], by_hand["mirrored"]
        expect(lr.get("pair") == ri and rr.get("pair") == li,
               f"each row names the other: {rows}")
        expect(rr["part"] == "bracket (mirrored)" and lr["part"] == "bracket",
               f"default names: {rows}")
        expect(abs(lr["unit_mass_g"] - rr["unit_mass_g"]) < 1e-9,
               f"row masses equal: {rows}")
        d.call("set_hand_names", part="bracket", as_modelled="bracket LH",
               mirrored="bracket RH")
        names = sorted(r["part"] for r in d.call("bom")["rows"])
        expect(names == ["bracket LH", "bracket RH"], f"hand names: {names}")
        csv = os.path.join(tmp, "car-bom.csv")
        d.call("export_bom", path=csv)
        lines = open(csv).read().strip().splitlines()
        expect(lines[0].startswith("part,configuration,hand,quantity,"),
               f"csv header: {lines[0]}")
        rh = [ln for ln in lines if ln.startswith("bracket RH,")]
        expect(rh and ",mirrored,1," in rh[0], f"csv RH row: {lines}")

        # --- refusals change nothing ------------------------------------------
        screw = d.call("add_fastener", standard="iso4762", size="M6",
                       length=20, position=[50, 0, 0])
        sid = screw["id"] if "id" in screw else screw["occurrence"]
        before = d.call("list_occurrences")["occurrences"]
        refused(d, "set_occurrence_transform", "standard part", id=sid,
                transform={"mirror": True})
        refused(d, "add_occurrence", "standard part",
                mirror_of={"occurrence": sid, "plane": "XZ"})
        refused(d, "add_occurrence", "unknown plane",
                mirror_of={"occurrence": left, "plane": "XQ"})
        expect(d.call("list_occurrences")["occurrences"] == before,
               "a refused call changes nothing")
        refused(d, "edit_in_context", "mirrored", occurrence=rid)

        d.call("add_assembly", name="corner")
        d.call("add_occurrence", part="bracket")
        parts = {p["name"]: p for p in d.call("list_parts")["parts"]}
        d.call("set_active_part", index=parts["car"]["index"])
        # A sub-assembly mirrors whole
        # (docs/assemblies/README.md#mirrored-sub-assemblies): its bracket is
        # the other hand, and the BOM counts it with the mirrored row.
        unit = d.call("add_occurrence", part="corner",
                      transform={"position": [0, -200, 0],
                                 "orientation": [0, 0, 0, 1],
                                 "mirror": True})
        expect(occurrence(d, unit["id"])["transform"].get("mirror") is True,
               f"the sub-assembly is placed mirrored: {unit}")
        counts = {r["hand"]: r["quantity"] for r in d.call("bom")["rows"]
                  if r["part"].startswith("bracket")}
        expect(counts == {"as_modelled": 1, "mirrored": 2},
               f"the corner's bracket is counted as the other hand: {counts}")
        d.call("remove_occurrence", id=unit["id"])
        d.call("remove_occurrence", id=sid)

        # --- a part drawing of the bracket says the other hand exists --------
        d.call("create_drawing", name="bracket-dwg",
               sheet={"size": "a4", "landscape": True})
        d.call("add_drawing_view", source="bracket", orientation="top",
               scale=2.0, position=[120, 120])
        svg = os.path.join(tmp, "bracket.svg")
        d.call("export_drawing", path=svg)
        expect("bracket LH shown, bracket RH opposite hand" in open(svg).read(),
               "the part drawing carries the opposite-hand note")
        parts = {p["name"]: p for p in d.call("list_parts")["parts"]}
        d.call("set_active_part", index=parts["car"]["index"])

        # --- STEP: two products, the mirrored one a real solid ---------------
        step = os.path.join(tmp, "car.step")
        d.call("export_step", path=step)
        text = open(step, errors="replace").read()
        expect("bracket RH" in text and "bracket LH" in text,
               "both hands are products, by their names")
        d.call("new_project")
        d.call("import_step", path=step, as_assembly=True, keep_origin=True,
               up_axis="none")
        # Each hand is one part of its two bodies (a body is not a part,
        # docs/interchange/README.md#importing-an-assembly): the plate as
        # modelled and the plate mirrored.
        parts = {p["name"]: p for p in d.call("list_parts")["parts"]}
        expect("bracket LH" in parts and "bracket RH" in parts,
               f"both hands re-imported as parts: {list(parts)}")
        states = {}
        for name in ("bracket LH", "bracket RH"):
            d.call("set_active_part", index=parts[name]["index"])
            st = d.call("get_state")
            bodies = {b["name"]: b for b in st["bodies"]}
            expect(set(bodies) == {"Plate", "Post"},
                   f"{name}: its two bodies: {st['bodies']}")
            p, q = bodies["Plate"], bodies["Post"]
            states[name] = (p["volume_mm3"], q["bbox_min"], q["bbox_max"])
        (vl, l0, l1), (vr, r0, r1) = states["bracket LH"], states["bracket RH"]
        expect(vr > 0 and abs(vl - vr) < 1e-3 and abs(vl - 1000.0) < 1e-3,
               f"the mirrored solid is valid, of the same volume: {vl} {vr}")
        # Each part is centred on its two bodies, so the posts reflect about
        # the part's XZ plane.
        reflected = (close(r0, [l0[0], -l1[1], l0[2]], 1e-3) and
                     close(r1, [l1[0], -l0[1], l1[2]], 1e-3))
        expect(reflected,
               f"one post is the other reflected: {l0}..{l1} vs {r0}..{r1}")

        exact_mirrored_box(d)
        print("mirror_smoke: OK")
    finally:
        app.terminate()


if __name__ == "__main__":
    main()
