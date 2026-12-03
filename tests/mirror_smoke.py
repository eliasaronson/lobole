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
the bracket carries the opposite-hand note.

Usage: mirror_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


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
        # Each hand's product holds its two bodies, which import as parts of
        # their own: the plate as modelled and the plate mirrored.
        parts = {p["name"]: p for p in d.call("list_parts")["parts"]}
        expect("Plate" in parts and "Plate 2" in parts,
               f"both hands' plates re-imported: {list(parts)}")
        states = {}
        for name in ("Plate", "Plate 2"):
            d.call("set_active_part", index=parts[name]["index"])
            st = d.call("get_state")
            expect(len(st["bodies"]) == 1, f"{name}: one solid: {st['bodies']}")
            b = st["bodies"][0]
            states[name] = (b["volume_mm3"], b["bbox_min"], b["bbox_max"])
        (vl, l0, l1), (vr, r0, r1) = states["Plate"], states["Plate 2"]
        expect(vr > 0 and abs(vl - vr) < 1e-3 and abs(vl - 1000.0) < 1e-3,
               f"the mirrored solid is valid, of the same volume: {vl} {vr}")
        reflected = (close(r0, [l0[0], -l1[1], l0[2]], 1e-3) and
                     close(r1, [l1[0], -l0[1], l1[2]], 1e-3))
        expect(reflected,
               f"one plate is the other reflected: {l0}..{l1} vs {r0}..{r1}")

        print("mirror_smoke: OK")
    finally:
        app.terminate()


if __name__ == "__main__":
    main()
