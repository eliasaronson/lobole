#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: check_print over RPC, headless.

docs/tolerances/README.md#checking-a-print. The negative controls a check
needs to be one: a 60 degree overhang fails where a 45 degree flank passes
(and reads 45, off the B-rep, not a facet's 47), a print-in-place pair that
touches fails as one piece, a pair closer than the gap fails, a part off
the bed fails, and a block one layer over another fails stacking twice: off
the bed, and under the minimum air. Then the limits it takes from the part's print, what an
unprinted part skips, and the refusals.

Usage: print_check_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402

PLA = {"process": "fdm", "material": "pla"}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, needle, **kw):
    before = d.call("get_state")
    try:
        d.call("check_print", **kw)
    except RuntimeError as e:
        expect(needle in str(e),
               f"check_print refused, but not naming '{needle}': {e}")
        after = d.call("get_state")
        expect(before.get("features") == after.get("features"),
               "a refused check_print changed the part")
        return
    raise AssertionError(f"check_print was accepted: {kw}")


def wedge(d, name, deg):
    """A block 10 high whose +X side leans out over the bed at `deg` from
    vertical: a sketch in the XZ plane (V = +Z) extruded along -Y."""
    run = 10.0 * math.tan(math.radians(deg))
    pts = [(0, 0), (10, 0), (10 + run, 10), (0, 10)]
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": f"{name} profile",
        "plane": {"origin": [0, 0, 0], "normal": [0, -1, 0],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "line", "a": list(pts[i]),
                      "b": list(pts[(i + 1) % 4])} for i in range(4)]})
    d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": 8.0, "mode": "new_body"})


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_print_check_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")

        # --- Overhangs: 45 reads 45 and passes, 60 fails ------------------
        d.call("add_part", name="flank 45")
        d.call("set_print_process", **PLA)
        wedge(d, "Wedge", 45.0)
        r = d.call("check_print")
        oh = r["overhang"]
        expect(abs(oh["worst_deg"] - 45.0) < 1e-6,
               f"a 45 degree flank reads 45, off the B-rep: {oh}")
        expect(oh["status"] == "pass" and oh["area_mm2"] == 0.0,
               f"45 passes: {oh}")
        expect(oh["limit_deg"] == 45.0 and oh["limit_from"] == "process",
               f"the limit is the process's: {oh}")
        expect(r["bed"]["status"] == "pass", f"on the bed: {r['bed']}")
        expect(r["ok"], f"the 45 degree wedge prints: {r}")
        expect(r["receipt"]["standing"] == "verified",
               f"a passing receipt: {r['receipt']}")

        bf = r["bed_fit"]
        expect(bf["status"] == "skipped" and "profile" not in bf and
               "no printer" in bf["note"],
               f"the built-in table is no printer's: {bf}")

        # --- The bed: a profile's build volume ------------------------------
        prof = {"name": "Small bed", "process": "fdm", "material": "pla",
                "bed_mm": [100, 100, 50]}
        saved = d.call("save_print_profile", profile=prof)
        expect(saved["bed_mm"] == [100, 100, 50], f"saved with it: {saved}")
        d.call("add_part", name="plate")
        d.call("set_print_process", profile="Small bed")
        box(d, (0, 0, 0), (60, 20, 10), "A")
        box(d, (61, 0, 0), (60, 20, 10), "B")
        r = d.call("check_print")
        bf = r["bed_fit"]
        expect(bf["status"] == "fail" and abs(bf["extent_mm"][0] - 121) < 1e-6
               and abs(bf["shortfall_mm"][0] - 21) < 1e-6 and
               bf["shortfall_mm"][1] == 0 and bf["profile"] == "Small bed",
               f"121 mm on a 100 mm bed is 21 over: {bf}")
        expect(not r["ok"], "a plate off the bed does not print")
        d.call("save_print_profile", profile=dict(prof, bed_mm=[200, 200, 50]))
        d.call("set_print_process", profile="Small bed")  # use mine
        r = d.call("check_print")
        expect(r["bed_fit"]["status"] == "pass", f"it fits: {r['bed_fit']}")
        d.call("save_print_profile",
               profile={"name": "No bed", "process": "fdm",
                        "material": "pla"})
        d.call("set_print_process", profile="No bed")
        r = d.call("check_print")
        bf = r["bed_fit"]
        expect(bf["status"] == "skipped" and bf["profile"] == "No bed" and
               "states no bed_mm" in bf["note"],
               f"a profile without a bed skips, saying so: {bf}")

        d.call("add_part", name="flank 60")
        d.call("set_print_process", **PLA)
        wedge(d, "Wedge", 60.0)
        r = d.call("check_print")
        oh = r["overhang"]
        expect(oh["status"] == "fail", f"a 60 degree overhang fails: {oh}")
        expect(abs(oh["worst_deg"] - 60.0) < 1e-6, f"reads 60: {oh}")
        # The leaning face: 8 deep, 10 / cos(60) = 20 long.
        expect(abs(oh["area_mm2"] - 160.0) < 1.0, f"its area: {oh}")
        expect(oh["worst"]["face"] >= 0 and "element" in oh["worst"],
               f"where, as an element: {oh['worst']}")
        expect(not r["ok"] and r["receipt"]["standing"] == "failed",
               f"the part fails: {r['receipt']}")
        # A stated limit past it passes.
        r = d.call("check_print", max_overhang_deg=61.0)
        expect(r["overhang"]["status"] == "pass"
               and r["overhang"]["limit_from"] == "asked",
               f"a stated limit: {r['overhang']}")

        # --- Print-in-place: a gap, a fused pair, a near pair ---------------
        d.call("add_part", name="pair")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (10, 10, 10), "A")
        box(d, (10.5, 0, 0), (10, 10, 10), "B")
        r = d.call("check_print")
        cl = r["clearance"]
        expect(cl["required_mm"] == 0.25 and cl["required_from"] == "process",
               f"the gap a side of fdm pla is 0.25: {cl}")
        expect(cl["status"] == "pass" and abs(cl["min_mm"] - 0.5) < 1e-6,
               f"0.5 apart keeps 0.25: {cl}")
        expect(r["shells"]["pieces"] == 2 and r["shells"]["status"] == "pass",
               f"two pieces: {r['shells']}")
        expect(r["chords"]["status"] == "pass"
               and abs(r["chords"]["deflection_mm"] - 0.025) < 1e-9
               and r["chords"]["deflection_from"] == "gap",
               f"export_stl's chords, a tenth of the gap: {r['chords']}")
        expect(r["ok"], f"the pair prints: {r}")
        # Coarser chords than a fifth of the gap fail.
        r = d.call("check_print", stl_deflection_mm=0.1)
        expect(r["chords"]["status"] == "fail", f"0.1 mm chords: {r['chords']}")

        d.call("add_part", name="fused pair")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (10, 10, 10), "A")
        box(d, (10, 0, 0), (10, 10, 10), "B")
        r = d.call("check_print")
        expect(r["shells"]["status"] == "fail" and r["shells"]["pieces"] == 1
               and r["shells"]["expected"] == 2,
               f"a fused print-in-place pair is one piece: {r['shells']}")
        expect(r["shells"]["joined"] == [["A", "B"]]
               or r["shells"]["joined"] == [["B", "A"]],
               f"which bodies joined: {r['shells']}")
        expect(r["clearance"]["status"] == "fail", f"and no gap: {r}")

        d.call("add_part", name="near pair")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (10, 10, 10), "A")
        box(d, (10.1, 0, 0), (10, 10, 10), "B")
        r = d.call("check_print")
        expect(r["clearance"]["status"] == "fail"
               and abs(r["clearance"]["min_mm"] - 0.1) < 1e-6,
               f"0.1 apart is under 0.25: {r['clearance']}")
        expect(r["shells"]["status"] == "pass", f"still two: {r['shells']}")
        # Only one body asked about: nothing to keep apart.
        r = d.call("check_print", bodies=["A"])
        expect(len(r["bodies"]) == 1 and r["clearance"]["status"] == "pass",
               f"one body: {r}")

        # --- Off the bed -----------------------------------------------------
        d.call("add_part", name="lifted")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 2), (10, 10, 10), "Up")
        r = d.call("check_print")
        expect(r["bed"]["status"] == "fail"
               and abs(r["bed"]["lowest_mm"] - 2.0) < 1e-6,
               f"2 mm off the bed: {r['bed']}")
        # Only the bed item fails: the faces are judged from the part's own
        # lowest point, so its underside is what it would stand on.
        expect(not r["bridges"]["faces"] and r["overhang"]["status"] == "pass",
               f"its underside is not a ceiling: {r}")
        # Printed along +X, its x = 0 face is the bed.
        r = d.call("check_print", direction=[2, 0, 0])
        expect(r["direction"] == [1.0, 0.0, 0.0], f"normalised: {r}")
        expect(r["bed"]["status"] == "pass", f"on x = 0: {r['bed']}")

        # --- Stacking: a block one layer over another ----------------------
        d.call("add_part", name="stacked")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (10, 10, 2), "Lower")
        box(d, (0, 0, 2.2), (10, 10, 2), "Upper")
        r = d.call("check_print")
        st = r["stacking"]
        expect(st["status"] == "fail" and not r["ok"],
               f"a block one layer over another fails: {st}")
        expect(abs(st["limit_mm"] - 0.6) < 1e-9
               and st["limit_from"] == "process"
               and "coupon" in st["source"],
               f"three layers of 0.2 for fdm pla, to confirm: {st}")
        expect(st["pieces"] == 2 and len(st["lifted"]) == 1
               and st["lifted"][0]["piece"] == ["Upper"]
               and abs(st["lifted"][0]["height_mm"] - 2.2) < 1e-6,
               f"the upper block starts off the bed: {st}")
        expect(len(st["pairs"]) == 1, f"one pair: {st}")
        pr = st["pairs"][0]
        expect(pr["above"] == ["Upper"] and pr["below"] == ["Lower"]
               and abs(pr["min_air_mm"] - 0.2) < 1e-6
               and abs(pr["area_mm2"] - 100.0) < 1e-3
               and "element" in pr["where"],
               f"its whole underside one layer over the lower: {pr}")
        expect(r["bed"]["status"] == "pass", f"the print is on the bed: {r}")
        # A stated air under the layer: no face is within it, and the
        # lifted piece still fails.
        r = d.call("check_print", min_air_mm=0.1)
        st = r["stacking"]
        expect(st["limit_from"] == "asked" and st["status"] == "fail"
               and not st["pairs"] and len(st["lifted"]) == 1,
               f"stated 0.1 mm: still off the bed: {st}")

        # --- An unprinted part ---------------------------------------------
        d.call("add_part", name="unprinted")
        box(d, (0, 0, 0), (10, 10, 10), "Block")
        r = d.call("check_print")
        expect(r["process"] is None, f"no process: {r}")
        for k in ("overhang", "bridges", "clearance", "chords", "stacking"):
            expect(r[k]["status"] == "skipped"
                   and "set_print_process" in r[k]["note"],
                   f"{k} skipped, saying why: {r[k]}")
        expect(r["receipt"]["standing"] == "unverified",
               f"skipped items are unverified: {r['receipt']}")
        r = d.call("check_print", max_overhang_deg=45, max_bridge_mm=10,
                   min_gap_mm=0.2, min_air_mm=0.6)
        for k in ("overhang", "bridges", "clearance", "stacking"):
            expect(r[k]["status"] == "pass", f"{k} stated, run: {r[k]}")

        # --- Slender: a pin stood on its end, and a brim under it ------------
        d.call("add_part", name="pillar")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (5, 5, 123), "Pin")
        r = d.call("check_print")
        sl = r["slender"]
        expect(sl["status"] == "fail" and sl["over"] == 1 and
               sl["limit"] == 8 and sl["limit_from"] == "default" and
               "NOT MEASURED" in sl["source"],
               f"a 123 mm pin on 5 mm is slender, by the unmeasured 8: {sl}")
        p0 = sl["pieces"][0]
        expect(abs(p0["height_mm"] - 123) < 1e-6 and
               abs(p0["footprint_mm"] - 5.0) < 1e-6 and p0["over"] and
               abs(p0["ratio"] - 123 / 5) < 1e-6,
               f"with its height, footprint and ratio: {p0}")
        expect(not r["ok"], "a slender piece does not print")
        r = d.call("check_print", max_slender_ratio=30)
        expect(r["slender"]["status"] == "pass" and
               r["slender"]["limit_from"] == "asked",
               f"a stated ratio: {r['slender']}")
        d.call("add_part", name="short pillar")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (5, 5, 45), "Pin")
        r = d.call("check_print")
        expect(r["slender"]["status"] == "fail",
               f"45 on 5 is 9:1: {r['slender']}")
        d.call("set_print_settings", brim="outer")
        r = d.call("check_print")
        p0 = r["slender"]["pieces"][0]
        expect(r["slender"]["status"] == "pass" and p0["brim_mm"] == 10 and
               p0["brim_holds"],
               f"a 5 mm brim each side holds it, and says so: {p0}")
        refused(d, "max_slender_ratio", max_slender_ratio=0)

        # --- Flex: what is meant to bend, by how it lies to the layers -------
        d.call("add_part", name="latch")
        d.call("set_print_process", **PLA)
        box(d, (0, 0, 0), (40, 30, 6), "Plate")
        r = d.call("check_print")
        expect(r["flex"]["status"] == "skipped" and not r["flex"]["members"]
               and "declared to bend" in r["flex"]["note"],
               f"nothing declared to bend, nothing judged: {r['flex']}")
        body = d.call("list_elements")["bodies"][0]
        top = [f for f in body["faces"]
               if f["kind"] == "plane" and f["normal"][2] > 0.9][0]
        hook = d.call("add_feature", feature={
            "type": "SnapHook", "name": "Latch",
            "face": {"feature_id": body["created_by"],
                     "element": top["name"]},
            "toward": [1, 0, 0], "length_mm": 12, "thickness_mm": 1.6,
            "undercut_mm": 0.5})
        expect(hook["regen"]["ok"], f"the hook built: {hook['regen']}")
        rep = hook["report"]
        pla = d.call("describe", area="materials")["materials"]["pla"]
        stress = pla["young_gpa"] * 1000 * rep["root_strain_pct"] / 100
        # Printed as modelled the hook stands UP the print direction: all of
        # its root's bending stress pulls its layers apart.
        r = d.call("check_print")
        fx = r["flex"]
        m = fx["members"][0]
        expect(fx["status"] == "fail" and fx["over"] == 1 and not r["ok"]
               and m["member"] == "Latch" and m["flex_plane"] == "upright"
               and abs(m["across_share"] - 1.0) < 1e-12
               and abs(m["root_stress_mpa"] - stress) < 1e-9
               and abs(m["across_layers_mpa"] - stress) < 1e-9
               and abs(m["limit_mpa"] - pla["interlayer_mpa"]
                       / rep["design_factor"]) < 1e-9 and m["over"],
               f"a hook standing up fails flex: {fx}")
        expect("root_fillet_front" in m["where"]["element"]["name"],
               f"and points at its root: {m['where']}")
        expect("bends" in str(r["receipt"]["claims"])
               and r["receipt"]["standing"] != "verified",
               f"the receipt claims it: {r['receipt']}")
        # Laid on its side (the print direction along its width) it bends
        # in the layer plane: nothing crosses the layers.
        r = d.call("check_print", direction=[0, 1, 0])
        m = r["flex"]["members"][0]
        expect(r["flex"]["status"] == "pass" and m["flex_plane"] == "in_layer"
               and abs(m["across_layers_mpa"]) < 1e-9 and not m["over"],
               f"the same hook on its side passes: {r['flex']}")
        r = d.call("check_print", direction=[1, 0, 0])
        expect(r["flex"]["status"] == "pass"
               and r["flex"]["members"][0]["flex_plane"] == "across_layers",
               f"and with its thickness up: {r['flex']}")
        # Leaning 10 degrees out of the bed it still passes: the numbers
        # decide, not an angle.
        lean = math.radians(10)
        r = d.call("check_print",
                   direction=[0, math.cos(lean), math.sin(lean)])
        m = r["flex"]["members"][0]
        expect(r["flex"]["status"] == "pass"
               and abs(m["across_share"] - math.sin(lean) ** 2) < 1e-9,
               f"ten degrees off the bed: {m}")
        # Tilted, the plate stands on an edge: its slender ratio has no
        # number, and the receipt says so without one (an infinite value
        # there made the whole answer unreadable).
        sl = [c for c in r["receipt"]["claims"] if "slender" in str(c)][0]
        expect(r["slender"]["pieces"][0].get("on_edge")
               and sl.get("value") is None,
               f"a piece on an edge claims no ratio: {sl}")
        # A member that is no SnapHook is declared by the caller.
        declared = {"member": "clip", "body": body["created_by"],
                    "axis": [0, 0, 1], "bends": [1, 0, 0],
                    "root_strain_pct": 2.0}
        r = d.call("check_print", direction=[0, 1, 0], flex=[declared])
        names = {m["member"]: m for m in r["flex"]["members"]}
        expect(set(names) == {"Latch", "clip"} and r["flex"]["status"]
               == "pass", f"a declared member is judged too: {r['flex']}")
        # The worst first is the one furthest over its own limit.
        r = d.call("check_print", flex=[dict(declared, root_strain_pct=3.0)])
        expect(r["flex"]["over"] == 2
               and r["flex"]["members"][0]["member"] == "clip",
               f"the worst first: {r['flex']}")
        r = d.call("check_print", flex=[dict(declared, design_factor=50,
                                             root_strain_pct=0.01)])
        clip = [m for m in r["flex"]["members"] if m["member"] == "clip"][0]
        expect(abs(clip["limit_mpa"] - pla["interlayer_mpa"] / 50) < 1e-9,
               f"its design factor divides the limit: {clip}")
        refused(d, "bends", flex=[dict(declared, bends=[0, 0, 2])])
        refused(d, "root_strain_pct", flex=[dict(declared, root_strain_pct=0)])
        refused(d, "accepted", flex=[dict(declared, strain=1)])
        refused(d, "flex", flex={"member": "clip"})
        refused(d, "design_factor", flex=[dict(declared, design_factor=0.5)])
        refused(d, "flex body", flex=[dict(declared, body=987654)])

        # --- Refusals --------------------------------------------------------
        refused(d, "direction", direction=[0, 0, 0])
        refused(d, "direction", direction=[0, 1])
        refused(d, "max_overhang_deg", max_overhang_deg=90)
        refused(d, "max_overhang_deg", max_overhang_deg=-5)
        refused(d, "min_gap_mm", min_gap_mm=0)
        refused(d, "min_air_mm", min_air_mm=0)
        refused(d, "min_air_mm", min_air_mm=-0.2)
        refused(d, "min_air_mm", min_air_mm="three layers")
        refused(d, "no body", bodies=["Nope"])
        refused(d, "part", part="no such part")
        print("print_check_smoke: OK")
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    main()
