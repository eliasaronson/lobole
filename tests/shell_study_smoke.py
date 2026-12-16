#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Shell studies through the RPCs alone (docs/simulation/README.md
#shell-studies).

A 2 mm steel L-bracket made as sheet metal (a base flange and an edge
flange): set_sim_geometry {shells: [{body}]} takes one side of the sheet
(every face joined smoothly to its largest) at the gauge's thickness, and
list_simulations answers what that resolves to. The bracket clamped at its
base's far rim and pushed at its flange's top rim solves as shells and as
tet10 solids (and on CalculiX's S6 where there is a ccx), and the
deflections agree; the result says what the
model is and what it leaves out, and survives a save and reopen. Refused,
changing nothing: a stated wall the bracket does not have, a buckling
study, a load a shell does not take, a shell modelling under half of a
block, and both sides of one wall picked. A force at a point of the wall
lands on it; a point off the wall, a region beside it, and a point on a
body solved as tets are refused.

Skips (exit 77) on a build without Netgen.

Usage: shell_study_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.49, "dofs": 91000, "elements": 17000}


SKIP = 77
W, D, H, T = 60.0, 40.0, 40.0, 2.0


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused without '{needle}': {e}")
        return str(e)
    raise AssertionError(f"{method} {params} was accepted")


def bracket(d):
    d.call("set_sheet_metal_rules", material="steel", gauge="2mm")
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Blank",
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [
            {"type": "line", "id": 1, "a": [0, 0], "b": [W, 0]},
            {"type": "line", "id": 2, "a": [W, 0], "b": [W, D]},
            {"type": "line", "id": 3, "a": [W, D], "b": [0, D]},
            {"type": "line", "id": 4, "a": [0, D], "b": [0, 0]}]})["id"]
    base = d.call("add_feature", feature={
        "type": "BaseFlange", "name": "Base", "sketch_id": sk})["id"]
    body = d.call("list_elements")["bodies"][0]
    edge = [e["name"] for e in body["edges"]
            if e.get("kind") == "line" and e.get("midpoint") and
            all(abs(a - b) < 1e-6
                for a, b in zip(e["midpoint"], (W, D / 2, T)))][0]
    r = d.call("add_feature", feature={
        "type": "EdgeFlange", "name": "Wall", "length": H,
        "position": "bend_outside",
        "edges": [{"feature_id": base, "element": edge}]})
    expect(r["regen"]["ok"], r["regen"])
    body = d.call("list_elements")["bodies"][0]
    d.call("set_material", feature_id=body["created_by"], material="steel")
    return d.call("list_elements")["bodies"][0]


def main():
    binary = os.path.abspath(sys.argv[1])
    with launch(binary, memory_ceiling=MEMORY_CEILING) as app:
        d = app.client
        if not d.call("ping").get("features", {}).get("mesher"):
            print("shell_study_smoke: SKIP (built without Netgen)")
            return SKIP
        d.call("new_project")
        body = bracket(d)
        ref = lambda f: {"feature_id": body["created_by"],
                         "element": f["name"]}
        # The base's far rim (x = 0) and the wall's top rim.
        rim = ref([f for f in body["faces"] if f.get("kind") == "plane"
                   and abs(abs(f["normal"][0]) - 1) < 1e-9
                   and abs(f["centroid"][0]) < 1e-6][0])
        top = max((f for f in body["faces"] if f.get("kind") == "plane"
                   and abs(abs(f["normal"][2]) - 1) < 1e-9),
                  key=lambda f: f["centroid"][2])
        expect(top["centroid"][2] > H - 1, top)
        sid = d.call("add_study", name="Push")["id"]
        d.call("set_study", id=sid, converge="never", mesh_size=2.0)
        d.call("add_load", study=sid, type="fixed", face=rim)
        d.call("add_load", study=sid, type="force", face=ref(top),
               magnitude=50.0, direction=[-1, 0, 0])
        solid = d.call("run_study", id=sid)
        expect("shell" not in solid["bodies"][0], solid["bodies"][0])

        # Refused, changing nothing: a wall it does not have, a block's
        # face (under half of it), an unknown key.
        sim = lambda: d.call("list_simulations")["simulations"][0]["geometry"]
        before = sim()
        refused(d, "set_sim_geometry", "measures",
                shells=[{"body": body["name"], "thickness_mm": 3.0}])
        refused(d, "set_sim_geometry", "unknown key",
                shells=[{"body": body["name"], "wall": 2}])
        refused(d, "set_sim_geometry", "no body",
                shells=[{"body": "Nope"}])
        expect(sim() == before, sim())

        g = d.call("set_sim_geometry", shells=[{"body": body["name"]}])
        res = g["geometry"]["shells"][0]["resolved"]
        expect(all(abs(f["thickness_mm"] - T) < 1e-9 for f in res["faces"]),
               res)
        # One side of the sheet: the base's, the bend's and the wall's.
        expect(len(res["faces"]) == 3, res)
        expect(res["left_out"] == [], res)
        share = res["modelled_volume_mm3"] / res["body_volume_mm3"]
        expect(0.9 < share < 1.1, res)

        shell = d.call("run_study", id=sid, recompute=True)
        b = shell["bodies"][0]
        expect("shell" in b, b)
        expect(b["shell"]["elements"] > 100, b["shell"])
        expect(shell["solver"].startswith("cpu (shell"), shell["solver"])
        top_vm = b["shell"]["surfaces"]["top"]["max_von_mises_mpa"]
        bot_vm = b["shell"]["surfaces"]["bottom"]["max_von_mises_mpa"]
        expect(abs(max(top_vm, bot_vm) - b["max_von_mises_mpa"]) <
               1e-6 * b["max_von_mises_mpa"], b)
        ds = solid["max_displacement_mm"]["value"]
        dsh = shell["max_displacement_mm"]["value"]
        print(f"shell_study_smoke: deflection solid {ds:.5g} mm, shell "
              f"{dsh:.5g} mm ({100 * (dsh / ds - 1):+.2f} %); von Mises "
              f"solid {solid['max_von_mises_mpa']['value']:.4g}, shell "
              f"{shell['max_von_mises_mpa']['value']:.4g} MPa")
        expect(abs(dsh / ds - 1) < 0.03, (ds, dsh))
        reaction = b["reactions"][0]["force_n"]
        expect(abs(reaction[0] - 50.0) < 1e-6 * 50, reaction)
        expect("shell" in shell["receipt"]["verified_by"]["procedure"],
               shell["receipt"])

        # On CalculiX's S6 shells, where this build finds a ccx: the same
        # model, a second answer (docs/simulation/README.md
        # #a-shell-study-on-calculix).
        if d.call("ping").get("features", {}).get("calculix"):
            d.call("set_study", id=sid, solver="calculix")
            ccx = d.call("run_study", id=sid, recompute=True)
            expect(ccx["solver"].startswith("calculix"), ccx["solver"])
            dc = ccx["max_displacement_mm"]["value"]
            print(f"shell_study_smoke: on CalculiX {dc:.5g} mm "
                  f"({100 * (dc / dsh - 1):+.2f} % on the in-house shell)")
            expect(abs(dc / dsh - 1) < 0.03, (dsh, dc))
            rc = ccx["bodies"][0]["reactions"][0]["force_n"]
            expect(abs(rc[0] - 50.0) < 1e-3 * 50, rc)
            d.call("set_study", id=sid, solver="auto")
            d.call("run_study", id=sid, recompute=True)

        # A force at a point of the wall (docs/simulation/README.md
        # #a-force-at-a-point): the top rim's middle, on its face.
        pf = d.call("add_study", name="Point")["id"]
        d.call("set_study", id=pf, converge="never", mesh_size=2.0)
        d.call("add_load", study=pf, type="fixed", face=rim)
        at = top["centroid"]
        d.call("add_load", study=pf, type="force", face=ref(top),
               magnitude=50.0, direction=[-1, 0, 0], point_mm=at)
        point = d.call("run_study", id=pf)
        rp = point["bodies"][0]["reactions"][0]["force_n"]
        expect(abs(rp[0] - 50.0) < 1e-6 * 50, rp)
        loads = [st for st in d.call("list_studies")["studies"]
                 if st["id"] == pf][0]["loads"]
        expect(any(l.get("point_mm") == at for l in loads), loads)
        print(f"shell_study_smoke: 50 N at the rim's middle moves it "
              f"{point['max_displacement_mm']['value']:.5g} mm")
        # Refused: a region beside the point, a point off the wall, and a
        # point on a body solved as tets.
        refused(d, "add_load", "takes no region", study=pf, type="force",
                face=ref(top), magnitude=1.0, point_mm=at,
                region={"center_mm": at, "radius_mm": 5.0})
        off = d.call("add_load", study=pf, type="force", face=ref(top),
                     magnitude=1.0, point_mm=[at[0], at[1], at[2] + 10.0])
        refused(d, "run_study", "from the mid-surface", id=pf)
        d.call("remove_load", study=pf, id=off["id"])
        d.call("set_sim_geometry", shells=[])
        refused(d, "run_study", "acts at a point", id=pf, recompute=True)
        d.call("set_sim_geometry", shells=[{"body": body["name"]}])
        d.call("remove_study", id=pf)

        # A study a shell does not take.
        bk = d.call("add_study", name="Buckle")["id"]
        d.call("set_study", id=bk, type="buckling")
        d.call("add_load", study=bk, type="fixed", face=rim)
        d.call("add_load", study=bk, type="force", face=ref(top),
               magnitude=50.0, direction=[0, 0, -1])
        refused(d, "run_study", "static or modal", id=bk)
        d.call("remove_study", id=bk)
        tq = d.call("add_load", study=sid, type="torque", face=ref(top),
                    torque_nmm=10.0, axis_origin_mm=[W, D / 2, H],
                    axis_dir=[0, 0, 1])["id"]
        refused(d, "run_study", "a shell model takes", id=sid,
                recompute=True)
        d.call("remove_load", study=sid, id=tq)

        # Saved and reopened, the shell result reads the same.
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "bracket.lob")
            d.call("save_project", path=path)
            d.call("open_project", path=path)
            again = d.call("study_results", id=sid)
            expect(again["bodies"][0]["shell"]["surfaces"] ==
                   b["shell"]["surfaces"] or
                   abs(again["max_von_mises_mpa"]["value"] -
                       shell["max_von_mises_mpa"]["value"]) <
                   1e-5 * shell["max_von_mises_mpa"]["value"], again)
            expect(again["bodies"][0]["shell"]["faces"] == b["shell"]["faces"],
                   again["bodies"][0])
            g = d.call("list_simulations")["simulations"][0]["geometry"]
            expect(g["shells"][0]["body"] == body["name"], g)

        # A thin flange on a block: the flange's face as a shell models
        # under half the body.
        d.call("new_project")
        pts = [(0, 0), (60, 0), (60, 2), (20, 2), (20, 20), (0, 20)]
        sk = d.call("add_feature", feature={
            "type": "Sketch", "name": "S",
            "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "line", "id": i + 1, "a": list(a),
                          "b": list(pts[(i + 1) % len(pts)])}
                         for i, a in enumerate(pts)]})["id"]
        d.call("add_feature", feature={
            "type": "Extrude", "name": "Block", "sketch_id": sk,
            "distance": 20.0, "mode": "new_body"})
        blk = d.call("list_elements")["bodies"][0]
        flange = [f for f in blk["faces"] if f.get("kind") == "plane" and
                  abs(f["centroid"][1] - 2) < 1e-6][0]
        d.call("add_study", name="S")
        refused(d, "set_sim_geometry", "over half the body",
                shells=[{"faces": [{"feature_id": blk["created_by"],
                                    "element": flange["name"]}]}])
        # Both sides of the flange: the one wall modelled twice over.
        under = [f for f in blk["faces"] if f.get("kind") == "plane" and
                 abs(f["centroid"][1]) < 1e-6 and f["normal"][1] < -0.5][0]
        refused(d, "set_sim_geometry", "the two sides of one wall",
                shells=[{"faces": [{"feature_id": blk["created_by"],
                                    "element": g["name"]}
                                   for g in (flange, under)]}])
    print("shell_study_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
