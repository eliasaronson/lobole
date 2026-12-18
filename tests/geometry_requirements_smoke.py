#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Requirements on a motion value, an edge radius and a volume, over the RPC
(docs/requirements/README.md#motion-values, #edge-radius,
#inside-a-volume).

- On the slider-crank (crank 20, rod 70): the piston's speed per degree of
  crank at 90 degrees is -R pi / 180, the rod's angle spans 2 asin(R / L),
  the crank pin (read through its Frame, an anchor) stands R above the
  bore's axis where the piston is sqrt(L^2 - R^2) out, and the driver mate
  spans the study. A requirement holding the speed passes; the crank's
  radius moved to 22 makes it stale, and checking again FAILS it. A value
  outside the sampled range reads unresolved, saying it is not
  extrapolated; motion_value refuses a study with no current run.
- A plate with every edge filleted 2 mm reads 2 and fails `at_least 3`;
  the fillet's variable at 4 makes it stale and then pass. Unrounded, it
  reads 0 (sharp); facing a way nothing convex faces reads none.
- A pod 12 mm on a side, 7 mm out of a 100 mm box, fails `contained_in`
  at_most 0 by 7 (outside 1008 mm3); moved 10 mm in, it passes with 0.
  The same pod as a leaf of a sub-assembly, named by its id chain
  ("unit/leaf"), reads the same 7; moved inside its sub-assembly, the
  requirement goes stale and then passes; deleted, it is unresolved.
- A gasket ring 4 mm wide pressed on a plate seals it 4 mm wide; lifted
  off, nothing touches: 0, with `detail.why`.

Usage: geometry_requirements_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "generators"))
sys.path.insert(0, HERE)
from lobole.client import Client  # noqa: E402
from lobole.sdk import connect  # noqa: E402
from slider_crank import build as build_crank  # noqa: E402
from smoke_app import launch  # noqa: E402
from smoke_shapes import box  # noqa: E402

R, L = 20.0, 70.0


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def close(a, b, tol, what):
    expect(a is not None and abs(a - b) <= tol, f"{what}: {a} vs {b}")


def refused(d, method, needle, **params):
    try:
        r = d.call(method, **params)
    except Exception as e:  # noqa: BLE001
        expect(needle in str(e), f"{method}: refusal names {needle!r}: {e}")
        return
    raise AssertionError(f"{method} {params} was not refused: {r}")


def rows(d):
    return {r["name"]: r for r in d.call("list_requirements")["requirements"]}


def check(d, *ids):
    return {r["name"]: r
            for r in d.call("check_requirements", ids=list(ids))["requirements"]}


def add(d, name, measure, bound):
    return d.call("add_requirement", name=name, measure=measure,
                  bound=bound)["id"]


def motion_values(d, app):
    rig, axle, _, _ = build_crank(connect(app.port), R, L)
    parts = d.call("list_parts")["parts"]
    asm = next(p["id"] for p in parts if p["type"] == "assembly")
    crank_part = next(p["id"] for p in parts if p["name"] == "crank")
    d.call("set_active_part", part=asm)
    occ = {o["name"]: o["id"]
           for o in d.call("list_occurrences")["occurrences"]}
    crank = next(v for k, v in occ.items() if "crank" in k)
    rod = next(v for k, v in occ.items() if "rod" in k)
    piston = next(v for k, v in occ.items() if "piston" in k)
    # The crank pin's Frame, as the mate to the rod's big end holds it.
    pin = None
    for m in d.call("list_mates")["mates"]:
        for side in ("a", "b"):
            c = m[side]
            if c["occurrence"] == crank and "frame" in c.get("anchor", {}):
                if m["id"] != axle:
                    pin = c["anchor"]
    expect(pin is not None, "the crank pin's frame anchor")
    half = d.call("add_motion_study", driver=axle, dof="rotation", to=180,
                  samples=73, name="half turn", check_clash=False,
                  **{"from": 0})["id"]
    full = d.call("add_motion_study", driver=axle, dof="rotation", to=360,
                  samples=73, name="full turn", check_clash=False,
                  **{"from": 0})["id"]
    q1 = d.call("add_motion_study", driver=axle, dof="rotation", to=60,
                samples=25, name="quarter turn", check_clash=False,
                **{"from": 0})["id"]
    d.call("set_variable", name="k_scale", expression="2", scope="project")
    piston_x = {"quantity": "position",
                "a": {"occurrence": piston, "point_mm": [0, 0, 0]},
                "along": [1, 0, 0]}
    rod_angle = {"quantity": "angle",
                 "a": {"occurrence": rod, "direction": [1, 0, 0]},
                 "b": [1, 0, 0], "about": [0, 1, 0]}
    pin_z = {"quantity": "position",
             "a": {"occurrence": crank, "anchor": pin}, "along": [0, 0, 1]}

    refused(d, "motion_value", "run_motion_study first", study=half,
            reading=piston_x)
    d.call("run_motion_study", study=half)
    d.call("run_motion_study", study=full)
    d.call("run_motion_study", study=q1)
    r = d.call("motion_value", study=half, reading=piston_x, take="slope",
               at=90)
    speed = -R * math.pi / 180
    close(r["value"], speed, 2e-3, "piston speed at 90 deg, mm/deg")
    expect(r["unit"] == "mm/deg" and len(r["samples"]) == 73, r["unit"])
    r = d.call("motion_value", study=full, reading=rod_angle, take="span")
    close(r["value"], 2 * math.degrees(math.asin(R / L)), 0.05,
          "the rod's swing, deg")
    r = d.call("motion_value", study=half, reading=pin_z, against=piston_x,
               take="at", at=math.sqrt(L * L - R * R))
    close(abs(r["value"]), R, 0.05, "the pin's height where the rod is "
          "square to it")
    r = d.call("motion_value", study=half,
               reading={"quantity": "mate", "mate": axle}, take="span")
    close(r["value"], 180.0, 1e-6, "the driver's own span")
    expect("points_mm" not in r, f"plain reading omits points_mm: {r.keys()}")
    refused(d, "motion_value", "accepted: at, slope, min, max, span",
            study=half, reading=piston_x, take="mean")
    refused(d, "motion_value", "unknown parameter 'step'", study=half, reading=piston_x,
            take="max", step=2)

    # ---- Constructed points/directions and formula readings ----------------
    pin_pt = {"occurrence": crank, "anchor": pin}
    piston_pt = {"occurrence": piston, "point_mm": [0, 0, 0]}
    ic_rod = {"instant_centre": {"of": rod, "plane": {"normal": [0, 1, 0]}}}
    ic_lines = {
        "intersect": [
            {"through": [{"occurrence": crank, "point_mm": [0, 0, 0]}, pin_pt]},
            {"point": piston_pt,
             "direction": {"square_to": {"direction": {"velocity": {"of": piston_pt}},
                                         "in": {"normal": [0, 1, 0]}}}}],
        "plane": {"normal": [0, 1, 0]}}
    theta45 = math.radians(45.0)
    bx45 = R * math.cos(theta45) + math.sqrt(L * L - (R * math.sin(theta45)) ** 2)
    r_ic = d.call("motion_value", study=q1,
                  reading={"quantity": "position", "a": ic_rod, "along": [0, 0, 1]},
                  take="at", at=45)
    close(r_ic["value"], -bx45, 5e-2, "rod instant_centre Z at 45 deg")
    expect(len(r_ic.get("points_mm", [])) == 25, "points_mm per sample")
    close(r_ic["points_mm"][r_ic["sample"]][0], bx45, 5e-2, "points_mm x")
    close(r_ic["points_mm"][r_ic["sample"]][2], -bx45, 5e-2, "points_mm z")
    r_lines = d.call("motion_value", study=q1,
                     reading={"quantity": "position", "a": ic_lines, "along": [0, 0, 1]},
                     take="at", at=45)
    close(r_lines["value"], -bx45, 5e-2, "intersect of square_to-velocity lines")
    refused(d, "motion_value", "only translates", study=half,
            reading={"quantity": "position", "a": ic_rod, "along": [0, 0, 1]})

    top_of_pin = {"lowest_on": {
        "circle": {"centre": pin_pt, "axis": [0, 1, 0], "radius_mm": 5.0},
        "along": [0, 0, 1]}}
    r_low = d.call("motion_value", study=half,
                   reading={"quantity": "position", "a": top_of_pin, "along": [0, 0, 1]},
                   take="at", at=90)
    close(r_low["value"], -R + 5.0, 1e-2, "lowest_on circle top at 90 deg")
    mir_pin = {"mirror": {"point": pin_pt, "plane": {"normal": [0, 0, 1]}}}
    r_mir = d.call("motion_value", study=half,
                   reading={"quantity": "position", "a": mir_pin, "along": [0, 0, 1]},
                   take="at", at=90)
    close(r_mir["value"], R, 1e-2, "mirror point across Z=0 at 90 deg")

    r_form = d.call("motion_value", study=half,
                    readings={"px": piston_x, "pz": pin_z},
                    expression="px + k_scale * pz", unit="mm",
                    take="at", at=90)
    close(r_form["value"], math.sqrt(L * L - R * R) - 2 * R, 5e-2,
          "formula reading with project variable")
    expect(r_form["unit"] == "mm" and "points_mm" not in r_form, r_form)
    refused(d, "motion_value", "intersect, instant_centre, lowest_on, mirror",
            study=half,
            reading={"quantity": "position", "a": {"bogus": {}}, "along": [0, 0, 1]})
    refused(d, "motion_value", "ONE of `reading`", study=half,
            reading=piston_x, readings={"px": piston_x}, expression="px")

    # ---- As requirements -------------------------------------------------
    sp = add(d, "piston speed at 90", {
        "kind": "motion_value", "document": asm, "study": half,
        "reading": piston_x, "take": "slope", "at": 90},
        {"kind": "within", "min": speed - 0.01, "max": speed + 0.01})
    far = add(d, "past the study", {
        "kind": "motion_value", "document": asm, "study": half,
        "reading": piston_x, "take": "at", "at": 200},
        {"kind": "at_most", "value": 1000})
    refused(d, "add_requirement", "at: is required", name="x",
            measure={"kind": "motion_value", "document": asm, "study": half,
                     "reading": piston_x, "take": "slope"},
            bound={"kind": "at_most", "value": 1})
    refused(d, "add_requirement", "accepted: angle, distance, position, mate",
            name="x",
            measure={"kind": "motion_value", "document": asm, "study": half,
                     "reading": {"quantity": "camber"}, "take": "max"},
            bound={"kind": "at_most", "value": 1})
    got = check(d, sp, far)
    expect(got["piston speed at 90"]["state"] == "pass",
           got["piston speed at 90"])
    expect(got["past the study"]["state"] == "unresolved" and
           "not extrapolated" in got["past the study"].get("note", ""),
           got["past the study"])

    # The crank's radius moved: the requirement no longer stands on its
    # evidence, and checked again it fails by the new speed.
    d.call("set_active_part", part=crank_part)
    d.call("set_variable", name="crank_r", expression="22", scope="part")
    d.call("set_active_part", part=asm)
    now = rows(d)["piston speed at 90"]
    expect(now["state"] == "stale", f"a moved pickup is stale: {now}")
    got = check(d, sp)["piston speed at 90"]
    expect(got["state"] == "fail", got)
    close(got["value"], -22 * math.pi / 180, 2e-3, "the new speed")

    # Constructed point + formula reading as motion_value requirements, and
    # project-variable staleness on the formula requirement.
    d.call("run_motion_study", study=q1)
    d.call("run_motion_study", study=half)
    bx45_22 = 22 * math.cos(theta45) + math.sqrt(L * L - (22 * math.sin(theta45)) ** 2)
    ic_req = add(d, "rod instant centre at 45", {
        "kind": "motion_value", "document": asm, "study": q1,
        "reading": {"quantity": "position", "a": ic_rod, "along": [0, 0, 1]},
        "take": "at", "at": 45},
        {"kind": "at_most", "value": 0})
    form_req = add(d, "scaled pin height", {
        "kind": "motion_value", "document": asm, "study": half,
        "readings": {"px": piston_x, "pz": pin_z},
        "expression": "px + k_scale * pz", "unit": "mm",
        "take": "at", "at": 90},
        {"kind": "within", "min": 0, "max": 100})
    got = check(d, ic_req, form_req)
    expect(got["rod instant centre at 45"]["state"] == "pass",
           got["rod instant centre at 45"])
    close(got["rod instant centre at 45"]["value"], -bx45_22, 5e-2,
          "ic requirement value")
    expect(got["scaled pin height"]["state"] == "pass",
           got["scaled pin height"])
    close(got["scaled pin height"]["value"], math.sqrt(L * L - 22 * 22) - 2 * 22,
          5e-2, "formula requirement value")
    d.call("set_variable", name="k_scale", expression="3", scope="project")
    expect(rows(d)["scaled pin height"]["state"] == "stale",
           "changing k_scale marks formula requirement stale")
    got = check(d, form_req)["scaled pin height"]
    expect(got["unit"] == "mm", got)
    close(got["value"], math.sqrt(L * L - 22 * 22) - 3 * 22, 5e-2,
          "updated formula requirement value")


def edge_radius(d):
    d.call("add_part", name="plate")
    plate = next(p["id"] for p in d.call("list_parts")["parts"]
                 if p["name"] == "plate")
    d.call("set_active_part", part=plate)
    blk = box(d, (0, 0, 0), (40, 20, 10), "Plate")["id"]
    r = d.call("min_radius")
    expect(r["sharp"] and r["radius_mm"] == 0.0, f"unrounded is sharp: {r}")
    r = d.call("min_radius", facing=[0, 0, -1], within_deg=10)
    expect(r.get("none") is True and "radius_mm" not in r,
           f"nothing convex faces down within 10 deg of a flat bottom: {r}")
    refused(d, "min_radius", "both or neither", facing=[1, 0, 0])
    refused(d, "min_radius", "not both", facing=[1, 0, 0],
            away_from={"origin_mm": [0, 0, 0]}, within_deg=10)
    refused(d, "min_radius", "it takes origin_mm and direction",
            away_from={"origin_mm": [0, 0, 0], "axis": [1, 0, 0]},
            within_deg=10)
    # Away from the block's centre: every outside edge, all round -- sharp.
    r = d.call("min_radius", away_from={"origin_mm": [20, 10, 5]},
               within_deg=60)
    expect(r["sharp"] and r["radius_mm"] == 0.0,
           f"the outside's sharp edges, away from the centre: {r}")
    d.call("set_variable", name="round_r", expression="2", scope="part")
    edges = d.call("list_elements", body=0)["bodies"][0]["edges"]
    d.call("add_feature", feature={
        "type": "Fillet", "name": "Round", "radius": 2,
        "radius_expr": "round_r",
        "edges": [{"feature_id": blk, "element": e["name"]} for e in edges]})
    r = d.call("min_radius")
    close(r["radius_mm"], 2.0, 1e-3, "every edge rounded 2")
    expect(not r["sharp"], r)
    rid = add(d, "edges rounded (T 2.4.1)", {
        "kind": "min_radius", "document": plate, "facing": [1, 0, 0],
        "within_deg": 60}, {"kind": "at_least", "value": 3})
    got = check(d, rid)["edges rounded (T 2.4.1)"]
    expect(got["state"] == "fail", got)
    close(got["value"], 2.0, 1e-3, "the 2 mm round fails a 3 mm minimum")
    out = add(d, "rounded all round", {
        "kind": "min_radius", "document": plate,
        "away_from": {"origin_mm": [20, 10, 5], "direction": [0, 0, 1]},
        "within_deg": 60}, {"kind": "at_least", "value": 1})
    got = check(d, out)["rounded all round"]
    expect(got["state"] == "pass", got)
    close(got["value"], 2.0, 1e-3, "away from the axis reads the round")
    refused(d, "add_requirement", "not both", name="x", measure={
        "kind": "min_radius", "document": plate, "facing": [1, 0, 0],
        "away_from": {"origin_mm": [0, 0, 0]}, "within_deg": 60},
        bound={"kind": "at_least", "value": 1})
    d.call("set_variable", name="round_r", expression="4", scope="part")
    expect(rows(d)["edges rounded (T 2.4.1)"]["state"] == "stale",
           "the fillet moved")
    got = check(d, rid)["edges rounded (T 2.4.1)"]
    expect(got["state"] == "pass", got)
    close(got["value"], 4.0, 1e-3, "rounded 4")


def containment(d, port):
    d.call("add_part", name="aero box")
    box(d, (0, 0, 0), (100, 100, 100), "Allowed")
    d.call("add_part", name="pod")
    box(d, (95, 20, 20), (12, 12, 12), "Pod")
    d.call("add_assembly", name="car")
    asm = next(p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "car")
    d.call("set_active_part", part=asm)
    allowed = d.call("add_occurrence", part="aero box", fixed=True)["id"]
    pod = d.call("add_occurrence", part="pod", name="pod",
                 transform={"position": [0, 0, 0],
                            "orientation": [0, 0, 0, 1]})["id"]
    r = d.call("check_containment", a=pod, b=allowed)
    expect(not r["inside"], r)
    close(r["protrusion_mm"], 7.0, 1e-6, "the pod's reach out of the box")
    containment_off_frame(d, port, pod, allowed)
    close(r["outside_volume_mm3"], 7 * 12 * 12, 1e-3, "what lies outside")
    refused(d, "check_containment", "same occurrence", a=pod, b=pod)
    rid = add(d, "inside the aero box (T 8.2)", {
        "kind": "contained_in", "document": asm, "a": pod, "b": allowed},
        {"kind": "at_most", "value": 0})
    got = check(d, rid)["inside the aero box (T 8.2)"]
    expect(got["state"] == "fail", got)
    close(got["value"], 7.0, 1e-6, "contained_in reads the reach")
    d.call("set_occurrence_transform", id=pod,
           transform={"position": [-10, 0, 0]})
    expect(rows(d)["inside the aero box (T 8.2)"]["state"] == "stale",
           "the pod moved")
    got = check(d, rid)["inside the aero box (T 8.2)"]
    expect(got["state"] == "pass" and got["value"] == 0.0, got)
    nested_containment(d, asm, allowed)


def containment_off_frame(d, port, pod, allowed):
    """check_containment waits on a cancellable `containment` job, held by
    LOBOLE_TEST_INSERTION_MS so it is seen (docs/ui/long-operations.md
    #containment): another client is answered meanwhile, and a cancelled
    one is refused saying so. On the frame, a car's rear wing held the app
    for five minutes."""
    other = Client(port, timeout=60)
    for cancel in (False, True):
        out = {}

        def go():
            try:
                out["answer"] = d.call("check_containment", a=pod, b=allowed)
            except RuntimeError as e:
                out["error"] = str(e)

        worker = threading.Thread(target=go)
        worker.start()
        job, deadline = None, time.time() + 30
        while job is None:
            job = next((j for j in other.call("background_jobs")["jobs"]
                        if j["kind"] == "containment"), None)
            if job is None:
                expect(worker.is_alive() and time.time() < deadline,
                       f"no containment job while the call waited: {out}")
                time.sleep(0.02)
        expect(job["cancellable"] is True, f"it can be cancelled: {job}")
        if cancel:
            other.call("cancel_background_job", kind="containment")
        worker.join(60)
        expect(not worker.is_alive(), "check_containment never answered")
        if cancel:
            expect("cancelled" in out.get("error", ""),
                   f"a cancelled check_containment says so: {out}")
        else:
            close(out["answer"]["protrusion_mm"], 7.0, 1e-6,
                  "the reach, answered off the frame")
    other.close()


def nested_containment(d, asm, allowed):
    """A leaf of a sub-assembly held inside a zone of the top level, named
    by its id chain (docs/requirements/README.md#pairs-of-occurrences)."""
    d.call("add_assembly", name="pod unit")
    d.call("set_active_part", name="pod unit")
    unit_box = d.call("add_occurrence", part="aero box", fixed=True,
                      transform={"position": [0, 300, 0]})["id"]
    leaf = d.call("add_occurrence", part="pod", name="inner pod",
                  transform={"position": [0, 0, 0]})["id"]
    d.call("set_active_part", part=asm)
    # The unit's own box stands 300 mm off, so only its pod can be inside.
    unit = d.call("add_occurrence", part="pod unit",
                  transform={"position": [0, 0, 0]})["id"]
    chain = f"{unit}/{leaf}"
    r = d.call("check_containment", a=chain, b=allowed)
    close(r["protrusion_mm"], 7.0, 1e-6, "the inner pod's reach")
    r = d.call("check_containment", a="pod unit/inner pod", b=allowed)
    close(r["protrusion_mm"], 7.0, 1e-6, "the inner pod's reach, by names")
    refused(d, "check_containment", "inside", a=chain, b=unit)
    refused(d, "add_requirement", "ids, not names", name="by names",
            measure={"kind": "contained_in", "document": asm,
                     "a": "pod unit/inner pod", "b": allowed},
            bound={"kind": "at_most", "value": 0})
    refused(d, "add_requirement", "overlap", name="nested",
            measure={"kind": "contained_in", "document": asm,
                     "a": chain, "b": unit},
            bound={"kind": "at_most", "value": 0})
    name = "inner pod inside the aero box"
    rid = add(d, name, {"kind": "contained_in", "document": asm,
                        "a": chain, "b": allowed},
              {"kind": "at_most", "value": 0})
    got = check(d, rid)[name]
    expect(got["state"] == "fail", got)
    close(got["value"], 7.0, 1e-6, "contained_in reads the inner reach")
    # The leaf moved inside its sub-assembly: the answer is stale, then
    # passes.
    d.call("set_active_part", name="pod unit")
    d.call("set_occurrence_transform", id=leaf,
           transform={"position": [-10, 0, 0]})
    d.call("set_active_part", part=asm)
    expect(rows(d)[name]["state"] == "stale", "the inner pod moved")
    got = check(d, rid)[name]
    expect(got["state"] == "pass" and got["value"] == 0.0, got)
    # A clearance between two leaves of the unit: the pod's top face at
    # y = 32 to the unit's own box at y = 300.
    cid = add(d, "inner pod clear of the unit's box",
              {"kind": "clearance", "document": asm, "a": chain,
               "b": f"{unit}/{unit_box}", "mode": "exact"},
              {"kind": "at_least", "value": 250})
    got = check(d, cid)["inner pod clear of the unit's box"]
    expect(got["state"] == "pass", got)
    close(got["value"], 268.0, 1e-3, "the gap between two inner leaves")
    # A step that is gone leaves it unverifiable, never a pass.
    d.call("set_active_part", name="pod unit")
    d.call("remove_occurrence", id=leaf)
    d.call("set_active_part", part=asm)
    row = rows(d)[name]
    expect(row["state"] == "unresolved" and "gone" in str(row), row)


def seals(d):
    """A `seal` requirement read off what check_seal finds
    (docs/requirements/README.md, "A seal"): a gasket ring pressed flat on a
    plate closes all the way round, as wide as the ring's wall; lifted clear
    of it nothing touches, which reads 0 with the reason in `detail.why` --
    the detail's other shape, read back strictly from the measure's own
    answer."""
    d.call("add_part", name="seat plate")
    box(d, (-30, -30, 0), (60, 60, 5), "Seat")
    d.call("add_part", name="gasket")
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Ring",
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "circle", "center": [0, 0], "radius": 20},
                     {"type": "circle", "center": [0, 0], "radius": 16}]})
    d.call("add_feature", feature={
        "type": "Extrude", "name": "Gasket", "sketch_id": sk["id"],
        "distance": 3.0, "mode": "new_body"})
    d.call("add_assembly", name="lid")
    asm = next(p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "lid")
    d.call("set_active_part", part=asm)
    seat = d.call("add_occurrence", part="seat plate", fixed=True)["id"]
    ring = d.call("add_occurrence", part="gasket", name="gasket",
                  transform={"position": [0, 0, 5]})["id"]
    name = "the gasket seals the plate"
    rid = add(d, name, {"kind": "seal", "document": asm, "a": ring,
                        "b": seat}, {"kind": "at_least", "value": 3})
    got = check(d, rid)[name]
    det = got["detail"]
    expect(got["state"] == "pass" and det["sealed"] and "why" not in det,
           got)
    close(got["value"], 4.0, 1e-3, "the ring's wall is the seal's width")
    close(det["rings"][0]["least_width_mm"], 4.0, 1e-3, "and its ring's")
    # Lifted 2 mm off the plate: nothing touches, so there is no seal --
    # a reading of 0 and why, never a pass.
    d.call("set_occurrence_transform", id=ring,
           transform={"position": [0, 0, 7]})
    expect(rows(d)[name]["state"] == "stale", "the gasket moved")
    got = check(d, rid)[name]
    det = got["detail"]
    expect(got["state"] == "fail" and got["value"] == 0.0
           and det["sealed"] is False and det["least_width_mm"] == 0.0
           and det["why"], f"nothing touching is no seal, saying why: {got}")
    expect(set(det) == {"sealed", "least_width_mm", "why"},
           f"the none-found shape, and only it: {det}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    # Holds each containment job before it computes (tests only), so the
    # smoke sees one running off the frame.
    env["LOBOLE_TEST_INSERTION_MS"] = "500"
    with launch(binary, env=env) as app:
        d = Client(app.port, timeout=300)
        motion_values(d, app)
        d.call("new_project")
        edge_radius(d)
        containment(d, app.port)
        d.call("new_project")
        seals(d)
    print("geometry_requirements_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
