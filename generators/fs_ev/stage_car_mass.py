# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's numbers: mass, centre, inertia, splits, tilt, clearance.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_mass'

Opens car_joints' project and reads the app's mass budget: the totals of
`Car` (without the driver) and `Car with driver`, with their centres and
inertias, `Car`'s mass groups (the systems' rows, `ungrouped` beside them)
and mass items (each corner's planetary, the accumulator's allowance for
what is not modelled), the driver as a selection of `Car with driver`, and
the mass requirements car_joints stated (the targets); then the weight
splits, the tilt criterion (fs_tilt) and the ground clearance. Saves
nothing: its receipt is its output, and car_dynamics, car_present,
equipment and the car's receipt read it.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_spec as S               # noqa: E402

WITH_DRIVER = CS.WITH_DRIVER


def _mass_row(row):
    """A total, group or selection of mass_properties as the receipt
    carries it: kg, mm, the inertia about its own centre in kg m^2."""
    if row.get("mass_g") is None or row.get("inertia_g_mm2") is None:
        raise SystemExit(f"the app's mass is unknown: "
                         f"{row.get('unknown') or row.get('inertia_why')}")
    I = np.array(row["inertia_g_mm2"], float) * 1e-3     # kg mm^2
    return {"mass_kg": round(row["mass_g"] / 1000.0, 2),
            "cog_mm": [round(v, 1) for v in row["center_of_mass_mm"]],
            "inertia_about_cog_kg_m2": {
                "roll_xx": round(I[0, 0] * 1e-6, 2),
                "pitch_yy": round(I[1, 1] * 1e-6, 2),
                "yaw_zz": round(I[2, 2] * 1e-6, 2),
                "full_kg_mm2": I.round(0).tolist()},
            "by_source_kg": {k: round(v / 1000.0, 3) for k, v in
                             (row.get("by_source") or {}).items()}}


def _group_row(g):
    return {"mass_kg": round(g["mass_g"] / 1000.0, 2),
            "bought_kg": round((g.get("bought_g") or 0.0) / 1000.0, 2),
            "made_kg": round((g.get("made_g") or 0.0) / 1000.0, 2),
            "parts": g.get("leaves"), "items": g.get("items"),
            "cog_mm": [round(v, 1) for v in g["center_of_mass_mm"]]}


def measure(d, data):
    """The car's mass, centre and inertia, its groups and items: the app's
    `mass_properties` of `Car` and of `Car with driver` (the driver a
    selection of it). Returns the leaves' rows (part, bodies) the tilt
    places its fluids by."""
    parts = {p["id"]: p["name"] for p in d.call("list_parts")["parts"]}
    car = d.call("mass_properties", part="Car")
    driver = CS.occurrence_ids(d, WITH_DRIVER)["Driver"]
    wd = d.call("mass_properties", part=WITH_DRIVER,
                occurrences=[driver])
    res = {"without_driver": _mass_row(car["total"]),
           "with_driver": _mass_row(wd["total"])}
    if not car.get("groups"):
        raise SystemExit("`Car` has no mass groups (car_joints states them)")
    by = {g["name"]: _group_row(g) for g in car["groups"]}
    by["ungrouped"] = _group_row(car["ungrouped"])
    by["driver"] = _group_row(wd["selection"])
    res["by_system"] = by
    res["items"] = [{k: it.get(k) for k in (
        "name", "mass_g", "basis", "note", "path", "center_of_mass_mm")}
        for it in car.get("items") or []]
    res["overridden_bodies"] = len(car["total"].get("overridden") or [])
    res["how"] = (
        "the app's mass_properties of `Car` (without the driver) and `Car "
        "with driver`: every correction of an envelope is a mass override or "
        "a part mass where the part is built (a bought part's from its "
        "source's catalogue mass), the planetaries and the allowance for "
        "what is not modelled are mass items, the systems' rows are `Car`'s "
        "mass groups and the driver a selection of `Car with driver`. Axes: "
        "x rearward, y left, z up; roll about x, pitch about y, yaw about "
        "z, all through the CoG")
    data["mass"] = res
    rows = []
    for o in wd.get("occurrences") or []:
        if o.get("mass_g"):
            rows.append({"part": parts.get(o["part_id"], ""),
                         "occurrence": o["name"],
                         "bodies": [[o["mass_g"] / 1000.0,
                                     np.array(o["center_of_mass_mm"])]]})
    return rows


def splits(data):
    """Static weight splits from the CoG with driver (rigid car on four
    contact patches at the wheel centres' x and the tracks' y)."""
    m = data["mass"]["with_driver"]
    x, y, z = m["cog_mm"]
    wb = S.WHEELBASE_MM
    front = (wb - x) / wb
    t = S.TRACK_F_MM + (S.TRACK_R_MM - S.TRACK_F_MM) * x / wb
    left = 0.5 + y / t
    lo, hi = S.TARGET["front_weight_pct"]
    data["splits"] = {
        "front_pct": round(100 * front, 2), "rear_pct": round(100 * (1 - front),
                                                              2),
        "left_pct": round(100 * left, 2), "right_pct": round(100 * (1 - left),
                                                             2),
        "how": "front = (wheelbase - x_cog) / wheelbase; left = 0.5 + "
        "y_cog / track at the CoG's x (tracks interpolated front to rear)",
        "target_front_pct": [lo, hi],
        "front_in_target": bool(lo <= 100 * front <= hi)}


def lowest_points(d):
    """Every body's lowest point in `Car` (the driver is not in it): its
    measured box (mass_properties of its part) through its leaf's
    placement, the corners of a turned box taken (conservative for a
    turned body, exact for the frame, the floor and the wings, which are
    not). [(z, "path [body]")], the tires left out."""
    import fs_tree as TR
    parts = d.call("list_parts")["parts"]
    by_id = {p["id"]: p["name"] for p in parts}
    kinds = {p["name"]: p["type"] for p in parts}
    refs = {p["name"] for p in parts if p.get("reference")}
    cache, low = {}, []
    for lf in TR.leaves(d, "Car", by_id, kinds):
        if lf["part"] in refs or lf["part"] == "tire":
            continue
        if lf["part"] not in cache:
            cache[lf["part"]] = d.call("mass_properties",
                                       part=lf["part"])["bodies"]
        for b in cache[lf["part"]]:
            lo_, hi_ = np.array(b["bbox_min"]), np.array(b["bbox_max"])
            corners = np.array([[x, y, z] for x in (lo_[0], hi_[0])
                                for y in (lo_[1], hi_[1])
                                for z in (lo_[2], hi_[2])])
            w = (lf["R"] @ corners.T).T + lf["p"]
            low.append((float(w[:, 2].min()),
                        "/".join(lf["path"] + (lf["occurrence"],))
                        + f" [{b.get('name', '')}]"))
    return low


def clearance(d, data):
    """The lowest point of every body but the tires, at static ride height
    with the driver (the suspension's static pose is the with-driver one;
    `lowest_points`)."""
    low = lowest_points(d)
    low.sort()
    import fs_hardpoints as H
    z0, who = low[0]
    # the frame stage's own `overruns` check lists the tube ends that stand
    # proud of their node (an uncoped end past the rail): metal the model
    # has, so the rule reads it; the floor as designed is the next one
    fr = S.read_stage_data("frame") or {}
    over = {o["member"] for o in fr.get("checks", {}).get("overruns", [])}
    designed = [(z, n) for z, n in low
                if not any(f"[{m}]" in n for m in over)]
    fw = [z for z, n in low if "/Front wing" in n]
    data["ground_clearance"] = {
        "lowest_non_tire_mm": round(z0, 1), "part": who,
        # the front wing's own lowest point (fs_dynamics' braking case)
        "front_wing_lowest_mm": round(min(fw), 1) if fw else None,
        "next": [(round(z, 1), n) for z, n in low[1:10]],
        "rule": "T 2.2.1: >= 30 mm static with driver, all but the tires",
        "pass": z0 >= S.GROUND_CLEARANCE_MIN_MM,
        "target_ride_height_mm": S.TARGET["ride_height_mm"],
        "ride_height_target_met": z0 >= S.TARGET["ride_height_mm"],
        "how": "each body's measured box (app mass_properties) placed by "
        "its occurrence; the tires excluded",
        "without_the_frame_overruns_mm": round(designed[0][0], 1),
        "without_the_frame_overruns_part": designed[0][1],
        "overruns_below_30_mm": sorted({n for z, n in low
                                        if z < S.GROUND_CLEARANCE_MIN_MM
                                        and any(f"[{m}]" in n
                                                for m in over)}),
        "overruns_in_frame_receipt": sorted(over),
        "how_overruns_are_read": "frame.json checks.overruns lists tube "
        "ends standing proud of their nodes; the number without them is "
        "beside the measured one, and the rule reads the measured one"}
    sh = {}
    for axle in ("front", "rear"):
        g = H.corner(axle, H.load()["solution"][axle])
        sh[axle] = {"wheel_centre_z_mm": round(float(g["WC"][2]), 1)}
    data["ride_height"] = {
        "static_with_driver": sh,
        "frame_lower_rail_underside_mm": S.FRAME_FLOOR_Z - 12.7,
        "fs_hardpoints_ride_height_mm": getattr(H, "RIDE_HEIGHT_MM", None),
        "note": "the suspension's static pose is designed at the car's "
        "target with driver (fs_hardpoints.CAR_KG); with no springs in the "
        "app the static pose does not move with the measured mass"}


# the targets car_joints states as requirements (fs_car.mass_budget): the
# receipt's row, its unit and the scale from the requirement's value
BUDGET = (("car_mass", "car mass without driver (kg)", 1e-3),
          ("cog_height", "CoG height with driver (mm)", 1.0),
          ("cog_x", "CoG x with driver (mm; the front axle's share)", 1.0),
          ("frame_mass", "frame and what is welded to it (kg, its mass "
           "group)", 1e-3),
          ("accumulator_mass", "accumulator (kg, its mass group)", 1e-3))


def targets(d, data):
    """The car's targets: the mass budget's requirements as the app judged
    them (car_joints states and checks them), the clearance and the
    frame's stiffness beside them."""
    T_ = S.TARGET
    rows = []

    def row(name, value, target, ok, note=""):
        rows.append({"what": name, "value": value, "target": target,
                     "result": "pass" if ok else "miss", "note": note})
    ids = CS.data_of("car_joints")["budget"]
    # checked here, on the project as opened: a row car_joints checked
    # reads stale once the project is saved and opened again
    d.request("check_requirements", {"ids": list(ids.values())},
              timeout=600)
    reqs = {r["id"]: r for r in d.call("list_requirements")["requirements"]}
    for key, what, k in BUDGET:
        r = reqs[ids[key]]
        b = r["bound"]
        tgt = ([round(b["min"] * k, 2), round(b["max"] * k, 2)]
               if b["kind"] == "within" else
               f"{'<=' if b['kind'] == 'at_most' else '>='} "
               f"{round(b['value'] * k, 2)}")
        v = r.get("value")
        rows.append({"what": what,
                     "value": None if v is None else round(v * k, 2),
                     "target": tgt,
                     "result": {"pass": "pass", "fail": "miss"}.get(
                         r["state"], r["state"]),
                     "note": f"requirement {r['id']} ({r['name']}): "
                     f"{r.get('source', '')}"})
    sp = data["splits"]
    row("front weight with driver (%)", sp["front_pct"],
        T_["front_weight_pct"], sp["front_in_target"])
    gc = data["ground_clearance"]
    row("lowest non-tire point (mm)", gc["lowest_non_tire_mm"],
        f">= {T_['ride_height_mm']}", gc["ride_height_target_met"],
        gc["part"])
    fr = S.read_stage_data("frame") or {}
    tor = (fr.get("torsion") or {}).get("stiffness_nm_per_deg")
    if tor is None:
        # the frame's beam study not run on this frame (studies off)
        rows.append({"what": "torsional stiffness (Nm/deg, frame receipt, "
                     "app beam study)", "value": None,
                     "target": f">= {T_['torsional_stiffness_nm_per_deg']}",
                     "result": (fr.get("torsion") or {}).get(
                         "state", "unchecked"),
                     "note": "the frame's beam study was not run"})
    else:
        row("torsional stiffness (Nm/deg, frame receipt, app beam study)",
            round(tor), f">= {T_['torsional_stiffness_nm_per_deg']}",
            tor >= T_["torsional_stiffness_nm_per_deg"],
            fr["torsion"].get("source", ""))
    data["targets"] = rows


def main():
    st = CS.context("car_mass")
    d = CS.client(st)
    data = {}
    with st.step("open the car"):
        CS.open_saved(st, "car_joints")
        data["read_project"] = CS.project_hash(d)
    with st.step("mass, CoG, inertia"):
        rows = measure(d, data)
        splits(data)
        # T 2.9.3 / IN 7: the tallest driver, the fluids full, the roll the
        # springs, bars and tires allow (fs_tilt)
        import fs_tilt
        data["tilt"] = fs_tilt.tilt(data["mass"], rows)
        data["rules"] = [data["tilt"].pop("rule_row")]
        # and its vents: each vented volume's vent over its fluid at the
        # table's angle plus the body's roll (fs_tilt.vents)
        import fs_car as K
        data["tilt_vents"] = fs_tilt.vents(
            K.systems_design()["vents"], data["tilt"]["at_deg"],
            data["tilt"]["body_roll_deg"])
        data["rules"].append(data["tilt_vents"].pop("rule_row"))
    with st.step("ground clearance"):
        clearance(d, data)
    targets(d, data)
    CS.finish(st, data)


if __name__ == "__main__":
    main()
