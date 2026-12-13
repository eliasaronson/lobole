# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's numbers: mass, centre, inertia, splits, tilt, clearance.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_mass'

Weighs the planetary in corner.lob, then opens car_joints' project and
asks the app for the mass with and without the driver, the centre of mass,
the weight splits at static ride height and the inertia (the app's totals
of `Car` and `Car with driver`, the planetaries added as point masses),
then the tilt criterion (fs_tilt), the ground clearance and the car's
targets. Saves nothing: its receipt is its output, and car_dynamics,
car_present, equipment and the car's receipt read it.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_car_mass as KM          # noqa: E402
import fs_spec as S               # noqa: E402

WITH_DRIVER = CS.WITH_DRIVER


def gearbox_masses(d, out_dir):
    """The planetary (corner.lob, not placed in the car: the corner stage
    models it in its own project) weighed per corner."""
    d.call("open_project", path=os.path.join(out_dir, "corner.lob"))
    rows = {}
    occ = d.call("list_parts")["parts"]
    names = [p["name"] for p in occ]
    for nm in ("sun", "planet", "ring", "carrier"):
        if nm not in names:
            continue
        with S.probe_muted(d):
            try:
                mp = d.call("mass_properties", part=nm)
            except Exception as e:     # noqa: BLE001 - a receipt row
                rows[nm] = {"mass_g": 0.0, "volume_mm3": 0.0,
                            "note": f"not weighed: {e}"}
                continue
        t = mp["total"]
        rows[nm] = {"mass_g": t.get("mass_g"), "volume_mm3": t["volume_mm3"],
                    "material": sorted({b.get("material") for b in
                                        mp["bodies"]})}
    d.call("set_active_part", part="gearbox")
    lo = d.call("list_occurrences")["occurrences"]
    count = {}
    for o in lo:
        pn = [p["name"] for p in occ if p["id"] == o["part_id"]]
        if pn:
            count[pn[0]] = count.get(pn[0], 0) + 1
    kg = 0.0
    for nm, r in rows.items():
        m = r["mass_g"] if r["mass_g"] is not None else r["volume_mm3"] \
            * 7850e-6
        r["count"] = count.get(nm, 1)
        r["mass_kg_each"] = round(m / 1000.0, 3)
        kg += r["count"] * m / 1000.0
    return {"parts": rows, "kg_per_corner": round(kg, 3),
            "source": "scratch/fs_ev/corner.lob 'gearbox' (app mass, "
                      "steel where the part has no material)"}


def _about(M, cg, I_cg):
    """An inertia about the centre of mass moved to the car's origin."""
    cg = np.asarray(cg, float)
    return I_cg + M * ((cg @ cg) * np.eye(3) - np.outer(cg, cg))


def _point(M, cg, I_cg, m, c):
    """(M, cg, I about cg) with a point mass m at c added (kg, mm)."""
    c = np.asarray(c, float)
    M2 = M + m
    cg2 = (M * np.asarray(cg, float) + m * c) / M2
    I = _about(M, np.asarray(cg) - cg2, I_cg) + _about(m, c - cg2,
                                                       np.zeros((3, 3)))
    return M2, cg2, I


def _app_total(d, asm):
    """The app's own total of an assembly: kg, mm, kg mm^2 about it."""
    d.call("set_active_part", part=asm)
    mp = d.call("mass_properties")
    tot = mp["total"]
    if tot.get("mass_g") is None or tot.get("inertia_g_mm2") is None:
        raise SystemExit(f"{asm}: the app's mass is unknown "
                         f"({tot.get('inertia_why') or tot})")
    return (tot["mass_g"] / 1000.0, np.array(tot["center_of_mass_mm"],
                                             float),
            np.array(tot["inertia_g_mm2"], float) * 1e-3, mp)


def _mass_row(M, cg, I):
    return {"mass_kg": round(M, 2),
            "cog_mm": [round(v, 1) for v in cg],
            "inertia_about_cog_kg_m2": {
                "roll_xx": round(I[0, 0] * 1e-6, 2),
                "pitch_yy": round(I[1, 1] * 1e-6, 2),
                "yaw_zz": round(I[2, 2] * 1e-6, 2),
                "full_kg_mm2": I.round(0).tolist()}}


def measure(d, data):
    """The car's mass, centre and inertia: the app's own totals of `Car`
    and `Car with driver` (every correction a mass override where the
    part is built), plus the planetaries' point masses. The leaves are
    walked here only for the budget's rows and the clearance."""
    ids = d.call("list_parts")["parts"]
    by_id = {p["id"]: p["name"] for p in ids}
    kinds = {p["name"]: p["type"] for p in ids}
    lv = KM.leaves(d, "Car", by_id, kinds)
    # the driver, placed beside the car in `Car with driver`
    lv += [lf for lf in KM.leaves(d, WITH_DRIVER, by_id, kinds)
           if not lf["path"] and lf["occurrence"] == "Driver"]
    # a reference part (the Skeleton) is no matter: the app weighs it
    # nothing and refuses to be asked
    refs = {p["name"] for p in ids if p.get("reference")}
    lv = [lf for lf in lv if lf["part"] not in refs]
    cache = {}
    rows = []
    for lf in lv:
        mp = KM.body_rows(d, lf["part"], cache)
        br = []
        for b in mp["bodies"]:
            # the body's volume inertia per volume is the radius of
            # gyration tensor (mm^2) any mass scales
            br.append([(b.get("mass_g") or 0.0) / 1000.0,
                       np.array(b["center_of_mass_mm"], float),
                       np.array(b["inertia"], float) / b["volume_mm3"],
                       b.get("mass_source") or "no material"])
        lf["bodies"] = KM.world_bodies(lf, br)
        lf["low"] = []
        for b in mp["bodies"]:
            lo_, hi_ = np.array(b["bbox_min"]), np.array(b["bbox_max"])
            corners = np.array([[x, y, z] for x in (lo_[0], hi_[0])
                                for y in (lo_[1], hi_[1])
                                for z in (lo_[2], hi_[2])])
            w = (lf["R"] @ corners.T).T + lf["p"]
            lf["low"].append((float(w[:, 2].min()), b.get("name", "")))
            bx = (w.min(axis=0), w.max(axis=0))
            lf["box"] = bx if "box" not in lf else (
                np.minimum(lf["box"][0], bx[0]), np.maximum(lf["box"][1],
                                                            bx[1]))
        lf["system"] = KM.system_of(lf)
        lf["mass_kg"] = sum(r[0] for r in br)
        rows.append(lf)
    # the planetary: a point mass at each wheel centre (not placed)
    import fs_hardpoints as H
    gb = data["gearbox"]["kg_per_corner"]
    planets = []
    for axle in ("front", "rear"):
        wc = H.corner(axle, H.load()["solution"][axle])["WC"]
        for sgn, sd in ((1, "L"), (-1, "R")):
            c = np.array([wc[0], sgn * wc[1], wc[2]], float)
            planets.append(c)
            rows.append({"occurrence": f"gearbox {axle[0].upper()}{sd}",
                         "part": "planetary (corner.lob, as a point mass)",
                         "path": ("susp_" + axle,), "system": "corners",
                         "bodies": [[gb, c, np.zeros((3, 3)),
                                     "corner.lob app mass"]],
                         "mass_kg": gb})
    res = {}
    for label, asm, keep in (
            ("without_driver", "Car", lambda r: r["system"] != "driver"),
            ("with_driver", WITH_DRIVER, lambda r: True)):
        M, cg, I, mp = _app_total(d, asm)
        res.setdefault("app_total", {})[label] = {
            "assembly": asm, "mass_kg": round(M, 2),
            "cog_mm": [round(v, 1) for v in cg],
            "overridden_bodies": len(mp["total"].get("overridden") or []),
            "bbox_mm": mp.get("bbox_mm")}
        for c in planets:
            M, cg, I = _point(M, cg, I, gb, c)
        res[label] = _mass_row(M, cg, I)
        # the cross-check: the same leaves' body rows placed by the walk
        # above and combined here must be the app's total
        Mc, cgc, Ic = KM.mass_model([r for r in rows if keep(r)])
        res[label]["client_check"] = {
            "mass_kg": round(Mc, 2), "cog_mm": [round(v, 1) for v in cgc],
            "worst_inertia_diff_pct": round(100.0 * max(
                abs(Ic[i, i] - I[i, i]) / I[i, i] for i in range(3)), 3)}
    res["how"] = (
        "the app's mass_properties totals of `Car` and `Car with driver` "
        "(every correction of an envelope is a mass override where the part "
        "is built: the motors', the cells', the seat's and the panels' "
        "layups, the wings' laid-up mass, the driver's segments), plus the "
        "planetaries as point masses at the wheel centres; `client_check` "
        "combines the leaves' body rows here, which must agree. Axes: x "
        "rearward, y left, z up; roll about x, pitch about y, yaw about z, "
        "all through the CoG")
    res["unweighed_parts"] = sorted({r["part"] for r in rows
                                     for b in r["bodies"]
                                     if b[3] == "no material"})
    # per system
    budget = {}
    for r in rows:
        s = r["system"]
        b = budget.setdefault(s, {"mass_kg": 0.0, "bought_kg": 0.0,
                                  "parts": 0})
        b["mass_kg"] += r["mass_kg"]
        b.setdefault("_mom", np.zeros(3))
        for m_, c_, _, _ in r["bodies"]:
            b["_mom"] = b["_mom"] + m_ * c_
        b["parts"] += 1
        if KM.is_bought(r["part"], r.get("system")):
            b["bought_kg"] += r["mass_kg"]
    for b in budget.values():
        b["cog_mm"] = [round(v, 1) for v in b.pop("_mom") / max(
            b["mass_kg"], 1e-9)]
        for k in ("mass_kg", "bought_kg"):
            b[k] = round(b[k], 2)
    res["by_system"] = budget
    res["overrides"] = sorted({(r["part"], br[3]) for r in rows
                               for br in r["bodies"]
                               if br[3] not in ("material",)})
    allowance = sum(KM.NOT_MODELLED_KG.values())
    res["not_modelled_allowance_kg"] = dict(KM.NOT_MODELLED_KG,
                                            total=allowance)
    res["estimated_complete_without_driver_kg"] = round(
        res["without_driver"]["mass_kg"] + allowance, 1)
    data["mass"] = res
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


def clearance(data, rows):
    """The lowest point of every body but the tires, at static ride height
    with the driver (the suspension's static pose is the with-driver one):
    each body's measured box (mass_properties) through its occurrence's
    placement, the corners of a turned box taken (conservative for a turned
    body, exact for the frame, the floor and the wings, which are not)."""
    low = []
    for lf in rows:
        for z, bn in lf.get("low", []):
            if lf["part"] == "tire":
                continue
            if lf["system"] == "driver":
                continue
            low.append((z, "/".join(lf["path"] + (lf["occurrence"],))
                        + f" [{bn}]"))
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


def targets(data):
    m = data["mass"]
    T_ = S.TARGET
    rows = []

    def row(name, value, target, ok, note=""):
        rows.append({"what": name, "value": value, "target": target,
                     "result": "pass" if ok else "miss", "note": note})
    mm = m["without_driver"]["mass_kg"]
    row("car mass without driver, as modelled (kg)", mm,
        f"<= {T_['car_mass_kg']}", mm <= T_["car_mass_kg"],
        "the modelled parts only")
    est = m["estimated_complete_without_driver_kg"]
    row("car mass without driver, with the not-modelled allowance (kg)",
        est, f"<= {T_['car_mass_kg']}", est <= T_["car_mass_kg"],
        "allowance = generator estimates (fs_car.NOT_MODELLED_KG)")
    h = m["with_driver"]["cog_mm"][2]
    row("CoG height with driver (mm)", h, f"<= {T_['cog_height_mm']}",
        h <= T_["cog_height_mm"])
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
    fk = fr["mass"]["frame_with_tabs_kg"]
    row("frame mass (kg, frame receipt)", fk, f"<= {T_['frame_mass_kg']}",
        fk <= T_["frame_mass_kg"])
    data["targets"] = rows


def main():
    st = CS.context("car_mass")
    d = CS.client(st)
    data = {}
    with st.step("gearbox masses (corner.lob)"):
        data["gearbox"] = gearbox_masses(d, str(st.out))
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
    with st.step("ground clearance"):
        clearance(data, rows)
    targets(data)
    CS.finish(st, data)


if __name__ == "__main__":
    main()
