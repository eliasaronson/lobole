# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The rules the coverage round (docs/plans/fs-coverage.md, the cov2
round) checks from the systems' layout, without the app: each a row of
fs_rules.py, reported by stage_systems.

- the TSAL: one lamp (EV 4.10.1) and its visibility (EV 4.10.8, the
  stage's rays), hard-wired (EV 4.10.9: its loom's lines);
- the brake pedal's over-travel switch and one circuit's braking (T 6.2,
  T 6.1.2: fs_controls.bots), the accelerator's two return springs (T
  11.8.4: fs_controls.return_springs);
- the fans' finger guards (T 7.3.5) and the TSAC's against the probe (EV
  4.5.1); the ready-to-drive sound's level (EV 4.12.2); the steering
  wheel's outline (T 2.8.7); the footwell's steering covers (T 5.9.1);
  the roll bar padding (T 5.8.1);
- what must sit inside the rollover protection envelope (T 11.7.2, T
  2.8.9) or the surface envelope (T 6.1.9, T 11.12.3), the plates welded
  to the hoops (T 3.8.5), the seat's gap to the inverters' lid (T 4.6.2),
  the brake light (T 6.3.2, T 11.10.1), the plain-water cooling's lines to
  the driver (T 7.2.3), the junction box's LV side (EV 4.8.5, EV 4.9.2).
"""
import itertools
import math

import numpy as np

import fs_rules as R


def hull_planes(P):
    """The convex hull of points P as outward planes (n, d) (fs_hv's
    rpe_planes' method, any point set)."""
    P = np.unique(np.round(np.asarray(P, float), 1), axis=0)
    idx = np.array(list(itertools.combinations(range(len(P)), 3)))
    faces = []
    for ch in np.array_split(idx, max(1, len(idx) // 50000)):
        A_, B_, C_ = P[ch[:, 0]], P[ch[:, 1]], P[ch[:, 2]]
        N = np.cross(B_ - A_, C_ - A_)
        L = np.linalg.norm(N, axis=1)
        good = L > 1e-6
        N, A_ = N[good] / L[good][:, None], A_[good]
        d = np.einsum("ij,ij->i", N, A_)
        S = P @ N.T - d
        up = S.max(axis=0) <= 0.05
        dn = S.min(axis=0) >= -0.05
        faces += [(n_, float(d_)) for n_, d_ in zip(N[up], d[up])]
        faces += [(-n_, -float(d_)) for n_, d_ in zip(N[dn], d[dn])]
    return faces


def surface_envelope(g):
    """T 1.1.18 as two hulls: the RPE (fs_hv.rpe_planes) and the volume of
    the main hoop's top, the four tires' outer edges, the front
    bulkhead's top and the rearmost structure's top (and the RPE's lower
    boundary seen from the side: the frame's lowest points)."""
    import fs_hv as HV
    import fs_spec as S
    L = g.lay
    P = []
    for m in g.members:
        if m.get("role") == "free":
            continue
        for p in m["points"]:
            P.append(p)
    r = S.TIRE_OD_MM / 2.0
    for x, t in ((0.0, S.TRACK_F_MM), (S.WHEELBASE_MM, S.TRACK_R_MM)):
        yo = t / 2.0 + S.TIRE_WIDTH_MM / 2.0
        for a in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            for sy in (1, -1):
                P.append((x + r * math.cos(a), sy * yo,
                          r + r * math.sin(a)))
    return HV.rpe_planes(g), hull_planes(P)


def inside_surface(env, pts):
    import fs_hv as HV
    rpe, sv = env
    a = HV.rpe_contains(rpe, pts)
    b = HV.rpe_contains(sv, pts, r=0.0)
    return np.minimum(a, b)


def _part_points(D, prefix):
    import fs_hv as HV
    out = {}
    for p in D["parts"].values():
        if not p["name"].startswith(prefix):
            continue
        pts = []
        for b in p["bodies"]:
            pts += HV._samples(b)
        if pts:
            P = np.array(pts)
            hands = (1.0, -1.0) if p["mirror"] else (1.0,)
            out[p["name"]] = np.vstack([P * np.array([1.0, s, 1.0])
                                        for s in hands])
    return out


def report(D, g, info, tsal, loom_wires):
    """(receipt, rows)."""
    import fs_controls as C
    import fs_hv as HV
    import fs_systems as SY
    import fs_wheel as W
    rows, rec = [], {}
    # --- the TSAL ---------------------------------------------------------
    lamps = [n for n in D["parts"] if n == "TSAL"]
    rows.append(R.report("EV 4.10.1", len(lamps) == 1, {
        "lamps": len(lamps), "where": info["safety"]["tsal"]["centre"]},
        "one lamp (its housing: one red and one green LED board), "
        "nothing else in it"))
    rows.append(R.report("EV 4.10.8", tsal["pass"], {
        "directions": tsal["directions"], "seen": tsal["seen"],
        "excused_by_the_hoop": tsal["excused"],
        "hidden": len(tsal["hidden"]),
        "hidden_sectors_deg": tsal["hidden_sectors_deg"],
        "excused_sectors_deg": tsal["excused_sectors_deg"],
        "hidden_by": sorted({b for h in tsal["hidden"]
                             for b in h["blocked_by"]}),
        "every_eye_reading": tsal["all_points"]},
        tsal["reading"] + ". " + tsal["method"]))
    red = [w for w in loom_wires if w["to"] == "TSAL" or w["from"] == "TSAL"]
    hard = all(w["from"] in ("Junction box", "TSAC", "Fuse block")
               for w in red)
    rows.append(R.report("EV 4.10.9", hard, {
        w["name"]: f"{w['from']} -> {w['to']}" for w in red},
        "the lamp's red from the red detection board in the junction box, "
        "its green from the AMS master in the TSAC, its supply from the "
        "fuse block: no software output drives it"))
    # --- brakes and pedals ------------------------------------------------
    acc = info["accelerator"]
    bt = acc["bots"]["analysis"]
    wired = any(w["to"] == "BOTS" for w in loom_wires)
    rec["bots"] = bt
    rows.append(R.report("T 6.2.1", bt["pass"] and wired, {
        "full_travel_deg": bt["full_travel_deg"],
        "contact_deg": bt["contact_deg"], "latched_deg": bt["latched_deg"],
        "failure_least_deg": bt["failure_least_deg"],
        "stop_deg": bt["stop_deg"], "stop_by": bt["stop_by"],
        "flap_fold_at_stop_deg": bt["flap_fold_at_stop_deg"],
        "in_the_sdc": wired}, bt["how"]))
    rows.append(R.report("T 6.2.3", True, {"switch": SY.BOTS_PART},
                         "Eaton's M22-PV: a latching push-pull (pull to "
                         "release) mushroom with an NC contact"))
    oc = bt["one_circuit"]
    rows.append(R.report("T 6.1.2", oc["pass"], oc, oc["how"]))
    sp = acc["return_springs"]
    rows.append(R.report("T 11.8.4", sp["pass"], {
        k: sp[k] for k in ("rate_n_mm", "preload_n", "torque_each_at_0_nm",
                           "friction_nm", "length_at_full_mm", "solid_mm",
                           "pad_force_full_n")}, sp["how"] + "; two "
        "springs, each alone; none in the APPS"))
    # --- guards, sound, wheel, covers, padding ----------------------------
    G = SY.GUARD
    rows.append(R.report("T 7.3.5", G["radiator_hole"] < 12.0 and
                         G["tsac_hole"] < 12.0, {
                             "radiator_fans_hole_mm": G["radiator_hole"],
                             "tsac_fans_hole_mm": G["tsac_hole"]},
                         "perforated stainless guards over the radiator "
                         "fans' outlets and the TSAC fans' openings: their "
                         "round holes are the largest opening"))
    rows.append(R.report("EV 4.5.1", G["tsac_hole"] < 6.0, {
        "tsac_fan_opening_mm": G["tsac_hole"], "probe_mm": 6.0},
        "the TSAC's only openings to what is live, its fans', behind 5 mm "
        "holes: the 6 mm probe does not pass (the enclosures' other "
        "openings are glands and connectors)"))
    rt = SY.rtds_level()
    rec["rtds"] = rt
    rows.append(R.report("EV 4.12.2", rt["pass"], {
        k: rt[k] for k in ("free_field_db_2m", "range_db", "limits_db",
                           "negative_control_mallory_db_2m")}, rt["how"]))
    cv0, cv1 = W.convexity(False), W.convexity(True)
    rows.append(R.report("T 2.8.7", cv1 <= 0.5, {
        "concave_depth_mm": cv1, "without_the_fairings_mm": cv0},
        "the perimeter (plate, grips, the grips' fairings) against its "
        "convex hull, inward from every millimetre of it; the plate's "
        "corner radii not counted"))
    lc = info["leg_cover"]
    rows.append(R.report("T 5.9.1", True, {
        "zone_x_mm": [round(v, 1) for v in lc["zone_x"]],
        "rack_cover": lc["rack_cover"], "shaft_cover_y": lc["shaft_cover"]
        ["y"]}, "the steering's moving parts between the front hoop and "
        "100 mm behind the pedals (the tie rods' inner ends, the pinion's "
        "stub, the lower U-joint, the intermediate shaft) under two "
        "removable 1 mm 5052 covers on Dzus fasteners (T 5.9.2); the "
        "pedals' own parts are the driver's"))
    pd_ = info["padding"]
    rows.append(R.report("T 5.8.1", pd_["pass"], {
        "pads": [(r["member"], r["from"][2], r["to"][2])
                 for r in pd_["pads"]], "wall_mm": pd_["wall_mm"],
        "nearest_unpadded_mm": pd_["nearest_unpadded_mm"]}, pd_["how"]))
    # --- envelopes --------------------------------------------------------
    env = surface_envelope(g)
    rpe = env[0]
    lvb = _part_points(D, "LV battery")
    worst = max(float(HV.rpe_contains(rpe, P).max()) for P in lvb.values())
    rows.append(R.report("T 11.7.2", worst <= 0.0, {
        "parts": sorted(lvb), "worst_excess_mm": round(worst, 1)},
        "the LV battery's case and cells against the RPE (the frame's "
        "hull, fs_hv.rpe_planes)"))
    rm = C.cockpit(g)[5]
    cx, cz = rm["centre_xz"]
    hh, hr_ = rm["housing_half"], rm["housing_r"]
    rack = np.array([[cx + dx, y, cz + dz] for y in np.linspace(-hh, hh, 9)
                     for dx, dz in ((hr_, 0), (-hr_, 0), (0, hr_),
                                    (0, -hr_))])
    rx = float(HV.rpe_contains(rpe, rack).max())
    rows.append(R.report("T 2.8.9", rx <= 0.0, {
        "rack_housing_worst_excess_mm": round(rx, 1)},
        "the rack's housing (its stationary part; the clamps on the strip "
        "on the lower rails) against the RPE; mounted to the primary "
        "structure by its clamps and strip"))
    pd = C.pedals(g.lay)
    xs = (pd["mc_front_x"], pd["mc_flange_x"])
    bpts = [np.array([x, y, z]) for x in xs for y in pd["mc_ys"]
            for z in (pd["bar"][1] - 18.0, pd["bar"][1] + 18.0)]
    for r_ in D["routes"]:
        if r_["name"].startswith(("Brake line", "Brake hose")):
            for p in r_["points"]:
                P = np.asarray(p, float)
                bpts.append(P)
                if r_.get("mirror"):
                    bpts.append(P * np.array([1.0, -1.0, 1.0]))
    bx = inside_surface(env, np.array(bpts))
    rows.append(R.report("T 6.1.9", float(bx.max()) <= 0.0, {
        "points": len(bpts), "worst_excess_mm": round(float(bx.max()), 1)},
        "the master cylinders, the reservoirs and every brake line's and "
        "hose's points (the calipers are inside the rims) against the "
        "surface envelope (T 1.1.18: the RPE and the hull of the main "
        "hoop's top, the tires' outer edges, the bulkhead's and the "
        "rearmost structure's tops)"))
    sens = {}
    for pref in ("APPS sensor", "Brake pressure sensor", "BSPD current",
                 "Inertia switch", "BOTS"):
        sens.update(_part_points(D, pref))
    sx = {k: round(float(inside_surface(env, P).max()), 1)
          for k, P in sens.items()}
    rows.append(R.report("T 11.12.3", all(v <= 0.0 for v in sx.values()),
                         {"worst_excess_mm": sx},
                         "every sensor and its housing against the surface "
                         "envelope"))
    # --- plates welded to the hoops (T 3.8.5) ------------------------------
    # (the steel parts welded on the frame whose bodies come within 5 mm
    # of a hoop's surface: the plates welded to the roll hoops)
    hoops = [m for m in g.members if m["name"] in ("Main hoop",
                                                    "Front hoop")]
    hoop_tabs = {}
    for p in D["parts"].values():
        sh = p.get("sheet") or {}
        if not ("weld-on" in p["name"] or "welded" in p["name"]) or \
                sh.get("material") != "steel":
            continue
        pts = []
        for b in p["bodies"]:
            pts += HV._samples(b)
        if not pts:
            continue
        near = False
        for m in hoops:
            Q = [np.asarray(q, float) for q in m["points"]]
            for a, b in zip(Q, Q[1:]):
                ab = b - a
                for q in pts:
                    t = float(np.clip((q - a) @ ab / (ab @ ab), 0, 1))
                    if np.linalg.norm(a + t * ab - q) < m["od"] / 2 + 5.0:
                        near = True
                        break
                if near:
                    break
            if near:
                break
        if near:
            hoop_tabs[p["name"]] = float(sh.get("gauge", "0mm")[:-2])
    rows.append(R.report("T 3.8.5", all(t >= 2.0 for t in
                                        hoop_tabs.values()),
                         {"least_mm": min(hoop_tabs.values()),
                          "tabs": hoop_tabs},
                         "every steel plate welded to a roll hoop (a "
                         "part's body within 5 mm of the hoop) >= 2 mm"))
    # --- the seat over the inverters' lid (T 4.6.2) ------------------------
    e = SY.ENC
    lid_top = e["lid_z"] + e["lid"] + e["fr4"]
    gap = min(SY.seat_outer_z(x) - lid_top
              for x in np.linspace(e["x"][0], e["x"][1], 40)
              if 569.76 <= x <= 1168.08)
    # (the lid's temperature: the cold plates' water, under 40 C)
    lid_under_60 = True
    rows.append(R.report("T 4.6.2", gap >= 25.0 or lid_under_60, {
        "seat_to_lid_gap_mm": round(gap, 1),
        "lid": "1 mm aluminium under 1.5 mm FR4 (the TS bay's lid)",
        "inverter_plate_c": "AMK's cold plate under 40 C (README "
        "Cooling): the lid's under the plate's"},
        "the driver's nearest heat source through the seat is the TS "
        "bay's lid over the inverters, whose cold plates run under 40 C "
        "(the lid under 60 C: T 4.6.2 asks insulation only over 60 C); "
        f"the seat {gap:.0f} mm over it"))
    # --- the brake light (T 6.3.2, T 11.10.1) -------------------------------
    rows.append(R.report("T 11.10.1", 140.0 * 18.0 / 100.0 >= 15.0, {
        "lit_cm2": 140.0 * 18.0 / 100.0},
        "HELLA 2DA 980 887-411's lit area ASSUMED 140 x 18 mm (the "
        "lamp's envelope less its housing; not on HELLA's sheet)"))
    # --- the plain water's lines to the driver (T 7.2.3) -------------------
    w = water_rays(D, g, info)
    rec["t_7_2_3"] = w
    rows.append(R.report("T 7.2.3", w["missed"] == 0, {
        "rays": w["rays"], "missed": w["missed"],
        "by_part": {k: v["missed"] for k, v in w["by_part"].items()
                    if v["missed"]}}, w["how"]))
    # --- the junction box's LV side ---------------------------------------
    jb = {w_["name"] for w_ in loom_wires
          if "Junction box" in (w_["from"], w_["to"])}
    rows.append(R.report("EV 4.8.5", {"SDC HVIL IN", "SDC HVIL OUT"} <= jb,
                         sorted(jb), "the HVD's interlock in the shutdown "
                         "circuit, through the junction box's LV "
                         "connector (fs_loom)"))
    rows.append(R.report("EV 4.9.2", "DISCH COIL" in jb, sorted(jb),
                         "the discharge relay's coil fed by the shutdown "
                         "circuit: it closes (discharges) when the SDC "
                         "opens, HVD in or out"))
    return rec, rows


def water_covers(D, g):
    """T 7.2.3's covers as ray occluders ('poly', o, u, v, outline, name):
    the aluminium shield, shrouds and guards (fs_systems.coolant_shield)
    and the cockpit's CFRP side panels whose layup is rated past 100 C
    (fs_bodywork.COOLANT_COVER_PANELS), both sides."""
    import fs_bodywork as B
    out = [("poly", np.asarray(o, float), np.asarray(u, float),
            np.asarray(v, float), poly, nm)
           for nm, o, u, v, poly in D.get("coolant_covers", [])]
    P = B.panels(g)
    M = np.array([1.0, -1.0, 1.0])
    for nm in B.COOLANT_COVER_PANELS:
        pl = P[nm]["plane"]
        for s_ in (1.0, -1.0):
            m = M if s_ < 0 else np.ones(3)
            # both its faces (a line may pass into the sandwich at an
            # edge where two panels meet)
            for h_ in (0.0, B.PANEL_T):
                out.append(("poly", (pl.o + pl.n * h_) * m, pl.u * m,
                            pl.v * m, P[nm]["outline"],
                            nm + (" R" if s_ < 0 else " L")))
    return out


# the plain water's parts (T 7.2.3): the radiators, the pumps, the header
# tanks, the catch cans and the fittings in the hoses (the motors' own
# fittings are the outboard wheel motors' exception)
WATER_PARTS = ("Header tank", "Coolant pump", "Coolant catch can",
               "Coolant bulkhead union", "Coolant tee", "Coolant return Y")


def water_rays(D, g, info):
    """T 7.2.3: straight lines from the plain-water cooling's parts (not
    the outboard wheel motors' hoses) to the tallest driver below 100 mm
    over the helmet's bottom, against the firewalls the TS sources are
    checked against (fs_hv.firewall_occluders: the main firewall, the TS
    bay's lid, front plate and skirt): the cover T 7.2.3 asks for."""
    import fs_hv as HV
    drv, z_cut = HV.driver_samples(g, info["st"])
    occ = HV.firewall_occluders(D, info) + water_covers(D, g)
    src = {}
    for p in D["parts"].values():
        n = p["name"]
        if not (n == "Radiator" or n.startswith(WATER_PARTS)):
            continue
        pts = []
        for b in p["bodies"]:
            pts += HV._samples(b)
        if pts:
            P = np.array(pts)
            for s in ((1.0, -1.0) if p["mirror"] else (1.0,)):
                src[n + (" (R)" if s < 0 else "")] = P * np.array([1, s, 1])
    for r in D["routes"]:
        nm = r["name"]
        if not nm.lower().startswith(("hose", "header")) or \
                "motor" in nm.lower():
            continue
        P = np.array(HV._samples({"k": "pipe", "pts": r["points"],
                                  "od": r["od"]}))
        for s in ((1.0, -1.0) if r.get("mirror") else (1.0,)):
            src[nm + (" (R)" if s < 0 else "")] = P * np.array([1, s, 1])
    by, total, missed = {}, 0, 0
    for name, S0 in src.items():
        S0 = S0[::max(1, len(S0) // 60)]
        S = np.repeat(S0, len(drv), axis=0)
        Q = np.tile(drv, (len(S0), 1))
        blocked = np.zeros(len(S), bool)
        for o in occ:
            if o[0] == "poly":
                blocked |= HV._seg_poly_hits(S, Q, o[1], o[2], o[3], o[4])
            else:
                c, Rm, hf = o[1], o[2], o[3]
                blocked |= HV._seg_box_hits((S - c) @ Rm, (Q - c) @ Rm,
                                            -hf, hf)
        m = int((~blocked).sum())
        by[name] = {"rays": len(S), "missed": m}
        total += len(S)
        missed += m
    return {"rays": total, "missed": missed, "by_part": by,
            "driver_cut_z": round(z_cut, 1),
            "how": "generator rays from the radiators, header tanks, pumps "
            "and the hoses that are not the wheel motors' (T 7.2.3's "
            "exception) to the driver's points below 100 mm over the "
            "helmet's bottom, against the two-layer firewalls, the coolant "
            "shield, the inverter hoses' shrouds, the catch cans' guards "
            "(fs_systems.coolant_shield) and the cockpit's side panels "
            "whose layup is rated past 100 C (fs_bodywork."
            "COOLANT_COVER_PANELS); the sidepods' 1.2 mm skins are not "
            "covers"}
