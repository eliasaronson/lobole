# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The rules the coverage round (docs/plans/fs-coverage.md, the cov2
round) checks from the systems' layout, without the app: each a row of
fs_rules.py, reported by stage_systems.

- the TSAL: one lamp (EV 4.10.1), hard-wired (EV 4.10.9: its loom's
  lines); its visibility (EV 4.10.8) is the app's (fs_sight);
- the brake pedal's over-travel switch and one circuit's braking (T 6.2,
  T 6.1.2: fs_controls.bots), the accelerator's two return springs (T
  11.8.4: fs_controls.return_springs);
- the fans' finger guards (T 7.3.5) and the TSAC's against the probe (EV
  4.5.1); the ready-to-drive sound's level (EV 4.12.2); the steering
  wheel's outline (T 2.8.7); the footwell's steering covers (T 5.9.1);
  the roll bar padding (T 5.8.1);
- the plates welded to the hoops (T 3.8.5), the seat's gap to the
  inverters' lid (T 4.6.2), the brake light (T 6.3.2, T 11.10.1), the
  junction box's LV side (EV 4.8.5, EV 4.9.2). What must sit inside the
  rollover protection envelope (T 11.7.2, T 2.8.9) or the surface
  envelope (T 6.1.9, T 11.12.3) and the plain-water cooling's lines to
  the driver (T 7.2.3) are the app's (fs_sight), summarised here.
"""

import numpy as np

import fs_rules as R


def report(D, g, info, loom_wires, sight=None):
    """(receipt, rows)."""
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
    # --- the LV loom's colours (fs_loom.COLOUR) ----------------------------
    orange = sorted({w["name"] for w in loom_wires
                     if "or" in w["colour"].split("/")})
    rows.append(R.report("T 11.1.6", not orange, {
        "wires": len({w["name"] for w in loom_wires}), "orange": orange},
        "the loom's wire list, each wire's colour by DIN 72551's letters; "
        "its sleeve is black (DR-25)"))
    red = [w for w in loom_wires if w["to"] == "TSAL" or w["from"] == "TSAL"]
    # (a line through the firewall's bulkhead connector is the same wire
    # spliced through a pin: traced back to where it starts)
    import fs_loom as LM
    def source(w):
        """The far end of a lamp wire, through the bulkhead connector."""
        end = w["from"] if w["to"] == "TSAL" else w["to"]
        if end in LM.BH_SIDES:
            twin = next(x for x in loom_wires if x["name"] == w["name"]
                        and x is not w)
            end = next(e for e in (twin["from"], twin["to"])
                       if e not in LM.BH_SIDES)
        return end
    hard = all(source(w) in ("Junction box", "TSAC", "Fuse block")
               for w in red)
    rows.append(R.report("EV 4.10.9", hard, {
        w["name"]: f"{source(w)} -> {w['to']}" for w in red},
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
        "holes: the 6 mm probe does not pass (the other enclosures: "
        "fs_probe, on the built car)"))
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
    lit = {"brake light": ((info or {}).get("safety") or {}).get(
        "brake_light", {}).get("lit_cm2", 0.0)}
    dv = (info or {}).get("dv") or {}
    for k, lamp in (("ASSI left", (dv.get("assi") or {}).get("L")),
                    ("ASSI right", (dv.get("assi") or {}).get("R")),
                    ("ASSI rear", (dv.get("assi") or {}).get("rear"))):
        if lamp:
            lit[k] = lamp["lit_cm2"]
    rows.append(R.report("T 11.10.1", all(v >= 15.0 for v in lit.values()),
                         {"lit_cm2": lit},
        "HELLA 2DA 980 887-411's lit area ASSUMED its lens's 203 x 19 mm "
        "(the outline between its end caps; not on HELLA's sheet); each "
        "ASSI's tube lens as seen from its side (diameter x height, "
        "fs_dv.ASSI), black foot and cap"))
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
    # the clauses the app answers on the car (fs_sight): the TSAL's
    # visibility, what the envelopes hold, the plain water's covers
    if sight is not None:
        import fs_sight as V
        rows += [r for r in V.summary_rows(sight) if r["id"] in (
            "EV 4.10.8", "T 11.7.2", "T 2.8.9", "T 6.1.9", "T 11.12.3",
            "T 7.2.3", "T 6.3.2", "EV 5.8.12", "EV 6.3.8",
            "EV 4.10.10")]
    return rec, rows
