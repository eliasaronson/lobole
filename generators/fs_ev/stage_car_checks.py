# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's checks: clash, wheels at lock x travel, BOM, fasteners, held.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_checks'

Opens car_joints' project (cache/car_joints.lob) and asks the app what the
car is checked on: the clash sweep (each confirmed overlap classed
touching, designed or TO RESOLVE), each corner over its travel at both
locks against the wings, the bodywork and the frame (T 2.8.3), the BOM and its nuts (T 10.2.1),
check_fasteners, and the mounting round's `attached` and `sourced`
requirements. Saves nothing (the configurations and evidence it adds stay
in the app). The app's answers to the clash sweep and the requirements are
memoized on the documents' input hashes (st.memo).
"""
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_rules as R              # noqa: E402

ROOT = CS.ROOT
WITH_DRIVER = CS.WITH_DRIVER

# Pairs that overlap BY DESIGN in this model: joint envelopes (a ball
# joint's housing in its clevis, a rod end on its stud, a damper's shaft in
# its body), parts that are bolted or sit on each other, and the driver body
# in the seat and on the pedals. Each is still listed with its volume.
DESIGNED = [
    (("damper_body_", "damper_shaft_"), "the damper's shaft inside its body "
     "(telescopic)"),
    # Öhlins' eyes (their STEP) are bored 15.97 / 15.98 for the spherical
    # bearing Öhlins presses in: the joint's GE 8 E (16.00) is that bearing
    (("damper_body_", "GE 8 E"), "the eye's spherical bearing pressed into "
     "Öhlins' eye (bore 15.97 on the 16.00 ring)"),
    (("damper_shaft_", "GE 8 E"), "the eye's spherical bearing pressed into "
     "Öhlins' eye (bore 15.98 on the 16.00 ring)"),
    (("Pedal box", "Master cylinder"), "the master cylinders bolted through "
     "the pedal box's front plate (envelopes)"),
    # (the driver's own occurrence, by its whole name: "Driver" as a
    # substring also matched `Driver safety, IA and jacking` and its
    # `Driver harness`, and passed the harness through the seat)
    (("=Driver", ""), "the driver body sits on the seat, holds the wheel "
     "and rests on the pedals: a stand-in mass, not a fit check"),
    (("TSAC box", "TSAC mounts"), "the brackets bolted to the container's "
     "walls"),
    # (the body panels' screws run in their panels' clearance holes, drilled
    # on the tabs' patterns: fs_bodywork.panel_pattern; the sweep checks them)
    (("ISO 7380 M5", "ISO 4032 M5"), "a body panel's screw in its weld nut"),
    (("GND measuring point socket", "GND measuring point lead"), "the GND "
     "lead's end soldered into the socket's solder cup"),
    (("P-clip", "hose "), "a coolant hose through its P-clip: the clip's "
     "rubber liner (the 0.6 mm between its band and the hose, not "
     "modelled) takes the hose's curve across the clip's width"),
    # (up to a cubic millimetre: a stand-off crossing a tube is not this)
    (("=Frame", "clip stand-off"), "a clip's stand-off welded on its tube, "
     "leaning with the line it holds: its foot's edge in the tube's wall, "
     "under the weld", 1.0),
    # AMK's STEP draws its cold plate's tapped holes at the tap drill
    # (dia 4.14): a screw in one overlaps its thread's depth
    (("AMK 2WD inverter", "ISO 4762 M5x12"), "a floor screw in the cold "
     "plate's M5 thread (AMK's file draws the hole at its tap drill)",
     65.0),
]

# the sweep's request: part of its memo's key
SWEEP = {"mode": "mesh", "confirm": "exact", "deadline_s": 500,
         "max_pairs": 20000}


def designed(a, b, volume_mm3=0.0):
    """Why a pair overlaps by design, or None. A key matches as a
    substring of the path; "=Name" matches a whole occurrence name in it;
    a row's third element, where it has one, is the most it may overlap
    (mm3)."""
    def hit(key, path):
        if key.startswith("="):
            return key[1:] in path.split("/")
        return key in path
    for row in DESIGNED:
        (x, y), why = row[0], row[1]
        if len(row) > 2 and volume_mm3 > row[2]:
            continue
        for p, q in ((a, b), (b, a)):
            if hit(x, p) and hit(y, q):
                return why
    return None


def _rel(path):
    return (os.path.relpath(path, ROOT)
            if os.path.abspath(path).startswith(ROOT + os.sep) else path)


def clash(d, data, st):
    """The whole car at static: the mesh sweep resolves every flagged unit
    pair to the leaf pairs that clash (`leaf_clashes`) and confirms each
    exactly on its own workers (`confirm: 'exact'`: the named pair's answer
    under `exact`, docs/inspect/README.md), so this is one call. Each
    confirmed overlap is classed: touching, designed (DESIGNED) or TO
    RESOLVE. The app's answer is memoized on the car's input hash and the
    request; the classing runs on it every time, so an edit to DESIGNED
    is never answered from a memo."""
    d.call("set_active_part", part="Car")

    def sweep():
        t = time.time()
        r = d.request("interference", dict(SWEEP), timeout=1800)
        return {"answer": r, "sweep_s": round(time.time() - t, 1)}

    got = st.memo("clash sweep", {"docs": st.hashes(documents=[
        CS.doc_id(d, "Car")]), "request": SWEEP}, sweep)
    r, sweep_s = got["answer"], got["sweep_s"]
    keep = {k: r.get(k) for k in r
            if k not in ("clashes", "pairs", "leaf_clashes")}
    flagged = [(c.get("a"), c.get("b")) for c in r.get("clashes") or []]
    leaf = r.get("leaf_clashes") or []
    exact = []
    for lc in leaf:
        a, b = lc.get("a"), lc.get("b")
        e = lc.get("exact")
        if e is None:
            exact.append({"a": a, "b": b, "error": "not confirmed (past "
                          "the deadline)"})
            continue
        if e.get("error"):
            exact.append({"a": a, "b": b, "error": e["error"]})
            continue
        if e.get("state") == "clear":
            continue
        why = designed(a, b, e.get("volume_mm3") or 0.0)
        exact.append({"a": a, "b": b, "ids": [lc.get("a_ref"),
                                               lc.get("b_ref")],
                      "state": e.get("state"),
                      "volume_mm3": round(e.get("volume_mm3") or 0.0, 1),
                      "centroid_mm": [round(v, 1) for v in
                                      (e.get("centroid_mm") or [])],
                      "class": ("touching" if e.get("state") == "touching"
                                else "designed" if why else "TO RESOLVE"),
                      "why": why})
    open_ = [x for x in exact if x.get("class") == "TO RESOLVE"
             or x.get("error")]
    data["clash"] = {
        "mode": "mesh sweep over every level of the tree, each flagged pair "
        "resolved to its clashing leaves and confirmed exactly by the sweep "
        "itself (confirm: exact)",
        "why": "one call: the leaf pairs and their exact booleans run on "
        "the sweep's workers, where one named call per pair paid a round "
        "trip and a cold mesh each",
        "sweep": keep, "sweep_s": sweep_s,
        "flagged_units": [list(x) for x in flagged],
        "leaf_clashes": len(leaf),
        "confirm": r.get("confirm"),
        "exact": exact,
        "to_resolve": len(open_),
        "designed": sum(1 for x in exact if x.get("class") == "designed"),
        "touching": sum(1 for x in exact if x.get("class") == "touching")}
    # a pair left to resolve fails the stage: the car is not done while two
    # of its parts want the same space
    if open_:
        st.fail("clash sweep", f"{len(open_)} pairs to resolve: " + "; ".join(
            f"{x['a']} / {x['b']} ({x.get('volume_mm3', x.get('error'))})"
            for x in open_[:6]))


def bom(d, data, out_dir):
    d.call("set_active_part", part="Car")
    path = os.path.join(out_dir, "fs_ev_bom.csv")
    r = d.call("export_bom", path=path)
    b = d.call("bom")
    data["bom"] = {"csv": _rel(path),
                   "rows": len(b.get("rows") or b.get("items") or []),
                   "warnings": b.get("warnings"),
                   "export": {k: v for k, v in r.items()
                              if k not in ("rows",)}}
    # the nuts by standard, for the record (T 10.2.1 and T 10.2.4 are read
    # from the screws as placed: `critical`)
    import csv
    nuts = {}
    with open(path) as fh:
        for row in csv.DictReader(fh):
            st_ = row.get("standard") or ""
            if st_ in ("iso4032", "iso7040", "iso7042", "asme_b18_2_2",
                       "asme_b18_16_6"):
                key = f"{row['designation']}"
                nuts[key] = nuts.get(key, 0) + int(float(row["quantity"]))
    data["nuts"] = nuts
    cb = cost_bom(path, os.path.join(out_dir, "fs_ev_cost_bom.csv"))
    data["cost_bom"] = dict(cb, csv=_rel(os.path.join(
        out_dir, "fs_ev_cost_bom.csv")))
    data["rules"].append(R.report("S 3.4.1", cb["pass"], {
        "rows": cb["rows"], "sorted": cb["sorted"],
        "complete": cb["complete"],
        "more_than_one_purchase": [f"{m['part']} ({m['match']})"
                                   for m in cb["multi"]],
        "combined_order_codes": len(cb["combined"]),
        "negative_controls_found": cb["negative_controls_found"]},
        "the cost BOM one purchase a row, sorted made then bought, by "
        "part: a model part that holds several purchases (a bearing pair, "
        "a set of clips, a pack's cells) written as its purchases, each "
        "its order code and count (ccbom_rows); no bought row counts more "
        "than one item in its name or order code (a run by the metre is "
        "one purchase); the negative controls ('the pair', 'two a motor', "
        "'(x 3)') are found",
        by="stage_car (BOM)"))


# S 3.4.1: a row of the cost BOM is one purchase. A bought part whose name
# or order code counts more than one item ("the pair", "two a motor", "two
# RH and two LH", "40 cells", "the set") is more than one purchase in one
# row; a run bought by the metre (a route: its `length_mm`) is one
# purchase of its length. Two order codes joined into one assembled item
# ("M22-PV + M22-A + M22-K01") are listed apart (`combined`): whether such
# a unit is one part of the CCBOM is the team's to define (S 3.4.3).
MULTI = re.compile(
    r"\bpairs?\b|\b(the|a) set\b|\bset of\b"
    r"|\b(two|three|four|five|six|eight|[2-9]) (a|per|each) \w+"
    r"|\b(two|three|four|[2-9]) (RH|LH|left|right)\b"
    r"|\b\d+ (cells|pieces|pcs|off)\b|\(x ?\d+\)|\bx ?[2-9] off\b",
    re.I)
COMBINED = re.compile(r"\s\+\s")


def purchases(rows):
    """The bought rows that are more than one purchase (`multi`), and the
    ones combining order codes (`combined`): {part, quantity, text,
    match}."""
    multi, combined = [], []
    for r in rows:
        if r.get("source") != "bought" or (r.get("length_mm") or "").strip():
            continue
        text = f"{r['part']} | {r.get('part_number') or ''}"
        m = MULTI.search(text)
        row = {"part": r["part"], "quantity": r["quantity"], "text": text}
        if m:
            multi.append(dict(row, match=m.group(0)))
        elif COMBINED.search(r.get("part_number") or ""):
            combined.append(row)
    return multi, combined


# the negative controls: each a row the check must find
PURCHASE_CONTROLS = (
    {"part": "Brake pressure sensor (TE XPM10)", "source": "bought",
     "quantity": "1", "part_number": "XPM10, the pair"},
    {"part": "Motor coolant fittings", "source": "bought", "quantity": "1",
     "part_number": "3/8 in hose tail: 90 deg elbows, two a motor"},
    {"part": "TS measuring point sockets (x 3)", "source": "bought",
     "quantity": "1", "part_number": "SLB4-F/N-X"},
)


# S 3.4.1: a model part that stands for more than one purchase (a bearing
# pair, a set of clips, a pack's cells) is written to the cost BOM as its
# purchases: each its order code and how many one model part holds, or a
# run by the metre. Keyed by the part's name less its hand; the counts are
# the generator's (a set's from its mass and the one item's, as the
# generator weighs it).
def _set_of(per_g):
    return lambda r: max(1, round(float(r["unit_mass_g"] or 0.0) / per_g))


def _ccbom_purchases():
    import fs_systems as SY
    import fs_systems_calc as SC
    return {
        "bearings_FL": [("SKF 71816 CDGB/P4", 1), ("SKF 61814-2RS1", 1)],
        "bearings_RL": [("SKF 71816 CDGB/P4", 1), ("SKF 61814-2RS1", 1)],
        "Motor coolant fittings (3/8 in x G 1/8), front": [
            ("3/8 in hose tail, G 1/8 male, 90 deg elbow (6061, anodised)",
             2)],
        "Motor coolant fittings (3/8 in x G 1/8), rear": [
            ("3/8 in hose tail, G 1/8 male, 90 deg elbow (6061, anodised)",
             2)],
        "TSAC maintenance plug (Amphenol SurLok Plus)": [
            ("SLPPA08BSR (SurLok Plus 8 mm plug)", 1),
            ("SLPRA08BSR (SurLok Plus 8 mm receptacle)", 1)],
        "Rear wing stay rod ends (SKF SAKAC 6 M)": [
            ("SAKAC 6 M (right-hand thread)", 2),
            ("SALKAC 6 M (left-hand thread)", 2)],
        "LV battery cells (A123 ANR26650M1B, 8s5p)": [
            ("ANR26650M1B (300832-001)", 40)],
        "Hose clamps (worm drive)": [
            ("worm-drive hose clamp, 9 mm W4 band, sized to its hose",
             _set_of(SY.CLAMP_G))],
        # the leads' bodies inside the frame: three cores by the metre
        "Phase cables (LAPP OLFLEX HV EV T6, orange)": [
            ("OLFLEX HV EV T6 FHLR2GCB2G 1x4 mm2 (550000000806)",
             lambda r: 1, lambda r: round(3.0 * float(r["unit_mass_g"]) /
                                          SC.CABLE["hv_phase"]["kg_m"], 0))],
    }


def ccbom_rows(rows):
    """The cost BOM's rows: each BOM row, or its purchases
    (_ccbom_purchases; a P-clip set by its clips' mass, as fs_systems.clip
    weighs one)."""
    import re as re_
    table = _ccbom_purchases()
    out = []
    for r in rows:
        name = re_.sub(r" \(mirrored\)$", "", r["part"])
        spec = table.get(name)
        mc = re_.match(r"^P-clip (\d+) mm$", name)
        if spec is None and mc:
            per = 8.4 if int(mc.group(1)) < 18 else 12.0
            spec = [(f"HellermannTyton ALU series P-clip, {mc.group(1)} mm",
                     _set_of(per))]
        if spec is None or r.get("source") != "bought":
            out.append(r)
            continue
        q = float(r.get("quantity") or 1)
        for k, item in enumerate(spec):
            code, n = item[0], item[1]
            n = n(r) if callable(n) else n
            # (the model part's mass is the BOM's; a purchase's own is not
            # split from it here)
            row = dict(r, part=f"{r['part']} [{k + 1}]", part_number=code,
                       quantity=str(int(round(q * n))), unit_mass_g="")
            if len(item) > 2:
                row["length_mm"] = str(item[2](r))
                row["quantity"] = "1"
            out.append(row)
    return out


def cost_bom(path, out_path):
    """S 3.4.1: the cost BOM as one purchase a row, sorted (made, then
    bought; by part within each): `fs_ev_cost_bom.csv` written from the
    app's export, every bought row checked for more than one purchase
    (`purchases`, with its negative controls)."""
    import csv
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    rows = [r for r in rows if (r.get("part") or "").strip() and
            r.get("part") != "total"]
    rows = ccbom_rows(rows)
    key = (lambda r: ({"made": 0, "bought": 1}.get(r.get("source"), 2),
                      r["part"].casefold(), r.get("hand") or ""))
    rows_sorted = sorted(rows, key=key)
    cols = ["part", "hand", "quantity", "source", "vendor", "part_number",
            "standard", "designation", "process", "material",
            "unit_mass_g", "length_mm"]
    with open(out_path, "w", newline="") as fh:
        w = csv.DictWriter(fh, cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows_sorted)
    # read back: sorted as written, and every row of the export in it
    with open(out_path) as fh:
        back = list(csv.DictReader(fh))
    is_sorted = [key(r) for r in back] == sorted(key(r) for r in back)
    complete = sorted((r["part"], r.get("hand") or "") for r in back) == \
        sorted((r["part"], r.get("hand") or "") for r in rows)
    multi, combined = purchases(rows)
    controls = [bool(purchases([c])[0]) for c in PURCHASE_CONTROLS]
    return {"rows": len(back), "sorted": is_sorted, "complete": complete,
            "multi": multi, "combined": combined,
            "negative_controls_found": controls,
            "pass": is_sorted and complete and not multi and all(controls)}


def check_fasteners_step(d, data):
    """check_fasteners on Bodywork: panels and the whole Car (the Car's
    with every screw's stack, which `critical` reads: kept in
    data["_stacks"], not written)."""
    occ_names = CS.occurrence_ids(d, "Car")
    occ_names = {v: k for k, v in occ_names.items()}
    out = {}
    for key, asm in (("bodywork_panels", "Bodywork: panels"), ("car", "Car")):
        d.call("set_active_part", part=asm)
        r = d.request("check_fasteners",
                      {"stacks": True} if key == "car" else {}, timeout=600)
        if key == "car":
            data["_stacks"] = r.get("fasteners") or []
        by_kind = {}
        by_occ = {}
        rows = []
        for f in r.get("findings") or []:
            k = f.get("kind") or "other"
            by_kind[k] = by_kind.get(k, 0) + 1
            onm = occ_names.get(f.get("occurrence"), str(f.get("occurrence")))
            by_occ[onm] = by_occ.get(onm, 0) + 1
            rows.append(dict(f, occurrence_name=onm) if key == "car" else f)
        out[key] = {
            "examined": r.get("examined"),
            "skipped": r.get("skipped"),
            "findings_count": len(rows),
            "by_kind": by_kind,
            "by_occurrence": by_occ if key == "car" else {},
            "findings": rows,
        }
    d.call("set_active_part", part="Car")
    data["check_fasteners"] = out


def frame_points(d, out_dir):
    """Points on the chassis structure's surface in the car's frame: the
    frame with its welded tabs (`Frame (car)`), exported as STL and read
    along its triangles' edges (fs_critical.stl_edge_points)."""
    import numpy as np
    import fs_critical as CR
    path = os.path.join(out_dir, "frame_for_ground.stl")
    d.call("set_active_part", part="Car")
    occ = next(o for o in d.call("list_occurrences")["occurrences"]
               if o["name"] == "Frame (car)")
    d.call("set_active_part", part="Frame (car)")
    d.call("export_stl", path=path, stl_deflection_mm=0.5)
    d.call("set_active_part", part="Car")
    pts = CR.stl_edge_points(path)
    x, y, z, w = occ["transform"]["orientation"]
    R_ = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    os.remove(path)
    return pts @ R_.T + np.array(occ["transform"]["position"])


def critical(d, data, out_dir):
    """T 10's rows from the screws as placed (fs_critical): which are
    critical (T 10.1.1), their grade and type (T 10.1.2, T 10.1.3), their
    locking (T 10.2.1), the thread past every lock nut (T 10.2.4), the
    rod ends and spherical bearings (T 10.2.5) and what touches the ground
    first (T 10.1.5), each with its negative control."""
    import fs_critical as CR
    import fs_spec as S
    stacks = data.pop("_stacks")
    bores = CR.bearing_bores(d.call("list_rod_ends")["rod_ends"],
                             d.call("list_spherical_bearings")["bearings"])
    pts = frame_points(d, out_dir)
    low = float(pts[:, 2].min())
    cases = CR.tilts(low, min(S.TRACK_F_MM, S.TRACK_R_MM),
                     S.WHEELBASE_MM)
    w = CR.walk(stacks, bores, pts, cases)
    ctl = CR.controls(stacks, bores, pts, cases)
    data["critical_fasteners"] = dict(
        {k: v for k, v in w.items()}, controls=ctl,
        frame_lowest_mm=round(low, 1),
        cases=[n for n, _ in cases],
        locks_declared=[{"matches": rx.pattern, "how": how, "why": why}
                        for rx, how, why in CR.LOCKS])

    def names(faults, n=12):
        return [f"{f['path']}: {f['why']}" for f in faults[:n]]
    by = "stage_car (check_fasteners stacks)"
    base = {"examined": w["examined"], "critical": w["critical"]}
    data["rules"].append(R.report(
        "T 10.1.2", not w["grade"] and ctl.get("grade_5_6", False),
        dict(base, by_system=w["critical_by_system"],
             failing=len(w["grade"]), first=names(w["grade"]),
             control_found=ctl.get("grade_5_6")),
        "every critical screw (by the parts it joins: T 10.1.1, T 3.17.5, "
        "EV 5.5.16) steel, M4 or more, of a class 8.8 or more carried in "
        "its designation (an ASME B18.3 screw by its standard: ASTM A574); "
        "the negative control (one made 5.6) fails", by=by))
    data["rules"].append(R.report(
        "T 10.1.3", not w["type"] and ctl.get("type_iso7380", False)
        and ctl.get("type_equivalent_outside", True),
        dict(base, types=w["critical_types"], failing=len(w["type"]),
             first=names(w["type"]),
             equivalent={k: v[1] for k, v in CR.EQUIVALENT.items()},
             control_found=ctl.get("type_iso7380"),
             control_equivalent_outside=ctl.get("type_equivalent_outside")),
        "every critical screw a hex bolt or a socket head cap screw "
        "(ISO 4017/4014/4762; ASME B18.3 the inch ISO 4762), or in the "
        "suspension and steering a type shown equivalent (T 10.1.6: "
        "fs_critical.EQUIVALENT); the negative controls (one made an ISO "
        "7380 button head, one made the equivalent type outside those "
        "systems) fail", by=by))
    data["rules"].append(R.report(
        "T 10.2.1", not w["lock"] and ctl.get("lock_tapped_undeclared",
                                              False)
        and ctl.get("lock_plain_nut", False),
        dict(base, locked_by=w["locked_by"], failing=len(w["lock"]),
             first=names(w["lock"]),
             controls_found=[ctl.get("lock_tapped_undeclared"),
                             ctl.get("lock_plain_nut")]),
        "every critical screw on a lock nut of T 10.2.2 (ISO 7040, ISO "
        "7042, ASME B18.16.6), or threaded into a part and safety-wired "
        "through a drilled head (declared: fs_critical.LOCKS; the wire is "
        "not modelled); the negative controls (a tapped one no "
        "declaration covers, one on a plain nut) fail", by=by))
    data["rules"].append(R.report(
        "T 10.2.4", not w["past"] and ctl.get("past_one_pitch", False),
        {"lock_nuts": w["lock_nuts"], "failing": len(w["past"]),
         "first": names(w["past"]),
         "control_found": ctl.get("past_one_pitch")},
        "measured as built: every screw on a lock nut stands two pitches "
        "or more past the nut's face (check_fasteners' past_nut_mm, from "
        "the parts as placed); the negative control (one pitch) fails",
        by=by))
    data["rules"].append(R.report(
        "T 10.2.5", not w["bearings"] and ctl.get("bearing_single_shear",
                                                  False),
        {"bearing_screws": w["bearing_screws"],
         "failing": len(w["bearings"]), "first": names(w["bearings"]),
         "control_found": ctl.get("bearing_single_shear")},
        "every screw through a rod end's or a spherical bearing's ring has "
        "a part of the joint on both sides of the ring (double shear), or a "
        "head or washer wider than the housing's bore; the negative control "
        "(the far ear taken away) fails", by=by))
    data["rules"].append(R.report(
        "T 10.1.5", not w["ground"] and ctl.get("ground_lowered", False),
        {"on_chassis": w["on_chassis"], "failing": len(w["ground"]),
         "first": [f"{g['path']} ({g['case']}): {g['screw_mm']} vs "
                   f"{g['structure_mm']}" for g in w["ground"][:12]],
         "cases": [n for n, _ in cases],
         "control_found": ctl.get("ground_lowered")},
        "every critical screw on the chassis (its parts the frame or "
        "welded to it) no lower than the chassis structure within 100 mm of "
        "it, the chassis level (full jounce) and tipped onto each side and "
        "end (a failed corner: about the far wheels until the frame's "
        "lowest point meets the ground); the negative control (one 200 mm "
        "lower) fails", by=by))


SOURCED = ": every part bought or made"


def held(d, data, st):
    """The mounting round's requirements (fs_car_mount.requirements): the
    car's `attached` (the frame the ground, the driver aside) and a
    `sourced` per system. check_attachment on the whole car takes minutes:
    the app's answers memoized on the Car/Car-with-driver hashes."""
    rq = {}
    for asm in ("Car", WITH_DRIVER):
        d.call("set_active_part", part=asm)
        rq.update({r["name"]: r["id"] for r in
                   d.call("list_requirements")["requirements"]
                   if r.get("source", "").startswith("the mounting round")})
    # the assemblies the round holds to a source: its `sourced`
    # requirements' (fs_car_mount.requirements: a system each, then Car)
    systems = [n[:-len(SOURCED)] for n in rq if n.endswith(SOURCED)]
    if "Car" not in systems:
        raise SystemExit("the car has no `sourced` requirement of the "
                         f"mounting round: {sorted(rq)}")

    def compute():
        t = time.time()
        chk = d.request("check_requirements", {"ids": list(rq.values())},
                        timeout=1800)
        rows = []
        for r in chk.get("requirements", []):
            row = {"name": r.get("name"), "state": r.get("state")}
            det = r.get("detail") or {}
            if r.get("state") != "pass":
                row["detail"] = det
            for k in ("checked", "held", "by_source"):
                if k in det:
                    row[k] = det[k]
            rows.append(row)
        srcs = {}
        for s in systems:
            c = d.call("check_sources", assembly=s)
            srcs[s] = {"ok": c.get("ok"), "by_source": c.get("by_source"),
                       "failing": c.get("failing")}
        return {"requirements": rows, "check_s": round(time.time() - t, 1),
                "sources": srcs}

    docs = [CS.doc_id(d, "Car"), CS.doc_id(d, WITH_DRIVER)]
    data["held"] = st.memo("held", {"docs": st.hashes(documents=docs),
                                    "ids": rq, "systems": systems}, compute)


def main():
    st = CS.context("car_checks")
    d = CS.client(st)
    data = {"rules": []}
    with st.step("open the car"):
        CS.open_saved(st, "car_joints")
        data["read_project"] = CS.project_hash(d)
    with st.step("clash sweep"):
        clash(d, data, st)
    # T 2.8.3 / T 2.6.4 in the car: each corner over the travel at both
    # locks against the wings, the bodywork and the frame (corner_motion)
    with st.step("wheels at lock x travel (T 2.8.3)"):
        import corner_motion as CMO
        w = CMO.car_wheels_over_motion(d)
        data["rules"].extend(w.pop("rows"))
        # its time is the step's: a stage that saves no project hands on
        # its data, and a time in it reran car_rules and the merge each run
        w.pop("s", None)
        data["wheels_in_motion"] = w
    with st.step("BOM"):
        bom(d, data, str(st.out))
    with st.step("check_fasteners"):
        check_fasteners_step(d, data)
    with st.step("critical fasteners (T 10)"):
        critical(d, data, str(st.out))
    with st.step("attached and sourced (requirements)"):
        held(d, data, st)
    # (last: it puts the RPE's hull in the open car, which is not saved)
    with st.step("what hangs on the main hoop and its braces (T 3.8.7)"):
        import fs_car as K
        import fs_sight
        hi = fs_sight.hoop_items(d, K.stage_graph())
        data["hoop_items"] = hi
        data["rules"].append(R.report("T 3.8.7", hi["pass"], {
            "braced": len(hi["braced"]), "alone": len(hi["alone"]),
            "outside": {r["item"]: {k: r[k] for k in (
                "outside_mm", "on", "hangs_from")} for r in hi["outside"]},
            "control": hi["control"]},
            "every part with a joint on the main hoop or its braces. "
            "Read: one that is joined to another member of the frame too "
            "is braced by it; one that is not, and what hangs from it, "
            "stays inside the RPE's hull (check_containment); the brake "
            "light is the control seen outside", by="fs_sight (app)"))
    CS.finish(st, data)


if __name__ == "__main__":
    main()
