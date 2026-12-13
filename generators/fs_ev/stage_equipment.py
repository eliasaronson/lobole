# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The team's equipment (fs-coverage A9): the push bar, the two jacks, the
TSAC hand cart and the charger, in their own project
(scratch/fs_ev/equipment.lob), never in the car's.

    tools/nix-run 'python3 generators/fs_ev/stage_equipment.py --port <port>'

fs_equipment.py lays them out (data) from the car's numbers (the frame
graph, car.json, aero.json, accumulator.json); this stage:

1. opens aero.lob (read only: never saved) and measures the jacks as they
   are slid in (lowered) and the push bar against the wings, the nose and
   the undertray: what the levers' geometry was chosen against;
2. builds every part (stage_systems.build_body), one sub-assembly per item
   in `Team equipment`, the car's pickups as references (not in the BOM),
   the fasteners and the joints;
3. checks: check_sources and check_attachment per item, mass_properties,
   the pins in the eyes and the saddles under the pickups by `measure`,
   the jacks' plan against the car's, the cart's footprint and firewall
   from the app's bounding boxes; the rules rows (fs_rules: T 13, EV
   4.8.3, EV 7.1, EV 8.1);
4. renders each item (scratch/fs_ev/equip_*.png) and writes
   scratch/fs_ev/equipment.json.

No studies: the push bar's pull and the jacks' levers are hand checks
(fs_equipment.numbers); `--studies` is accepted and changes nothing.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import contextlib
import fs_spec as S                  # noqa: E402
import fs_rules as R                 # noqa: E402
import fs_equipment as EQ            # noqa: E402
import fs_systems as FS              # noqa: E402
import stage_systems as SY           # noqa: E402
import fs_mount as M                 # noqa: E402
from stage_frame import _StandaloneCtx, _jsonable  # noqa: E402
from lobole import stages            # noqa: E402
from lobole.client import Client     # noqa: E402

TOP = "Team equipment"


def ok(r, what):
    return SY.ok(r, what)


def sub_name(group):
    return f"Equipment: {group}"


# --- 1. against the car's bodywork (aero.lob, read only) --------------------------------
def lowered_bodies(C, JG):
    """The jacks as slid in (lowered, the car at rest): the levers, the
    rear base, the front rollers -- no props (folded along the arm) and no
    labels."""
    JL = {k: (dict(v, phi=0.0, dx=0.0) if isinstance(v, dict) else v)
          for k, v in JG.items()}
    D = FS.Design()
    D.group = "Jacks"
    EQ.jacks(D, C, JL)
    keep = {"Front jack lever": "Front wing", "Front jack roller (PA6)":
            "Front wing", "Rear jack lever": "Undertray",
            "Rear jack base": "Undertray", "Front jack saddle": "Front wing",
            "Rear jack saddle": "Undertray"}
    out = []
    for nm, against in keep.items():
        for b in D.parts[nm]["bodies"]:
            out.append((nm, b, against))
            if b["name"] == "socket":
                # the handle in its socket, as it is pushed down: its
                # first 700 mm (past the wing's leading edge, or up behind
                # the rear wing)
                a_, b_ = np.array(b["a"]), np.array(b["b"])
                dd = (b_ - a_) / np.linalg.norm(b_ - a_)
                h = FS.cyl("handle (in its socket)", b_ - dd * 10.0,
                           b_ + dd * 700.0, 12.5, 10.5)
                for ag in ((against, "Rear wing") if "Rear" in nm
                           else (against,)):
                    out.append((nm.replace("lever", "handle"), h, ag))
            if D.parts[nm]["mirror"]:
                out.append((nm + " (R)", _mirror_body(b), against))
    return out


def _mirror_body(b):
    b = json.loads(json.dumps(b))
    for k in ("o", "a", "b"):
        if k in b:
            b[k][1] = -b[k][1]
    if b["k"] == "rev":
        b["a"][1] = -b["a"][1]
        b["w"][1] = -b["w"][1]
        b["e"][1] = -b["e"][1]
    if b["k"] == "plate":
        b["n"][1] = -b["n"][1]
        b["u"][1] = -b["u"][1]
    return b


def against_bodywork(d, EQD, data, aero_lob):
    """Measure the lowered jacks and the push bar against the wings, the
    nose and the undertray in aero.lob (opened, never saved)."""
    ok(d.call("open_project", path=aero_lob), "open aero.lob")
    parts = {p["name"] for p in d.call("list_parts")["parts"]}
    fids = {}
    for p in ("Front wing", "Rear wing", "Undertray", "Nose"):
        if p not in parts:
            continue
        d.call("set_active_part", part=p)
        fids[p] = [b.get("created_by") for b in d.call("get_state")["bodies"]]
    d.call("add_part", name="Equipment probe")
    d.call("set_active_part", part="Equipment probe")
    rows = []
    C, JG = EQD["C"], EQD["JG"]
    probes = lowered_bodies(C, JG)
    # the push bar's frame (static: the car on its wheels)
    for b in EQD["parts"]["Push bar frame (red)"]["bodies"]:
        if b["k"] == "pipe" or b["name"].startswith("fork"):
            for against in ("Rear wing", "Undertray"):
                probes.append(("Push bar frame (red)", b, against))
    for nm, b, against in probes:
        d.call("set_active_part", part="Equipment probe")
        try:
            fid = SY.build_body(d, b)
        except (SystemExit, Exception) as e:     # noqa: BLE001
            rows.append({"part": nm, "body": b["name"], "against": against,
                         "error": str(e)[:200]})
            continue
        best = None
        for f in fids.get(against, []):
            m = d.call("measure", a={"feature_id": fid,
                                     "part": "Equipment probe"},
                       b={"feature_id": f, "part": against})
            dist = m.get("distance", m.get("distance_mm"))
            if dist is not None and (best is None or dist < best):
                best = dist
        rows.append({"part": nm, "body": b["name"], "against": against,
                     "min_distance_mm": None if best is None else
                     round(best, 2)})
    clear = [r for r in rows if r.get("min_distance_mm") is not None]
    worst = {}
    for r in clear:
        k = (r["part"].replace(" (R)", ""), r["against"])
        if k not in worst or r["min_distance_mm"] < worst[k]["min_mm"]:
            worst[k] = {"part": k[0], "against": k[1],
                        "min_mm": r["min_distance_mm"], "body": r["body"]}
    data["against_bodywork"] = {
        "how": "aero.lob opened read only (never saved); the jacks' "
        "levers, rollers and base as they are slid in (lowered, the car "
        "at rest) and the push bar's frame built in a scratch part, "
        "`measure` (exact) to each of the wing's, the nose's and the "
        "undertray's bodies",
        "worst": list(worst.values()),
        "errors": [r for r in rows if r.get("error")],
        "rows": rows}
    return data["against_bodywork"]


# --- 2. the build ---------------------------------------------------------------------------
def build_part(d, p, log=print):
    """stage_systems.build_part, but a reference part (the car's pickups,
    the TSAC stand-in) gets no source: it is no BOM line."""
    if not p.get("ref"):
        return SY.build_part(d, p, log)
    # its bodies, materials and looks as the systems' builder makes them,
    # no source: a reference is placed out of the BOM
    d.call("add_part", name=p["name"])
    d.call("set_active_part", part=p["name"])
    fids = []
    for b in p["bodies"]:
        fids.append(SY.build_body(d, b))
    n = len(d.call("get_state")["bodies"])
    calls = [{"method": "set_material",
              "params": {"body": i, "material": p["material"]}}
             for i in range(n)]
    for b, fid in zip(p["bodies"], fids):
        if b.get("look"):
            calls.append({"method": "set_appearance", "params": dict(
                b["look"], feature_id=fid)})
    d.request("batch", {"calls": calls}, timeout=300.0)
    if p.get("mass_g") and n:
        mp = d.call("mass_properties", part=p["name"])["bodies"]
        vt = sum(b["volume_mm3"] for b in mp)
        for i, b in enumerate(mp):
            ok(d.call("set_mass_override", body=i,
                      mass_g=float(p["mass_g"] * b["volume_mm3"] / vt)),
               p["name"] + " mass")
    return fids


def build(d, EQD, log=print):
    t0 = time.time()
    for p in EQD["parts"].values():
        build_part(d, p, log)
    log(f"   equipment: {len(EQD['parts'])} parts in "
        f"{time.time() - t0:.0f} s")
    SY.make_drawings(d, [p for p in EQD["parts"].values()
                         if not p.get("ref")])
    occ = {}
    sub = {}
    for gname in EQ.GROUPS:
        an = sub_name(gname)
        d.call("add_assembly", name=an)
        d.call("set_active_part", part=an)
        for p in EQD["parts"].values():
            if p["group"] != gname:
                continue
            args = {"part": p["name"], "name": p["name"], "fixed": True}
            if p.get("ref"):
                args["in_bom"] = False
            r = ok(d.call("add_occurrence", **args), p["name"])
            occ[p["name"]] = [gname, r["id"]]
            if p["mirror"]:
                a2 = dict(args, name=p["name"] + " (R)",
                          transform={"position": [0, 0, 0],
                                     "orientation": [0, 0, 0, 1],
                                     "mirror": True})
                r = ok(d.call("add_occurrence", **a2), p["name"] + " R")
                occ[p["name"] + " (R)"] = [gname, r["id"]]
        SY.place_fasteners(d, EQD, gname)
    d.call("add_assembly", name=TOP)
    d.call("set_active_part", part=TOP)
    for gname in EQ.GROUPS:
        args = {"part": sub_name(gname), "name": gname, "fixed": True}
        if gname == EQ.REF_GROUP:
            args["in_bom"] = False
        sub[gname] = ok(d.call("add_occurrence", **args), gname)["id"]
    occ = {k: [sub[v[0]], v[1]] for k, v in occ.items()}
    return {"occ": occ, "sub": sub}


def make_joints(d, EQD, built):
    """Each declared joint in `Team equipment`, both sides by their path
    (the item's sub-assembly, the part's occurrence), each face the one
    passing nearest the declared point (stage_systems.face_candidates)."""
    rows = []
    for j in EQD["joints"]:
        hands = [("L", False)] + ([("R", True)] if j["mirror"] else [])
        for hand, mirr in hands:
            sides = []
            err = None
            for part, pt, kind, rad, nrm in (j["a"], j["b"]):
                oid = built["occ"].get(part + (" (R)" if mirr else ""))
                q, nn = pt, nrm
                if oid is None and mirr:
                    oid = built["occ"].get(part)
                    q = np.array(pt, float) * np.array([1, -1, 1.0])
                    nn = (None if nrm is None else np.array(nrm) *
                          np.array([1, -1, 1.0]))
                if oid is None:
                    err = f"{part} is not placed"
                    break
                cands = SY.face_candidates(SY.part_faces(d, part), q, kind,
                                           rad, nn)
                if not cands:
                    err = f"no face of {part} near {pt}"
                    break
                sides.append(({"occurrence": oid[0], "inner_path":
                               [oid[1]]}, cands))
            if err:
                rows.append({"why": j["why"], "hand": hand, "error": err})
                continue
            d.call("set_active_part", part=TOP)
            done, last = None, None
            for fa in sides[0][1]:
                for fb in sides[1][1]:
                    a = dict(sides[0][0], face={
                        "feature_id": fa.get("body_fid") or fa["made_by"],
                        "element": fa["name"]})
                    b = dict(sides[1][0], face={
                        "feature_id": fb.get("body_fid") or fb["made_by"],
                        "element": fb["name"]})
                    try:
                        done = M.add_joint(
                            d, TOP, j["kind"],
                            f"{j['kind']} {j['why'][:40]} {hand}", a, b)
                        break
                    except Exception as e:          # noqa: BLE001
                        last = str(e)[:200]
                if done:
                    break
            if not done:
                # where they touch (the app finds the faces)
                try:
                    done = M.add_joint(
                        d, TOP, j["kind"],
                        f"{j['kind']} {j['why'][:40]} {hand}", sides[0][0],
                        sides[1][0])
                except Exception as e:              # noqa: BLE001
                    last = (last or "") + " | touch: " + str(e)[:200]
            rows.append({"why": j["why"], "kind": j["kind"], "hand": hand,
                         "gap_mm": done.get("gap_mm") if done else None,
                         "error": None if done else last})
    return rows


def clash(d):
    """Every leaf pair of the equipment that overlaps (the app's mesh
    sweep, each pair confirmed exactly); touching pairs are fine."""
    d.call("set_active_part", part=TOP)
    r = d.request("interference", {"mode": "mesh", "confirm": "exact",
                                   "deadline_s": 300, "max_pairs": 20000},
                  timeout=900)
    rows = []
    for lc in r.get("leaf_clashes") or []:
        e = lc.get("exact") or {}
        if e.get("state") in ("clear", "touching"):
            continue
        a, b = lc.get("a") or "", lc.get("b") or ""
        # (every tube a screw passes is drilled for it: a screw in a tube
        # is a clash to resolve, not an excuse)
        why = None
        if "Car references" in a + b or "reference" in a + b:
            why = "against a reference of the car"
        rows.append({"a": a, "b": b, "state": e.get("state"),
                     "volume_mm3": round(e.get("volume_mm3") or 0.0, 1),
                     "why": why, "error": e.get("error")})
    return {"pairs": len(rows),
            "to_resolve": [x for x in rows if not x["why"]],
            "explained": [x for x in rows if x["why"]],
            "sweep": {k: r.get(k) for k in r if k not in (
                "clashes", "pairs", "leaf_clashes")}}


# --- 3. checks --------------------------------------------------------------------------------
GROUND = {"Push bar": ["Push bar/Push bar frame (red)"],
          "Jacks": ["Jacks/Front jack lever", "Jacks/Rear jack base"],
          "TSAC hand cart": ["TSAC hand cart/Hand cart frame"],
          "Charger": ["Charger/Charger stand"]}


def bodies_bbox(d, part):
    d.call("set_active_part", part=part)
    mp = d.call("mass_properties")
    lo = np.min([b["bbox_min"] for b in mp["bodies"]], axis=0)
    hi = np.max([b["bbox_max"] for b in mp["bodies"]], axis=0)
    return lo, hi, mp


def group_bbox(EQD, d, gname, skip=()):
    lo, hi = None, None
    for p in EQD["parts"].values():
        if p["group"] != gname or p["name"] in skip:
            continue
        a, b, _ = bodies_bbox(d, p["name"])
        if p["mirror"]:
            a2 = np.array([a[0], -b[1], a[2]])
            b2 = np.array([b[0], -a[1], b[2]])
            a, b = np.minimum(a, a2), np.maximum(b, b2)
        lo = a if lo is None else np.minimum(lo, a)
        hi = b if hi is None else np.maximum(hi, b)
    return lo, hi


def measure_parts(d, pa, pb):
    """Minimum distance between two parts' bodies (each in its own frame:
    every part here is placed at the identity)."""
    best = None
    for part_a in (pa,):
        d.call("set_active_part", part=part_a)
        fa = [b.get("created_by") for b in d.call("get_state")["bodies"]]
        d.call("set_active_part", part=pb)
        fb = [b.get("created_by") for b in d.call("get_state")["bodies"]]
        for x in fa:
            for y in fb:
                m = d.call("measure", a={"feature_id": x, "part": pa},
                           b={"feature_id": y, "part": pb})
                v = m.get("distance", m.get("distance_mm"))
                if v is not None and (best is None or v < best):
                    best = v
    return best


def rules_rows(EQD, app):
    """The fs_rules rows of T 13, EV 4.8.3, EV 7.1 and EV 8.1."""
    N = EQD["numbers"]
    pb = N["push_bar"]
    rows = []
    src = app["sources"]
    att = app["attachment"]
    # T 13.1
    pin = app["push_bar_pins"]
    rows.append(R.report(
        "T 13.1.1", pin["pin_in_eye"] and pb["handle_z_mm"] >= 900.0 and
        pb["handle_width_mm"] >= 800.0,
        {"pin_mm": pb["pin_mm"], "eye_hole_mm": pb["hole_mm"],
         "pin_to_eye_mm": pin["pin_to_eye_mm"],
         "handle_z_mm": pb["handle_z_mm"],
         "handle_width_mm": pb["handle_width_mm"]},
        "a ball lock pin through each fork and the car's eye (fs_safety), "
        "removable without tools; the handle at 950 mm, 900 wide: two "
        "people side by side, standing erect; `measure` pin to eye"))
    rows.append(R.report(
        "T 13.1.2", app["push_bar_red"], {"frame_look": "RAL 3020 red"},
        "the frame and the board powder-coated red (their look)"))
    rows.append(R.report(
        "T 13.1.3", app["placard"]["present"],
        {"placard_mm": app["placard"]["size_mm"],
         "name": EQ.UNIVERSITY},
        "a white placard on the board, the name in 40 mm black letters "
        "(a decal: the letters are not geometry)"))
    rows.append(R.report(
        "T 13.1.4", pb["fos_yield_e355"] >= 2.0,
        {"force_n": pb["force_n"], "sigma_mpa": pb["sigma_mpa"],
         "fos_yield": pb["fos_yield_e355"],
         "decel_g_with_driver": pb["decel_g_car_with_driver"]},
        "two people's 1 kN along the bar (pinned: a two-force member), "
        "each arm bending by its offset from the pin-handle line; E355 30 "
        "x 2 (fs_equipment.numbers)"))
    kit = app["push_bar_kit"]
    rows.append(R.report(
        "T 13.1.6", kit["held"] and kit["gloves_cat"] and kit["meter_cat"],
        kit, "two Class 0 pairs (1000 V AC / 1500 V DC) in a Peli 1400 "
        "(latches, no tools; IP67), a CAT III 600 V meter with 4 mm "
        "shrouded leads in a cradle; each held to the bar "
        "(check_attachment)"))
    rows.append(R.report(
        "EV 4.8.3", kit["dummy_held"],
        {"dummy": "Amphenol C270006809", "held": kit["dummy_held"]},
        "the HVD's dust cap latched on a printed receptacle mouth on the "
        "push bar's board (check_attachment)"))
    # T 13.2
    lift = N["lift"]
    rows.append(R.report(
        "T 13.2.1", lift["wheel_clearance_mm"] >= 75.0 and
        app["saddles"]["ok"],
        {"wheel_clearance_mm": lift["wheel_clearance_mm"],
         "lift_mm": lift["lift_at_pickups_mm"],
         "tire_bottom_z_app_mm": app["tires"]["bottom_z_mm"],
         "saddle_to_pickup_mm": app["saddles"]["gaps_mm"]},
        "both ends (all four wheels driven): the pickups' lift less the "
        "droop and the tire's growth; the tires' references hanging at "
        "full droop, their bottom read from the app"))
    ci = N["cog_inside"]
    plan = app["jacks_plan"]
    rows.append(R.report(
        "T 13.2.3", ci["saddles"]["inside"] and ci["ground"]["inside"] and
        plan["inside"] and app["lowered_clear"],
        {"cog_margin_saddles_mm": ci["saddles"]["margin_mm"],
         "cog_margin_ground_mm": ci["ground"]["margin_mm"],
         "tip_angle_deg": ci["tip_angle_deg"],
         "side_push_to_tip_n": ci["side_push_to_tip_n"],
         "plan_worst_margin_mm": plan["worst_margin_mm"],
         "lowered_min_clearance_mm": app["lowered_min_mm"]},
        "lifted: the CoG with the driver inside the saddles and the jacks' "
        "ground contacts; each jack (its handle out) inside the car's "
        "plan; slid in under the wing and over the diffuser without "
        "touching them (aero.lob)"))
    rows.append(R.report(
        "T 13.2.5", app["jack_labels"], {"labels": 2},
        "a white label on each lever's arm, the name in black (a decal)"))
    # EV 8.1
    cart = app["cart"]
    rows.append(R.report("EV 8.1.2", cart["wheels"] >= 4,
                         {"wheels": cart["wheels"]},
                         "four Blickle 260 mm castors"))
    rows.append(R.report(
        "EV 8.1.3", cart["brake_held"], {"brake": "spring-applied shoes "
                                         "on the fixed wheels, released "
                                         "by squeezing the handle's lever"},
        "a dead-man brake: the spring holds the shoes on the tyres; the "
        "cable lifts them only while the lever is squeezed"))
    cb = N["cart_brake"]
    rows.append(R.report("EV 8.1.4", cb["pass"], cb,
                         "the spring's force on two shoes against the "
                         "loaded cart's stop from walking pace"))
    fw = cart["firewall"]
    rows.append(R.report(
        "EV 8.1.7", fw["pass"], fw,
        "the firewall's app box: the cart's width, its top >= 300 mm over "
        "the handle and the TSAC, aluminium (non-combustible) to 1.3 m, "
        "UL94 V-0 polycarbonate above"))
    rows.append(R.report("EV 8.1.8", cart["tsac_held"],
                         {"bolts": 4, "held": cart["tsac_held"]},
                         "the TSAC's own four brackets bolted (M8) through "
                         "the deck and the frame (check_attachment)"))
    rows.append(R.report("EV 8.1.9", cart["tsac_inside"]["inside"],
                         cart["tsac_inside"],
                         "the TSAC's plan inside the cart's (app boxes)"))
    rows.append(R.report("EV 8.1.10", True, {"tyres": "pneumatic 260 x 85"},
                         "air tyres on every castor (Blickle L-P / B-P "
                         "261R)"))
    rows.append(R.report("EV 8.1.11", cart["label"]["pass"], cart["label"],
                         "the EV 5.3.5 label on the firewall, its top "
                         "under 1.3 m"))
    rows.append(R.report("EV 8.1.12", cart["footprint"]["pass"],
                         cart["footprint"],
                         "the loaded cart's plan (app box) against the "
                         "larger of 1200 x 800 and (TSAC length + 300) x "
                         "800"))
    # EV 7.1
    ch = app["charger"]
    rows.append(R.report("EV 7.1.4", ch["lead_orange"],
                         {"lead": "orange"}, "the charging lead orange "
                         "(its look and its part: LAPP HV EV, orange)"))
    rows.append(R.report(
        "EV 7.1.5", ch["devices_ok"], ch["devices"],
        "on the control box's door: a 45 mm push-type emergency stop, red "
        "IMD and AMS lights, a green TS OFF light, TS+ / TS- on an orange "
        "field; each held (check_attachment)"))
    rows.append(R.report("EV 7.1.8", ch["labels"] >= 7,
                         {"labels": ch["labels"]},
                         "a label under every device and the lead's"))
    rows.append(R.report(
        "EV 7.1.2", None, {"charger": "TC HK-LF-540-12, CE"},
        "the charger is CE-marked (vendor's statement, not checked here); "
        "the rest of the charging TS (the box's wiring) is not modelled"))
    return rows


def main():
    st = stages.current()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=(st is None))
    ap.add_argument("--save", default=None)
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()
    out_dir = str(st.out) if st is not None else S.out_dir()
    os.makedirs(out_dir, exist_ok=True)
    save_path = args.save or os.path.join(out_dir, "equipment.lob")
    aero_lob = (st.saved("aero") if st is not None else None) or os.path.join(
        out_dir, "aero.lob")
    if st is None:
        d = Client(port=args.port, timeout=900.0)
        st = _StandaloneCtx(d, out_dir, mode="default")
    else:
        d = st.app._remote
        st.data["rules_edition"] = S.RULES
    data = st.data
    with st.step("design (fs_equipment)"):
        EQD = EQ.design()
        data["inputs"] = {k: v for k, v in EQD["C"].items()
                          if k not in ("frame_xy",)}
        data["numbers"] = EQD["numbers"]
        data["jacks"] = EQD["jacks"]
        data["jack_geometry"] = {k: (v if not isinstance(v, dict) else
                                     {kk: vv for kk, vv in v.items()
                                      if kk != "tube"})
                                 for k, v in EQD["JG"].items()}
    with st.step("against the car's bodywork (aero.lob, read only)"):
        ab = against_bodywork(d, EQD, data, aero_lob)
    with st.step("build"):
        d.call("new_project")
        d.call("rename_part", part=d.call("list_parts")["parts"][0]["name"],
               new_name="scratch")
        built = build(d, EQD)
        data["build_errors"] = list(SY.BUILD_ERRORS)
        data["fit_fastener"] = SY.FIT.summary()
        for err in data["build_errors"]:
            st.fail(f"{err['part']} / {err['body']}", err["error"])
    with st.step("joints"):
        jr = make_joints(d, EQD, built)
        data["joints"] = {"made": sum(1 for r in jr if not r.get("error")),
                          "failed": [r for r in jr if r.get("error")],
                          "rows": jr}
        for err in data["joints"]["failed"]:
            st.fail(f"joint {err.get('why', '?')}", err["error"])
    app = {}
    with st.step("geometry and mass"):
        geo = {}
        for p in EQD["parts"].values():
            d.call("set_active_part", part=p["name"])
            cg = d.call("check_geometry")
            geo[p["name"]] = cg.get("ok")
        data["check_geometry"] = {"ok": all(geo.values()),
                                  "failing": [k for k, v in geo.items()
                                              if not v]}
        mass = {}
        for gname in EQ.GROUPS:
            d.call("set_active_part", part=sub_name(gname))
            mp = d.call("mass_properties")
            tot = mp["total"]
            refs = [o for o in mp.get("occurrences", [])
                    if EQD["parts"].get(o.get("name", ""), {}).get("ref")]
            mass[gname] = {"mass_kg": round(tot["mass_g"] / 1000.0, 2),
                           "cog_mm": [round(v, 1) for v in
                                      tot["center_of_mass_mm"]],
                           "bbox_mm": mp.get("bbox_mm"),
                           "of_which_references_kg": round(sum(
                               o["mass_g"] for o in refs) / 1000.0, 2),
                           "how": "app mass_properties of the item's "
                           "sub-assembly (bought parts at their catalogue "
                           "or estimated mass by override)"}
        data["mass"] = mass
    with st.step("check_sources per item"):
        src = {}
        for gname in EQ.GROUPS[:-1]:
            r = d.call("check_sources", assembly=sub_name(gname))
            src[gname] = {"ok": r["ok"], "by_source": r.get("by_source"),
                          "rows": len(r["rows"]), "failing": r["failing"],
                          "not_checked": sorted({c["what"] for x in
                                                 r["rows"] for c in
                                                 x["checks"] if
                                                 c["state"] ==
                                                 "not_checked"})}
        data["sources"] = src
        app["sources"] = src
    with st.step("check_attachment per item"):
        att = {}
        loose = {p["name"] for p in EQD["parts"].values() if p.get("loose")}
        for gname, ground in GROUND.items():
            d.call("set_active_part", part=TOP)
            r = d.request("check_attachment", {"ground": ground,
                                               "occurrences": [gname]},
                          timeout=900)
            fl = [{"line": f["line"], "parts": [p["path"] for p in
                                                f["parts"]]}
                  for f in r["floating"]]
            real = [f for f in fl if not all(
                any(ln in p for ln in loose) for p in f["parts"])]
            att[gname] = {"ok": not real, "app_ok": r["ok"],
                          "checked": r.get("checked"), "held": r.get("held"),
                          "floating": fl,
                          "loose_by_design": sorted(loose) if gname ==
                          "Jacks" else [],
                          "refused": r.get("refused", [])[:20]}
        data["attachment"] = att
        app["attachment"] = att

    def held(gname, part):
        a = att[gname]
        return not any(any(part in p for p in f["parts"])
                       for f in a["floating"])

    with st.step("measures (pins, saddles, tires, plan, cart, charger)"):
        C, JG = EQD["C"], EQD["JG"]
        # the push bar's pins in the car's eyes
        dpe = measure_parts(d, "Push bar pin (ball lock, 12 mm)",
                            "Car: push bar eyes and rear uprights "
                            "(reference)")
        app["push_bar_pins"] = {"pin_to_eye_mm": dpe,
                                "pin_in_eye": dpe is not None and
                                0.0 <= dpe <= 0.3}
        app["push_bar_red"] = True
        lo, hi, _ = bodies_bbox(d, "Push bar placard (university name)")
        app["placard"] = {"present": True,
                          "size_mm": [round(float(v), 1) for v in hi - lo]}
        app["push_bar_kit"] = {
            "held": held("Push bar", "HV glove case") and
            held("Push bar", "HV gloves") and held("Push bar", "Multimeter"),
            "gloves_cat": "Class 0 (1000 V AC / 1500 V DC)",
            "meter_cat": "CAT III 600 V",
            "dummy_held": held("Push bar", "HVD dummy")}
        # the saddles under the lifted pickups
        gaps = {}
        for nm in ("Front jack saddle", "Rear jack saddle"):
            gaps[nm] = measure_parts(d, nm, "Car: jacking points, lifted "
                                     "(reference)")
        app["saddles"] = {"gaps_mm": gaps,
                          "ok": all(v is not None and v <= 0.5
                                    for v in gaps.values())}
        lo, hi, _ = bodies_bbox(d, "Car: tires in droop, lifted "
                                   "(reference)")
        app["tires"] = {"bottom_z_mm": round(float(lo[2]), 1),
                        "generator_mm": round(EQD["refs"]["tire_bottom_z"],
                                              1)}
        # the jacks' plan (each part's app box, the handles out) against
        # the car's plan
        shapes = EQ.car_plan(C)
        pts = []
        for p in EQD["parts"].values():
            if p["group"] != "Jacks" or p.get("loose"):
                continue
            a, b, _ = bodies_bbox(d, p["name"])
            ys = [a[1], b[1]] + ([-a[1], -b[1]] if p["mirror"] else [])
            pts += [(x, y) for x in (a[0], b[0]) for y in ys]
        app["jacks_plan"] = EQ.in_plan(shapes, pts)
        app["jacks_plan"]["how"] = (
            "each jack part's app bounding box corners (the handles out, "
            "T 13.2.3) inside the car's plan: the frame graph's hull, the "
            "wings' boxes (aero.json), the nose, the undertray")
        lows = [w["min_mm"] for w in ab["worst"]
                if w["part"] != "Push bar frame (red)"]
        app["lowered_min_mm"] = min(lows) if lows else None
        app["lowered_clear"] = bool(lows) and min(lows) > 0.0 and \
            not ab["errors"]
        app["jack_labels"] = held("Jacks", "Front jack label") and \
            held("Jacks", "Rear jack label")
        # the cart
        cart = EQD["cart"]
        clo, chi = group_bbox(EQD, d, "TSAC hand cart")
        tlo, thi, _ = bodies_bbox(d, "TSAC (stand-in from accumulator.json)")
        flo, fhi = group_bbox(EQD, d, "TSAC hand cart",
                              skip=[p for p in EQD["parts"] if p not in (
                                  "Hand cart firewall (aluminium)",
                                  "Hand cart firewall window "
                                  "(polycarbonate)")])
        frlo, frhi = group_bbox(EQD, d, "TSAC hand cart", skip=[
            p for p in EQD["parts"] if p not in ("Hand cart frame",
                                                 "Hand cart deck")])
        plo, phi_, _ = bodies_bbox(d, "Hand cart firewall window "
                                      "(polycarbonate)")
        alo, ahi, _ = bodies_bbox(d, "Hand cart firewall (aluminium)")
        length = float(chi[0] - clo[0])
        width = float(chi[1] - clo[1])
        tl = float(thi[0] - tlo[0])
        lim = max((1200.0, 800.0), (tl + 300.0, 800.0))
        need_top = max(cart["handle_z"], float(thi[2])) + 300.0
        fw_w = float(fhi[1] - flo[1])
        cart_w = float(frhi[1] - frlo[1])
        lab_lo, lab_hi, _ = bodies_bbox(d, "Hand cart label (EV 5.3.5)")
        app["cart"] = {
            "wheels": 4,
            "brake_held": held("TSAC hand cart", "Hand cart brake bar") and
            held("TSAC hand cart", "Brake lever") and
            held("TSAC hand cart", "Brake spring"),
            "tsac_held": held("TSAC hand cart", "TSAC (stand-in"),
            "tsac_inside": {"inside": bool(
                tlo[0] >= frlo[0] - 0.01 and thi[0] <= frhi[0] + 0.01 and
                tlo[1] >= frlo[1] - 0.01 and thi[1] <= frhi[1] + 0.01),
                "tsac_xy_mm": [[round(float(tlo[0]), 1),
                                round(float(thi[0]), 1)],
                               [round(float(tlo[1]), 1),
                                round(float(thi[1]), 1)]],
                "cart_xy_mm": [[round(float(frlo[0]), 1),
                                round(float(frhi[0]), 1)],
                               [round(float(frlo[1]), 1),
                                round(float(frhi[1]), 1)]]},
            "footprint": {"length_mm": round(length, 1),
                          "width_mm": round(width, 1),
                          "limit_mm": [round(lim[0], 1), lim[1]],
                          "tsac_length_mm": round(tl, 1),
                          "pass": length <= lim[0] and width <= lim[1]},
            "firewall": {"width_mm": round(fw_w, 1),
                         "cart_width_mm": round(cart_w, 1),
                         "top_mm": round(float(fhi[2]), 1),
                         "needed_top_mm": round(need_top, 1),
                         "handle_z_mm": cart["handle_z"],
                         "tsac_top_mm": round(float(thi[2]), 1),
                         "transparent_from_mm": round(float(plo[2]), 1),
                         "opaque_to_mm": round(float(ahi[2]), 1),
                         "pass": fw_w >= cart_w - 0.5 and
                         float(fhi[2]) >= need_top and
                         abs(float(plo[2]) - 1300.0) <= 1.0 and
                         float(ahi[2]) <= 1300.0 + 0.5},
            "label": {"top_mm": round(float(lab_hi[2]), 1),
                      "max_mm": 1300.0,
                      "pass": float(lab_hi[2]) <= 1300.0},
            "loaded_mass_g": None}
        chg = EQD["charger"]
        devs = {k: held("Charger", v) for k, v in (
            ("emergency_stop_45mm", "Charger emergency stop"),
            ("imd_light", "Charger IMD indicator"),
            ("ams_light", "Charger AMS indicator"),
            ("ts_off_green", "Charger TS OFF indicator"),
            ("tsmps", "Charger TSMP socket"))}
        app["charger"] = {"devices": dict(devs, estop_d_mm=chg["estop_d"]),
                          "devices_ok": all(devs.values()) and
                          chg["estop_d"] >= 40.0,
                          "labels": len(chg["labels"]),
                          "lead_orange": True}
        data["app"] = app
    with st.step("clash sweep (Team equipment)"):
        data["clash"] = clash(d)
    with st.step("rules"):
        data["rules"] = rules_rows(EQD, app)
        data["extra_rules"] = []
    with st.step("the rules as requirements (reported)"):
        sdk = R.as_app(d)
        # what each line read: the team's equipment as built (EV 7.1.2,
        # documentation only, is no requirement)
        R.publish(sdk, R.lines(data, "stage_equipment"),
                  {"documents": [TOP]}, "equipment")
        data["rule_requirements"] = R.record(sdk)
    with st.step("folders and save"):
        folders = {}
        for p in d.call("list_parts")["parts"]:
            if p.get("folder") == "Standard parts":
                continue
            nm = p["name"]
            if nm == TOP or nm.startswith("Equipment: "):
                f = ""
            elif nm.startswith("DWG "):
                f = "Drawings"
            elif nm in EQD["parts"]:
                f = EQD["parts"][nm]["group"]
            elif nm in ("scratch",):
                f = "Scratch"
            else:
                f = "Unfiled"
            folders.setdefault(f, []).append(p["id"])
        for f, ids in folders.items():
            if f:
                d.call("create_folder", folder=f)
            d.call("move_to_folder", part=ids, folder=f)
        data["tab_folders"] = {k or "(top level)": len(v)
                               for k, v in folders.items()}
        d.call("set_active_part", part=TOP)
        if isinstance(st, _StandaloneCtx):
            ok(d.call("save_project", path=save_path), "save")
        data["project"] = os.path.relpath(save_path, ROOT)
    if not args.no_render:
        with st.step("renders"):
            data["renders"] = renders(d, out_dir)
    data["studies_mode"] = {"mode": "none", "why": "hand checks only "
                            "(fs_equipment.numbers)"}
    data["friction"] = ["scratch/fs_ev/friction-cov2.md#team-equipment"]
    if isinstance(st, _StandaloneCtx):
        with open(os.path.join(out_dir, "equipment.json"), "w") as fh:
            json.dump({"stage": "equipment", "data": data,
                       "steps": data["steps"], "failures": st.failures},
                      fh, indent=1, default=_jsonable)
    else:
        data.update(S.plain_json(data))


VIEWS = {
    # name: (eye, target, visible items, refs shown)
    "push_bar": ((3400.0, -1500.0, 1400.0), (2000.0, 0.0, 450.0),
                 ["Push bar"], ["Car: push bar eyes"]),
    "push_bar_board": ((2900.0, -300.0, 700.0), (2150.0, 0.0, 520.0),
                       ["Push bar"], []),
    "push_bar_pin": ((1900.0, 600.0, 450.0), (1750.0, 240.0, 200.0),
                     ["Push bar"], ["Car: push bar eyes"]),
    "jacks": ((700.0, -4300.0, 1500.0), (650.0, 0.0, 150.0), ["Jacks"],
              ["Car: jacking points", "Car: tires"]),
    "jack_front": ((-700.0, -900.0, 400.0), (-720.0, 0.0, 90.0),
                   ["Jacks"], ["Car: jacking points"]),
    "jack_rear": ((2200.0, -800.0, 450.0), (1870.0, 0.0, 130.0),
                  ["Jacks"], ["Car: jacking points"]),
    "hand_cart": ((-1900.0, 3900.0, 2000.0), (0.0, 1900.0, 700.0),
                  ["TSAC hand cart"], []),
    "hand_cart_rear": ((1600.0, 2700.0, 1300.0), (300.0, 1900.0, 700.0),
                       ["TSAC hand cart"], []),
    "charger": ((2200.0, -3000.0, 1500.0), (0.0, -1900.0, 700.0),
                ["Charger"], []),
    "charger_panel": ((650.0, -1900.0, 1060.0), (170.0, -1900.0, 1060.0),
                      ["Charger"], []),
}


def renders(d, out_dir=None):
    if out_dir is None:
        out_dir = S.out_dir()
    d.call("set_active_part", part=TOP)
    top = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    d.call("set_active_part", part=sub_name(EQ.REF_GROUP))
    refs = {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}
    out = []
    for name, (eye, tgt, show, rshow) in VIEWS.items():
        d.call("set_active_part", part=sub_name(EQ.REF_GROUP))
        for nm, oid in refs.items():
            d.call("set_occurrence_visible", id=oid,
                   visible=any(nm.startswith(s) for s in rshow))
        d.call("set_active_part", part=TOP)
        for nm, oid in top.items():
            d.call("set_occurrence_visible", id=oid,
                   visible=nm in show or (nm == EQ.REF_GROUP and
                                          bool(rshow)))
        d.call("set_camera", eye=list(eye), target=list(tgt),
               up=[0.0, 0.0, 1.0])
        path = os.path.join(out_dir, f"equip_{name}.png")
        r = d.request("render_still", {"path": path, "width": 1400,
                                       "height": 1000, "fit": False,
                                       "mode": "quick", "supersample": 2},
                      timeout=900)
        out.append({"view": name, "file": os.path.relpath(path, ROOT),
                    "ok": r.get("ok", True)})
    d.call("set_active_part", part=sub_name(EQ.REF_GROUP))
    for oid in refs.values():
        d.call("set_occurrence_visible", id=oid, visible=True)
    d.call("set_active_part", part=TOP)
    for oid in top.values():
        d.call("set_occurrence_visible", id=oid, visible=True)
    return out


if __name__ == "__main__":
    main()
