# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The corner in motion: T 2.8.3 and T 2.6.4 at every steering angle and
ride height, in the corner stage's project (corner_on_suspension.lob).

T 2.8.3: "The stops must be placed on the rack and must prevent the tires
and rims from contacting any other parts." T 2.6.4: "The radial clearance
between any non-rotating part and the rim must be at least 5 mm in static
condition at any steering angle and any ride height."

The studies are the suspension stage's (stage_suspension.LOCK_STUDIES): the
rack from stop to stop (its slider's range, 1 mm past the lock) at full
rebound, at ride height and at full bump, the two ends being the damper's
(the `travel` study's); the rear, which does not steer, over its `travel`
and `roll` studies. Per side, the corner -- the wheel (tire and rim), the
machined upright, the motor and its end cap, the caliper, the disc -- is
checked against every occurrence that moves relative to its upright: the
frame's tubes and tabs near the axle (`chassis_*`, `tab_*`), the links, the
rocker, the damper, the ARB, the rack, the joints' bought parts: one
`motion_clearance` requirement of the suspension per side over the axle's
studies, which drops the pairs that never move relative to each other,
screens the rest on their boxes within the bound + 15 mm and measures what
is left at every sample that can hold the minimum
(docs/assemblies/README.md#nearest-approach-over-a-motion). The wheel's
held to 5 mm (T 2.6.4's figure; a tire is held to it as well, which is
stricter than T 2.8.3's "no contact"), the rest of the corner to 2 mm
(packaging). Excepted, as the existing corner checks do: the upright
against the wishbones and the tie rod (or toe link) and their joints' outer
rings, which meet it at the ball joints.

What is not here: the wings, the bodywork and the real frame, which only
the car holds; `car_wheels_over_motion` checks them in the car.
"""
import time

import numpy as np

import fs_spec as S

SUFFIX = {"front": "F", "rear": "R"}
STUDIES = {"front": ("lock_rebound", "lock_static", "lock_bump"),
           "rear": ("travel", "roll")}
WHEEL_MIN_MM = 5.0      # T 2.6.4
CORNER_MIN_MM = 2.0     # packaging (corner_assembly's members' bound)
SCREEN_MM = 15.0        # within_mm = bound + this: nearer pairs are named
CORNER = ("rim_{s}", "tire_{s}", "upright_mach_{s}", "motor_{s}", "motor end cap {s}",
          "caliper_{s}", "disc_{s}")
AT_BALL_JOINTS = ("lca", "uca", "tierod")


def _rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _joint_rings(axle, side):
    """The occurrence ids of the joints' parts that ride with a link at the
    upright (the outer ring of each ball joint and of the tie rod's or toe
    link's rod end)."""
    sj = S.read_stage_data("suspension")["axles"][axle]
    X = SUFFIX[axle]
    out = set()
    for k in ("lbj", "ubj", "tro"):
        j = sj["joints"].get(f"{k} {X}{side}")
        if j:
            out.add(j.get("outer"))
    return out


def run(d, axles=("front", "rear"), clock=None, recompute=False):
    """Per axle and side, the corner against everything that moves relative
    to it, over the lock x travel studies: `motion_clearance` requirements
    of the suspension over the axle's studies (the wheel held to
    WHEEL_MIN_MM, the rest of the corner to CORNER_MIN_MM), checked; the
    rows for T 2.6.4 and T 2.8.3. The app drops the pairs that do not move
    relative to each other and screens the rest on their boxes
    (docs/assemblies/README.md#nearest-approach-over-a-motion)."""
    out = {}
    rows_all = []
    for axle in axles:
        t0 = time.time()
        X = SUFFIX[axle]
        from lobole.sdk import App
        a_ = App(d).assembly(f"susp_{axle}", create=False)
        a_.activate()
        asm = a_.id
        occs = d.call("list_occurrences")["occurrences"]
        by_name = {}
        for o in occs:
            by_name.setdefault(o["name"], []).append(o["id"])
        studies = {s["name"]: s for s in
                   d.call("list_motion_studies")["studies"]}
        sids = []
        for k in STUDIES[axle]:
            sname = f"{axle} {k}"
            if sname not in studies:
                raise SystemExit(f"{sname}: no such study (the suspension "
                                 "stage makes it: rerun it)")
            sids.append(studies[sname]["id"])
            if recompute:
                d.request("run_motion_study", {"study": sids[-1],
                                               "recompute": True},
                          timeout=1800)
        ax_out = {"studies": {k: {"id": studies[f"{axle} {k}"]["id"],
                                  "from": studies[f"{axle} {k}"]["from"],
                                  "to": studies[f"{axle} {k}"]["to"],
                                  "unit": studies[f"{axle} {k}"]["unit"]}
                              for k in STUDIES[axle]}}
        req_ids = {}
        for side in ("L", "R"):
            s = f"{X}{side}"
            corner = {c.format(s=s): by_name[c.format(s=s)][0] for c in CORNER
                      if c.format(s=s) in by_name}
            up = corner.get(f"upright_mach_{s}")
            # the upright meets the wishbones and the tie rod (or toe
            # link) and their joints' outer rings at the ball joints
            meets = [by_name[f"{p}_{s}"][0] for p in AT_BALL_JOINTS
                     if f"{p}_{s}" in by_name]
            ids = {o["id"] for o in occs}
            meets += [r for r in _joint_rings(axle, side) if r in ids]
            for wheel in (True, False):
                of = [i for n, i in corner.items()
                      if n.startswith(("rim_", "tire_")) == wheel]
                bound = WHEEL_MIN_MM if wheel else CORNER_MIN_MM
                nm = (f"{axle} {s}: the {'wheel' if wheel else 'corner'} "
                      "clears what moves relative to it")
                meas = {"kind": "motion_clearance", "document": asm,
                        "studies": sids, "of": of,
                        "within_mm": bound + SCREEN_MM, "mode": "mesh",
                        "limit": 10}
                if not wheel and up is not None and meets:
                    meas["except"] = [[up, m] for m in meets]
                rq = d.call("add_requirement", name=nm, measure=meas,
                            bound={"kind": "at_least", "value": bound},
                            source=("T 2.6.4, T 2.8.3" if wheel
                                    else "packaging (corner in motion)"))
                req_ids[nm] = (rq.get("id"), wheel, bound)
        chk = d.request("check_requirements",
                        {"ids": [v[0] for v in req_ids.values()]},
                        timeout=3600)
        st = {r.get("id"): r for r in
              d.call("list_requirements").get("requirements", [])}
        rows = []
        for nm, (rid, wheel, bound) in req_ids.items():
            r = st.get(rid, {})
            det = r.get("detail") if isinstance(r.get("detail"), dict) \
                else {}
            near = (det.get("pairs") or [{}])[0]
            rows.append({"name": nm, "wheel": wheel, "bound_mm": bound,
                         "state": r.get("state"), "value": r.get("value"),
                         "nearest": {k: near.get(k) for k in (
                             "a_name", "b_name", "gap_mm", "clash",
                             "study", "sample")},
                         "pairs_measured": det.get("pairs_measured"),
                         "pairs_rigid": det.get("pairs_rigid")})
        ax_out["requirements"] = rows
        ax_out["summary"] = chk.get("summary")
        ax_out["pairs_measured"] = sum(r["pairs_measured"] or 0
                                       for r in rows)
        ax_out["s"] = round(time.time() - t0, 1)
        if clock:
            clock(f"corner {axle}: in motion, {len(rows)} requirements", t0)
        out[axle] = ax_out
        rows_all += rows
    out["rules"] = rule_rows(out, rows_all)
    return out


def _least(rows):
    vals = [r for r in rows if isinstance(r.get("value"), (int, float))]
    if not vals:
        return None
    w = min(vals, key=lambda r: r["value"])
    n = w.get("nearest") or {}
    return {"mm": round(w["value"], 2), "pair": f"{w['name']}: "
            f"{n.get('a_name')} / {n.get('b_name')}"}


def rule_rows(out, rows):
    import fs_rules as R
    wheel = [r for r in rows if r["wheel"]]
    bad = [r for r in wheel if r["state"] != "pass"]
    # an unresolved one (a clash has no value) is a contact
    contact = [r for r in wheel if r["state"] != "pass" and not (
        isinstance(r.get("value"), (int, float)) and r["value"] > 0)]
    studies = {ax: v["studies"] for ax, v in out.items()
               if isinstance(v, dict) and "studies" in v}
    least = _least(wheel)
    others = [r for r in rows if not r["wheel"]]
    v264 = {"least_wheel_mm": least, "pairs": len(wheel),
            "failing": [f"{r['name']}: {r['state']} {r['value']}"
                        for r in bad][:12],
            "studies": studies}
    v283 = {"least_wheel_mm": least, "contacts": [
        f"{r['name']}: {r['state']} {r['value']}" for r in contact][:12],
        "rack_stops_mm": next((s["lock_static"]["to"] for ax, s in
                               studies.items() if "lock_static" in s), None),
        "corner_least_mm": _least(others),
        "corner_failing": [f"{r['name']}: {r['state']} {r['value']}"
                           for r in others if r["state"] != "pass"][:12]}
    how = ("the app's motion_clearance requirements (mesh: a floor) over "
           "the suspension's studies, the rack stop to stop at full rebound, "
           "ride height and full bump (the damper's ends); rear over travel "
           "and roll. The tire is held to the rim's 5 mm too. Not here: the "
           "wings, bodywork and the real frame (the car's check)")
    return [R.report("T 2.6.4", not bad if wheel else None, v264, how,
                     by="corner_motion"),
            R.report("T 2.8.3", not contact if wheel else None, v283, how,
                     by="corner_motion")]


# --- the whole car ------------------------------------------------------------

def car_wheels_over_motion(d, rack_mm=None, samples=9,
                           exclude=("Driver", "Hose clamps (worm drive)"),
                           travel_study="travel"):
    """T 2.8.3 in the CAR (`Car` assembly), by the app: each suspension
    placed flexible, a heave study per rack position (front: both stops
    and straight ahead, the rack held by the study's `holds`; rear: one)
    driving the left lower wishbone over the suspension's `travel` study's
    range, and two `motion_clearance` requirements of `Car` over those
    studies: the wheels (rim and tire) against every car leaf outside the
    suspensions held to WHEEL_MIN_MM, the rest of the corner (upright,
    motor and end cap, caliper, disc) to CORNER_MIN_MM
    (docs/assemblies/README.md#nearest-approach-over-a-motion). Left out:
    the car's routes and the hoses' clamps (their motion is
    stage_systems.routes_over_motion's) and the driver. Returns {axles:
    {front|rear: {studies, requirements}}, least_wheel_mm,
    least_corner_mm, corner_tight, rows: [fs_rules.report T 2.8.3]}; the
    car is left at static, rigid, as it was (its studies, configuration
    and requirements removed)."""
    import fs_hardpoints as H
    import fs_rules as R
    t_start = time.time()
    if rack_mm is None:
        lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
        rack_mm = (-(lock + 1.0), 0.0, lock + 1.0)
    car_id = {p["name"]: p["id"] for p in
              d.call("list_parts")["parts"]}["Car"]
    d.call("set_active_part", part="Car")
    top = d.call("list_occurrences")["occurrences"]
    occ = {o["name"]: o for o in top}
    routes = {r["name"] for r in d.call("list_routes")["routes"]}
    leaves = car_leaves(d, top, skip=("susp_front", "susp_rear")
                        + tuple(exclude), routes=routes)
    against = sorted(leaves)
    out, rows_w, rows_c = {}, [], []
    for axle in ("front", "rear"):
        sub = f"susp_{axle}"
        X = SUFFIX[axle]
        d.call("set_active_part", part=sub)
        sub_occs = d.call("list_occurrences")["occurrences"]
        mates = {m["name"]: m["id"] for m in d.call("list_mates")["mates"]}
        rel = {x["name"]: x["id"] for x in
               d.call("list_relations")["relations"]}
        tr = [s for s in d.call("list_motion_studies")["studies"]
              if s["name"] == f"{axle} {travel_study}"]
        if not tr:
            raise SystemExit(f"{sub}: no `{axle} {travel_study}` study (the "
                             "suspension stage makes it)")
        tr = tr[0]
        cfg, made = tr["configuration"], None
        if axle == "front":
            # the heave's configuration holds the rack at centre: one that
            # leaves it to the studies' holds
            made = cfg = d.call("add_configuration",
                                name="wheel check (rack free)")["id"]
            d.call("set_configuration", id=cfg,
                   suppressed_relations=[rel["roll"]])
        d.call("set_active_part", part="Car")
        sid = occ[sub]["id"]
        wheel, other = [], []
        for o in sub_occs:
            for c in CORNER:
                if o["name"] in (c.format(s=f"{X}L"), c.format(s=f"{X}R")):
                    (wheel if c.startswith(("rim_", "tire_")) else
                     other).append(f"{sid}/{o['id']}")
        d.request("set_occurrence_flexible", {"id": sid, "flexible": True})
        d.request("set_occurrence_configuration",
                  {"id": sid, "configuration": cfg})
        sids, studies = [], {}
        for rack in (rack_mm if axle == "front" else (None,)):
            kw = {"from": tr["from"], "to": tr["to"]}
            if rack is not None:
                kw["holds"] = [{"mate": mates["rack"], "path": [sid],
                                "value_mm": rack}]
            nm = (f"wheel check {axle} rack "
                  f"{'none' if rack is None else f'{rack:+.1f}'}")
            st = d.call("add_motion_study", name=nm, driver=mates["lca_L"],
                        driver_path=[sid], dof="rotation", samples=samples,
                        check_clash=False, **kw)
            sids.append(st["id"])
            studies[nm] = {"id": st["id"], "rack_mm": rack}
        reqs = {}
        for what, of, bound in (("wheels", wheel, WHEEL_MIN_MM),
                                ("corner", other, CORNER_MIN_MM)):
            nm = f"{axle} {what} clear of the car over lock x travel"
            reqs[what] = d.call("add_requirement", name=nm, measure={
                "kind": "motion_clearance", "document": car_id,
                "studies": sids, "of": of, "against": against,
                "within_mm": bound + SCREEN_MM, "mode": "exact",
                "limit": 10},
                bound={"kind": "at_least", "value": bound},
                source=("T 2.8.3" if what == "wheels"
                        else "packaging (corner in motion)"))["id"]
        d.request("check_requirements", {"ids": list(reqs.values())},
                  timeout=3600)
        got = {r["id"]: r for r in
               d.call("list_requirements")["requirements"]}
        ax = {"studies": studies, "requirements": {}}
        for what, rid in reqs.items():
            r = got[rid]
            det = r.get("detail") if isinstance(r.get("detail"), dict) \
                else {}
            pairs = [{k: p.get(k) for k in (
                "a_name", "b_name", "gap_mm", "clash", "volume_mm3",
                "study", "sample", "driver_deg")}
                for p in det.get("pairs") or []]
            row = {"state": r.get("state"), "value": r.get("value"),
                   "bound_mm": WHEEL_MIN_MM if what == "wheels"
                   else CORNER_MIN_MM, "of": len(wheel if what == "wheels"
                                                 else other),
                   "against": len(against), "pairs": pairs,
                   "measured": {k: det.get(k) for k in (
                       "pairs_within", "pairs_screened", "pairs_measured",
                       "pairs_rigid")}}
            ax["requirements"][what] = row
            (rows_w if what == "wheels" else rows_c).append((axle, row))
            d.call("remove_requirement", id=rid)
        for i in sids:
            d.call("remove_motion_study", study=i)
        d.request("set_occurrence_configuration",
                  {"id": sid, "configuration": 0})
        d.request("set_occurrence_flexible", {"id": sid, "flexible": False})
        if made is not None:
            d.call("set_active_part", part=sub)
            d.call("remove_configuration", id=made)
            d.call("set_active_part", part="Car")
        out[axle] = ax

    def least(rows):
        best = None
        for axle, r in rows:
            for p in r["pairs"]:
                g = p.get("gap_mm")
                if isinstance(g, (int, float)) and (
                        best is None or g < best["mm"]):
                    best = {"mm": round(g, 2), "corner": p["a_name"],
                            "other": p["b_name"], "axle": axle,
                            "study": p.get("study"),
                            "sample": p.get("sample")}
        return best
    contact = [f"{p['a_name']} / {p['b_name']}" for _, r in rows_w
               for p in r["pairs"] if p.get("clash") or (
                   isinstance(p.get("gap_mm"), (int, float))
                   and p["gap_mm"] <= 0.0)]
    tight = [f"{p['a_name']} / {p['b_name']}: "
             f"{'clash' if p.get('clash') else p.get('gap_mm')}"
             for _, r in rows_c for p in r["pairs"] if p.get("clash") or (
                 isinstance(p.get("gap_mm"), (int, float))
                 and p["gap_mm"] < CORNER_MIN_MM)]
    passed = all(r["state"] == "pass" for _, r in rows_w)
    how = ("the app's motion_clearance requirements of Car (exact) over a "
           "heave study per rack position (both stops and straight ahead, "
           "held by the studies' `holds`), each suspension flexible: the "
           "wheels against every car leaf outside the suspensions at least "
           f"{WHEEL_MIN_MM:g} mm, the rest of the corner {CORNER_MIN_MM:g} "
           "mm; the routes (hoses, brake lines, cables) are "
           "stage_systems.routes_over_motion's")
    return {"axles": out, "least_wheel_mm": least(rows_w),
            "least_corner_mm": least(rows_c), "corner_tight": tight,
            "s": round(time.time() - t_start, 1),
            "rows": [R.report("T 2.8.3", passed and not contact,
                              {"least_wheel_mm": least(rows_w),
                               "contacts": contact[:12],
                               "least_corner_mm": least(rows_c)},
                              how, by="corner_motion (car)")]}


def car_leaves(d, top, skip=(), routes=()):
    """Every part occurrence of the car outside `skip` (names) and
    the routes' bodies (`routes`: their motion is checked as routes, by
    stage_systems.routes_over_motion), as {path: (occurrence, R, t)} with
    its world placement, a sub-assembly's leaves by their id path, every
    level down."""
    out = {}

    def walk(occs, prefix, Rp, tp):
        for o in occs:
            if not o.get("visible", True):
                continue
            base = o["name"].removesuffix(" (R)")
            if o["name"] in skip or base in skip:
                continue
            if o["name"] in routes or base in routes:
                continue
            R = _rot(o["transform"]["orientation"])
            t = np.array(o["transform"]["position"], float)
            R, t = Rp @ R, Rp @ t + tp
            path = f"{prefix}{o['id']}"
            if o.get("ref_kind") == "part":
                out[path] = (o, R, t)
                continue
            d.call("set_active_part", part=o["part_id"])
            try:
                inner = d.call("list_occurrences")["occurrences"]
            finally:
                d.call("set_active_part", part="Car")
            walk(inner, path + "/", R, t)
    walk(top, "", np.eye(3), np.zeros(3))
    return out
