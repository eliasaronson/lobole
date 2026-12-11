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
rocker, the damper, the ARB, the rack, the joints' bought parts. A pair is
measured when the app's poses bring their boxes within the bound + 15 mm
at some sample (`screen`); every other pair is further apart than that at
every sample. Each measured pair is a clearance requirement over its study:
the wheel's held to 5 mm (T 2.6.4's figure; a tire is held to it as well,
which is stricter than T 2.8.3's "no contact"), the rest of the corner to
2 mm (packaging). Excluded, as the existing corner checks do: the upright
against the wishbones and the tie rod (or toe link) and their joints' outer
rings, which meet it at the ball joints.

What is not here: the wings, the bodywork and the real frame, which only
the car holds; `car_wheels_over_motion` checks them in the car.
"""
import json
import time
from pathlib import Path

import numpy as np

import fs_spec as S

OUT = Path(S.out_dir())
SUFFIX = {"front": "F", "rear": "R"}
STUDIES = {"front": ("lock_rebound", "lock_static", "lock_bump"),
           "rear": ("travel", "roll")}
WHEEL_MIN_MM = 5.0      # T 2.6.4
CORNER_MIN_MM = 2.0     # packaging (corner_assembly's members' bound)
SCREEN_MM = 15.0        # boxes further apart than bound + this: not measured
CORNER = ("rim_{s}", "tire_{s}", "upright_mach_{s}", "motor_{s}", "motor end cap {s}",
          "caliper_{s}", "disc_{s}")
AT_BALL_JOINTS = ("lca", "uca", "tierod")


def _rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def local_boxes(d, occs, cache=None):
    """Each occurrence's box in its own coordinates (the union of its
    part's bodies' measured boxes), reflected in local Y where the
    occurrence is a mirrored placement (the app places a mirror as R S p +
    t, S = diag(1, -1, 1))."""
    cache = {} if cache is None else cache
    out = {}
    for o in occs:
        pid = o.get("part_id")
        if pid is None:
            continue
        if pid not in cache:
            with S.probe_muted(d):
                try:
                    mp = d.call("mass_properties", part=pid)
                    los = [b["bbox_min"] for b in mp.get("bodies", [])
                           if b.get("bbox_min")]
                    his = [b["bbox_max"] for b in mp.get("bodies", [])
                           if b.get("bbox_max")]
                    cache[pid] = ((np.min(los, axis=0), np.max(his, axis=0))
                                  if los else None)
                except Exception:       # noqa: BLE001 - an empty part: no box
                    cache[pid] = None
        b = cache[pid]
        if b is None:
            continue
        lo, hi = np.array(b[0], float), np.array(b[1], float)
        if (o.get("transform") or {}).get("mirror"):
            lo[1], hi[1] = -hi[1], -lo[1]
        out[o["id"]] = (lo, hi)
    return out


def _world(lo, hi, R, t):
    c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                  for z in (lo[2], hi[2])])
    w = c @ R.T + t
    return w.min(axis=0), w.max(axis=0)


def _gap(a, b):
    g = np.maximum(0.0, np.maximum(a[0] - b[1], b[0] - a[1]))
    return float(np.linalg.norm(g))


def poses(run, static):
    """Per sample {occurrence: (R, t)}, the static placement for any the
    sample does not list."""
    out = []
    for s in run.get("samples", []):
        if not s.get("solved", True):
            continue
        P = dict(static)
        for p in s.get("poses", []):
            P[p["occurrence"]] = (_rot(p["orientation"]),
                                  np.array(p["position"], float))
        out.append(P)
    return out


def rigid_with(samples, ref, ids, tol=1e-4):
    """The occurrences whose placement relative to `ref` is the same at
    every sample (fastened to it, or carried with it)."""
    keep = []
    R0, t0 = samples[0][ref]
    for i in ids:
        Ri, ti = samples[0][i]
        rel_R, rel_t = R0.T @ Ri, R0.T @ (ti - t0)
        same = True
        for P in samples[1:]:
            Rr, tr = P[ref]
            Rj, tj = P[i]
            if (np.abs(Rr.T @ Rj - rel_R).max() > tol
                    or np.abs(Rr.T @ (tj - tr) - rel_t).max() > 1e-3):
                same = False
                break
        if same:
            keep.append(i)
    return set(keep)


def screen(samples, boxes, A, B, margin):
    """Pairs (a in A, b in B) whose world boxes come within `margin` at some
    sample: {(a, b): (smallest box gap, its sample index)}."""
    best = {}
    for k, P in enumerate(samples):
        wa = {a: _world(*boxes[a], *P[a]) for a in A if a in boxes}
        wb = {b: _world(*boxes[b], *P[b]) for b in B if b in boxes}
        for a, ba in wa.items():
            for b, bb in wb.items():
                g = _gap(ba, bb)
                if g < margin and g < best.get((a, b), (1e9,))[0]:
                    best[(a, b)] = (g, k)
    return best


def _joint_rings(axle, side):
    """The joints' parts that ride with a link at the upright (the outer
    ring of each ball joint and of the tie rod's or toe link's rod end)."""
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
    to it, over the lock x travel studies; requirements, checked; the rows
    for T 2.6.4 and T 2.8.3."""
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
        name_of = {o["id"]: o["name"] for o in occs}
        static = {o["id"]: (_rot(o["transform"]["orientation"]),
                            np.array(o["transform"]["position"], float))
                  for o in occs}
        boxes = local_boxes(d, occs)
        studies = {s["name"]: s for s in
                   d.call("list_motion_studies")["studies"]}
        runs = {}
        for k in STUDIES[axle]:
            sname = f"{axle} {k}"
            if sname not in studies:
                raise SystemExit(f"{sname}: no such study (the suspension "
                                 "stage makes it: rerun it)")
            req_p = {"study": studies[sname]["id"], "include_poses": True}
            if recompute:
                req_p["recompute"] = True
            r = d.request("run_motion_study", req_p, timeout=1800)
            unsolved = [s["index"] for s in r["samples"]
                        if not s.get("solved", True)]
            if unsolved:
                raise SystemExit(f"{sname}: samples {unsolved} unsolved")
            runs[k] = poses(r, static)
        ax_out = {"studies": {k: {"id": studies[f"{axle} {k}"]["id"],
                                  "from": studies[f"{axle} {k}"]["from"],
                                  "to": studies[f"{axle} {k}"]["to"],
                                  "unit": studies[f"{axle} {k}"]["unit"]}
                              for k in runs},
                  "pairs": {}}
        req_ids = {}
        for side in ("L", "R"):
            s = f"{X}{side}"
            ref = by_name[f"upright_{s}"][0]
            every = [P for k in runs for P in runs[k]]
            moving = set(name_of) - rigid_with(every, ref, list(name_of))
            corner = [by_name[c.format(s=s)][0] for c in CORNER
                      if c.format(s=s) in by_name]
            links = {by_name[f"{p}_{s}"][0] for p in AT_BALL_JOINTS
                     if f"{p}_{s}" in by_name}
            rings = _joint_rings(axle, side)
            up = by_name.get(f"upright_mach_{s}", [None])[0]
            for k, samples in runs.items():
                pairs = screen(samples, boxes, corner, moving,
                               max(WHEEL_MIN_MM, CORNER_MIN_MM) + SCREEN_MM)
                for (a, b), (g, i) in sorted(pairs.items()):
                    if a == up and (b in links or b in rings):
                        continue
                    wheel = name_of[a].startswith(("rim_", "tire_"))
                    bound = WHEEL_MIN_MM if wheel else CORNER_MIN_MM
                    if g >= bound + SCREEN_MM:
                        continue
                    nm = (f"{axle} {k}: {name_of[a]} clears {name_of[b]} "
                          f"#{b}")
                    rq = d.call("add_requirement", name=nm, measure={
                        "kind": "clearance", "document": asm, "a": a,
                        "b": b, "mode": "mesh",
                        "motion_study": studies[f"{axle} {k}"]["id"]},
                        bound={"kind": "at_least", "value": bound},
                        source=("T 2.6.4, T 2.8.3" if wheel
                                else "packaging (corner in motion)"))
                    req_ids[nm] = (rq.get("id"), wheel, bound,
                                   round(g, 1), i)
        chk = d.request("check_requirements",
                        {"ids": [v[0] for v in req_ids.values()]},
                        timeout=3600)
        st = {r.get("name"): r for r in chk.get("requirements", [])}
        rows = []
        for nm, (rid, wheel, bound, g, i) in req_ids.items():
            r = st.get(nm, {})
            rows.append({"name": nm, "wheel": wheel, "bound_mm": bound,
                         "state": r.get("state"), "value": r.get("value"),
                         "box_gap_mm": g, "box_gap_sample": i})
        ax_out["requirements"] = rows
        ax_out["summary"] = chk.get("summary")
        ax_out["pairs_measured"] = len(rows)
        ax_out["s"] = round(time.time() - t0, 1)
        if clock:
            clock(f"corner {axle}: in motion, {len(rows)} pairs", t0)
        out[axle] = ax_out
        rows_all += rows
    out["rules"] = rule_rows(out, rows_all)
    return out


def _least(rows):
    vals = [r for r in rows if isinstance(r.get("value"), (int, float))]
    if not vals:
        return None
    w = min(vals, key=lambda r: r["value"])
    return {"mm": round(w["value"], 2), "pair": w["name"]}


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
    how = ("the app's clearance requirements (mesh: a floor) over the "
           "suspension's studies, the rack stop to stop at full rebound, "
           "ride height and full bump (the damper's ends); rear over travel "
           "and roll. The tire is held to the rim's 5 mm too. Not here: the "
           "wings, bodywork and the real frame (the car's check)")
    return [R.report("T 2.6.4", not bad if wheel else None, v264, how,
                     by="corner_motion"),
            R.report("T 2.8.3", not contact if wheel else None, v283, how,
                     by="corner_motion")]


# --- the whole car ------------------------------------------------------------

def car_wheels_over_motion(d, rack_mm=None, samples=9, margin=25.0,
                           exclude=("Driver", "Hose clamps (worm drive)"),
                           travel_study="travel"):
    """T 2.8.3 / T 2.6.4 in the CAR (`Car` assembly): each suspension
    placed flexible, a motion study per rack position (front: both stops
    and straight ahead; rear: none) driving the left lower wishbone over
    the suspension's `travel` study's range, every sample's inner poses
    read back; each corner leaf (wheel, upright, motor, caliper, disc) is
    screened against every car leaf outside its suspension by their boxes
    at those poses, and each pair within `margin` is measured with the
    app's exact `interference` at the sample where its boxes come closest
    (the live assembly left there by `run_motion_study {leave_at}`). Left
    out: the car's routes (hoses, brake lines) and the hoses' clamps, and
    the parts that ride on the corner from outside the suspension (the end
    cap's fittings, gland and brake union, the phase cables: `riders`),
    which all stand where they were built while the corner moves; their
    motion is stage_systems.routes_over_motion's check. The driver too.

    A clearance requirement does not follow a flexible placement's inner
    poses (docs/requirements/README.md#not-done), which is why this poses
    the car and measures instead. Returns {pairs: [...], least_wheel_mm,
    least_corner_mm, corner_tight, riders, rows: [fs_rules.report T 2.8.3]};
    the car is left at static, rigid, as it was (its studies and
    configurations removed)."""
    import fs_hardpoints as H
    import fs_rules as R
    t_start = time.time()
    if rack_mm is None:
        lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
        rack_mm = (-(lock + 1.0), 0.0, lock + 1.0)
    d.call("set_active_part", part="Car")
    top = d.call("list_occurrences")["occurrences"]
    occ = {o["name"]: o for o in top}
    pairs, studies, riders_all = [], {}, {}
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
        held = []
        for rack in (rack_mm if axle == "front" else (None,)):
            if rack is None:
                held.append((None, tr["configuration"]))
                continue
            c = d.call("add_configuration",
                       name=f"wheel check rack {rack:+.1f}")["id"]
            d.call("set_configuration", id=c, mate_overrides=[
                {"mate": mates["rack"], "offset": rack}],
                suppressed_relations=[rel["roll"]])
            held.append((rack, c))
        d.call("set_active_part", part="Car")
        sid = occ[sub]["id"]
        # the car's leaves: every top-level part occurrence outside this
        # suspension, and every sub-assembly's leaves (by path) but this one
        routes = {r["name"] for r in d.call("list_routes")["routes"]}
        # (the other axle's suspension is out of the wheel's reach; the
        # clamps are the hoses', which are routes)
        leaves = car_leaves(d, top, skip=("susp_front", "susp_rear")
                            + tuple(exclude), routes=routes)
        cboxes = {}
        lb = leaf_boxes(d, leaves, cboxes)
        corner = {}
        for side in "LR":
            for c in CORNER:
                nm = c.format(s=f"{X}{side}")
                for o in sub_occs:
                    if o["name"] == nm:
                        corner[o["id"]] = o
        ib = local_boxes(d, list(corner.values()), cboxes)
        Rs, ts = (_rot(occ[sub]["transform"]["orientation"]),
                  np.array(occ[sub]["transform"]["position"], float))
        # the parts that ride on the corner from outside the suspension
        # (the fittings, glands and unions on the motor's end cap, what is
        # on them): they stand where they were built while the corner
        # moves, so they are not the corner's to clear; found at static,
        # touching a corner leaf or a rider of one
        static = {cid: _world(*ib[cid], Rs @ _rot(co["transform"][
            "orientation"]), Rs @ np.array(co["transform"]["position"],
                                           float) + ts)
            for cid, co in corner.items() if cid in ib}
        rid = riders(d, sid, static, lb)
        riders_all[axle] = sorted({leaves[p_][0]["name"] for p_ in rid})
        lb = {p_: b_ for p_, b_ in lb.items() if p_ not in rid}
        d.request("set_occurrence_flexible", {"id": sid, "flexible": True})
        for rack, c in held:
            d.request("set_occurrence_configuration",
                      {"id": sid, "configuration": c})
            st = d.call("add_motion_study",
                        name=f"wheel check {axle} rack "
                        f"{'none' if rack is None else f'{rack:+.1f}'}",
                        driver=mates["lca_L"], driver_path=[sid],
                        dof="rotation", samples=samples, check_clash=False,
                        **{"from": tr["from"], "to": tr["to"]})
            rs = d.request("run_motion_study", {"study": st["id"],
                                                "include_poses": True},
                           timeout=1800)
            studies[st["name"]] = {"id": st["id"], "rack_mm": rack,
                                   "samples": len(rs.get("samples", []))}
            near = []
            for k, s in enumerate(rs.get("samples", [])):
                if not s.get("solved", True):
                    studies[st["name"]].setdefault("unsolved", []).append(k)
                    continue
                P = {}
                for p in s.get("poses", []):
                    o = p.get("path") or p["occurrence"]
                    key = tuple(o) if isinstance(o, list) else o
                    P[key] = (_rot(p["orientation"]),
                              np.array(p["position"], float))
                for cid, co in corner.items():
                    pose = P.get((sid, cid))
                    if cid not in ib:
                        continue
                    if pose is None:
                        # the sample lists the moving inner occurrences by
                        # path; one it does not list stands where the
                        # sub-assembly puts it
                        studies[st["name"]]["static_poses"] = studies[
                            st["name"]].get("static_poses", 0) + 1
                        R0 = _rot(co["transform"]["orientation"])
                        t0_ = np.array(co["transform"]["position"], float)
                        pose = (Rs @ R0, Rs @ t0_ + ts)
                    wc = _world(*ib[cid], *pose)
                    for path, (blo, bhi) in lb.items():
                        g = _gap(wc, (blo, bhi))
                        if g < margin:
                            near.append((g, k, cid, path))
            # the closest sample per pair
            best = {}
            for g, k, cid, path in near:
                if g < best.get((cid, path), (1e9,))[0]:
                    best[(cid, path)] = (g, k)
            by_k = {}
            for (cid, path), (g, k) in best.items():
                by_k.setdefault(k, []).append((cid, path, g))
            for k in sorted(by_k):
                # the live car left at that sample (one solve), then each
                # pair measured as it stands
                d.request("run_motion_study", {"study": st["id"],
                                               "leave_at": k}, timeout=600)
                for cid, path, g in by_k[k]:
                    r = d.call("interference", a=f"{sid}/{cid}",
                               b=int(path) if path.isdigit() else path,
                               mode="exact")
                    wheel = corner[cid]["name"].startswith(("rim_", "tire_"))
                    pairs.append({
                        "axle": axle, "rack_mm": rack, "sample": k,
                        "corner": corner[cid]["name"],
                        "other": leaves[path][0]["name"], "path": path,
                        "box_gap_mm": round(g, 1), "state": r.get("state"),
                        "distance_mm": r.get("distance"), "wheel": wheel,
                        "bound_mm": WHEEL_MIN_MM if wheel
                        else CORNER_MIN_MM})
            d.call("remove_motion_study", study=st["id"])
        d.request("set_occurrence_configuration",
                  {"id": sid, "configuration": 0})
        d.request("set_occurrence_flexible", {"id": sid, "flexible": False})
        d.call("set_active_part", part=sub)
        for rack, c in held:
            if rack is not None:
                d.call("remove_configuration", id=c)
        d.call("set_active_part", part="Car")
    w = [p for p in pairs if p["wheel"]]
    o = [p for p in pairs if not p["wheel"]]

    def least(ps):
        v = [p for p in ps if isinstance(p.get("distance_mm"), (int, float))]
        if not v:
            return None
        m = min(v, key=lambda p: p["distance_mm"])
        return {"mm": round(m["distance_mm"], 2), "corner": m["corner"],
                "other": m["other"], "rack_mm": m["rack_mm"]}
    contact = [p for p in w if p["state"] in ("clash", "touching")]
    # the corner's other parts against the car: packaging, no rule
    tight = [p for p in o if p["state"] in ("clash", "touching") or
             (p.get("distance_mm") is not None
              and p["distance_mm"] < CORNER_MIN_MM)]
    how = ("the car with each suspension flexible, the rack at both stops "
           "and straight ahead, the lower wishbone over the damper's "
           "travel; corner leaves screened by box against every car leaf, "
           "pairs within 25 mm measured (interference, exact) at their "
           "closest sample; the routes (hoses, brake lines, cables) are "
           "stage_systems.routes_over_motion's. T 2.6.4 is the corner "
           "stage's: nothing of the car outside the suspension is "
           "radially inside a rim")
    return {"pairs": pairs, "studies": studies, "riders": riders_all,
            "least_wheel_mm": least(w), "least_corner_mm": least(o),
            "corner_tight": [f"{p['corner']} / {p['other']} rack "
                             f"{p['rack_mm']}: {p['state']} "
                             f"{p['distance_mm']}" for p in tight],
            "s": round(time.time() - t_start, 1),
            "rows": [R.report("T 2.8.3", not contact,
                              {"least_wheel_mm": least(w),
                               "contacts": [f"{p['corner']} / {p['other']} "
                                            f"rack {p['rack_mm']}"
                                            for p in contact][:12],
                               "least_corner_mm": least(o)},
                              how, by="corner_motion (car)")]}


def riders(d, sid, static, lb, hops=2):
    """Car leaves (paths) that touch the static corner, or touch one that
    does (up to `hops`): the exact `interference` of each pair whose boxes
    meet within 2 mm, `touching` or `clash` (a press fit, a thread) or
    under 0.5 mm apart."""
    found = set()
    front = {f"{sid}/{c}": b for c, b in static.items()}
    for _ in range(hops):
        new = {}
        for a, ba in front.items():
            for p_, bb in lb.items():
                if p_ in found or p_ in new or _gap(ba, bb) > 2.0:
                    continue
                r = d.call("interference", a=int(a) if a.isdigit() else a,
                           b=int(p_) if p_.isdigit() else p_, mode="exact")
                if r.get("state") in ("touching", "clash") or (
                        r.get("distance") is not None
                        and r["distance"] < 0.5):
                    new[p_] = bb
        found |= set(new)
        front = new
        if not front:
            break
    return found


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


def leaf_boxes(d, leaves, cache):
    """World boxes of the car's leaves at static."""
    out = {}
    for path, (o, R, t) in leaves.items():
        b = local_boxes(d, [o], cache).get(o["id"])
        if b is not None:
            out[path] = _world(*b, R, t)
    return out
