# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame under the car's design cases, loaded through the car's own
suspension (stage_car_loads.py).

Until round 26 the frame stage resolved each tyre's force through the
links itself (fs_frame_beam.corner_loads) and moved every pickup's force
onto a tube by hand. Now each suspension assembly holds the Frame (fixed),
its tabs welded to it, the rocker, the rack and the ARB on it, and a
reaction case per design case under a configuration whose mates are the
load path (docs/assemblies/README.md#reaction-cases); the frame's beam
study reads what each of the Frame's mates carries
(docs/simulation/README.md#a-load-from-a-reaction-case). A hardpoint, a
tab or a mass that moves makes the study's result stale.

The car: `car` = (kg with the driver, CoG height mm, the front axle's
share), the design's (fs_hardpoints) or the car as weighed (car_mass).
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_corner as C             # noqa: E402
import fs_frame as F              # noqa: E402
import fs_frame_beam as B         # noqa: E402
import fs_hardpoints as H         # noqa: E402
import fs_spec as S               # noqa: E402

AXLES = ("front", "rear")
CONFIG = "load path on the frame"
FRAME = "Frame"
# the kinematic mates to the chassis stand-in, whose place the tabs' rod
# ends and the Frame's own mates take in the load path
KINEMATIC = ("lca_L", "lca_R", "uca_L", "uca_R", "rocker_L", "rocker_R",
             "arb_L", "arb_R", "rack")
ON_FRAME = ("rocker_L", "rocker_R")
# the rack slides in its mount, whose strip is bolted to a tab inboard of
# each lower rail (fs_car_mount): held at the two tabs, so its load goes
# into the rails there and not into whatever tube passes its middle
RACK_HOLDS = ("rack hold L", "rack hold R")
RACK_BOLT_IN = 11.0     # the strip's bolts inboard of the rails' side
# (the anti-roll bar's arms turn free in their bearings: it carries nothing,
# and in roll its share is left on the dampers, whose frame eyes' load is so
# an upper bound)


def ok(r, what):
    if isinstance(r, dict) and (r.get("error") or
                                r.get("regen", {}).get("failed")):
        raise SystemExit(f"{what}: {r.get('error') or r['regen']['failed']}")
    return r


def design_car():
    return (float(H.CAR_KG), float(H.COG_H), float(H.FRONT_FRAC))


def cases(car):
    """{case: {(axle, "L" | "R"): the tyre's force on the car (N, car
    frame: x aft, y left, z up)}}, the four tyres of one instant:

    - braking 1.5 g: the front tyres' forces as fs_corner gives them, the
      rear the rest of 1.5 m g on the rear's dynamic load;
    - cornering 1.6 g to the right: the left wheels outer, the inner at
      static less the transfer and the outer's friction ratio;
    - bump 3 g on all four wheels (a landing);
    - traction 1 g: the rear motors' peak, the front the rest of the 1 g
      (a 4WD launch), each on its dynamic load."""
    m, h_mm, ff = car
    g0, h, wb = S.G, h_mm / 1000.0, S.WHEELBASE_MM / 1000.0
    fr, rr = C.load_cases_front(car), C.load_cases_rear(car)
    v = lambda *a: np.asarray(a, float)     # noqa: E731
    out = {}
    fb = v(*fr["braking"]["F"])
    rb = v((1.5 * m * g0 - 2.0 * fb[0]) / 2.0, 0.0,
           m * g0 * ((1.0 - ff) - h / wb * 1.5) / 2.0)
    out["braking 1.5 g"] = {("front", s): fb for s in "LR"} | \
        {("rear", s): rb for s in "LR"}
    t = {}
    for axle, c, fz0 in (("front", fr["cornering"], m * g0 * ff / 2.0),
                         ("rear", rr["cornering"], m * g0 * (1 - ff) / 2.0)):
        fo = v(*c["F"])
        fz_in = max(0.0, 2.0 * fz0 - fo[2])
        t[(axle, "L")] = fo
        t[(axle, "R")] = v(0.0, fo[1] / fo[2] * fz_in, fz_in)
    out["cornering 1.6 g"] = t
    out["bump 3 g"] = {(ax, s): v(*c["bump"]["F"]) for ax, c in
                       (("front", fr), ("rear", rr)) for s in "LR"}
    ft = v(*rr["traction"]["F"])
    fx = (-1.0 * m * g0 - 2.0 * ft[0]) / 2.0
    ff_ = v(min(fx, 0.0), 0.0, m * g0 * (ff - h / wb * 1.0) / 2.0)
    out["traction 1 g"] = {("rear", s): ft for s in "LR"} | \
        {("front", s): ff_ for s in "LR"}
    return out


def gravity_of(tyres, m):
    """The effective gravity (m/s^2) the tyres' forces hold the whole car
    under: its weight and its inertia."""
    return -sum(tyres.values()) / m


# --- the load path -----------------------------------------------------------
def rack_tabs(g):
    """Where the rack mount's strip is bolted down, left and right: beside
    each lower rail, on its top."""
    import fs_car_mount as CM
    import fs_controls as FC
    rm = FC.rack_mount(g.lay, g)
    x, z = float(rm["centre_xz"][0]), float(rm["strip"]["z"][0])
    y = abs(CM.rail_y(g, "L", x)) - F.R_TUBE - RACK_BOLT_IN
    return [(x, y, z), (x, -y, z)]


def frames_on_frame(d, g):
    """The chassis stand-ins' Frames the rockers turn on, and the rack's two
    holds, as explicit Frames of the Frame part (the holds of the rack
    too): {(axle, mate): the Frame's name}."""
    made = {}

    def frame(part, name, o, z, x):
        d.call("set_active_part", part=part)
        ok(d.call("add_feature", feature={
            "type": "Frame", "name": name, "kind": "explicit",
            "origin": [float(v) for v in o], "z_axis": list(z),
            "x_axis": list(x)}), f"{part}: Frame {name}")
    for axle in AXLES:
        d.call("set_active_part", part=f"chassis_{axle}")
        got = {m: d.call("frame", frame=m) for m in ON_FRAME}
        for m, f in got.items():
            made[(axle, m)] = f"{axle} {m}"
            frame(FRAME, made[(axle, m)], f["origin"], f["z"], f["x"])
    for name, p in zip(RACK_HOLDS, rack_tabs(g)):
        for part in (FRAME, "rack_front"):
            frame(part, name, p, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    return made


def load_path(d, axle, on_frame):
    """The axle's assembly with the Frame in it and the `load path`
    configuration. Returns {occ, mates, config, moving}."""
    asm = f"susp_{axle}"
    d.call("set_active_part", part=asm)
    listed = d.call("list_occurrences")["occurrences"]
    occ = {o["name"]: o["id"] for o in listed}
    mates = {m["name"]: m for m in d.call("list_mates")["mates"]}
    rel = [r["id"] for r in d.call("list_relations")["relations"]]
    fr = ok(d.call("add_occurrence", part=FRAME, fixed=True, name=FRAME,
                   transform={"position": [0, 0, 0],
                              "orientation": [0, 0, 0, 1]}), "Frame")["id"]
    tabs = sorted(n for n in occ if n.startswith("tab_"))
    w = d.request("add_mate", {"name": "tabs on the frame",
                               "joint": {"kind": "weld"}, "a": tabs,
                               "b": [FRAME], "all": True}, timeout=900)
    if w.get("apart"):
        raise SystemExit(f"{asm}: tabs apart from the frame: {w['apart']}")
    mine = {}
    for nm in ON_FRAME:
        m = mates[nm]
        mine[nm] = ok(d.call(
            "add_mate", type=m["type"], name=f"{nm} (frame)",
            a={"occurrence": fr, "frame": on_frame[(axle, nm)]},
            b={"occurrence": m["b"]["occurrence"],
               "frame": m["b"]["anchor"]["frame"]},
            flipped=m.get("flipped", False)), nm)["id"]
    for nm in RACK_HOLDS if "rack" in mates else ():
        mine[nm] = ok(d.call(
            "add_mate", type="slider", name=f"{nm} (frame)",
            a={"occurrence": fr, "frame": nm},
            b={"occurrence": occ["rack_front"], "frame": nm},
            flipped=False), nm)["id"]
    out_m = [m["id"] for nm, m in mates.items()
             if nm.startswith("skeleton ") or nm in KINEMATIC]
    fixed = {o["id"] for o in listed if o.get("fixed")} | {fr}
    cfg = d.call("add_configuration", name=CONFIG)["id"]
    ok(d.call("set_configuration", id=cfg, suppressed_mates=out_m,
              suppressed_relations=rel), CONFIG)
    return {"assembly": asm, "occ": occ, "frame": fr, "config": cfg, "fixed": fixed,
            "mates": {n: m["id"] for n, m in mates.items()} |
            {f"{n} (frame)": i for n, i in mine.items()},
            "welds": len(w.get("mates") or [])}


def corner_bodies(d, axle, lp):
    """What turns and travels with each upright -- every occurrence fastened
    to it, through any number of fastened mates: the wheel, the hub, the
    motor, the brake -- as the app weighs it: {"L" | "R": (kg, centre
    mm)}. (The links' own weight stays with the sprung car: a rod between
    two ball joints is free to spin, and its hardware's weight off its
    axis would turn it.)"""
    d.call("set_active_part", part=lp["assembly"])
    adj = {}
    for m in d.call("list_mates")["mates"]:
        if m["type"] == "fastened":
            a, b = m["a"]["occurrence"], m["b"]["occurrence"]
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
    w = {o["occurrence"]: o for o in d.call(
        "mass_properties", part=lp["assembly"])["occurrences"]}
    out = {}
    for s in "LR":
        seen = {lp["occ"][f"upright_{axle[0].upper()}{s}"]}
        todo = list(seen)
        while todo:
            for k in adj.get(todo.pop(), ()):
                if k not in seen:
                    seen.add(k)
                    todo.append(k)
        fixed = seen & lp["fixed"]
        if fixed:
            raise SystemExit(f"{lp['assembly']}: an upright is fastened to "
                             f"what stands still ({sorted(fixed)})")
        rows = [(w[i]["mass_g"] / 1000.0,
                 np.asarray(w[i]["center_of_mass_mm"], float))
                for i in seen if w.get(i, {}).get("mass_g")]
        kg = sum(m for m, _ in rows)
        out[s] = (kg, sum(m * c for m, c in rows) / kg)
    return out


def reaction_cases(d, axle, lp, car, corners):
    """One reaction case per design case: each tyre's force at its contact
    patch and the corner's own weight and inertia at its centre, on the
    upright; the dampers and the rack held. Returns {case: the answer}."""
    d.call("set_active_part", part=lp["assembly"])
    cp = np.asarray(H.OUTBOARD[axle]["left"]["contact_patch"], float)
    hold = [{"mate": lp["mates"][f"damper_{s}"]} for s in "LR"]
    hold += [{"mate": lp["mates"][f"{n} (frame)"]} for n in RACK_HOLDS
             if f"{n} (frame)" in lp["mates"]]
    A = axle[0].upper()
    out = {}
    for name, tyres in cases(car).items():
        g_eff = gravity_of(tyres, car[0])
        loads = []
        for s, k in (("L", 1.0), ("R", -1.0)):
            up = lp["occ"][f"upright_{A}{s}"]
            kg, c = corners[s]
            loads += [{"occurrence": up, "name": f"tyre {A}{s}",
                       "point_mm": [float(v) for v in cp * [1.0, k, 1.0]],
                       "force_n": [float(v) for v in tyres[(axle, s)]]},
                      {"occurrence": up, "name": f"corner's mass {A}{s}",
                       "point_mm": [float(v) for v in c],
                       "force_n": [float(v) for v in kg * g_eff]}]
        out[name] = d.request("add_reaction_case", {
            "name": name, "loads": loads, "hold": hold,
            "configuration": lp["config"]}, timeout=900)
    return out
