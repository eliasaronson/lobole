#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 5: the wheel corner in the app.

    tools/nix-run 'python3 generators/fs_ev/stage_corner.py --port P [--steps gearbox,upright,corner]'

- gearbox: the stepped-planet planetary (fs_corner.choose_gears) as real
  involute gears (generators/gear.py), three planets on a kinematic carrier,
  the train as an `epicyclic` relation, and a motion study over one carrier
  turn with the clash check on: no tooth may clash.
- upright: the design domain (everything non-rotating may fill inside the
  rim less T 2.6.4's 5 mm, outside the gearbox and the disc), its topology
  optimised ON THE GPU under braking, cornering and bump at once; then the
  machined upright modelled over the result, and a static study of it per
  case (mass, factor of safety per case).
- corner: hub, bearings, disc, caliper, motor, its scatter shield and the
  machined upright placed on the suspension's front-left upright, the rim
  clearance (>= 5 mm, T 2.6.4) a requirement over the steer and heave
  studies.

Writes scratch/fs_ev/corner.lob and scratch/fs_ev/corner.json. A topology
result is saved with the project and REUSED when its inputs did not change.
"""
import argparse
import json
import math
import os
import sys
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = Path(HERE).resolve().parent.parent
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, str(ROOT / "python"))
from _lib import check, circle, connect, line  # noqa: E402
from gear import involute_profile  # noqa: E402
import fs_corner as C  # noqa: E402
import fs_hardpoints as H  # noqa: E402
import fs_spec as S  # noqa: E402
import fs_rules as R  # noqa: E402
from lobole import stages  # noqa: E402

PRESSURE_DEG = 20.0
BACKLASH = 0.10          # mm on the pitch circle, per mesh (a ground set)
CARRIER_SAMPLES = 120    # one carrier turn in 3-degree steps


def frac(x):
    return x - math.floor(x)


def plane_z(z):
    return {"origin": [0.0, 0.0, float(z)], "normal": [0, 0, 1],
            "uAxis": [1, 0, 0]}


def _make_clock():
    rows = []

    def clock(what, t0):
        dt = time.time() - t0
        rows.append({"step": what, "s": round(dt, 1)})
        print(f"  [{dt:7.1f} s] {what}", flush=True)

    clock.rows = rows
    return clock


def set_mat(d, slug):
    """Every body of the active part in `slug`."""
    for i in range(len(d.call("get_state").get("bodies", []))):
        d.call("set_material", body=i, material=slug)


# --- gearbox ------------------------------------------------------------------

def planet_phases(g):
    ph = C.planet_phases(g)
    if ph is None:
        raise SystemExit("gearbox: the planets disagree on the ring phase")
    return ph


def gear_body(d, name, m, z, z0, b, phase, centre=(0.0, 0.0), bore=0.0):
    ents, radii = involute_profile(m, z, PRESSURE_DEG, backlash=BACKLASH / 2,
                                   phase_deg=math.degrees(phase))
    pl = plane_z(z0)
    pl["origin"] = [centre[0], centre[1], z0]
    sk = check(d.call("add_feature", feature={
        "type": "Sketch", "name": f"{name} outline", "plane": pl,
        "entities": ents}), name)
    body = check(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": b, "mode": "new_body"}), name)["id"]
    if bore > 0:
        sk = check(d.call("add_feature", feature={
            "type": "Sketch", "name": f"{name} bore", "plane": pl,
            "entities": [circle((0.0, 0.0), bore / 2)]}), name + " bore")
        body = check(d.call("add_feature", feature={
            "type": "Extrude", "name": f"{name} bore cut",
            "sketch_id": sk["id"], "distance": b, "mode": "cut"}),
            name + " bore")["id"]
    return body, radii


PLANET_PIN_D = 8.0    # a K 8x12x10 needle cage's pin in the planet's bore


def build_gearbox(d, g, clock):
    """Parts sun, planet (both stages, one part), ring, carrier (frames);
    the assembly `gearbox` and its carrier-turn study."""
    L = C.LAYOUT
    ph = planet_phases(g)
    s1, s2 = L["stage1"], L["stage2"]
    t0 = time.time()
    # a rerun rebuilds the gearbox from empty, leaving the rest of the
    # project (the uprights' cached topology) alone
    have = {p["name"] for p in d.call("list_parts")["parts"]}
    for nm in ("gearbox", "gearbox (control: planet 1 half a tooth off)",
               "sun", "planet", "ring", "carrier", "gearbox ground"):
        if nm in have:
            d.call("delete_part", part=nm)
    d.call("add_part", name="sun")
    gear_body(d, "sun", g["m1"], g["zs"], s1[0], s1[1] - s1[0], 0.0,
              bore=C.MOTOR["spline_d_mm"])
    set_mat(d, "steel")
    d.call("add_part", name="planet")
    # Planet in its own frame (centre at 0): stage 1 and stage 2 gears with
    # their tooth 0 on +X; the assembly turns it by its phase.
    gear_body(d, "planet 1", g["m1"], g["zp1"], s1[0], s1[1] - s1[0], 0.0,
              bore=12.0)
    gear_body(d, "planet 2", g["m2"], g["zp2"], s2[0], s2[1] - s2[0], 0.0,
              bore=12.0)
    set_mat(d, "steel")
    d.call("add_part", name="ring")
    m2, zr = g["m2"], g["zr"]
    sk = check(d.call("add_feature", feature={
        "type": "Sketch", "name": "ring blank", "plane": plane_z(s2[0]),
        "entities": [circle((0, 0), g["ring_od"] / 2)]}), "ring blank")
    blank = check(d.call("add_feature", feature={
        "type": "Extrude", "name": "ring blank", "sketch_id": sk["id"],
        "distance": s2[1] - s2[0], "mode": "new_body"}), "ring blank")["id"]
    ents, _ = involute_profile(m2, zr, PRESSURE_DEG, backlash=-BACKLASH / 2,
                               phase_deg=math.degrees(ph["ring"]),
                               addendum=1.25, dedendum=1.0)
    sk = check(d.call("add_feature", feature={
        "type": "Sketch", "name": "ring cutter", "plane": plane_z(s2[0] - 1),
        "entities": ents}), "ring cutter")
    cutter = check(d.call("add_feature", feature={
        "type": "Extrude", "name": "ring cutter", "sketch_id": sk["id"],
        "distance": s2[1] - s2[0] + 2, "mode": "new_body"}), "cutter")["id"]
    check(d.call("add_feature", feature={
        "type": "Boolean", "name": "ring", "target_id": blank,
        "tool_id": cutter, "op": "subtract"}), "ring teeth")
    set_mat(d, "steel")
    # The carrier: the planets' pins (its plate is the hub's, u
    # carrier_plate, built with the corner). Each planet runs on a needle
    # cage (K 8x12x10 class: pin 8, the planet's 12 bore) on a steel pin
    # from the stage-1 face through the plate. The frame it turns about is
    # its own part, `gearbox ground`, held still: with the carrier as its
    # own ground, a carrier with bodies would clash with itself.
    d.call("add_part", name="carrier")
    for i, (th, _) in enumerate(ph["planets"]):
        c = (g["a"] * math.cos(th), g["a"] * math.sin(th))
        check(d.call("add_feature", feature={
            "type": "Frame", "name": f"planet {i + 1}", "kind": "explicit",
            "origin": [c[0], c[1], 0.0],
            "z_axis": [0, 0, 1], "x_axis": [1, 0, 0]}), "frame")
        pl = plane_z(s1[0] - 1.0)
        pl["origin"] = [c[0], c[1], s1[0] - 1.0]
        sk = check(d.call("add_feature", feature={
            "type": "Sketch", "name": f"pin {i + 1}", "plane": pl,
            "entities": [{"type": "circle", "center": [0.0, 0.0],
                          "radius": PLANET_PIN_D / 2.0}]}), "pin sketch")
        check(d.call("add_feature", feature={
            "type": "Extrude", "name": f"pin {i + 1}", "sketch_id": sk["id"],
            "distance": L["carrier_plate"][1] - (s1[0] - 1.0),
            "mode": "new_body"}), "pin")
    set_mat(d, "steel")
    d.call("add_part", name="gearbox ground")
    clock("gearbox: parts", t0)
    out = assemble_gearbox(d, g, ph, clock, "gearbox", 0.0)
    # The negative control: planet 1 turned half a stage-1 tooth off its
    # mesh. The same study must find the clash, or "no clash" above means
    # nothing.
    ctl = assemble_gearbox(d, g, ph, clock, "gearbox (control: planet 1 "
                           "half a tooth off)", math.pi / g["zp1"])
    out["negative_control"] = {k: ctl[k] for k in (
        "clean", "collision_status", "n_samples_with_clash",
        "samples_with_clash")}
    out["negative_control"]["fails_as_it_must"] = \
        ctl["n_samples_with_clash"] > 0
    return out


def assemble_gearbox(d, g, ph, clock, name, planet1_off):
    t0 = time.time()
    asm = d.call("add_assembly", name=name)["id"]
    occ = {"ground": d.call("add_occurrence", part="gearbox ground",
                            name="ground",
                            fixed=True)["id"]}
    for k in ("ring", "sun", "carrier"):
        occ[k] = d.call("add_occurrence", part=k, name=k)["id"]
    for i in range(C.PLANETS):
        occ[f"planet {i + 1}"] = d.call("add_occurrence", part="planet",
                                        name=f"planet {i + 1}")["id"]

    def origin(o):
        return {"occurrence": occ[o], "origin": True}
    mates = {k: d.call("add_mate", type="revolute", name=f"{k} axis",
                       a=origin("ground"), b=origin(k), flipped=False)["id"]
             for k in ("sun", "ring", "carrier")}
    for i, (_, phi) in enumerate(ph["planets"]):
        o = f"planet {i + 1}"
        mates[o] = d.call("add_mate", type="revolute", name=f"{o} axis",
                          a={"occurrence": occ["carrier"], "frame": o},
                          b=origin(o), flipped=False,
                          rotation_deg=math.degrees(
                              phi + (planet1_off if i == 0 else 0.0)))["id"]
    # The stepped train as one epicyclic relation. Willis for stepped
    # planets: (ws - wc)/(wr - wc) = -(zr zp1)/(zs zp2), and a planet's turn
    # on the carrier is -(zs/zp1)(ws - wc). The relation takes simple
    # planets, so the counts it is given are the equivalent products:
    # sun zs*zp2, ring zr*zp1, planet zp1*zp2 (friction-suspension.md).
    rel = d.call("add_relation", type="epicyclic", name="stepped planetary",
                 sun=mates["sun"], ring=mates["ring"],
                 carrier=mates["carrier"], teeth_sun=g["zs"] * g["zp2"],
                 teeth_ring=g["zr"] * g["zp1"],
                 planets=[{"mate": mates[f"planet {i + 1}"],
                           "teeth": g["zp1"] * g["zp2"]}
                          for i in range(C.PLANETS)])
    rel_ok = not rel.get("error")
    # The ring stays on its own revolute: the epicyclic relation holds it
    # while the sun is driven (generators/planetary/build.py).
    sol = d.call("solve_assembly")
    clock("gearbox: assembly", t0)
    t0 = time.time()
    to = 360.0 * g["ratio"] + 0.7   # one carrier turn, off the symmetric pose
    st = d.call("add_motion_study", name="one carrier turn",
                driver=mates["sun"], dof="rotation", samples=CARRIER_SAMPLES,
                check_clash=True, clash_mode="mesh",
                clash_deflection_mm=0.01, **{"from": 0.7}, to=to)
    if st.get("why_not"):
        raise SystemExit(f"gearbox study: {st['why_not']}")
    r = d.request("run_motion_study", {"study": st["id"],
                                       "include_poses": True,
                                       "outlive_client": False},
                  timeout=3600)
    clock(f"gearbox: carrier turn ({len(r['samples'])} samples)", t0)
    # the carrier's angle at the end: the train's ratio, measured
    last = r["samples"][-1]
    car = next(m for m in last["mates"] if m["mate"] == mates["carrier"])
    first = r["samples"][0]
    car0 = next(m for m in first["mates"] if m["mate"] == mates["carrier"])
    sun_turn = last["value"] - first["value"]
    ratio_app = sun_turn / (car["rotation_deg"] - car0["rotation_deg"])
    clashes = [(s["index"], [(c.get("a_name"), c.get("b_name"))
                             for c in s.get("clashes", [])])
               for s in r["samples"] if s.get("clashes")]
    return {"assembly": asm, "study": st["id"], "relation_ok": rel_ok,
            "solve": {k: sol.get(k) for k in ("errored_mates", "dof",
                                              "loops_closed")},
            "ratio_designed": g["ratio"], "ratio_app": ratio_app,
            "clean": r.get("clean"), "collision_status": r.get("collision_status"),
            "rigid_clashes": r.get("rigid_clashes"),
            "samples_with_clash": clashes[:10],
            "n_samples_with_clash": len(clashes),
            "touching_pairs": sorted({(t.get("a_name"), t.get("b_name"))
                                      for s in r["samples"]
                                      for t in s.get("touching", [])}),
            "seconds": r.get("seconds")}


def lines(rec, out):
    """The corner's rules lines: T 2.6.4 and T 2.8.3 over lock x travel
    (corner_motion), and the rest of the corner (upright, motor, end cap,
    caliper, disc) against the links and the frame over the same studies:
    packaging, no rule, but a clash in motion all the same."""
    mo = out.get("motion", {})
    rec["rules"] = mo.get("rules", [])
    rows = [r for ax in ("front", "rear")
            for r in (mo.get(ax) or {}).get("requirements", [])
            if not r["wheel"]]
    bad = [f"{r['name']}: {r['state']} {r['value']}" for r in rows
           if r["state"] != "pass"]
    rec["extra_checks"] = {
        "corner in motion (packaging)": {
            "pass": bool(rows) and not bad, "pairs": len(rows),
            "bound_mm": 2.0, "failing": bad,
            "how": "corner_motion: clearance requirements over the "
                   "rack stop to stop at full rebound, ride height and "
                   "full bump (front), travel and roll (rear)"}}
    return R.lines(rec, "stage_corner")


def planetary_mass(d):
    """The planetary as modelled here (the gearbox assembly of corner.lob:
    the sun, the planets, the ring, the carrier), weighed by the app: what
    each corner's mass item carries in the car (corner_assembly.run)."""
    parts = {p["id"]: p["name"] for p in d.call("list_parts")["parts"]}
    d.call("set_active_part", part="gearbox")
    rows = {}
    for o in d.call("list_occurrences")["occurrences"]:
        nm = parts.get(o["part_id"])
        if nm not in ("sun", "planet", "ring", "carrier"):
            continue
        if nm not in rows:
            t = d.call("mass_properties", part=nm)["total"]
            if t.get("mass_g") is None:
                raise SystemExit(f"the planetary's {nm} has no mass: {t}")
            rows[nm] = {"mass_g": round(t["mass_g"], 1), "count": 0}
        rows[nm]["count"] += 1
    g = sum(r["mass_g"] * r["count"] for r in rows.values())
    return {"parts": rows, "mass_g": round(g, 1),
            "source": "corner.lob 'gearbox', the app's mass of each gear"}


def publish(d, rec, out):
    """The lines as requirements of corner_on_suspension.lob, read off
    both suspensions over their lock x travel studies."""
    mo = out.get("motion", {})
    asms = [f"susp_{ax}" for ax in ("front", "rear") if ax in mo]
    app = R.as_app(d)
    ids = R.doc_ids(app, asms)
    studies = [{"document": i, "study": v["id"]}
               for i, ax in zip(ids, [a[len("susp_"):] for a in asms])
               for v in mo[ax]["studies"].values()]
    R.publish(app, lines(rec, out), {"documents": asms,
                                     "motion_studies": studies}, "corner")


def main():
    st = stages.current()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int)
    ap.add_argument("--steps",
                    default="gearbox,upright,upright_rear,corner")
    ap.add_argument("--fresh", action="store_true")
    ap.add_argument("--retopo", action="store_true",
                    help="re-run the upright topology (its inputs changed)")
    args = ap.parse_args()
    out_dir = Path(st.out) if st is not None else Path(S.out_dir())
    out_dir.mkdir(parents=True, exist_ok=True)
    steps = args.steps.split(",")
    clock = _make_clock()
    step = (st.step if st is not None else (lambda _name: nullcontext()))
    d = st.app._remote if st is not None else connect(args.port)

    rec_path = out_dir / "corner.json"
    prev_raw = (st._prev_receipt if st is not None and st._prev_receipt
                else (json.loads(rec_path.read_text())
                      if rec_path.exists() else {}))
    rec = dict(prev_raw.get("data", prev_raw)) if isinstance(prev_raw, dict) else {}
    rec.pop("timing", None)
    proj = out_dir / "corner.lob"
    with step("project"):
        t0 = time.time()
        if st is not None or args.fresh or not proj.exists():
            d.call("new_project")
        else:
            d.call("open_project", path=str(proj))
        clock("project", t0)
    g = C.choose_gears()
    rec["motor"] = C.MOTOR
    rec["ratio_target"] = C.RATIO_TARGET
    rec["gears"] = {k: v for k, v in g.items()}
    rec["loads"] = {a: C.load_cases(a) for a in ("front", "rear")}
    rec["bearings"] = {"outboard": C.BEARING, "inboard": C.BEARING_IN,
                       "static_safety": {a: C.bearing_life_check(a)
                                         for a in ("front", "rear")}}
    rec["layout_u_mm"] = C.LAYOUT
    rec["brake"] = {"disc_od": C.DISC_OD, "caliper": C.CALIPER_FRONT,
                    "calipers": C.CALIPERS, "layout": C.BRAKE,
                    **C.brake_check()}
    import corner_wheel as W
    rec["wheel"] = {
        "tire": W.TIRE["name"], "rim": W.RIM["name"],
        "shell_volumes_mm3_revolved": W.shell_volumes(),
        "shell_volumes_mm3_keizer_step": {"inner": 485092.2,
                                          "outer": 189523.8},
        "note": "the shells are revolved from sections of Keizer's own STEP "
                "(traced through the axis by project_section); the STEP's "
                "volumes by the app's import"}
    if "gearbox" in steps:
        with step("gearbox"):
            rec["gearbox"] = build_gearbox(d, g, clock)
            print(json.dumps(rec["gearbox"], indent=1, default=str))
    if "upright" in steps:
        with step("upright (front)"):
            import corner_upright as U
            rec["upright"] = U.run(d, g, clock, rec.get("upright"),
                                   st=st, corner_lob=proj)
    if "upright_rear" in steps:
        with step("upright (rear)"):
            import corner_upright as U
            rec["upright_rear"] = U.run(d, g, clock, rec.get("upright_rear"),
                                        axle="rear", st=st, corner_lob=proj)
    with step("save corner.lob"):
        t0 = time.time()
        import fs_folders as FF
        rec["tab_folders"] = FF.file_tabs(d)
        S.save_built(d, proj)
        clock("save", t0)
    if "corner" in steps:
        rec["gearbox_mass"] = planetary_mass(d)
        # on the suspension's project (saved under its own name there)
        with step("corner on suspension"):
            import corner_assembly as CA
            rec["corner"] = CA.run(d, g, clock, st=st,
                                   planetary_g=rec["gearbox_mass"]["mass_g"],
                                   before_save=lambda out: publish(d, rec,
                                                                   out))
            rec["rule_requirements"] = rec["corner"].pop("rule_requirements")
            rec["corner_note"] = ("corner: both axles' corners placed on the "
                                  "suspension's left uprights, "
                                  "corner_on_suspension.lob")
            if st is not None and proj.exists():
                d.call("open_project", path=str(proj))
    if st is not None:
        st.data.update(S.plain_json(rec))
    else:
        rec["timing"] = clock.rows
        rec_path.write_text(json.dumps(rec, indent=1, default=float))
        print("receipt:", rec_path)


if __name__ == "__main__":
    main()
