# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's dynamics on its measured numbers (fs_dynamics.check).

    tools/nix-run 'python3 generators/fs_ev/build.py --only car_dynamics'

Needs no app and no car: fs_dynamics.check() runs on car_mass's receipt
(the mass, CoG and roll inertia, the front wing's lowest point) and the
suspension's; the brake test's lock forces (fs_brakes.lock_forces) on the
same numbers, the controls' pedals and the corner's brake. Writes
dynamics.json, a rules row per target
(`extra_rules`), and holds every achieved value to its target
(fs_dynamics.TARGETS) as a requirement row in the receipt: the bound the
car's `dyn_*` requirements had, judged the way the app judges one
(Requirements.cpp Holds: the bounds inclusive, a value that is not a
number fails) on the value as the variable carried it (6 significant
digits).
"""
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_brakes as FB            # noqa: E402
import fs_dynamics as DY          # noqa: E402


# the fronts lead the rears to the lock by at least this much of the
# braking force at every speed (fs_brakes.set_balance)
BRAKE_LEAD_MIN_PCT = 0.5


# D 6.1.3 (D 8.1 for the driverless layout): hairpins of 9 m outside
# diameter. Read at the car's outermost point, the tightest reading
HAIRPIN_OUTSIDE_D_MM = 9000.0


def turning_circle(steer, boxes):
    """The circles the car's outermost points sweep at full lock, turning
    at walking pace about a point on the rear axle's line (the rear
    wheels unsteered, no slip): the front axle steered by the mean of its
    two wheels' angles at the rack's stop (with 50 % Ackermann the inner
    and the outer each imply another centre; at no slip the two tires'
    side forces cancel near the mean), as the track simulator reads it.
    `steer`: the suspension's static steer curve (toe of each wheel by
    rack); `boxes`: {name: (x min, x max, y half)} the parts' plan
    extents (car frame: x rearward from the front axle). Returns
    {lock: ..., by_part: {name: diameter mm}, worst: (name, mm)}."""
    import fs_spec as S
    lock = max((-r["toe_L"] + r["toe_R"]) / 2.0 for r in steer)
    inner = max(max(abs(r["toe_L"]), abs(r["toe_R"])) for r in steer)
    outer = max(min(abs(r["toe_L"]), abs(r["toe_R"])) for r in steer
                if abs(r["rack"]) == max(abs(q["rack"]) for q in steer))
    L = S.WHEELBASE_MM
    r0 = L / math.tan(math.radians(lock))      # the centre off the car's
    #                                            centreline, on the rear axle
    out = {}
    # the outer tires: their tread's four corners, the front one turned
    # by the outer wheel's angle
    for nm, xc, half, d in (("outer front tire", 0.0, S.TRACK_F_MM / 2,
                             outer),
                            ("outer rear tire", L, S.TRACK_R_MM / 2, 0.0)):
        c, sn = math.cos(math.radians(d)), math.sin(math.radians(d))
        best = 0.0
        for a in (-1, 1):
            for b in (-1, 1):
                ax_ = (L - xc) + a * S.TIRE_OD_MM / 2 * c \
                    + b * S.TIRE_WIDTH_MM / 2 * sn
                ay_ = r0 + half - a * S.TIRE_OD_MM / 2 * sn \
                    + b * S.TIRE_WIDTH_MM / 2 * c
                best = max(best, math.hypot(ax_, ay_))
        out[nm] = 2.0 * best
    for nm, (x0, x1, yh) in boxes.items():
        out[nm] = 2.0 * max(math.hypot(L - x, r0 + yh) for x in (x0, x1))
    worst = max(out.items(), key=lambda kv: kv[1])
    return {"lock_mean_deg": round(lock, 2), "inner_deg": round(inner, 2),
            "outer_deg": round(outer, 2), "centre_off_axis_mm": round(r0),
            "by_part_mm": {k: round(v) for k, v in out.items()},
            "worst": [worst[0], round(worst[1])],
            "limit_mm": HAIRPIN_OUTSIDE_D_MM,
            "pass": worst[1] <= HAIRPIN_OUTSIDE_D_MM}


def bound_of(k, r, tgt):
    """The requirement's bound for row r of target k (tgt: its TARGETS
    row, None for the rows that hold the committed SETUP)."""
    if tgt is None:                      # the committed SETUP is the solve's
        return {"kind": "within", "min": 0.5, "max": 1.5}
    if k == "arb_span_front_pct":        # the holes reach the band's ends
        lo_, hi_ = tgt["target"]
        return ({"kind": "at_least", "value": hi_}
                if "stiffest" in r["at"] else {"kind": "at_most", "value": lo_})
    tv, tol = tgt["target"], tgt["tol"]
    if tol is not None:
        return {"kind": "within", "min": tv - tol, "max": tv + tol}
    if isinstance(tv[0], str):
        return {"kind": "at_least" if tv[0] == ">=" else "at_most",
                "value": tv[1]}
    return {"kind": "within", "min": tv[0], "max": tv[1]}


def holds(bound, value):
    """Requirements.cpp Holds() for an at_most / at_least / within bound."""
    if not math.isfinite(value):
        return False
    if bound["kind"] == "at_most":
        return value <= bound["value"]
    if bound["kind"] == "at_least":
        return value >= bound["value"]
    return bound["min"] <= value <= bound["max"]


# each target's unit (a number the app judges carries one)
UNITS = {"ride_hz_front": "Hz", "ride_hz_rear": "Hz",
         "jounce_braking_mm": "mm", "wing_clearance_braking_mm": "mm",
         "roll_gradient_deg_per_g": "deg/g", "lltd_front_pct": "%",
         "arb_span_front_pct": "%", "zeta_ls_rebound": "1",
         "zeta_ls_compression": "1", "zeta_hs": "1", "zeta_hop": "1",
         "zeta_roll": "1", "understeer_deg_per_g": "deg/g",
         "limit_front_first_pct": "%", "spring_clear_of_solid_mm": "mm",
         "collar_on_thread_mm": "mm", "bar_shear_mpa": "MPa",
         "setup_is_the_solve": "1"}


def requirements(out):
    """A requirement per achieved value: its variable (`dyn_<target>_<at>`,
    the value to 6 significant digits), its bound, its unit, its rule
    (`dyn <target>`: the target's rows roll up under it) and its state."""
    rows = []
    for k, rs in out["rows"].items():
        tgt = out["targets"].get(k)
        if k not in UNITS:
            raise SystemExit(f"dynamics target {k!r} has no unit; "
                             f"UNITS carries {sorted(UNITS)}")
        for r in rs:
            var = "dyn_" + re.sub(r"[^a-z0-9]+", "_",
                                  f"{k}_{r['at']}".lower()).strip("_")
            value = float(f"{r['value']:.6g}")
            b = bound_of(k, r, tgt)
            rows.append({"name": f"dynamics: {k} ({r['at']})",
                         "variable": var, "value": value, "bound": b,
                         "unit": UNITS[k], "rule": f"dyn {k}",
                         "summary": (tgt or {}).get("why") or k,
                         "state": "pass" if holds(b, value) else "fail"})
    return rows


def main():
    st = CS.context("car_dynamics")
    car = CS.data_of("car_mass")
    with st.step("dynamics (fs_dynamics: ride, roll, damping, balance)"):
        out = DY.check(car=car)
    rows = requirements(out)
    with st.step("the brake test: the pedal force that locks each axle"):
        pedals = CS.data_of("controls")["pedals"]
        brake = CS.data_of("corner")["brake"]
        # the bar set so the fronts lock first at every speed (the
        # downforce moves the ideal forward: fs_brakes.set_balance)
        bal = FB.set_balance(out["inputs"], pedals, brake)
        lock = FB.lock_forces(car, pedals, brake, bar_set=bal["bar"])
        lock["set_balance"] = bal
        lock["set_front_share"] = bal["front_share"]
        lock["bar_set"] = bal["bar"]
    # the bar's balance: the fronts lock first at every speed
    for r in bal["by_speed"]:
        at = f"{r['v_m_s']:g} m/s"
        var = "dyn_" + re.sub(r"[^a-z0-9]+", "_",
                              f"brake_front_leads_pct_{at}").strip("_")
        b = {"kind": "at_least", "value": BRAKE_LEAD_MIN_PCT}
        value = float(f"{r['front_leads_pct']:.6g}")
        rows.append({"name": f"dynamics: brake_front_leads_pct ({at})",
                     "variable": var, "value": value, "bound": b,
                     "unit": "%", "rule": "dyn brake_front_leads_pct",
                     "summary": "the balance bar as set: the front's share "
                     "of the braking over the ideal at this speed (the "
                     "fronts lock first; fs_brakes.set_balance)",
                     "state": "pass" if holds(b, value) else "fail"})
    # the hairpin: the outermost points at full lock
    steer = CS.data_of("suspension")["axles"]["front"]["steer"][
        "steer_static"]["curve"]
    wings = CS.data_of("aero")["wings"]
    boxes = {n: (w["bbox_mm"]["min"][0], w["bbox_mm"]["max"][0],
                 max(abs(w["bbox_mm"]["min"][1]), w["bbox_mm"]["max"][1]))
             for n, w in wings.items()}
    tc = turning_circle(steer, boxes)
    for nm, dmm in tc["by_part_mm"].items():
        b = {"kind": "at_most", "value": HAIRPIN_OUTSIDE_D_MM}
        rows.append({"name": f"dynamics: turning_circle_mm ({nm})",
                     "variable": "dyn_turning_circle_mm_" + re.sub(
                         r"[^a-z0-9]+", "_", nm.lower()).strip("_"),
                     "value": float(dmm), "bound": b, "unit": "mm",
                     "rule": "dyn turning_circle_mm",
                     "summary": "the circle this point sweeps at full lock "
                     "about the rear axle's line (D 6.1.3's 9 m hairpin "
                     "read at the outermost point; "
                     "stage_car_dynamics.turning_circle)",
                     "state": "pass" if holds(b, dmm) else "fail"})
    states = {}
    for r in rows:
        states[r["state"]] = states.get(r["state"], 0) + 1
    CS.finish(st, {
        "extra_rules": DY.rule_rows(out) + [
            {"id": "dyn brake_front_leads_pct",
             "summary": "the balance bar as set: the fronts lock first at "
             "every speed", "result": "pass" if bal["pass"] else "FAIL",
             "value": {"front_share": bal["front_share"], "bar": bal["bar"],
                       "least_lead_pct": bal["least_front_leads_pct"],
                       "by_mu_sens": bal["least_lead_by_mu_sens_pct"]},
             "how": bal["how"]},
            {"id": "dyn turning_circle_mm",
             "summary": "the outermost point's circle at full lock, <= "
             "9 m (D 6.1.3)", "result": "pass" if tc["pass"] else "FAIL",
             "value": dict(tc["by_part_mm"], lock_mean_deg=tc[
                 "lock_mean_deg"]),
             "how": "stage_car_dynamics.turning_circle: about the rear "
             "axle's line at the mean of the wheels' angles at the stop"}],
        "turning_circle": tc,
        # the car these numbers are of: car_mass' read of car_joints'
        # project (car_rules holds it to the project it reports into)
        "read_project": car.get("read_project"),
        "dynamics": {"pass": out["pass"], "setup": out["setup"],
                     "requirements": states,
                     "failing": {k: v for k, v in out["rows"].items()
                                 if not all(x["pass"] for x in v)},
                     "lat_grip": out["lat_grip"]},
        "requirement_rows": rows,
        # IN 11.1.1 (fs_brakes.lock_forces), reported by car_rules
        "brake_lock": lock, "rules": [FB.lock_line(lock)]})


if __name__ == "__main__":
    main()
