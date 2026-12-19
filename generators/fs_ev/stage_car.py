# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 9 of the Formula Student EV: the whole car, its receipt (car.json).

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --from car_parts'

The car is built and judged by a chain of sub-stages (build.py), each a
script that opens the project the one before it saved:

    car_parts -> car_assemble -> car_mount -> car_joints
    car_joints -> car_mass -> car_dynamics
    car_joints -> car_checks;  car_joints + car_mass -> car_present
    car_joints + car_mass + car_dynamics + car_checks -> car_rules (car.lob)

This stage needs no app: it merges their receipts into car.json in the
shape every reader has (rules_report, fs_dynamics.inputs, fs_laptime,
fs_ev.json's targets), sums their fit_fastener rows, and fails on
`build_failures`: what the app refused while the car was built.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_fit as FIT              # noqa: E402
import fs_spec as S               # noqa: E402

BUILD = ("car_parts", "car_assemble", "car_mount", "car_joints")
SUBSTAGES = BUILD + ("car_mass", "car_dynamics", "car_checks", "car_rules",
                     "car_present")


def build_failures(build):
    """What the app refused while the car was built: a body that did not
    build, a weld or a joint that did not attach, a route that did not
    solve. Each was a `!!` line and a receipt row that nothing read, so a
    car missing a part passed its stage; now any one fails it (and the
    sub-stage it happened in fails first, stopping the ones after it)."""
    s = build.get("systems") or {}
    out = [f"body {e['part']} / {e['body']}: {str(e['error'])[:160]}"
           for e in s.get("build_errors") or []]
    for key, what in (("weld_errors", "weld"), ("joint_errors", "joint")):
        out += [f"{what} '{e.get('why', '?')}' ({e.get('hand', '')}): "
                f"{str(e.get('error'))[:160]}" for e in s.get(key) or []]
    for rows in (s.get("routes"), s.get("driver_joints")):
        if isinstance(rows, list):
            out += [f"{'route ' + str(r['route']) if 'route' in r else 'joint ' + repr(r.get('why'))}: "
                    f"{str(r['error'])[:160]}"
                    for r in rows if isinstance(r, dict) and r.get("error")]
    return out


def merge(sub):
    """car.json's data from the sub-stages' receipts (`sub`: {stage:
    data}), in the order the single car stage wrote it."""
    parts, asm = sub["car_parts"]["build"], sub["car_assemble"]["build"]
    mount, joints = sub["car_mount"]["build"], sub["car_joints"]["build"]
    mass, dyn = sub["car_mass"], sub["car_dynamics"]
    checks, present = sub["car_checks"], sub["car_present"]
    systems = dict(parts["systems"])
    systems.update(asm["systems"])
    systems.update(joints["systems"])
    build = {k: v for k, v in parts.items() if k != "systems"}
    build["systems"] = systems
    build["hidden"] = asm["hidden"]
    build["wheel_spin"] = asm.get("wheel_spin")
    build["inherited_requirements"] = asm.get("requirements")
    build["mounting"] = mount["mounting"]
    build["tab_folders"] = joints["tab_folders"]
    # the bolted joints: how many went through fit_fastener (and the
    # mates that hold what they clamp), and why the rest did not, over
    # every sub-stage that fitted, in the order they ran
    log = []
    for s in BUILD:
        log += sub[s].get("fit_log") or []
    FIT.LOG[:] = log
    build["fit_fastener"] = FIT.summary()
    data = {"rules_edition": S.RULES, "build": build, "built": True}
    for k in ("mass", "splits", "tilt"):
        data[k] = mass[k]
    data["rules"] = list(mass["rules"]) + list(checks["rules"]) + list(
        dyn.get("rules") or [])
    data["brake_lock"] = dyn.get("brake_lock")
    for k in ("ground_clearance", "ride_height"):
        data[k] = mass[k]
    data["extra_rules"] = dyn["extra_rules"]
    data["dynamics"] = dyn["dynamics"]
    data["targets"] = mass["targets"]
    for k in ("clash", "wheels_in_motion", "bom", "nuts", "check_fasteners",
              "held"):
        data[k] = checks[k]
    data["held"] = dict(checks["held"], mounting=mount["mounting"])
    for k in ("renders", "film"):
        data[k] = present[k]
    # the car's rules as car.lob holds them (car_rules: the app's rows)
    data["rule_requirements"] = sub["car_rules"]["rule_requirements"]
    # per corner what a display spin of the wheel turns (car_assemble):
    # read by what films the car (lobole-racing's export)
    data["wheel_spin"] = asm.get("wheel_spin")
    data["build_failures"] = build_failures(build)
    return data


def main():
    st = CS.context("car")
    data = merge({s: CS.data_of(s) for s in SUBSTAGES})
    st.data.update(S.plain_json(data))
    failures = data["build_failures"]
    for f in failures:
        st.fail("build_failures", f)
    if failures:
        raise SystemExit(
            f"the car built with {len(failures)} refusal(s): "
            "a body, weld, joint or route the app refused "
            "(car.json build_failures)")


if __name__ == "__main__":
    main()
