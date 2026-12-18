# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's rules as requirements of car.lob.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_rules'

Opens car_joints' project (cache/car_joints.lob), holds it to the one
car_mass and car_checks computed from (the project's input hash each
recorded as it opened it: a car that moved since is refused, never
reported on), then states what they and car_dynamics computed as
`reported` requirements (docs/requirements/README.md#reported): the tilt,
the ground clearance, the wheels at lock x travel, the lock nuts, the
brake test's lock forces (IN 11.1.1), and a number per dynamics target
the app judges against its bound. Each declares what it was read from
(the car with its driver, the car, the suspension's roll centre and anti
numbers as the car's variables, the hardpoints they came from), so an
edit to any of them in the app turns the row stale. Saves car.lob: the
car as built, with its rules.

The rows live here rather than in the stages that compute them: those read
car_joints' project and save nothing, so a picture or a check that changed
reruns no stage that saves the 600 MB car (README "The car's stages").
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_rules as R              # noqa: E402
import fs_skeleton as SK          # noqa: E402

WITH_DRIVER = CS.WITH_DRIVER
# the suspension's numbers fs_dynamics reads, as the car carries them
# (stage_suspension writes them as project variables), and the hardpoints
# they were computed from (the skeleton's variables): a point moved in the
# app turns the dynamics stale even where no part's shape reads it
DYN_VARIABLES = ["susp_f_rc_height_mm", "susp_r_rc_height_mm",
                 "susp_f_anti_pct", "susp_r_anti_pct"] + SK.variables()


def ground_clearance_line(gc):
    """T 2.2.1 for the whole car, static with the driver (car_mass)."""
    return R.report("T 2.2.1", gc["pass"], {
        "lowest_non_tire_mm": gc["lowest_non_tire_mm"], "part": gc["part"]},
        "the whole car, static with driver (app world bounds)",
        by="stage_car_mass (app)")


def dynamics_numbers(rows):
    """car_dynamics' achieved values as numbers the app judges."""
    out = []
    for r in rows:
        b = r["bound"]
        bound = ({"within": (b["min"], b["max"])} if b["kind"] == "within"
                 else {b["kind"]: b["value"]})
        out.append(dict(bound, name=r["name"], rule=r["rule"],
                        value=r["value"], unit=r["unit"],
                        by="fs_ev/fs_dynamics", source=r["summary"][:200],
                        inputs={"documents": [WITH_DRIVER],
                                "variables": DYN_VARIABLES}))
    return out


def main():
    st = CS.context("car_rules")
    d = CS.client(st)
    mass, checks = CS.data_of("car_mass"), CS.data_of("car_checks")
    dyn = CS.data_of("car_dynamics")
    with st.step("open the car"):
        CS.open_saved(st, "car_joints")
        app = R.as_app(d)
        now = CS.project_hash(d)
        # (car_dynamics opens no project: it records the one car_mass
        # read, whose numbers it computed from)
        moved = [s for s, rec in (("car_mass", mass), ("car_checks", checks),
                                  ("car_dynamics", dyn))
                 if rec.get("read_project") != now]
        if moved:
            raise SystemExit(
                f"car_joints' project is not the one {', '.join(moved)} "
                f"computed from (input hash {now}): run them again")
        inherited = R.requirement_ids(app)
    with st.step("the rules as requirements (reported)"):
        lines = list(mass["rules"]) + [
            ground_clearance_line(mass["ground_clearance"])]
        R.publish(app, lines, {"documents": [WITH_DRIVER]}, "car_mass")
        R.publish(app, checks["rules"], {"documents": ["Car"]}, "car_checks")
        R.publish_numbers(app, dynamics_numbers(dyn["requirement_rows"]),
                          "car_dynamics")
        # IN 11.1.1: the brake test's lock forces on the car with its
        # driver (the mass, the CoG, the front share)
        R.publish(app, dyn["rules"], {"documents": [WITH_DRIVER]},
                  "car_dynamics")
        rec = R.record(app, inherited)
    CS.finish(st, {"rule_requirements": rec, "project": now})


if __name__ == "__main__":
    main()
