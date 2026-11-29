# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A straight steel tube clamped at one end, in three cases: a tip force
across it, a torque about it, a pull along it. A two-node Timoshenko beam is
exact at the nodes for a prismatic member under end loads, so each is the
closed form to rounding, not to a mesh."""

import common as c

L, OD, WALL = 800.0, 25.4, 1.65
P, T, F = 200.0, 50000.0, 10000.0


def run(d, solver):
    c.tube(d, "Tube", [(0, 0, 0), (L, 0, 0)], OD, WALL)
    sid = c.beam_study(d, "Tube", cases=["bend", "twist", "pull"])
    d.call("set_study", id=sid, solver=solver)
    c.beam_load(d, sid, "fixed", point_mm=[0, 0, 0])
    tip = [L, 0, 0]
    bend = c.beam_load(d, sid, "force", point_mm=tip, force_n=[0, 0, -P],
                       case="bend")
    twist = c.beam_load(d, sid, "moment", point_mm=tip,
                        moment_nmm=[T, 0, 0], case="twist")
    pull = c.beam_load(d, sid, "force", point_mm=tip, force_n=[F, 0, 0],
                       case="pull")
    d.call("run_study", id=sid, recompute=True)
    r = d.call("study_results", id=sid)
    u_bend, _ = c.load_point(r, "bend", bend)
    _, th = c.load_point(r, "twist", twist)
    u_pull, _ = c.load_point(r, "pull", pull)
    root = [m for m in r["cases"][0]["members"] if m["name"]][0]
    return {"tip_bend": -u_bend[2], "twist": th[0], "stretch": u_pull[0],
            "root_stress": root["bending_stress_mpa"]}
