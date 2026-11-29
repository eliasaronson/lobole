# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An L-frame whose two members miss: an arm along x clamped at its root,
and a leg along y whose path starts `E` above the arm's end (a gap joint,
the paths 25 mm apart, the metal still touching). The joint is a rigid link;
loaded along x at the leg's tip, the arm is bent by the moment the link
carries, so the tip moves by the offset's square as well as the leg's."""

import common as c

A, B, E, OD, WALL, P = 600.0, 120.0, 25.0, 40.0, 2.0, 100.0


def run(d, solver):
    c.tube(d, "Arm", [(0, 0, 0), (A, 0, 0)], OD, WALL)
    c.tube(d, "Leg", [(A, 0, E), (A, B, E)], OD, WALL)
    sid = c.beam_study(d, "Offset")
    d.call("set_study", id=sid, solver=solver)
    c.beam_load(d, sid, "fixed", point_mm=[0, 0, 0])
    tip = c.beam_load(d, sid, "force", point_mm=[A, B, E],
                      force_n=[P, 0, 0])
    d.call("run_study", id=sid, recompute=True)
    r = d.call("study_results", id=sid)
    u, _ = c.load_point(r, "", tip)
    joint = r["frame"]["joints"][0]
    return {"tip": u[0], "_linked": joint["linked"],
            "_eccentricity_mm": joint["eccentricity_mm"]}
