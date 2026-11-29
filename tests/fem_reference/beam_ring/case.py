# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A ring of bent tube, two half rings end to end, pinched across a
diameter: held at the bottom, pushed down at the top. The bends are chains
of straight elements, so this checks their discretisation."""

import common as c

R, OD, WALL, W = 200.0, 20.0, 2.0, 1000.0


def run(d, solver):
    # Two U's on a former of R: each a semicircle with no straight.
    c.tube(d, "Right", [(0, -R, 0), (R, -R, 0), (R, R, 0), (0, R, 0)], OD,
           WALL, radius=R)
    c.tube(d, "Left", [(0, -R, 0), (-R, -R, 0), (-R, R, 0), (0, R, 0)], OD,
           WALL, radius=R)
    sid = c.beam_study(d, "Ring")
    d.call("set_study", id=sid, solver=solver)
    c.beam_load(d, sid, "fixed", point_mm=[0, -R, 0])
    top = c.beam_load(d, sid, "force", point_mm=[0, R, 0],
                      force_n=[0, -W, 0])
    d.call("run_study", id=sid, recompute=True)
    r = d.call("study_results", id=sid)
    u, _ = c.load_point(r, "", top)
    return {"pinch": -u[1]}
