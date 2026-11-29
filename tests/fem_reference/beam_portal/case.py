# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A portal frame: two columns and a beam, the feet fixed, a horizontal
load at the top. Its sway checks the rigid joints."""

import common as c

H, L, OD, WALL, P = 1500.0, 2000.0, 25.4, 2.4, 1000.0


def run(d, solver):
    c.tube(d, "Left", [(0, 0, 0), (0, 0, H)], OD, WALL)
    c.tube(d, "Right", [(L, 0, 0), (L, 0, H)], OD, WALL)
    c.tube(d, "Beam", [(0, 0, H), (L, 0, H)], OD, WALL)
    sid = c.beam_study(d, "Portal")
    d.call("set_study", id=sid, solver=solver)
    c.beam_load(d, sid, "fixed", point_mm=[0, 0, 0])
    c.beam_load(d, sid, "fixed", point_mm=[L, 0, 0])
    top = c.beam_load(d, sid, "force", point_mm=[0, 0, H],
                      force_n=[P, 0, 0])
    d.call("run_study", id=sid, recompute=True)
    r = d.call("study_results", id=sid)
    u, _ = c.load_point(r, "", top)
    return {"sway": u[0]}
