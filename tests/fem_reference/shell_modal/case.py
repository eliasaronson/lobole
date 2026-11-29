# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A cantilever strip's first frequency as shell elements: 100 x 10 x 1 mm
steel clamped at x = 0, its top face the shell, against Euler-Bernoulli."""

import common as c

L, W, T = 100.0, 10.0, 1.0


def run(d, solver):
    part = c.Part(d, c.box(d, (0, 0, 0), (L, W, T), "Strip"), "steel")
    sid = c.study(d, "Modes", analysis="modal", solver=solver,
                  mesh_size=2.0, num_modes=2)
    d.call("set_sim_geometry", shells=[{"faces": [part.flat(2, T)]}])
    c.load(d, sid, "fixed", part.flat(0, 0.0))
    r = c.solve(d, sid)
    return {"f1": r["bodies"][0]["frequencies_hz"][0],
            "_nodes": r.get("nodes")}
