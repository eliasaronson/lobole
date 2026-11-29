# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A square plate as shell elements under a uniform pressure: 100 x 100 x 1
mm steel, its top face the shell (set_sim_geometry {shells}), simply
supported (each rim held across the plate, two held in its plane) and
clamped (each rim fixed). The deflection at its middle against Timoshenko's
thin-plate coefficients."""

import common as c

A, T, Q = 100.0, 1.0, 0.01
D = c.STEEL["E"] * T ** 3 / (12.0 * (1.0 - c.STEEL["nu"] ** 2))


def run(d, solver):
    part = c.Part(d, c.box(d, (0, 0, 0), (A, A, T), "Plate"), "steel")
    top = part.flat(2, T)
    rims = [part.flat(0, 0.0), part.flat(0, A), part.flat(1, 0.0),
            part.flat(1, A)]
    out = {}
    for name in ("simply_supported", "clamped"):
        sid = c.study(d, name, solver=solver, mesh_size=4.0)
        if name == "simply_supported":  # the simulation's, for both
            d.call("set_sim_geometry", shells=[{"faces": [top]}])
        for k, rim in enumerate(rims):
            if name == "clamped":
                c.load(d, sid, "fixed", rim)
            else:
                # Across the plate on every rim; in its plane on two, so it
                # cannot slide or turn in its plane.
                hold = ["z"] + (["x"] if k == 0 else []) + (
                    ["y"] if k == 2 else [])
                c.load(d, sid, "held", rim, hold=hold)
        c.load(d, sid, "pressure", top, magnitude=Q)
        r = c.solve(d, sid)
        w = -c.sample(d, sid, (A / 2, A / 2, T))["displacement_mm"][2]
        out[name] = w / (Q * A ** 4 / D)
        out["_nodes"] = r.get("nodes")
    return out
