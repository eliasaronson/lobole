# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE6, the skew plate under pressure: a 1 m rhombus of 30 degrees,
0.01 m thick, held across itself along its four edges and free to turn
there, under 0.7 kPa. The target is the larger principal stress on its lower
surface at its middle E: Morley's, 0.0191 q L^2 of bending."""

import math

import common as c

L, T, Q = 1000.0, 10.0, 0.7e-3
MATERIAL = {"young_gpa": 210.0, "poisson": 0.3}


def run(d, solver):
    cs, sn = (L * math.cos(math.radians(30.0)),
              L * math.sin(math.radians(30.0)))
    pts = [(0, 0), (L, 0), (L + cs, sn), (cs, sn)]
    part = c.Part(d, c.prism(d, pts, T, "Skew plate"), None)
    top = part.flat(2, T)
    slanted = lambda x: part.face(
        lambda f: f.get("kind") == "plane" and abs(f["normal"][2]) < 1e-9 and
        abs(f["centroid"][0] - x) < 1e-6, "the slanted edge at %g" % x)
    rims = [part.flat(1, 0.0), part.flat(1, sn), slanted(cs / 2),
            slanted(L + cs / 2)]
    sid = c.study(d, "LE6", solver=solver, mesh_size=12.5, material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": [top], "thickness_mm": T}])
    for k, rim in enumerate(rims):
        # Across the plate on every edge; in its plane on one, which the
        # pressure does not load.
        c.load(d, sid, "held", rim, hold=["x", "y", "z"] if k == 0 else ["z"])
    c.load(d, sid, "pressure", top, magnitude=Q)
    r = c.solve(d, sid)
    s = c.sample(d, sid, ((L + cs) / 2, sn / 2, T), surface="bottom")
    return {"sigma_1_E": c.principal(s["stress_mpa"]),
            "_nodes": r.get("nodes")}
