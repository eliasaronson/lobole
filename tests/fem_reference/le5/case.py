# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE5, the Z-section cantilever in torsion: a web 2 m wide and two
flanges 1 m high, 0.1 m thick, 10 m long, built in at x = 0 and twisted at x
= 10 m by 0.6 MN of shear on each flange's end edge, one up and one down
(1.2 MNm). The target is the axial stress at A, on the free edge of a flange
2.5 m from the clamp, at the mid-surface: warping held at the clamp, which
Saint-Venant's torsion does not have."""

import common as c

L, B, H, T = 10000.0, 2000.0, 1000.0, 100.0
S = 0.6e6
AT = 2500.0
MATERIAL = {"young_gpa": 210.0, "poisson": 0.3}
PLANE_X0 = {"origin": [0, 0, 0], "normal": [1, 0, 0], "uAxis": [0, 1, 0]}


def run(d, solver):
    b, t = B / 2, T / 2
    # (y, z): the flange at y = -b hangs down, the one at +b stands up.
    z = [(-b - t, -H), (-b + t, -H), (-b + t, -t), (b + t, -t), (b + t, H),
         (b - t, H), (b - t, t), (-b - t, t)]
    part = c.Part(d, c.extrude(d, c.sketch(
        d, c.polygon(z), "Z section", PLANE_X0), L, "Z"), None)
    # One side of the wall, all the way round: the hanging flange's outside,
    # the web's top and the standing flange's inside.
    faces = [part.flat(1, -b - t), part.flat(2, t), part.flat(1, b - t)]
    sid = c.study(d, "LE5", solver=solver, mesh_size=50.0, material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": faces, "thickness_mm": T}])
    c.load(d, sid, "fixed", part.flat(0, 0.0))
    end = part.flat(0, L)
    for up in (-1, 1):
        # Each flange's end edge, past the web's thickness.
        c.load(d, sid, "force", end, magnitude=S, direction=[0, 0, up],
               region={"normal": [0, 0, up], "from_mm": t + 1.0,
                       "to_mm": H + 1.0})
    r = c.solve(d, sid)
    s = c.sample(d, sid, (AT, -b - t, -H), surface="mid")
    return {"sigma_xx_A": s["stress_mpa"][0], "_nodes": r.get("nodes")}
