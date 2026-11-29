# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""MacNeal and Harder's Scordelis-Lo roof as shell elements: a cylindrical
roof of radius 25 (its mid-surface), 50 long, 80 degrees of arc, 0.25
thick, E 4.32e8 and nu 0 (1e-4: a study's ratio is above 0) stated by the study (its units read as mm and
MPa), 90 per unit area downwards, its curved ends on diaphragms (held
across the axis) and its straight sides free; half of it, cut at its middle. The
outer face is the shell; the free edge's middle moves down."""

import math

import common as c

R, L, T, HALF = 25.0, 50.0, 0.25, 40.0
# nu 0 is refused (a study states a ratio above 0): 1e-4 moves the answer
# in its fifth digit.
MATERIAL = {"young_gpa": 4.32e5, "poisson": 1e-4}
PLANE_X0 = {"origin": [0, 0, 0], "normal": [1, 0, 0], "uAxis": [0, 1, 0]}


def run(d, solver):
    ro, ri = R + T / 2, R - T / 2
    a0, a1 = 90.0 - HALF, 90.0 + HALF
    pt = lambda r, a: [r * math.cos(math.radians(a)),
                       r * math.sin(math.radians(a))]
    sk = c.sketch(d, [
        {"type": "arc", "center": [0, 0], "radius": ro,
         "start_angle_deg": a0, "end_angle_deg": a1},
        {"type": "arc", "center": [0, 0], "radius": ri,
         "start_angle_deg": a0, "end_angle_deg": a1},
        {"type": "line", "a": pt(ri, a0), "b": pt(ro, a0)},
        {"type": "line", "a": pt(ri, a1), "b": pt(ro, a1)}],
        "Roof section", PLANE_X0)
    # Half its length: the middle is a symmetry plane (a roller, which a
    # shell takes as the motion across it and the turns in it held).
    part = c.Part(d, c.extrude(d, sk, L / 2, "Roof"), None)
    outer = part.curved("cylinder", ro)
    sid = c.study(d, "Roof", solver=solver, mesh_size=1.5, material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": [outer],
                                        "thickness_mm": T}])
    c.load(d, sid, "held", part.flat(0, 0.0), hold=["y", "z"])
    c.load(d, sid, "roller", part.flat(0, L / 2))
    # 90 a unit of the mid-surface's area, straight down, spread by area.
    total = 90.0 * (L / 2) * R * math.radians(2 * HALF)
    c.load(d, sid, "force", outer, magnitude=total, direction=[0, 0, -1])
    r = c.solve(d, sid)
    edge = pt(ro, a0)
    s = c.sample(d, sid, (L / 2, edge[0], edge[1]))
    return {"w_free_edge": -s["displacement_mm"][2], "_nodes": r.get("nodes")}
