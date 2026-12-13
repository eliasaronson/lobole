# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""MacNeal and Harder's pinched cylinder as shell elements: radius 300 (its
mid-surface), 600 long, 3 thick, E 3e6 and nu 0.3 stated by the study (its
units read as mm and MPa), its ends on rigid diaphragms (held across the
axis), pinched at the middle of its length by two forces of 1 a diameter
apart. An eighth of it -- a quarter of the section, half the length -- its
three cuts on rollers (symmetry planes), and a quarter of one force at the
point where two cuts meet (add_load force {point_mm}): the motion there
along the force."""

import math

import common as c

R, L, T = 300.0, 600.0, 3.0
P = 1.0
MATERIAL = {"young_gpa": 3.0e3, "poisson": 0.3}
PLANE_X0 = {"origin": [0, 0, 0], "normal": [1, 0, 0], "uAxis": [0, 1, 0]}


def run(d, solver):
    ro, ri = R + T / 2, R - T / 2
    sk = c.sketch(d, [
        {"type": "arc", "center": [0, 0], "radius": ro,
         "start_angle_deg": 0.0, "end_angle_deg": 90.0},
        {"type": "arc", "center": [0, 0], "radius": ri,
         "start_angle_deg": 0.0, "end_angle_deg": 90.0},
        {"type": "line", "a": [ri, 0], "b": [ro, 0]},
        {"type": "line", "a": [0, ri], "b": [0, ro]}],
        "Cylinder section", PLANE_X0)
    # x along the axis, from the diaphragm (x = 0) to the middle (x = L/2).
    part = c.Part(d, c.extrude(d, sk, L / 2, "Cylinder"), None)
    outer = part.curved("cylinder", ro)
    sid = c.study(d, "Pinched cylinder", solver=solver, mesh_size=6.0,
                  material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": [outer],
                                        "thickness_mm": T}])
    c.load(d, sid, "held", part.flat(0, 0.0), hold=["y", "z"])
    c.load(d, sid, "roller", part.flat(0, L / 2))
    c.load(d, sid, "roller", part.flat(2, 0.0, tol=1.0))
    c.load(d, sid, "roller", part.flat(1, 0.0, tol=1.0))
    at = (L / 2, 0.0, ro)
    c.load(d, sid, "force", outer, magnitude=P / 4, direction=[0, 0, -1],
           point_mm=list(at))
    r = c.solve(d, sid)
    s = c.sample(d, sid, at)
    return {"w_load": -s["displacement_mm"][2], "_nodes": r.get("nodes")}
