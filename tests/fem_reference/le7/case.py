# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE7, the cylinder closed by a hemisphere under internal pressure:
mid-surface radius 1 m, 0.025 m thick, the cylinder 1.5 m from its mid-plane
to the joint, 1 MPa. A quarter of it as shells, its two cuts on rollers
(symmetry planes), its foot held up and down. The target is the axial stress on the outer
surface at D, 0.0966 m below the joint, where the bending the joint makes
peaks: p R / 2t (1 + 0.293)."""

import common as c

R, T, H = 1000.0, 25.0, 1500.0
ZD = 1403.4
P = 1.0
MATERIAL = {"young_gpa": 210.0, "poisson": 0.3}


def run(d, solver):
    ro, ri = R + T / 2, R - T / 2
    plane = {"origin": [0, 0, 0], "normal": [0, -1, 0], "uAxis": [1, 0, 0]}
    sk = c.sketch(d, [
        {"type": "line", "a": [ri, 0], "b": [ro, 0]},
        {"type": "line", "a": [ro, 0], "b": [ro, H]},
        {"type": "arc", "center": [0, H], "radius": ro,
         "start_angle_deg": 0.0, "end_angle_deg": 90.0},
        {"type": "line", "a": [0, H + ro], "b": [0, H + ri]},
        {"type": "arc", "center": [0, H], "radius": ri,
         "start_angle_deg": 0.0, "end_angle_deg": 90.0},
        {"type": "line", "a": [ri, H], "b": [ri, 0]}], "Meridian", plane)
    part = c.Part(d, c.revolve(d, sk, 90.0, "Vessel"), None)
    wall = [part.curved("cylinder", ro), part.curved("sphere", ro)]
    sid = c.study(d, "LE7", solver=solver, mesh_size=20.0, material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": wall, "thickness_mm": T}])
    for axis in (0, 1):
        c.load(d, sid, "roller", part.flat(axis, 0.0))
    # The foot as the benchmark holds it: up and down, free to turn.
    c.load(d, sid, "held", part.flat(2, 0.0), hold=["z"])
    for f in wall:
        c.load(d, sid, "pressure", f, magnitude=-P)
    r = c.solve(d, sid)
    s = c.sample(d, sid, (ro * 0.5 ** 0.5, ro * 0.5 ** 0.5, ZD),
                 surface="top")
    return {"sigma_zz_D": s["stress_mpa"][2], "_nodes": r.get("nodes")}
