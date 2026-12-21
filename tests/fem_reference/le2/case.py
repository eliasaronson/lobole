# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE2, the cylindrical shell patch test, its membrane load case: a
30 degree panel of a cylinder of mid-surface radius 1 m, 0.5 m long and
0.01 m thick, clamped along AB, its two curved edges held along the axis
and against turning (symmetry), under 0.6 MPa outward and a pull of 60 MPa
on its free edge DC. The tangential stress is 60 MPa everywhere; it is read
at E, 20 degrees from AB and 0.3 m along."""

import math

import common as c

R, W, T, ANGLE = 1000.0, 500.0, 10.0, 30.0
MATERIAL = {"young_gpa": 210.0, "poisson": 0.3}


def run(d, solver):
    ro, ri = R + T / 2, R - T / 2
    pt = lambda r, a: [r * math.cos(math.radians(a)),
                       r * math.sin(math.radians(a))]
    part = c.Part(d, c.extrude(d, c.sketch(d, [
        {"type": "arc", "center": [0, 0], "radius": ro,
         "start_angle_deg": 0.0, "end_angle_deg": ANGLE},
        {"type": "arc", "center": [0, 0], "radius": ri,
         "start_angle_deg": 0.0, "end_angle_deg": ANGLE},
        {"type": "line", "a": [ri, 0], "b": [ro, 0]},
        {"type": "line", "a": pt(ri, ANGLE), "b": pt(ro, ANGLE)}],
        "Panel section"), W, "Panel"), None)
    outer = part.curved("cylinder", ro)
    clamped = part.flat(1, 0.0)
    pulled = part.face(lambda f: f.get("kind") == "plane" and
                       abs(f["normal"][2]) < 1e-9 and
                       f["centroid"][1] > 1.0, "the edge DC")
    sid = c.study(d, "LE2", solver=solver, mesh_size=12.5, material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": [outer],
                                        "thickness_mm": T}])
    c.load(d, sid, "fixed", clamped)
    c.load(d, sid, "roller", part.flat(2, 0.0))
    c.load(d, sid, "roller", part.flat(2, W))
    c.load(d, sid, "pressure", outer, magnitude=-0.6)
    c.load(d, sid, "pressure", pulled, magnitude=-60.0)
    r = c.solve(d, sid)
    e = pt(ro, 2.0 * ANGLE / 3.0) + [300.0]
    s = c.sample(d, sid, e, surface="top")
    return {"sigma_t_E": c.along(s["stress_mpa"], c.tangent(s["node_at_mm"])),
            "_nodes": r.get("nodes")}
