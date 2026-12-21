# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE11, the solid cylinder, taper and sphere under a temperature
that grows with the radius and the height, T = (x^2 + y^2)^(1/2) + z (degrees
C, metres): a body of revolution, inside a sphere of radius 1 m to 45 degrees
and then a bore of 0.7071 m, outside a sphere of radius 1.4 m, a taper and a
cylinder of 1 m. A quarter of it on rollers at x = 0, y = 0, z = 0 and its top
z = 1.79 m; E 210 GPa, nu 0.3, alpha 2.3e-4 / C. The target is sigma_zz at A
(1, 0, 0), on the inside at the foot."""

import math

import common as c

MATERIAL = {"young_gpa": 210.0, "poisson": 0.3, "expansion_per_k": 2.3e-4}
TOP = 1790.0
FIELD = "(sqrt(x_mm^2 + y_mm^2) + z_mm) / 1000"


def run(d, solver):
    q = 1000.0 / math.sqrt(2.0)
    zd = 700.0
    xd = math.sqrt(1400.0 ** 2 - zd ** 2)
    zg = zd + 2 * 345.0
    plane = {"origin": [0, 0, 0], "normal": [0, -1, 0], "uAxis": [1, 0, 0]}
    sk = c.sketch(d, [
        {"type": "line", "a": [1000, 0], "b": [1400, 0]},
        {"type": "arc", "center": [0, 0], "radius": 1400.0,
         "start_angle_deg": 0.0, "end_angle_deg": 30.0},
        {"type": "line", "a": [xd, zd], "b": [1000, zg]},
        {"type": "line", "a": [1000, zg], "b": [1000, TOP]},
        {"type": "line", "a": [1000, TOP], "b": [q, TOP]},
        {"type": "line", "a": [q, TOP], "b": [q, q]},
        {"type": "arc", "center": [0, 0], "radius": 1000.0,
         "start_angle_deg": 0.0, "end_angle_deg": 45.0}], "Section", plane)
    part = c.Part(d, c.revolve(d, sk, 90.0, "Cylinder, taper and sphere"),
                  None)
    sid = c.study(d, "LE11", solver=solver, mesh_size=100.0,
                  material=MATERIAL)
    d.call("set_study", id=sid,
           thermal_load={"field_c": FIELD, "stress_free_c": 0.0})
    c.refine(d, sid, part.curved("sphere", 1000.0), 40.0)
    for axis, at in ((0, 0.0), (1, 0.0), (2, 0.0), (2, TOP)):
        c.load(d, sid, "roller", part.flat(axis, at))
    r = c.solve(d, sid)
    at = c.sample(d, sid, (1000.0, 0.0, 0.0))
    return {"sigma_zz_A": at["stress_mpa"][2], "_nodes": r.get("nodes")}
