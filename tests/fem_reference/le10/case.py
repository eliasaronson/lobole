# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE10, the thick plate under pressure: LE1's quarter between the
ellipses (x/2)^2 + y^2 = 1 and (x/3.25)^2 + (y/2.75)^2 = 1 (m), 0.6 m thick,
1 MPa on its top, on symmetry rollers at x = 0 and y = 0, its outer face held
in x and y and, along the line at half its height, in z. The target is
sigma_yy at D (2, 0) on the top."""

import math

import common as c

T = 600.0
BAND = 50.0  # the line, as one row of elements of the outer face


def run(d, solver):
    pts = c.sketch(d, [
        {"type": "line", "a": [2000, 0], "b": [3250, 0]},
        {"type": "ellipse_arc", "center": [0, 0], "r_major": 3250.0,
         "r_minor": 2750.0, "rotation": 0.0, "start_param": 0.0,
         "end_param": math.pi / 2},
        {"type": "line", "a": [0, 2750], "b": [0, 1000]},
        {"type": "ellipse_arc", "center": [0, 0], "r_major": 2000.0,
         "r_minor": 1000.0, "rotation": 0.0, "start_param": 0.0,
         "end_param": math.pi / 2},
    ], "Plate section")
    part = c.Part(d, c.extrude(d, pts, T, "Thick plate"), "steel")
    curved = lambda inner: part.face(
        lambda f: f.get("kind") != "plane" and inner == (
            f["centroid"][0] ** 2 + f["centroid"][1] ** 2 < 2500 ** 2),
        "the %s ellipse" % ("inner" if inner else "outer"))
    outer = curved(False)
    sid = c.study(d, "LE10", solver=solver, mesh_size=150.0)
    c.refine(d, sid, curved(True), 50.0)
    c.refine(d, sid, outer, BAND)
    for axis in (0, 1):
        c.load(d, sid, "roller", part.flat(axis, 0.0))
    c.load(d, sid, "held", outer, hold=["x", "y"])
    c.load(d, sid, "held", outer, hold=["z"],
           region={"normal": [0, 0, 1], "from_mm": (T - BAND) / 2,
                   "to_mm": (T + BAND) / 2})
    c.load(d, sid, "pressure", part.flat(2, T), magnitude=1.0)
    r = c.solve(d, sid)
    at = c.sample(d, sid, (2000.0, 0.0, T))
    return {"sigma_yy_D": at["stress_mpa"][1], "_nodes": r.get("nodes")}
