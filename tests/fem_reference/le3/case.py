# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""NAFEMS LE3, the hemisphere pinched by point loads: mid-surface radius 10
m, 0.04 m thick, no hole, pulled out by 2 kN at A on x and pushed in by 2 kN
at C on y. A quarter of it, its two cuts on rollers (symmetry planes, each
load whole on the quarter), its equator free. The benchmark holds it up and
down at the pole E; here one point of the equator is, which carries nothing
(the loads are level) and so moves the whole shell up or down and nothing
else. The target is A's motion along x."""

import math

import common as c

R, T, F = 10000.0, 40.0, 2000.0
SIZE = 250.0
MATERIAL = {"young_gpa": 68.25, "poisson": 0.3}


def eighth(d, name, deg):
    """An eighth turned from the meridian `deg` from x to 45 degrees on."""
    ro, ri = R + T / 2, R - T / 2
    cu, su = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    sk = c.sketch(d, [
        {"type": "arc", "center": [0, 0], "radius": ro,
         "start_angle_deg": 0.0, "end_angle_deg": 90.0},
        {"type": "arc", "center": [0, 0], "radius": ri,
         "start_angle_deg": 0.0, "end_angle_deg": 90.0},
        {"type": "line", "a": [ri, 0], "b": [ro, 0]},
        {"type": "line", "a": [0, ri], "b": [0, ro]}], name + " meridian",
        {"origin": [0, 0, 0], "normal": [su, -cu, 0], "uAxis": [cu, su, 0]})
    return c.revolve(d, sk, 45.0, name)


def run(d, solver):
    ro = R + T / 2
    # Two eighths fused, so the equator has a vertex at 45 degrees -- a node
    # -- to hold (as shell_hemisphere does).
    part = c.Part(d, c.boolean(d, eighth(d, "Eighth 1", 0.0),
                               eighth(d, "Eighth 2", 45.0), "union",
                               "Hemisphere"), None)
    outer = [part.ref(f) for f in sorted(
        (f for f in part.faces if f.get("kind") == "sphere" and
         abs(f["radius"] - ro) < 1e-6), key=lambda f: f["centroid"][1])]
    assert len(outer) == 2, part.faces
    sid = c.study(d, "LE3", solver=solver, mesh_size=SIZE, material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": outer, "thickness_mm": T}])
    c.load(d, sid, "roller", part.flat(1, 0.0, tol=T))
    c.load(d, sid, "roller", part.flat(0, 0.0, tol=T))
    at = ro * math.sqrt(0.5)
    foot = min((f for f in part.faces if f.get("kind") == "plane" and
                abs(abs(f["normal"][2]) - 1) < 1e-9),
               key=lambda f: f["centroid"][1])
    c.load(d, sid, "held", part.ref(foot), hold=["z"],
           region={"center_mm": [at, at, 0], "radius_mm": 0.1 * SIZE})
    c.load(d, sid, "force", outer[0], magnitude=F, direction=[1, 0, 0],
           point_mm=[ro, 0.0, 0.0])
    c.load(d, sid, "force", outer[1], magnitude=F, direction=[0, -1, 0],
           point_mm=[0.0, ro, 0.0])
    r = c.solve(d, sid)
    s = c.sample(d, sid, (ro, 0.0, 0.0))
    return {"u_x_A": s["displacement_mm"][0], "_nodes": r.get("nodes")}
