# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""MacNeal and Harder's pinched hemisphere with an 18 degree hole as shell
elements: radius 10 (its mid-surface), 0.04 thick, E 6.825e7 and nu 0.3
stated by the study (its units read as mm and MPa), open at the pole by 18
degrees and free at the equator, pulled out and pushed in by forces of 2 at
the equator a quarter turn apart. A quarter of it, its two cuts on rollers
(symmetry planes), held up and down at one point of the equator, and one
of each force at the equator's ends (add_load force {point_mm}): the
motion along the outward force."""

import math

import common as c

R, T, HOLE = 10.0, 0.04, 18.0
F = 1.0  # a quarter model carries half of each force of 2
SIZE = 0.4
MATERIAL = {"young_gpa": 6.825e4, "poisson": 0.3}


def quarter_meridian(d, name, deg):
    """The meridian section on the plane through z at `deg` from x."""
    ro, ri = R + T / 2, R - T / 2
    top = 90.0 - HOLE
    pt = lambda r, a: [r * math.cos(math.radians(a)),
                       r * math.sin(math.radians(a))]
    cu, su = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    # (u, v) on the sketch are (along the plane's horizontal, z).
    plane = {"origin": [0, 0, 0], "normal": [su, -cu, 0],
             "uAxis": [cu, su, 0]}
    return c.sketch(d, [
        {"type": "arc", "center": [0, 0], "radius": ro,
         "start_angle_deg": 0.0, "end_angle_deg": top},
        {"type": "arc", "center": [0, 0], "radius": ri,
         "start_angle_deg": 0.0, "end_angle_deg": top},
        {"type": "line", "a": pt(ri, 0.0), "b": pt(ro, 0.0)},
        {"type": "line", "a": pt(ri, top), "b": pt(ro, top)}], name, plane)


def run(d, solver):
    ro = R + T / 2
    # Two eighths turned from the meridians at 0 and 45 degrees and fused,
    # so the equator has a vertex at 45 degrees -- a node -- to hold the
    # model up and down at one point, as MacNeal and Harder do. Held over
    # two nodes it would hold the equator's slope there, which the
    # inextensional mode turns, and read the motion at an eighth.
    halves = []
    for k, deg in enumerate((0.0, 45.0)):
        sk = quarter_meridian(d, "Meridian %d" % (k + 1), deg)
        halves.append(d.call("add_feature", feature={
            "type": "Revolve", "name": "Eighth %d" % (k + 1),
            "sketch_id": sk,
            "axis": {"kind": "custom", "origin": [0, 0, 0],
                     "direction": [0, 0, 1]},
            "angle_deg": 45.0, "mode": "new_body"})["id"])
    solid = c.boolean(d, halves[0], halves[1], "union", "Hemisphere")
    part = c.Part(d, solid, None)
    outer = [part.ref(f) for f in part.faces
             if f.get("kind") == "sphere" and abs(f.get("radius", 0) - ro)
             < 1e-6]
    assert len(outer) == 2, part.faces
    sid = c.study(d, "Pinched hemisphere", solver=solver, mesh_size=SIZE,
                  material=MATERIAL)
    d.call("set_sim_geometry", shells=[{"faces": outer, "thickness_mm": T}])
    c.load(d, sid, "roller", part.flat(1, 0.0, tol=1.0))
    c.load(d, sid, "roller", part.flat(0, 0.0, tol=1.0))
    # Up and down at the equator's vertex at 45 degrees: the one node
    # within a tenth of an element of it.
    mid = [ro * math.cos(math.radians(45)), ro * math.sin(math.radians(45)),
           0]
    equator = [part.ref(f) for f in part.faces
               if f.get("kind") == "plane" and
               abs(abs(f["normal"][2]) - 1) < 1e-9 and
               abs(f["centroid"][2]) < 1e-6]
    hold = None
    for face in equator:
        try:
            hold = c.load(d, sid, "held", face, hold=["z"],
                          region={"center_mm": mid, "radius_mm": 0.1 * SIZE})
            break
        except RuntimeError:
            continue
    assert hold is not None, equator
    out_at = (ro, 0.0, 0.0)
    # Each force on the eighth it is at the end of.
    by_y = sorted(outer, key=lambda f: next(
        g["centroid"][1] for g in part.faces if g["name"] == f["element"]))
    c.load(d, sid, "force", by_y[0], magnitude=F, direction=[1, 0, 0],
           point_mm=list(out_at))
    c.load(d, sid, "force", by_y[1], magnitude=F, direction=[0, -1, 0],
           point_mm=[0.0, ro, 0.0])
    r = c.solve(d, sid)
    s = c.sample(d, sid, out_at)
    return {"u_load": s["displacement_mm"][0], "_nodes": r.get("nodes")}
