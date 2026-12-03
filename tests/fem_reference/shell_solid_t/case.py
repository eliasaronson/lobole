# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A shell tied to a solid: a 100 x 20 x 2 mm steel plate standing on its
rim on a 40 x 20 x 20 mm steel block (two bodies of one part), the plate
solved as shells and tied to the block (set_sim_geometry {shells: [{faces,
tie}]}), the block as tet10 and fixed on its underside; 10 N across the
plate's top rim. The tie carries the plate's rotations into the block, so
the plate is a cantilever: tied by its translations alone it would be a
hinge."""

import common as c

L, B, T = 100.0, 20.0, 2.0   # the plate: height, width, thickness
H = 20.0                     # the block's height
W = 10.0
E, NU = c.STEEL["E"], c.STEEL["nu"]


def reference():
    I = B * T ** 3 / 12
    G = E / (2 * (1 + NU))
    return {"tip": W * L ** 3 / (3 * E * I) + W * L / (5 / 6 * G * B * T)}


def run(d, solver):
    block = c.box(d, (-20, 0, 0), (20, B, H), "Block")
    plane = {"origin": [0, 0, H], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}
    plate = c.extrude(d, c.sketch(d, c.polygon(
        [(-T / 2, 0), (T / 2, 0), (T / 2, B), (-T / 2, B)]), "Plate section",
        plane), L, "Plate")
    for f in (block, plate):
        d.call("set_material", feature_id=f, material="steel")
    bodies = d.call("list_elements")["bodies"]
    by = {b["created_by"]: b for b in bodies}

    def face(feature, axis, at):
        b = by[feature]
        hits = [f for f in b["faces"] if f.get("kind") == "plane" and
                abs(abs(f["normal"][axis]) - 1) < 1e-9 and
                abs(f["centroid"][axis] - at) < 1e-6]
        assert len(hits) == 1, hits
        return {"feature_id": b["created_by"], "element": hits[0]["name"]}

    sid = c.study(d, "T joint", solver=solver, mesh_size=2.0)
    d.call("set_sim_geometry", shells=[{
        "faces": [face(plate, 0, T / 2)], "tie": [by[block]["name"]]}])
    c.load(d, sid, "fixed", face(block, 2, 0.0))
    c.load(d, sid, "force", face(plate, 2, H + L), magnitude=W,
           direction=[1, 0, 0])
    r = c.solve(d, sid)
    u = c.sample(d, sid, (T / 2, B / 2, H + L))["displacement_mm"]
    return {"tip": u[0], "_nodes": r.get("nodes")}


if __name__ == "__main__":
    print(reference())
