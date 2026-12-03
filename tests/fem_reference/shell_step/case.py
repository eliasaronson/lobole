# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A stepped strip as shells: 400 x 20 mm steel, 2 mm thick over its first
200 mm and 1 mm over the rest, flush on top, clamped at its thick end; the
two top faces (one each wall, meeting along an edge) the shell, each at its
own measured wall. Pulled along its axis at the thin end, through the thin
part's mid-surface, the step's eccentricity e = (t1 - t2)/2 bends the thick
part (M = P e) and the tip moves across the strip; pushed across its tip,
it bends as a beam of two sections. The pull again with the stepped
underside picked instead (two faces apart, joined across the riser)."""

import common as c

L1, L2, B, T1, T2 = 200.0, 200.0, 20.0, 2.0, 1.0
P = 100.0  # the pull, N
W = 0.1    # the push, N: 1.4 mm at the tip
E = c.STEEL["E"]
I1, I2 = B * T1 ** 3 / 12, B * T2 ** 3 / 12


def reference():
    e = (T1 - T2) / 2
    lift = P * e * L1 * (L1 / 2 + L2) / (E * I1)
    L = L1 + L2
    bend = W / (3 * E) * ((L ** 3 - L2 ** 3) / I1 + L2 ** 3 / I2)
    return {"pull_lift": lift, "push_tip": bend, "pull_lift_underside": lift}


def run(d, solver):
    thick = c.box(d, (0, 0, 0), (L1, B, T1), "Thick")
    plane = {"origin": [0, 0, T1 - T2], "normal": [0, 0, 1],
             "uAxis": [1, 0, 0]}
    thin = c.extrude(d, c.sketch(d, c.polygon(
        [(L1, 0), (L1 + L2, 0), (L1 + L2, B), (L1, B)]), "Thin section",
        plane), T2, "Thin")
    part = c.Part(d, c.boolean(d, thick, thin, "union", "Strip"), "steel")
    tops = [part.face(lambda f, x=x: f.get("kind") == "plane" and
                      abs(f["centroid"][2] - T1) < 1e-6 and
                      abs(f["centroid"][0] - x) < 1e-6, "a top face")
            for x in (L1 / 2, L1 + L2 / 2)]
    under = [part.flat(2, 0.0), part.flat(2, T1 - T2)]
    root, tip = part.flat(0, 0.0), part.flat(0, L1 + L2)
    out = {}
    for name, direction, f, faces in (
            ("pull_lift", [1, 0, 0], P, tops),
            ("push_tip", [0, 0, -1], W, tops),
            ("pull_lift_underside", [1, 0, 0], P, under)):
        sid = c.study(d, name, solver=solver, mesh_size=2.5)
        d.call("set_sim_geometry", shells=[{"faces": faces}])
        c.load(d, sid, "fixed", root)
        c.load(d, sid, "force", tip, magnitude=f, direction=direction)
        r = c.solve(d, sid)
        u = c.sample(d, sid, (L1 + L2, B / 2, T1))["displacement_mm"]
        # The step bends the thick part down (the pull acts above its
        # mid-surface): the size of the tip's motion across the strip.
        out[name] = abs(u[2])
        out["_nodes"] = r.get("nodes")
    return out


if __name__ == "__main__":
    print(reference())
