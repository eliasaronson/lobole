# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A thick wall standing on a thin one: an 8 mm steel pylon 60 tall on a
1.2 mm skin 200 long, both 40 wide, one body; the skin's outer face and
one side of the pylon the shell, each at its own wall. The pylon's foot is
on the skin's far side, which is not meshed: the two walls meet only
through the solid between them, tied over the pylon's foot (docs/simulation
/README.md#thick-to-thin-junctions). The skin is clamped at both ends, its
sides on rollers (cylindrical bending, plane strain), and the pylon's top
pushed 10 N along the skin: its moment turns the foot, which the skin
holds either side. At 2 and 1 mm elements, so the convergence shows."""

import common as c

A, B, TS, TP, H = 100.0, 40.0, 1.2, 8.0, 60.0
P = 10.0
E, NU = c.STEEL["E"], c.STEEL["nu"]
SIZES = (2.0, 1.0)


def reference():
    """Plane strain beams: the pylon a Timoshenko cantilever from the skin's
    top, its foot rigid (8 mm on 1.2), turning theta under the moment about
    the skin's mid-plane; each half of the skin clamped at its far end, its
    near end on the foot's edge c = TP/2 from the middle, so it turns theta
    and moves theta c: M = 2 E'I/a^3 (4 a^2 + 12 a c + 12 c^2) theta. Plus
    the skin's stretch under the push (half each side)."""
    Ep = E / (1 - NU ** 2)
    G = E / (2 * (1 + NU))
    Ip, Is = B * TP ** 3 / 12, B * TS ** 3 / 12
    lever = H + TS / 2
    pylon = P * H ** 3 / (3 * Ep * Ip) + P * H / (5 / 6 * G * B * TP)
    a, cc = A - TP / 2, TP / 2
    theta = P * lever / (2 * Ep * Is / a ** 3 *
                         (4 * a * a + 12 * a * cc + 12 * cc * cc))
    stretch = (P / 2) * a / (Ep * B * TS)
    tip = pylon + theta * lever + stretch
    return {"tip_%gmm" % s: tip for s in SIZES}


def run(d, solver):
    skin = c.box(d, (-A, 0, 0), (A, B, TS), "Skin")
    plane = {"origin": [0, 0, TS], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}
    pylon = c.extrude(d, c.sketch(d, c.polygon(
        [(-TP / 2, 0), (TP / 2, 0), (TP / 2, B), (-TP / 2, B)]),
        "Pylon section", plane), H, "Pylon")
    part = c.Part(d, c.boolean(d, skin, pylon, "union", "T"), "steel")
    sides = [part.ref(f) for f in part.faces
             if f.get("kind") == "plane" and abs(abs(f["normal"][1]) - 1)
             < 1e-9]
    out = {}
    for size in SIZES:
        sid = c.study(d, "pylon %g" % size, solver=solver, mesh_size=size)
        d.call("set_sim_geometry", shells=[{
            "faces": [part.flat(2, 0.0), part.flat(0, TP / 2)]}])
        c.load(d, sid, "fixed", part.flat(0, -A))
        c.load(d, sid, "fixed", part.flat(0, A))
        for f in sides:
            c.load(d, sid, "roller", f)
        c.load(d, sid, "force", part.flat(2, TS + H), magnitude=P,
               direction=[1, 0, 0])
        r = c.solve(d, sid)
        u = c.sample(d, sid, (TP / 2, B / 2, TS + H))["displacement_mm"]
        out["tip_%gmm" % size] = u[0]
        out["_nodes"] = r.get("nodes")
    return out


if __name__ == "__main__":
    print(reference())
