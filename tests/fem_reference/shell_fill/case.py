# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Shell and solid elements in one body: the pylon of shell_pylon (8 mm
steel, on a 1.2 mm skin 200 long, both 40 wide, one body) with a filled
root, a 20 x 3 mm block round its foot. The skin's outer face and the
pylon's side above the root are the shell; the root is the body's fill,
meshed as tet10 and tied to the walls (shells: [{faces, fill: true}],
docs/simulation/README.md#a-fill-in-the-same-body). Clamped at the skin's
ends, its sides on rollers (plane strain), the pylon's top pushed 10 N
along the skin. With the fill left out the root is not in the model and
the skin bends right up to the pylon's foot; with it, the root holds 20 mm
of the skin straight."""

import common as c

A, B, TS, TP, H = 100.0, 40.0, 1.2, 8.0, 60.0
RW, RH = 20.0, 3.0   # the root: its width along the skin and its height
P = 10.0
E, NU = c.STEEL["E"], c.STEEL["nu"]
SIZE = 1.0


def tip(c_half, free):
    """The pylon's tip: a Timoshenko cantilever `free` long from a rigid
    root c_half either side of the middle, whose turn under the moment
    about the skin's mid-plane each half of the skin (clamped at its far
    end) resists -- shell_pylon's closed form."""
    Ep = E / (1 - NU ** 2)
    G = E / (2 * (1 + NU))
    Ip, Is = B * TP ** 3 / 12, B * TS ** 3 / 12
    lever = H + TS / 2
    pylon = P * free ** 3 / (3 * Ep * Ip) + P * free / (5 / 6 * G * B * TP)
    a = A - c_half
    theta = P * lever / (2 * Ep * Is / a ** 3 *
                         (4 * a * a + 12 * a * c_half + 12 * c_half ** 2))
    stretch = (P / 2) * a / (Ep * B * TS)
    return pylon + theta * lever + stretch


def reference():
    """Filled, the root is rigid over its 20 mm; left out, only the
    pylon's 8 mm foot is (shell_pylon's tie over the foot)."""
    return {"tip_filled": tip(RW / 2, H - RH),
            "tip_left_out": tip(TP / 2, H - RH)}


def run(d, solver):
    skin = c.box(d, (-A, 0, 0), (A, B, TS), "Skin")
    up = {"origin": [0, 0, TS], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}
    root = c.extrude(d, c.sketch(d, c.polygon(
        [(-RW / 2, 0), (RW / 2, 0), (RW / 2, B), (-RW / 2, B)]),
        "Root section", up), RH, "Root")
    pylon = c.extrude(d, c.sketch(d, c.polygon(
        [(-TP / 2, 0), (TP / 2, 0), (TP / 2, B), (-TP / 2, B)]),
        "Pylon section", up), H, "Pylon")
    body = c.boolean(d, c.boolean(d, skin, root, "union", "Rooted"), pylon,
                     "union", "T")
    part = c.Part(d, body, "steel")
    sides = [part.ref(f) for f in part.faces
             if f.get("kind") == "plane" and abs(abs(f["normal"][1]) - 1)
             < 1e-9]
    shells = {"faces": [part.flat(2, 0.0), part.flat(0, TP / 2)]}
    out = {}
    for name, fill in (("left_out", False), ("filled", True)):
        sid = c.study(d, "root " + name, solver=solver, mesh_size=SIZE)
        d.call("set_sim_geometry", shells=[dict(shells, fill=fill)])
        c.load(d, sid, "fixed", part.flat(0, -A))
        c.load(d, sid, "fixed", part.flat(0, A))
        for f in sides:
            c.load(d, sid, "roller", f)
        c.load(d, sid, "force", part.flat(2, TS + H), magnitude=P,
               direction=[1, 0, 0])
        r = c.solve(d, sid)
        u = c.sample(d, sid, (TP / 2, B / 2, TS + H))["displacement_mm"]
        out["tip_" + name] = u[0]
        res = d.call("study_results", id=sid)
        shell = [b["shell"] for b in res["bodies"] if b.get("shell")][0]
        out["_fill_" + name] = shell.get("fill")
        out["_note_" + name] = shell.get("note")
        out["_nodes"] = r.get("nodes")
    sim = d.call("list_simulations")
    out["_resolved"] = sim
    return out


if __name__ == "__main__":
    print(reference(), tip(TP / 2, H))
