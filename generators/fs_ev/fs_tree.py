# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An assembly's leaves, each with its world placement and the id chain
that names it: what the generator still needs the tree for (where a body
stands, to drill it or to read its lowest point). What the car weighs is
the app's (`mass_properties` on the assembly, its mass items and groups),
not a sum over these.
"""
import numpy as np


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def leaves(d, asm, ids_by_id, kinds, T0=None, path=(), idpath=()):
    """Every visible leaf occurrence under `asm`, its world rotation and
    position (sub-assemblies composed)."""
    R0, p0 = T0 if T0 else (np.eye(3), np.zeros(3))
    d.call("set_active_part", part=asm)
    out = []
    for o in d.call("list_occurrences")["occurrences"]:
        if not o.get("visible", True):
            continue
        name = ids_by_id[o["part_id"]]
        tr = o["transform"]
        R = R0 @ quat_R(tr["orientation"])
        if tr.get("mirror") or o.get("mirrored"):
            # a mirrored occurrence: its bodies are the part's reflected in
            # its own XZ plane (S = diag(1, -1, 1)), then placed rigidly
            R = R @ np.diag([1.0, -1.0, 1.0])
        p = R0 @ np.array(tr["position"], float) + p0
        if kinds.get(name) == "assembly":
            out += leaves(d, name, ids_by_id, kinds, (R, p),
                          path + (o["name"],), idpath + (o["id"],))
        else:
            # `ids`: the id chain ("2/17") that names it where names
            # repeat (a bolt's occurrences all share its part's name)
            out.append({"occurrence": o["name"], "part": name,
                        "path": path, "R": R, "p": p,
                        "ids": idpath + (o["id"],)})
    return out
