# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Read the app's OBJ export (`export_visual`) into named triangle sets.

The app writes one OBJ group per placed body, every group named
`ASSEMBLY/ASSEMBLY/SOLID`; the occurrence path of each body is in its
material (`usemtl Aero (car)/Front wing`), so that is the name read here
(scratch/fs_ev/friction-cfd.md). Millimetres, Z up, the car's frame.
"""
import numpy as np


def read_obj(path):
    """{name: (V (n,3) float64, F (m,3) int)} with each body's own
    vertices, its faces indexed into them."""
    verts = []
    faces = {}
    cur = None
    with open(path, "r") as f:
        for line in f:
            c = line[:2]
            if c == "v ":
                verts.append(line[2:])
            elif c == "f ":
                p = line.split()
                faces.setdefault(cur, []).append(
                    [int(t.split("/")[0]) for t in p[1:4]])
                if len(p) > 4:          # a quad or polygon: fan it
                    idx = [int(t.split("/")[0]) for t in p[1:]]
                    for k in range(2, len(idx) - 1):
                        faces[cur].append([idx[0], idx[k], idx[k + 1]])
            elif line.startswith("usemtl "):
                cur = line[7:].strip()
    V = np.loadtxt(verts, dtype=np.float64) if verts else np.zeros((0, 3))
    out = {}
    for name, fl in faces.items():
        F = np.asarray(fl, dtype=np.int64) - 1
        used, inv = np.unique(F, return_inverse=True)
        out[name] = (V[used], inv.reshape(F.shape))
    return out


def write_stl(path, solids):
    """ASCII STL, one `solid` per (name, V, F): the region names
    snappyHexMesh makes patches of. Millimetres in, METRES out."""
    with open(path, "w") as f:
        for name, V, F in solids:
            f.write(f"solid {name}\n")
            P = V[F] * 1e-3
            n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
            ln = np.linalg.norm(n, axis=1)
            ln[ln == 0] = 1.0
            n = n / ln[:, None]
            for k in range(len(F)):
                a, b, c = P[k]
                f.write("facet normal %.6e %.6e %.6e\n outer loop\n"
                        "  vertex %.7e %.7e %.7e\n  vertex %.7e %.7e %.7e\n"
                        "  vertex %.7e %.7e %.7e\n endloop\nendfacet\n"
                        % (n[k][0], n[k][1], n[k][2], *a, *b, *c))
            f.write(f"endsolid {name}\n")
