# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""A closed triangle surface round a block of voxels, and its STL.

Surface nets: one vertex in every cell the surface passes through, at the
mean of where it crosses that cell's edges, and one quad for every grid
edge whose ends lie on opposite sides. Taken through a blurred copy of the
voxels, the surface is smooth to well under a voxel.
"""
from __future__ import annotations

import numpy as np  # type: ignore[import-not-found,unused-ignore]

# A cell's 8 corners as (k, j, i) offsets, and its 12 edges as corner pairs.
_CORNERS = np.array([[0, 0, 0], [0, 0, 1], [0, 1, 0], [0, 1, 1],
                     [1, 0, 0], [1, 0, 1], [1, 1, 0], [1, 1, 1]])
_EDGES = np.array([[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6],
                   [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]])


def _blur(f: np.ndarray, passes: int = 2) -> np.ndarray:
    """A small separable binomial blur along each axis."""
    for _ in range(passes):
        for axis in range(3):
            p = np.concatenate([np.take(f, [0], axis), f,
                                np.take(f, [-1], axis)], axis)
            n = f.shape[axis]
            f = (np.take(p, range(0, n), axis) + 2 * f +
                 np.take(p, range(2, n + 2), axis)) / 4
    return f


def _settle(f: np.ndarray) -> None:
    """Fill, in place, the samples that leave two inside ones touching only
    across a face's diagonal. Through such a face the surface could run
    either way, and surface nets runs it both: an edge shared by four
    triangles, which no reader calls closed. Filling keeps the surface
    outside what it was."""
    for _ in range(32):
        inside = f > 0
        fill = np.zeros(f.shape, bool)
        for a1, a2 in ((0, 1), (0, 2), (1, 2)):
            def corner(d1, d2):
                sl = [slice(None)] * 3
                sl[a1] = slice(d1, f.shape[a1] - 1 + d1)
                sl[a2] = slice(d2, f.shape[a2] - 1 + d2)
                return tuple(sl)
            p, q, r, t = (inside[corner(0, 0)], inside[corner(0, 1)],
                          inside[corner(1, 0)], inside[corner(1, 1)])
            one = p & t & ~q & ~r
            other = q & r & ~p & ~t
            fill[corner(0, 1)] |= one
            fill[corner(1, 0)] |= one
            fill[corner(0, 0)] |= other
            fill[corner(1, 1)] |= other
        if not fill.any():
            return
        f[fill] = 1e-3


def surface(vol: np.ndarray, stride: int = 2):
    """(vertices (N, 3) as fractional (k, j, i) voxel indices of `vol`,
    triangles (M, 3)) of the surface round the True voxels, sampled every
    `stride` voxels. The bottom layer k = 0 is closed flat."""
    f = _blur(np.pad(vol.astype(np.float32), ((0, 3), (3, 3), (3, 3))))
    # Nothing under the table: the field is cut off there, so the surface
    # closes on the plane half a sample below layer 0.
    f = np.concatenate([np.zeros_like(f[:stride]), f])[::stride, ::stride,
                                                       ::stride] - 0.5
    _settle(f)
    inside = f > 0
    nk, nj, ni = (s - 1 for s in f.shape)
    corner = [f[dk:dk + nk, dj:dj + nj, di:di + ni] for dk, dj, di in _CORNERS]
    sign = [inside[dk:dk + nk, dj:dj + nj, di:di + ni]
            for dk, dj, di in _CORNERS]
    total = np.zeros((nk, nj, ni, 3), np.float32)
    count = np.zeros((nk, nj, ni), np.float32)
    for a, b in _EDGES:
        cross = sign[a] != sign[b]
        denom = np.where(cross, corner[a] - corner[b], 1.0)
        t = np.where(cross, corner[a] / denom, 0.0)[..., None]
        total += cross[..., None] * (_CORNERS[a] + t * (_CORNERS[b] -
                                                        _CORNERS[a]))
        count += cross
    cells = count > 0
    index = np.full((nk, nj, ni), -1, np.int64)
    index[cells] = np.arange(int(cells.sum()))
    kk, jj, ii = np.nonzero(cells)
    verts = np.column_stack([kk, jj, ii]) + total[cells] / count[cells][:, None]
    quads = []
    # A grid edge along each axis, between two samples of opposite sign, is
    # shared by four cells: their vertices are the quad.
    for axis in range(3):
        o1, o2 = [a for a in range(3) if a != axis]
        lo = [slice(1, -1)] * 3
        hi = list(lo)
        lo[axis], hi[axis] = slice(0, -1), slice(1, None)
        a_in, b_in = inside[tuple(lo)], inside[tuple(hi)]
        cross = a_in != b_in
        e = np.argwhere(cross)  # sample index - (1 on the other two axes)
        if not len(e):
            continue
        base = e.copy()
        base[:, o1] += 1
        base[:, o2] += 1  # the sample at the edge's low end

        def cell(d1, d2):
            c = base.copy()
            c[:, o1] -= d1
            c[:, o2] -= d2
            return index[c[:, 0], c[:, 1], c[:, 2]]

        q = np.column_stack([cell(1, 1), cell(0, 1), cell(0, 0), cell(1, 0)])
        flip = a_in[cross] ^ (axis == 1)
        q[flip] = q[flip][:, ::-1]
        quads.append(q[:, [0, 1, 2]])
        quads.append(q[:, [0, 2, 3]])
    tris = np.concatenate(quads) if quads else np.zeros((0, 3), np.int64)
    # Back to voxel indices of `vol`: undo the stride, the layers put under
    # the table and the padding at the sides.
    verts = verts * stride - [stride, 3, 3]
    verts[:, 0] = np.maximum(verts[:, 0], -0.5)
    return verts, tris


def is_closed(tris: np.ndarray) -> bool:
    """Every edge joins exactly two triangles, which run opposite ways
    along it."""
    e = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
    n = int(e.max()) + 1
    fwd = np.sort(e[:, 0] * n + e[:, 1])
    back = np.sort(e[:, 1] * n + e[:, 0])
    return bool(len(np.unique(fwd)) == len(fwd) and (fwd == back).all())


def volume(points: np.ndarray, tris: np.ndarray) -> float:
    a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)


def write_stl(path: str, points: np.ndarray, tris: np.ndarray,
              name: str = "lobole photo reference") -> None:
    rec = np.zeros(len(tris), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                        ("a", "<u2")]))
    rec["v"] = points[tris]
    with open(path, "wb") as out:
        out.write(name.encode("ascii", "replace")[:80].ljust(80, b"\0"))
        out.write(np.uint32(len(tris)).tobytes())
        out.write(rec.tobytes())
