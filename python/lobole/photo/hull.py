# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Photos of one object that has not moved on the sheet, carved into a
visual hull: the space no photo sees paper through.

A voxel survives if in every photo it lands on something dark, or on the
tag ring or off the photo, where dark says nothing; and it must land on
the object itself in at least half of them. In soft light the hull is
never smaller than the object. It is larger wherever no photo looked: a
hollow no outline shows stays filled, and with no photo from the side a
tent is left standing on top.

The mesh is written in the frame a model is built in: millimetres, X along
the sheet's short side, Y up the page from its bottom-left corner, Z up off
the table, the sheet at Z = 0.
"""
from __future__ import annotations

import os

import cv2  # type: ignore[import-not-found,unused-ignore]
import numpy as np  # type: ignore[import-not-found,unused-ignore]

from . import cameras, mesh, outline, sheet
from .errors import PhotoError

STEP = 0.5  # mm
COARSE = 2.0
MIN_PHOTOS = 3
SPREAD_WARN_MM = 1.0
MAX_TRIANGLES = 40000
# Said in every reply, where whoever models against the mesh reads it.
READING = ("The mesh is the space no photo saw paper through. In soft light "
           "it is never smaller than the object, and 1 to 3 mm larger "
           "across, most at mid-height and under a rounded bottom edge. "
           "Its top is not the object's: above reliable_below_mm a tent of "
           "unseen space stands on it, so take a height from the width of "
           "another resting position's mesh. Hollows do not show.")


def _carve(views, cam, masks, xs, ys, zs):
    """Occupancy on the grid of voxel CENTRES (xs, ys in sheet mm, zs up)."""
    gx, gy = np.meshgrid(xs, ys)
    vol = np.zeros((len(zs), len(ys), len(xs)), bool)
    need = (len(views) + 1) // 2
    for k, z in enumerate(zs):
        pts = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, -z)])
        ok = np.ones(gx.size, bool)
        on_object = np.zeros(gx.size, np.int32)
        for v, m in zip(views, masks):
            p = np.round(cam.project(v, pts)).astype(np.int64)
            h, w = m.keep.shape
            inside = ((p[:, 0] >= 0) & (p[:, 0] < w) & (p[:, 1] >= 0) &
                      (p[:, 1] < h))
            px, py = p[inside, 0], p[inside, 1]
            hit = np.ones(gx.size, bool)  # off the photo: says nothing
            hit[inside] = m.keep[py, px] > 0
            ok &= hit
            on_object[inside] += m.solid[py, px] > 0
        vol[k] = (ok & (on_object >= need)).reshape(gx.shape)
        if k > 2 and not vol[k].any() and not vol[k - 1].any():
            break
    return vol


def _largest(vol):
    """Keep the piece with the largest footprint on the sheet."""
    foot = vol.any(axis=0).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(foot)
    if n < 2:
        return vol & False
    big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return vol & (lab == big)[None]


def _hull(views, cam, masks, scale):
    """Coarse over the whole clear area to find the object, then fine round
    it. Returns xs, ys, zs (voxel centres) and the occupancy."""
    lay = views[0].layout
    x0, y0, x1, y1 = np.array(lay.inner) * [scale[0], scale[1],
                                                scale[0], scale[1]]
    zmax = min(x1 - x0, y1 - y0)

    def axes(lo, hi, step):
        return np.arange(lo + step / 2, hi, step)

    cxs, cys, czs = axes(x0, x1, COARSE), axes(y0, y1, COARSE), axes(
        0.0, zmax, COARSE)
    coarse = _largest(_carve(views, cam, masks, cxs, cys, czs))
    if not coarse.any():
        raise PhotoError(
            "the photos do not agree on an object: no space is dark in all "
            "of them. Was the object or the sheet moved between photos? "
            "(Photos of one resting position at a time.)")
    kk, jj, ii = np.nonzero(coarse)
    pad = COARSE + 1.0
    fx0, fx1 = max(cxs[ii.min()] - pad, x0), min(cxs[ii.max()] + pad, x1)
    fy0, fy1 = max(cys[jj.min()] - pad, y0), min(cys[jj.max()] + pad, y1)
    fz1 = min(czs[kk.max()] + pad, zmax)
    xs, ys, zs = axes(fx0, fx1, STEP), axes(fy0, fy1, STEP), axes(
        0.0, fz1, STEP)
    vol = _largest(_carve(views, cam, masks, xs, ys, zs))
    touches = bool(fx0 <= x0 + 1e-6 and vol[:, :, 0].any() or
                   fx1 >= x1 - 1e-6 and vol[:, :, -1].any() or
                   fy0 <= y0 + 1e-6 and vol[:, 0, :].any() or
                   fy1 >= y1 - 1e-6 and vol[:, -1, :].any())
    return xs, ys, zs, vol, touches


def _sections(vol):
    """Per layer: area in voxels and the smallest rectangle round it."""
    out = []
    for sl in vol:
        cs, _ = cv2.findContours(sl.astype(np.uint8), cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        if not cs:
            out.append((0, 0.0, 0.0))
            continue
        _, (w, h), _ = cv2.minAreaRect(np.concatenate(cs))
        # A rectangle round pixel centres is a pixel short of their edges.
        out.append((int(sl.sum()), max(w, h) + 1, min(w, h) + 1))
    return out


def _measure(zs, vol):
    sec = _sections(vol)
    area = np.array([s[0] for s in sec])
    widest = int(np.argmax(area))
    full = np.nonzero(area >= 0.9 * area[widest])[0]
    filled = np.nonzero(area > 0)[0]
    return {
        "section_mm": {"length": round(sec[widest][1] * STEP, 2),
                       "width": round(sec[widest][2] * STEP, 2),
                       "at_height": round(float(zs[widest]), 2)},
        "top_mm": round(float(zs[filled.max()] + STEP / 2), 2),
        "reliable_below_mm": round(float(zs[full.max()] + STEP / 2), 2),
    }


def _draw(views, cam, xs, ys, zs, vol, folder):
    """The hull's outline drawn back on each photo, cropped round it: what
    to look at before believing a number."""
    os.makedirs(folder, exist_ok=True)
    kk, jj, ii = np.nonzero(vol)
    pts = np.column_stack([xs[ii], ys[jj], -zs[kk]])
    paths = []
    for v in views:
        m = np.zeros(v.image.shape[:2], np.uint8)
        p = np.round(cam.project(v, pts)).astype(np.int64)
        ok = ((p[:, 0] >= 0) & (p[:, 0] < m.shape[1]) & (p[:, 1] >= 0) &
              (p[:, 1] < m.shape[0]))
        m[p[ok, 1], p[ok, 0]] = 255
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        im = v.image.copy()
        cv2.drawContours(im, cs, -1, (0, 255, 0), 3)
        if cs:
            x, y, w, h = cv2.boundingRect(np.concatenate(cs))
            pad = max(w, h) // 3
            im = im[max(0, y - pad):y + h + pad, max(0, x - pad):x + w + pad]
        s = min(1.0, 1200 / max(im.shape[:2]))
        im = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        name = os.path.splitext(os.path.basename(v.path))[0] + ".outline.jpg"
        paths.append(os.path.join(folder, name))
        cv2.imwrite(paths[-1], im)
    return paths


def carve(photos, mesh_path, check_x_mm=None, check_y_mm=None,
          overlay_dir=None):
    """Carve `photos` (one resting position) into a mesh at `mesh_path`
    and say what it is worth. Raises PhotoError naming what is wrong with
    the photos; a doubtful result is written and comes back with
    `warnings`."""
    photos = list(photos)
    if len(photos) < MIN_PHOTOS:
        raise PhotoError(
            f"{len(photos)} photo(s) given and at least {MIN_PHOTOS} are "
            "needed, from different sides; four or five is a good set")
    for name, value in (("check_x_mm", check_x_mm), ("check_y_mm", check_y_mm)):
        if value is not None and not 0.9 * sheet.CHECK < value < 1.1 * sheet.CHECK:
            raise PhotoError(
                f"{name} = {value}: the check length is {sheet.CHECK:.0f} mm "
                "nominal, and a print more than 10 % off is not at 100 %")
    views = [cameras.read(p) for p in photos]
    papers = {v.layout.paper for v in views}
    if len(papers) != 1:
        raise PhotoError("the photos show different sheets ("
                         + ", ".join(sorted(papers)) + "): one sheet a set")
    scale = ((check_x_mm or sheet.CHECK) / sheet.CHECK,
             (check_y_mm or sheet.CHECK) / sheet.CHECK)
    cam = cameras.locate(views, scale)
    lay = views[0].layout

    results = []
    prepared = []
    for v in views:
        page, inner = outline.regions(v, cam, scale)
        prepared.append((page, inner, outline.brightness(v, inner)))
    for seed in outline.SEEDS:
        masks = [outline.cut_out(v, page, inner, bright, seed)
                 for v, (page, inner, bright) in zip(views, prepared)]
        xs, ys, zs, vol, touches = _hull(views, cam, masks, scale)
        results.append((xs, ys, zs, vol, touches, _measure(zs, vol)))
    xs, ys, zs, vol, touches, sizes = results[0]
    other = results[1][5]
    spread = max(abs(sizes["section_mm"][k] - other["section_mm"][k])
                 for k in ("length", "width"))

    # Coarser for a large object: the app reads a mesh of some tens of
    # thousands of triangles in seconds, and a hull has no detail to lose.
    for stride in (2, 3, 4, 6):
        verts, tris = mesh.surface(vol, stride)
        if len(tris) <= MAX_TRIANGLES and mesh.is_closed(tris):
            break
    # Voxel index (k, j, i) to the model's frame; the table is the lower
    # face of layer 0. y turns over, and with it the winding.
    height = lay.height * scale[1]
    points = np.column_stack([
        xs[0] + verts[:, 2] * STEP,
        height - (ys[0] + verts[:, 1] * STEP),
        np.maximum((verts[:, 0] + 0.5) * STEP, 0.0)])
    if mesh.volume(points, tris) < 0:
        tris = tris[:, ::-1]
    mesh.write_stl(mesh_path, points, tris)

    warnings = []
    if spread > SPREAD_WARN_MM:
        warnings.append(
            f"the outline moves {spread:.1f} mm with how the cut-out is "
            "started: hard shadows are being taken for object. Sizes from "
            "this mesh can be several mm large. Retake in soft, even light "
            "(open shade or an overcast window; no single lamp, no flash).")
    if touches:
        warnings.append("the object reaches the ring of tags: what lies "
                        "outside the clear middle is cut off")
    worst = max(views, key=lambda v: v.rms_mm)
    if worst.rms_mm > 0.8:
        warnings.append(
            f"{os.path.basename(worst.path)} fits the sheet to "
            f"{worst.rms_mm:.1f} mm only: a curled sheet or a blurred photo")
    if max(v.tilt_deg for v in views) < 20.0:
        warnings.append("every photo looks nearly straight down: the tent "
                        "of unseen space on top is at its largest")

    reply = {
        "mesh": {"path": os.path.abspath(mesh_path), "triangles": len(tris),
                 "closed": mesh.is_closed(tris),
                 "volume_mm3": round(mesh.volume(points, tris), 1)},
        "frame": "mm; X along the sheet's short side, Y up the page from "
                 "its bottom-left corner, Z up, the table at Z = 0",
        "reading": READING,
        "bbox_mm": {"min": points.min(axis=0).round(2).tolist(),
                    "max": points.max(axis=0).round(2).tolist()},
        **sizes,
        "outline_spread_mm": round(spread, 2),
        "paper": lay.paper,
        "print_scale": {"x": round(scale[0], 5), "y": round(scale[1], 5),
                        "measured": bool(check_x_mm or check_y_mm)},
        "camera": {"focal_px": round(cam.f, 1), "from": cam.source,
                   "k1": round(cam.k1, 4), "k2": round(cam.k2, 4)},
        "photos": [{"path": v.path, "tags": len(v.tags),
                    "sheet_rms_mm": round(v.rms_mm, 3),
                    "tilt_deg": round(v.tilt_deg, 1),
                    "camera_height_mm": round(v.height_mm, 1)}
                   for v in views],
        "warnings": warnings,
    }
    if overlay_dir:
        reply["outlines"] = _draw(views, cam, xs, ys, zs, vol, overlay_dir)
    return reply
