#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""lobole.photo against photographs made here, where every size is known
(docs/interchange/README.md#photos-to-a-reference-mesh).

A rounded block of known size on the sheet, seen by a pinhole camera from
several sides, with blur, noise and uneven light. A failure here is the
package's; a failure on a real photo that passes here is the camera's, the
print's or the light's.

  - soft light: the mesh is closed, stands where the block stood, is never
    smaller than it and no more than HULL_SLACK_MM larger across its
    largest cross-section; the tent is above `reliable_below_mm` only
  - a hard shadow: the mesh is still written, with the warning naming light
  - a sheet printed large, with its check lengths given: the same sizes
  - too few photos, a photo with its tags covered, the object moved between
    photos: refused, naming what is wrong

Exits 77 (ctest SKIP_RETURN_CODE) where OpenCV or numpy is not installed.
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "python"))
from lobole import photo  # noqa: E402

if not photo.available():
    print("photo_carve_smoke: OpenCV/numpy not installed, skipping")
    sys.exit(77)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from lobole.photo import sheet  # noqa: E402

W, H, F = 1512, 2016, 1450.0  # a phone photo at half size
SRC = 10.0  # px per mm of the sheet the camera looks at
BLOCK = (60.0, 34.0, 22.0)  # length, width, height
ROUND = 6.0
AT = (100.0, 155.0)  # sheet mm
TURN = 25.0
# A hull is larger than the object wherever no photo looked along its
# side: a wall seen from above is carved exactly at the table and at its
# top edge, and bulges between. Five photos 8 to 38 degrees off straight
# down leave about 2.5 mm on this 22 mm block (measured, not tuned to).
HULL_SLACK_MM = 3.0
SHY_MM = 0.6  # voxels are 0.5 mm: how far inside the truth a size may read

failures = []


def expect(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def block_points(at=AT):
    """Points on the surface of the rounded block, sheet frame (z up = -z)."""
    l, w, h = (d / 2 - ROUND for d in BLOCK)
    u, v = np.meshgrid(np.linspace(0, math.pi, 13), np.linspace(
        0, 2 * math.pi, 24, endpoint=False))
    ball = ROUND * np.column_stack([(np.sin(u) * np.cos(v)).ravel(),
                                    (np.sin(u) * np.sin(v)).ravel(),
                                    np.cos(u).ravel()])
    pts = np.concatenate([ball + [sx * l, sy * w, sz * h]
                          for sx in (-1, 1) for sy in (-1, 1)
                          for sz in (-1, 1)])
    a = math.radians(TURN)
    rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    xy = pts[:, :2] @ rot.T + at
    return np.column_stack([xy, -(pts[:, 2] + BLOCK[2] / 2)])


def look_at(cam, target):
    z = target - cam
    z /= np.linalg.norm(z)
    x = np.cross([0.0, 1.0, 0.0], z)
    x /= np.linalg.norm(x)
    return np.array([x, np.cross(z, x), z])


def photograph(path, lay, tilt_deg, swing_deg, shadow="soft", at=AT,
               print_scale=(1.0, 1.0), cover_tags=False, seed=1):
    aim = np.array([lay.width / 2, lay.height / 2, 0.0])
    t, s = math.radians(tilt_deg), math.radians(swing_deg)
    cam = aim + 330.0 * np.array([math.sin(t) * math.cos(s),
                                  math.sin(t) * math.sin(s), -math.cos(t)])
    R = look_at(cam, aim)
    K = np.array([[F, 0, (W - 1) / 2], [0, F, (H - 1) / 2], [0, 0, 1.0]])

    def px(p):  # sheet-frame points to pixels
        c = (np.asarray(p, np.float64) - cam) @ R.T
        return c[:, :2] / c[:, 2:] * F + [(W - 1) / 2, (H - 1) / 2]

    src = cv2.GaussianBlur(sheet.render(lay, SRC), (0, 0), 1.2)
    sx, sy = print_scale
    # Sheet raster pixel (j, i) is at ((j + .5) / SRC * sx, ...) true mm.
    corners = np.array([[0, 0], [lay.width, 0], [lay.width, lay.height],
                        [0, lay.height]], np.float64)
    src_px = (corners * SRC - 0.5).astype(np.float32)
    dst_px = px(np.column_stack([corners * [sx, sy], np.zeros(4)])).astype(
        np.float32)
    M = cv2.getPerspectiveTransform(src_px, dst_px)
    img = cv2.warpPerspective(src, M, (W, H), flags=cv2.INTER_AREA,
                              borderValue=0.35)
    if cover_tags:
        img = np.maximum(img, cv2.warpPerspective(
            np.ones_like(src), M, (W, H), borderValue=0.0) * 0.98)
        img[img < 0.36] = 0.35
    pts = block_points(at)
    if shadow != "none":
        # The block's shadow on the sheet from a lamp to one side.
        lamp = np.array([0.9, 0.5, 0.0]) * (1.2 if shadow == "hard" else 0.5)
        on_sheet = pts.copy()
        on_sheet[:, :2] += lamp[:2] * (-pts[:, 2:])
        on_sheet[:, 2] = 0.0
        m = np.zeros((H, W), np.float32)
        cv2.fillConvexPoly(m, cv2.convexHull(np.round(px(on_sheet)).astype(
            np.int32)), 1.0)
        if shadow == "hard":
            # Half as bright as the paper, as a lamp's shadow in a lit
            # room is: between surely-object and surely-paper. (One as
            # dark as the object is the object to any reading of
            # brightness, and is not what the warning is for.)
            m = cv2.GaussianBlur(m, (0, 0), 1.0) * 0.5
        else:
            m = cv2.GaussianBlur(m, (0, 0), 14.0) * 0.25
        img *= 1.0 - m
    m = np.zeros((H, W), np.float32)
    hull = cv2.convexHull(np.round(px(pts) * 16).astype(np.int32))
    cv2.fillConvexPoly(m, hull, 1.0, cv2.LINE_AA, shift=4)
    img = img * (1.0 - m) + 0.07 * m
    jj, ii = np.meshgrid(np.arange(W) / W, np.arange(H) / H)
    img *= (0.82 + 0.18 * jj * (1 - 0.5 * ii)).astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), 0.9) * 232.0
    img += np.random.default_rng(seed).normal(0.0, 2.0, img.shape)
    bgr = np.clip(np.stack([img * 0.97, img, img * 1.01], -1), 0, 255)
    cv2.imwrite(path, bgr.astype(np.uint8))
    return path


VIEWS = [(8, 20), (32, 80), (36, 150), (30, 225), (38, 300)]


def shoot(folder, name, lay, **how):
    return [photograph(os.path.join(folder, f"{name}{i}.png"), lay, tilt,
                       swing, seed=i, **how)
            for i, (tilt, swing) in enumerate(VIEWS)]


def refused(what, fn, *needles):
    try:
        fn()
    except photo.PhotoError as e:
        expect(all(n in str(e) for n in needles),
               f"{what}: refused naming it ({str(e)[:90]})")
        return
    expect(False, f"{what}: refused")


def check_sizes(reply, label):
    sec = reply["section_mm"]
    for key, true in (("length", BLOCK[0]), ("width", BLOCK[1])):
        d = sec[key] - true
        expect(-SHY_MM <= d <= HULL_SLACK_MM,
               f"{label}: {key} {sec[key]:.2f} against {true:.0f} "
               f"({d:+.2f} mm)")


def main():
    tmp = tempfile.mkdtemp(prefix="photo_carve_")
    lay = sheet.layout("a4")

    soft = shoot(tmp, "soft", lay)
    out = os.path.join(tmp, "soft.stl")
    r = photo.carve(soft, out, overlay_dir=os.path.join(tmp, "outlines"))
    print({k: v for k, v in r.items() if k not in ("photos", "outlines")})
    expect(os.path.getsize(out) == 84 + 50 * r["mesh"]["triangles"],
           "the STL holds the triangles the reply counts")
    expect(r["mesh"]["closed"], "the mesh is closed")
    # Counted here from the file, as a reader of it would: the reply's
    # `closed` once passed an edge shared by four triangles.
    tri = np.frombuffer(open(out, "rb").read(), np.dtype(
        [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), offset=84)["v"]
    _, index = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    t = index.reshape(-1, 3)
    edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]),
                    axis=1)
    _, uses = np.unique(edges, axis=0, return_counts=True)
    expect(bool((uses == 2).all()),
           "every edge of the STL joins exactly two triangles "
           f"({int((uses != 2).sum())} do not)")
    expect(not r["warnings"], f"soft light: no warning ({r['warnings']})")
    expect(all(p["tags"] >= 30 for p in r["photos"]),
           "every photo found the sheet's tags")
    expect(max(p["sheet_rms_mm"] for p in r["photos"]) < 0.15,
           "the sheet fits to under 0.15 mm in every photo")
    expect(abs(r["camera"]["focal_px"] - F) < 0.03 * F,
           f"focal length {r['camera']['focal_px']:.0f} px against {F:.0f}")
    check_sizes(r, "soft light")
    true_volume = (BLOCK[0] * BLOCK[1] * BLOCK[2])  # less its rounding
    expect(r["mesh"]["volume_mm3"] > 0.9 * true_volume,
           "the hull is not smaller than the block")
    lo, hi = r["bbox_mm"]["min"], r["bbox_mm"]["max"]
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    expect(abs(cx - AT[0]) < 1.5 and abs(cy - (lay.height - AT[1])) < 1.5,
           f"it stands where the block stood, Y up the page ({cx:.1f}, "
           f"{cy:.1f})")
    expect(abs(lo[2]) < 1e-6, "it stands on Z = 0")
    expect(r["top_mm"] >= BLOCK[2] - SHY_MM, "its top is not under the block's")
    expect(r["reliable_below_mm"] <= BLOCK[2] + 1.0 <= r["top_mm"] + 1.0 and
           r["reliable_below_mm"] > 0.4 * BLOCK[2],
           f"reliable_below_mm {r['reliable_below_mm']} is within the "
           f"block's {BLOCK[2]:.0f} mm, the tent ({r['top_mm']}) above it")
    expect(len(r["outlines"]) == len(soft) and all(
        os.path.getsize(p) > 0 for p in r["outlines"]),
        "an outline picture per photo")

    hard = shoot(tmp, "hard", lay, shadow="hard")
    out_hard = os.path.join(tmp, "hard.stl")
    r = photo.carve(hard, out_hard)
    expect(os.path.exists(out_hard), "a hard shadow: the mesh is written")
    print("hard:", r["section_mm"], r["outline_spread_mm"])
    expect(any("light" in w for w in r["warnings"]) and
           r["outline_spread_mm"] > 1.0,
           f"a hard shadow: warned about, naming the light (spread "
           f"{r['outline_spread_mm']} mm)")

    big = shoot(tmp, "big", lay, print_scale=(1.012, 1.004))
    r = photo.carve(big, os.path.join(tmp, "big.stl"),
                    check_x_mm=sheet.CHECK * 1.012,
                    check_y_mm=sheet.CHECK * 1.004)
    expect(r["print_scale"]["measured"] and
           abs(r["print_scale"]["x"] - 1.012) < 1e-4, "the print scale given")
    check_sizes(r, "a sheet printed 1.2 % and 0.4 % large, checked")

    letter = sheet.layout("letter")
    r = photo.carve(shoot(tmp, "letter", letter, at=(104.0, 140.0)),
                    os.path.join(tmp, "letter.stl"))
    expect(r["paper"] == "letter", "a letter sheet is known by its tags")
    check_sizes(r, "letter")

    refused("two photos", lambda: photo.carve(soft[:2], out), "at least 3")
    covered = photograph(os.path.join(tmp, "covered.png"), lay, 20, 40,
                         cover_tags=True)
    refused("a photo with its tags covered",
            lambda: photo.carve(soft[:3] + [covered], out), "covered.png",
            "tags")
    moved = shoot(tmp, "moved", lay, at=(120.0, 215.0), shadow="none")
    refused("the object moved between photos",
            lambda: photo.carve(soft[:2] + moved[2:], out), "moved")
    refused("a check length that is not one",
            lambda: photo.carve(soft, out, check_x_mm=14.0), "check_x_mm")
    refused("mixed sheets", lambda: photo.carve(
        soft[:3] + shoot(tmp, "l2_", letter)[:2], out), "different sheets")
    try:
        photo.write_sheet(os.path.join(tmp, "x.pdf"), "a3")
        expect(False, "an unknown paper is refused")
    except ValueError as e:
        expect("a4" in str(e) and "letter" in str(e),
               "an unknown paper is refused naming the two it knows")

    print(f"\nphoto_carve_smoke: {len(failures)} failure(s); files in {tmp}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
