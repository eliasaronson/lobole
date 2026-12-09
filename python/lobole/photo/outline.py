# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Which pixels of a photo are the object.

The object is taken to be DARKER than the paper it lies on. Brightness
alone only says what is surely object (very dark) and surely paper
(bright). The band between, where a lit face and a shadow look alike, is
left to a graph cut, which runs the boundary along the photo's strongest
edges: a real edge is sharp and a soft shadow's is not. `seed` only says
which side of that band a pixel starts on, and `carve` runs two seeds to
see whether it mattered.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2  # type: ignore[import-not-found,unused-ignore]
import numpy as np  # type: ignore[import-not-found,unused-ignore]

from .cameras import Camera, View
from .errors import PhotoError

SURE_OBJECT = 0.15  # of the paper's brightness
SURE_PAPER = 0.80
SEEDS = (0.42, 0.55)


@dataclass
class Mask:
    solid: np.ndarray  # uint8: object, on the page and clear of the tags
    keep: np.ndarray  # uint8: solid, or somewhere dark says nothing


def _polygon(shape, pts) -> np.ndarray:
    m = np.zeros(shape, np.uint8)
    cv2.fillPoly(m, [np.round(pts).astype(np.int32)], 255)
    return m


def regions(view: View, cam: Camera, scale):
    """The page and its clear middle as masks in the photo."""
    lay = view.layout
    sx, sy = scale

    def quad(x0, y0, x1, y1):
        p = np.array([[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0.0]])
        return cam.project(view, p * [sx, sy, 1.0])

    shape = view.image.shape[:2]
    return (_polygon(shape, quad(0, 0, lay.width, lay.height)),
            _polygon(shape, quad(*lay.inner)))


def brightness(view: View, inner: np.ndarray) -> np.ndarray:
    """The photo's brightness as a share of the paper's."""
    gray = cv2.cvtColor(view.image, cv2.COLOR_BGR2GRAY)
    paper = float(np.percentile(gray[inner > 0], 75))
    if paper < 40:
        raise PhotoError(f"{view.path}: the sheet is too dark to tell paper "
                         "from object; more light, no flash")
    return cv2.GaussianBlur(gray, (0, 0), 2.0).astype(np.float32) / paper


def cut_out(view: View, page: np.ndarray, inner: np.ndarray,
            bright: np.ndarray, seed: float) -> Mask:
    shape = bright.shape
    found = cv2.morphologyEx(((bright < 0.6) & (inner > 0)).astype(np.uint8),
                             cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    if not found.any():
        raise PhotoError(
            f"{view.path}: nothing darker than the paper inside the ring of "
            "tags. The object has to be darker than the sheet and lie "
            "inside the ring.")
    ys, xs = np.nonzero(found)
    pad = 120
    x0, x1 = max(xs.min() - pad, 0), min(xs.max() + pad, shape[1])
    y0, y1 = max(ys.min() - pad, 0), min(ys.max() + pad, shape[0])
    crop = cv2.pyrDown(view.image[y0:y1, x0:x1])
    b = cv2.resize(bright[y0:y1, x0:x1], (crop.shape[1], crop.shape[0]),
                   interpolation=cv2.INTER_AREA)
    m = np.full(b.shape, cv2.GC_PR_BGD, np.uint8)
    m[b < seed] = cv2.GC_PR_FGD
    m[b < SURE_OBJECT] = cv2.GC_FGD
    m[b > SURE_PAPER] = cv2.GC_BGD
    if (m == cv2.GC_FGD).any() and (m == cv2.GC_BGD).any():
        # The rectangle is unused when the mask starts the cut.
        cv2.grabCut(crop, m, (0, 0, 1, 1), np.zeros((1, 65)),
                    np.zeros((1, 65)), 6, cv2.GC_INIT_WITH_MASK)
    fg = ((m == cv2.GC_FGD) | (m == cv2.GC_PR_FGD)).astype(np.uint8)
    is_dark = bright < seed  # off the crop: the floor round the sheet
    is_dark[y0:y1, x0:x1] = cv2.resize(fg, (x1 - x0, y1 - y0),
                                       interpolation=cv2.INTER_LINEAR) > 0
    dark = cv2.morphologyEx(is_dark.astype(np.uint8) * 255, cv2.MORPH_OPEN,
                            np.ones((5, 5), np.uint8))
    # Holes inside an outline (a shiny wheel, a logo) are the object. Only
    # on the page: a dark floor round the sheet is an outline too, and
    # filling it would fill the whole sheet.
    contours, _ = cv2.findContours(dark & page, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    filled = np.zeros(shape, np.uint8)
    cv2.drawContours(filled, contours, -1, 255, cv2.FILLED)
    ring = page & ~inner
    solid = filled.copy()
    solid[ring > 0] = 0
    return Mask(solid, filled | ring | (dark & ~page))
