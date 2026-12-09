# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Where each photo was taken from, by the sheet's tags.

Pixel coordinates here are OpenCV's: a pixel's centre is at its integer
index. Sheet coordinates are `sheet`'s (mm, y down); a point `h` above the
sheet is at z = -h, which keeps the frame right-handed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2  # type: ignore[import-not-found,unused-ignore]
import numpy as np  # type: ignore[import-not-found,unused-ignore]

from . import sheet
from .errors import PhotoError

MIN_TAGS = 6  # of a ring of 32 or 34: fewer and the sheet's plane is a guess


@dataclass
class View:
    path: str
    image: np.ndarray  # BGR, turned upright (taller than wide)
    layout: sheet.Layout
    img_pts: np.ndarray  # the tag corners found, pixels
    mm_pts: np.ndarray  # where the sheet says they are, nominal mm
    tags: list[int]
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    t: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rms_mm: float = 0.0

    @property
    def size(self) -> tuple[int, int]:
        return (self.image.shape[1], self.image.shape[0])

    @property
    def tilt_deg(self) -> float:
        """How far the camera looks from straight down."""
        return math.degrees(math.acos(min(1.0, abs(float(self.R[2, 2])))))

    @property
    def height_mm(self) -> float:
        return abs(float((-self.R.T @ self.t)[2]))


@dataclass
class Camera:
    """One lens for every photo of a set: focal length in pixels, the
    principal point, two radial terms."""
    f: float
    cx: float
    cy: float
    k1: float = 0.0
    k2: float = 0.0
    source: str = "calibrated"  # calibrated | exif | perspective

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.f, 0, self.cx], [0, self.f, self.cy],
                         [0, 0, 1.0]])

    @property
    def dist(self) -> np.ndarray:
        return np.array([self.k1, self.k2, 0.0, 0.0, 0.0])

    def project(self, view: View, pts: np.ndarray) -> np.ndarray:
        """Sheet-frame points (N, 3), in TRUE mm, to pixels of `view`."""
        c = pts @ view.R.T + view.t
        x, y = c[:, 0] / c[:, 2], c[:, 1] / c[:, 2]
        r2 = x * x + y * y
        s = 1 + self.k1 * r2 + self.k2 * r2 * r2
        return np.column_stack([self.f * x * s + self.cx,
                                self.f * y * s + self.cy])


def _detect(gray: np.ndarray):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(sheet.DICT, params
                                               ).detectMarkers(gray)
    return corners, ([] if ids is None else [int(i) for i in ids.ravel()])


def read(path: str) -> View:
    """Load a photo and find the sheet in it. Refuses a photo that is not
    one, naming it."""
    image = cv2.imread(path)
    if image is None:
        raise PhotoError(f"{path}: not an image this can read (JPEG and PNG "
                         "are)")
    # One lens, one frame: a landscape shot is the same sensor turned.
    if image.shape[1] > image.shape[0]:
        image = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
    corners, ids = _detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    best = max(sheet.LAYOUTS.values(),
               key=lambda lay: len(set(ids) & set(lay.tags())))
    where = best.tags()
    img, mm, seen = [], [], []
    for quad, tag_id in zip(corners, ids):
        if tag_id in where and tag_id not in seen:
            seen.append(tag_id)
            img.append(quad.reshape(4, 2))
            mm.append(sheet.tag_corners(where[tag_id]))
    if len(seen) >= 4:
        # A tag read with the wrong id (a blurred or half-shadowed one
        # decodes as another now and then) sits tens of mm from where the
        # others put it: keep the tags that agree with the majority.
        a, b = np.array(img), np.array(mm)
        _, inl = cv2.findHomography(b.reshape(-1, 2), a.reshape(-1, 2),
                                    cv2.RANSAC, 10.0)
        keep = (inl.reshape(-1, 4).all(axis=1) if inl is not None
                else np.zeros(len(seen), bool))
        img = [q for q, k in zip(img, keep) if k]
        mm = [q for q, k in zip(mm, keep) if k]
        seen = [s for s, k in zip(seen, keep) if k]
    if len(seen) < MIN_TAGS:
        raise PhotoError(
            f"{path}: {len(seen)} of the sheet's {len(where)} tags found, "
            f"and {MIN_TAGS} are needed. Is the printed sheet in the photo, "
            "flat, in focus and mostly uncovered?")
    return View(path, image, best, np.concatenate(img).astype(np.float64),
                np.concatenate(mm), sorted(seen))


def _exif_focal_px(path: str, size) -> float | None:
    """From the 35 mm-equivalent focal length a phone writes, if it did.
    Read with Pillow where that is installed; none is an ordinary photo."""
    try:
        from PIL import Image  # type: ignore[import-not-found,unused-ignore]
        f35 = Image.open(path).getexif().get_ifd(0x8769).get(0xA405)
        if f35:
            return float(f35) * math.hypot(*size) / 43.27
    except Exception:  # noqa: BLE001
        pass
    return None


def _focal_from_h(H: np.ndarray, size) -> float | None:
    """The focal length one perspective implies (square pixels, the
    principal point at the centre), or None where it implies none."""
    T = np.array([[1, 0, -size[0] / 2.0], [0, 1, -size[1] / 2.0], [0, 0, 1]])
    h1, h2 = (T @ H)[:, 0], (T @ H)[:, 1]
    cands = []
    d1 = h1[2] * h2[2]
    if abs(d1) > 1e-12:
        cands.append((abs(d1), -(h1[0] * h2[0] + h1[1] * h2[1]) / d1))
    d2 = h1[2] ** 2 - h2[2] ** 2
    if abs(d2) > 1e-12:
        cands.append((abs(d2), (h2[0] ** 2 + h2[1] ** 2 - h1[0] ** 2 -
                                h1[1] ** 2) / d2))
    cands = [c for c in cands if c[1] > 0]
    return math.sqrt(max(cands)[1]) if cands else None


def _true(view: View, scale) -> np.ndarray:
    """The tag corners where the PRINT put them: nominal mm times the print
    scale, on the plane z = 0."""
    return np.column_stack([view.mm_pts * scale, np.zeros(len(view.mm_pts))])


def locate(views: list[View], scale=(1.0, 1.0)) -> Camera:
    """Fit one camera to the set and place every view. `scale` is the
    print's (x, y) against nominal, from the two check lengths."""
    sizes = {v.size for v in views}
    if len(sizes) != 1:
        raise PhotoError(
            "the photos are not all the same size ("
            + ", ".join(f"{w}x{h}" for w, h in sorted(sizes))
            + "): one camera at one zoom for a set")
    size = views[0].size
    scale = np.asarray(scale, np.float64)
    guesses = []
    for v in views:
        H, _ = cv2.findHomography(v.mm_pts * scale, v.img_pts, 0)
        f = _focal_from_h(H, size)
        if f:
            guesses.append(f)
    exif = _exif_focal_px(views[0].path, size)
    f0 = exif or (float(np.median(guesses)) if guesses else 1.2 * max(size))
    cam = Camera(f0, (size[0] - 1) / 2.0, (size[1] - 1) / 2.0,
                 source="exif" if exif else "perspective")

    def place(c: Camera):
        for v in views:
            _, r, t = cv2.solvePnP(_true(v, scale), v.img_pts, c.K, c.dist)
            v.R, v.t = cv2.Rodrigues(r)[0], t.ravel()

    place(cam)
    # A flat sheet seen from much the same angle says little about the
    # lens: calibrate only on a set that looks at it from several.
    tilts = [v.tilt_deg for v in views]
    if len(views) >= 4 and max(tilts) >= 15.0:
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO |
                 cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_ZERO_TANGENT_DIST |
                 cv2.CALIB_FIX_K3)
        _, K, d, _, _ = cv2.calibrateCamera(
            [_true(v, scale).astype(np.float32) for v in views],
            [v.img_pts.astype(np.float32) for v in views], size,
            cam.K.copy(), np.zeros(5), flags=flags)
        fitted = Camera(float(K[0, 0]), cam.cx, cam.cy, float(d.ravel()[0]),
                        float(d.ravel()[1]))
        # A fit that left the neighbourhood of every other estimate has
        # found a different sheet, not a better lens.
        if 0.7 * f0 < fitted.f < 1.4 * f0 and abs(fitted.k1) < 0.5:
            cam = fitted
            place(cam)
    for v in views:
        back = cam.project(v, _true(v, scale))
        px = np.linalg.norm(back - v.img_pts, axis=1)
        # In mm at the sheet: by the photo's own scale under the camera.
        per_mm = cam.f / max(v.height_mm, 1.0) * math.cos(
            math.radians(v.tilt_deg))
        v.rms_mm = float(math.sqrt((px ** 2).mean()) / max(per_mm, 1e-6))
    return cam
