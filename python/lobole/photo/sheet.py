# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The calibration sheet: one layout per paper size, written as a PDF to
print and as a raster for the tests.

Sheet coordinates are millimetres from the page's top-left corner, x to the
right and y down, as a photo of the page reads. A ring of AprilTag 36h11
tags runs round the border and the object goes in the white middle
(`Layout.inner`). Four ticks give two check lengths, one along each axis,
because a printer scales its feed direction and its carriage direction
separately.

Each paper size has its own tag ids, so a photo says which sheet it shows.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2  # type: ignore[import-not-found,unused-ignore]
import numpy as np  # type: ignore[import-not-found,unused-ignore]

MARGIN = 12.0  # tags start here; the instruction sits in the margin above
TAG = 16.0  # 8 cells of 2 mm: 6 data cells inside a black border
QUIET = 7.0  # white between the tags and where an object may lie
CHECK = 140.0  # mm between each pair of ticks
TICK_W = 0.15
TICK_LEN = 3.0

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


@dataclass(frozen=True)
class Layout:
    paper: str
    width: float  # of the page, mm
    height: float
    nx: int  # tags along the top and bottom rows
    ny: int  # tags down each side, corners included
    first_id: int

    @property
    def inner(self) -> tuple[float, float, float, float]:
        """x0, y0, x1, y1 of where an object may lie: clear of the tags,
        their quiet zone and the ticks."""
        edge = MARGIN + TAG + QUIET
        return (edge, edge, self.width - edge, self.height - edge)

    def tags(self) -> dict[int, tuple[float, float]]:
        """{id: (x, y)} the top-left corner of each tag, ids clockwise from
        the top-left."""
        xs = np.linspace(MARGIN, self.width - MARGIN - TAG, self.nx)
        ys = np.linspace(MARGIN, self.height - MARGIN - TAG, self.ny)
        ring = [(x, ys[0]) for x in xs]
        ring += [(xs[-1], y) for y in ys[1:]]
        ring += [(x, ys[-1]) for x in xs[-2::-1]]
        ring += [(xs[0], y) for y in ys[-2:0:-1]]
        return {self.first_id + i: (float(x), float(y))
                for i, (x, y) in enumerate(ring)}

    def ticks(self) -> list[tuple[float, float, float, float]]:
        """(x, y, w, h) of the four ticks: the pair under the top row
        measures along x, the pair beside the left column along y."""
        x0, y0, _, _ = self.inner
        ax = (self.width - CHECK) / 2
        ay = (self.height - CHECK) / 2
        top, left = y0 - 5.0, x0 - 5.0
        return [(ax - TICK_W / 2, top, TICK_W, TICK_LEN),
                (ax + CHECK - TICK_W / 2, top, TICK_W, TICK_LEN),
                (left, ay - TICK_W / 2, TICK_LEN, TICK_W),
                (left, ay + CHECK - TICK_W / 2, TICK_LEN, TICK_W)]


LAYOUTS = {
    "a4": Layout("a4", 210.0, 297.0, 8, 11, 0),
    "letter": Layout("letter", 215.9, 279.4, 8, 10, 100),
}


def layout(paper: str) -> Layout:
    try:
        return LAYOUTS[paper.lower()]
    except KeyError:
        raise ValueError(f"unknown paper {paper!r}; one of "
                         f"{sorted(LAYOUTS)}") from None


def tag_corners(xy) -> np.ndarray:
    """A tag's four corners in the detector's order: TL, TR, BR, BL."""
    x, y = xy
    return np.array([[x, y], [x + TAG, y], [x + TAG, y + TAG], [x, y + TAG]])


def tag_cells(tag_id: int) -> np.ndarray:
    """The tag as an 8x8 array, True where black."""
    return cv2.aruco.generateImageMarker(DICT, tag_id, 8, borderBits=1) < 128


def _black_boxes(lay: Layout):
    """Every black rectangle of the sheet, (x, y, w, h) in sheet mm. One per
    run of black cells, so a viewer's antialiasing leaves no hairline
    between neighbours."""
    cell = TAG / 8
    for tag_id, (x, y) in lay.tags().items():
        cells = tag_cells(tag_id)
        for r in range(8):
            c = 0
            while c < 8:
                if not cells[r, c]:
                    c += 1
                    continue
                end = c
                while end < 8 and cells[r, end]:
                    end += 1
                yield (x + c * cell, y + r * cell, (end - c) * cell, cell)
                c = end
    yield from lay.ticks()


def render(lay: Layout, px_per_mm: float) -> np.ndarray:
    """The sheet as a float image, 1.0 paper and 0.0 ink (no text). Pixel
    (i, j)'s centre is at ((j + 0.5) / ppm, (i + 0.5) / ppm) mm."""
    w, h = round(lay.width * px_per_mm), round(lay.height * px_per_mm)
    img = np.ones((h, w), np.float32)
    for x, y, bw, bh in _black_boxes(lay):
        img[round(y * px_per_mm):max(round((y + bh) * px_per_mm),
                                     round(y * px_per_mm) + 1),
            round(x * px_per_mm):max(round((x + bw) * px_per_mm),
                                     round(x * px_per_mm) + 1)] = 0.0
    return img


_PT = 72.0 / 25.4  # PDF points per mm


def write_pdf(path: str, paper: str = "a4") -> Layout:
    """Write the sheet as a one-page PDF at true size and return its
    layout. Rectangles and two lines of a standard font: nothing a printer
    driver can rescale differently from the tags."""
    lay = layout(paper)
    ops = ["0 g"]
    for x, y, w, h in _black_boxes(lay):
        ops.append(f"{x * _PT:.4f} {(lay.height - y - h) * _PT:.4f} "
                   f"{w * _PT:.4f} {h * _PT:.4f} re")
    ops.append("f")
    lines = [
        "Print at 100 % (actual size, no fit to page) on matt paper. Check "
        f"with calipers: {CHECK:.0f} mm between the two ticks under the top "
        "row,",
        f"and {CHECK:.0f} mm between the two ticks beside the left column. "
        "Keep the object inside the ring of tags; soft, even light.",
    ]
    ops.append("0.35 g BT /F1 6.5 Tf")
    for i, text in enumerate(lines):
        safe = text.replace("\\", r"\\").replace("(", r"\(").replace(")", r"\)")
        ops.append(f"1 0 0 1 {MARGIN * _PT:.3f} "
                   f"{(lay.height - 5.0 - 3.0 * i) * _PT:.3f} Tm ({safe}) Tj")
    ops.append("ET")
    stream = "\n".join(ops).encode("ascii")
    objects = [
        b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        (f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 "
         f"{lay.width * _PT:.4f} {lay.height * _PT:.4f}] /Contents 4 0 R "
         "/Resources << /Font << /F1 5 0 R >> >> >>").encode("ascii"),
        b"<< /Length %d >>\nstream\n" % len(stream) + stream + b"\nendstream",
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
        (f"<< /Title (Loböle photo sheet, {lay.paper}, AprilTag 36h11) >>"
         ).encode("latin-1"),
    ]
    out = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = []
    for i, body in enumerate(objects, 1):
        offsets.append(len(out))
        out += b"%d 0 obj\n" % i + body + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n" % (len(objects) + 1)
    out += b"0000000000 65535 f \n"
    for off in offsets:
        out += b"%010d 00000 n \n" % off
    out += (b"trailer\n<< /Size %d /Root 1 0 R /Info 6 0 R >>\nstartxref\n%d\n"
            b"%%%%EOF\n" % (len(objects) + 1, xref))
    with open(path, "wb") as f:
        f.write(out)
    return lay
