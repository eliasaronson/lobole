#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The printable sheet is to scale (docs/interchange/README.md
#photos-to-a-reference-mesh): a sheet printed 1 % off measures everything
1 % off, and nothing downstream can tell.

For each paper size, the PDF lobole.photo writes is read back two ways:

  - its own drawing operators, rasterised here at 300 dpi: the page is the
    paper's size, every tag is found where the layout says to a third of a
    pixel, and each pair of ticks is the check length apart
  - through poppler's `pdftoppm`, where it is installed: a real PDF reader
    finds the same tags at the same places (said when skipped)

Exits 77 (ctest SKIP_RETURN_CODE) where OpenCV or numpy is not installed.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "python"))
from lobole import photo  # noqa: E402

if not photo.available():
    print("photo_sheet_gate: OpenCV/numpy not installed, skipping")
    sys.exit(77)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from lobole.photo import cameras, sheet  # noqa: E402

DPI = 300
PPM = DPI / 25.4
PT = 72.0 / 25.4
failures = []


def expect(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def tags_at_scale(png, lay, label):
    view = cameras.read(png)
    expect(len(view.tags) == len(lay.tags()),
           f"{label}: all {len(lay.tags())} tags found ({len(view.tags)})")
    # A pixel's centre (j, i) is at ((j + .5) / PPM, (i + .5) / PPM) mm.
    off = view.img_pts - (view.mm_pts * PPM - 0.5)
    expect(float(np.abs(off).max()) < 0.34,
           f"{label}: every tag corner where the layout puts it at 100 % "
           f"(worst {np.abs(off).max():.2f} px at {DPI} dpi)")


def main():
    tmp = tempfile.mkdtemp(prefix="photo_sheet_")
    for paper in ("a4", "letter"):
        path = os.path.join(tmp, f"{paper}.pdf")
        reply = photo.write_sheet(path, paper)
        lay = sheet.layout(paper)
        data = open(path, "rb").read()
        box = re.search(rb"/MediaBox \[0 0 ([\d.]+) ([\d.]+)\]", data)
        expect(box is not None and
               abs(float(box[1]) - lay.width * PT) < 0.01 and
               abs(float(box[2]) - lay.height * PT) < 0.01,
               f"{paper}: the page is {lay.width} x {lay.height} mm")
        expect(reply["tags"] == len(lay.tags()) and
               reply["object_area_mm"] == [
                   round(lay.inner[2] - lay.inner[0], 1),
                   round(lay.inner[3] - lay.inner[1], 1)],
               f"{paper}: the reply states the tags and the object area "
               f"{reply['object_area_mm']}")
        stream = data[data.index(b"stream\n") + 7:data.index(b"\nendstream")]
        rects = [tuple(float(v) / PT for v in m.groups()) for m in re.finditer(
            rb"([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) re", stream)]
        # Eight samples a pixel, averaged: an edge between pixels is grey,
        # not moved to the nearer one.
        fine = 8 * PPM
        size = (round(lay.width * PPM), round(lay.height * PPM))
        big = np.full((size[1] * 8, size[0] * 8), 255, np.uint8)
        for x, y, w, h in rects:  # PDF's y runs up from the page's bottom
            top = lay.height - y - h
            big[round(top * fine):round((top + h) * fine),
                round(x * fine):round((x + w) * fine)] = 0
        img = cv2.resize(big, size, interpolation=cv2.INTER_AREA)
        own = os.path.join(tmp, f"{paper}-own.png")
        cv2.imwrite(own, img)
        tags_at_scale(own, lay, f"{paper}, its own operators")
        ticks = sorted(r for r in rects if min(r[2], r[3]) < 0.5)
        xs = sorted(r[0] + r[2] / 2 for r in ticks if r[2] < r[3])
        ys = sorted(r[1] + r[3] / 2 for r in ticks if r[3] < r[2])
        expect(len(xs) == 2 and len(ys) == 2 and
               abs(xs[1] - xs[0] - sheet.CHECK) < 0.01 and
               abs(ys[1] - ys[0] - sheet.CHECK) < 0.01,
               f"{paper}: each pair of ticks is {sheet.CHECK:.0f} mm apart")
        expect(b"100 %" in stream, f"{paper}: the printing instruction is "
               "on the page")
        if shutil.which("pdftoppm"):
            stem = os.path.join(tmp, f"{paper}-poppler")
            subprocess.run(["pdftoppm", "-r", str(DPI), "-gray", "-png",
                            "-singlefile", path, stem], check=True)
            tags_at_scale(stem + ".png", lay, f"{paper}, through pdftoppm")
        else:
            print(f"     {paper}: pdftoppm not installed, read back by its "
                  "own operators only")
    print(f"\nphoto_sheet_gate: {len(failures)} failure(s); files in {tmp}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
