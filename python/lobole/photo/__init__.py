# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Phone photos of an object on a printed sheet, to a mesh of it at true
size (docs/interchange/README.md#photos-to-a-reference-mesh).

    from lobole import photo
    photo.write_sheet("sheet.pdf")                  # print at 100 %
    photo.carve(["a.jpg", "b.jpg", "c.jpg"], "object.stl")

Needs the `photo` extra (`pip install 'lobole[photo]'`: OpenCV and numpy);
`available()` says whether it is installed without importing it.
"""
from __future__ import annotations

import importlib.util

from .errors import PhotoError

INSTALL = ("the photo tools need OpenCV and numpy, which are not installed "
           "here: pip install 'lobole[photo]' (or opencv-python-headless "
           "and numpy)")


def available() -> bool:
    return all(importlib.util.find_spec(m) is not None
               for m in ("cv2", "numpy"))


def _require():
    if not available():
        raise PhotoError(INSTALL)


def write_sheet(path: str, paper: str = "a4") -> dict:
    """Write the printable sheet as a PDF. Returns what to tell whoever
    prints it."""
    _require()
    from . import sheet
    lay = sheet.write_pdf(path, paper)
    x0, y0, x1, y1 = lay.inner
    return {"path": path, "paper": lay.paper,
            "page_mm": [lay.width, lay.height], "tags": len(lay.tags()),
            "tag_mm": sheet.TAG, "check_mm": sheet.CHECK,
            "object_area_mm": [round(x1 - x0, 1), round(y1 - y0, 1)],
            "print": "at 100 % (actual size, no fit to page), matt paper; "
                     "measure the two check lengths with calipers"}


def carve(photos, mesh_path, check_x_mm=None, check_y_mm=None,
          overlay_dir=None) -> dict:
    """Photos of ONE resting position to a mesh; see `hull.carve`."""
    _require()
    from . import hull
    return hull.carve(photos, mesh_path, check_x_mm, check_y_mm,
                      overlay_dir)


__all__ = ["PhotoError", "INSTALL", "available", "write_sheet", "carve"]
