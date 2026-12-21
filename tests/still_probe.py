# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What the light smokes read off a path-traced still: its pixels turned back
into the radiance the tracer accumulated, through the inverse of the display
transform (src/render/ToneCurve.h, docs/rendering/README.md#tone-mapping), so
a check can speak of light rather than of bytes.
"""
import math

from render_pixel_smoke import png_pixels

EXPOSURE = 0.6
A, B, C, D, E = 2.51, 0.03, 2.43, 0.59, 0.14


def to_radiance(byte):
    """The linear radiance a display byte stands for."""
    v = byte / 255.0
    v = v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4
    a, b, c = A - C * v, B - D * v, -E * v
    return (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a) / EXPOSURE


LUT = [to_radiance(i) if i < 255 else to_radiance(254) for i in range(256)]


class Picture:
    def __init__(self, path):
        with open(path, "rb") as f:
            self.w, self.h, ctype, self.px = png_pixels(f.read())
        self.bpp = {2: 3, 6: 4}[ctype]

    def rgb(self, x, y):
        """Linear radiance at pixel (x, y)."""
        o = (y * self.w + x) * self.bpp
        return tuple(LUT[self.px[o + i]] for i in range(3))

    def mean(self, box):
        """The mean linear rgb over [x0, x1) x [y0, y1), given as fractions of
        the picture."""
        x0, y0, x1, y1 = box
        xs = range(int(x0 * self.w), int(x1 * self.w))
        ys = range(int(y0 * self.h), int(y1 * self.h))
        total = [0.0, 0.0, 0.0]
        for y in ys:
            for x in xs:
                for i, c in enumerate(self.rgb(x, y)):
                    total[i] += c
        return tuple(t / (len(xs) * len(ys)) for t in total)

    def luma(self, box=(0, 0, 1, 1)):
        r, g, b = self.mean(box)
        return 0.2126 * r + 0.7152 * g + 0.0722 * b


def lumas(pic, box):
    """Every pixel's luminance over a box, row by row."""
    x0, y0, x1, y1 = box
    return [[0.2126 * r + 0.7152 * g + 0.0722 * b
             for r, g, b in (pic.rgb(x, y)
                             for x in range(int(x0 * pic.w),
                                            int(x1 * pic.w)))]
            for y in range(int(y0 * pic.h), int(y1 * pic.h))]
