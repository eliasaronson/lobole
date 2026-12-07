#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A sheet laid tangent to a tube reads touching, level or inclined, and a
0.1 mm overlap still reads as a clash.

A car's footwell floor laid exactly tangent to its inclined lower front rails
(a straight Pipe from (-564.6, 185, 125) to (-100, 216.1, 55): falling 8.6
deg and turning out 3.8 deg, its tangent plane r / cos(slope) under the axis
and containing its direction) was read as a clash by the car's exact
interference, while the same sheet under the level rails read touching. On
the car's own rail and sheet (and on this one) exact tangency reads touching;
this keeps it so, in both orientations, as a named pair in an assembly and
in the sweep, and keeps a real 0.1 mm overlap a clash.

Usage: tangent_tube_smoke.py <path-to-designer-binary>
"""
import math
import sys

import lobole.sdk as sdk  # noqa: E402
from lobole.sdk import Plane  # noqa: E402
from smoke_app import launch  # noqa: E402

OD, WALL = 25.4, 1.65
R = OD / 2.0
INCLINED = ((-564.6026955009647, 185.0, 125.0),
            (-100.00000000000006, 216.10537350182483, 55.0))
LEVEL = ((-564.6026955009647, 185.0, 90.0),
         (-100.00000000000006, 216.10537350182483, 90.0))


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def build(app, name, axis, into_mm):
    """A rail along `axis` and, in a part of its own, a 0.5 mm sheet whose
    face lies in the rail's tangent plane under it, `into_mm` into it."""
    a, b = axis
    rail = app.part(name + " rail")
    cl = rail._add({"type": "Curve3D", "name": "CL", "kind": "bent_path",
                    "radius": 101.6, "points": [list(a), list(b)]})["id"]
    rail._add({"type": "Pipe", "name": "rail", "path_id": cl,
               "outer_diameter": OD, "wall_thickness": WALL})
    # The plane through the axis's xz line, as the generator lays it: it
    # holds the y direction and the axis's own, so it is parallel to it.
    t = unit((b[0] - a[0], 0.0, b[2] - a[2]))
    n = unit((t[2], 0.0, -t[0]))            # t x y
    if n[2] > 0:
        n = tuple(-c for c in n)
    cos = abs(t[0])
    origin = (a[0], a[1], a[2] - R / cos + into_mm / cos)
    sheet = app.part(name + " sheet")
    length = math.dist((a[0], a[2]), (b[0], b[2]))
    sk = sheet.sketch(Plane(origin, n, t), name="sheet outline")
    sk.polyline([(40, -150), (length - 40, -150), (length - 40, 150),
                 (40, 150)])
    sheet.extrude(sk.add(), 0.5)
    asm = app.assembly(name)
    ro = asm.place(rail, fixed=True, name="rail")
    so = asm.place(sheet, fixed=True, name="sheet")
    asm.activate()
    return ro, so


def main():
    with launch(sys.argv[1]) as launched:
        app = sdk.App(launched.client)
        app.new()
        for label, axis in (("level", LEVEL), ("inclined", INCLINED)):
            ro, so = build(app, f"{label} tangent", axis, 0.0)
            r = app.call("interference", a=ro.id, b=so.id)
            expect(r["state"] == "touching",
                   f"{label}: a sheet tangent to the tube touches it "
                   f"({r['state']}, {r.get('volume_mm3')} mm^3)")
            sweep = app.call("interference")
            expect(not sweep.get("clashes"),
                   f"{label}: and the sweep finds no clash "
                   f"({sweep.get('clashes')})")
            ro, so = build(app, f"{label} overlap", axis, 0.1)
            r = app.call("interference", a=ro.id, b=so.id)
            expect(r["state"] == "clash" and r["volume_mm3"] > 1.0,
                   f"{label}: 0.1 mm into it is a clash "
                   f"({r['state']}, {r.get('volume_mm3')} mm^3)")
            sweep = app.call("interference")
            expect(len(sweep.get("clashes", [])) == 1,
                   f"{label}: and the sweep finds it")
    print("tangent_tube_smoke: OK")


if __name__ == "__main__":
    main()
