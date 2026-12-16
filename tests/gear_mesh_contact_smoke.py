#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Interference of two m2 spur gears against an independent measure.

The pose known-bugs.md once called a phantom: the 24- and 36-tooth gears of
a three-gear train at the pinion's pi/12, where `interference` read *clash,
162 mm3* and its neighbours read touching. Measured here against the
outlines' own overlap, sampled without OpenCASCADE, the 162 mm3 is REAL:
the train was phased tooth to tooth (both gears with a tooth on the line of
centres), and every pose of that pitch overlaps by 155-162 mm3. So this
holds the boolean to the sampled overlap at that pose and either side of it,
and holds the honest cases beside it: a meshing pair at its exactly
symmetric pose, flanks tangent, reads touching, and a round bar seated in a
V or between two pins reads touching where it is tangent and clash where it
is pushed in by a hundredth (docs/inspect/README.md#clashes-contact-and-floating-parts).

Usage: gear_mesh_contact_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "generators"))

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
import gear  # noqa: E402
from _lib import circle, line  # noqa: E402

MODULE, THICK = 2.0, 8.0
IDLER, WHEEL = 24, 36
CENTRES = MODULE * (IDLER + WHEEL) / 2.0  # 60 mm


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


# --- the independent measure ------------------------------------------------
# A gear outline is star-shaped about its centre: a point is inside when its
# radius is under the outline's along the same ray. The ray is met against the
# sketch entities gear.py draws (its arcs and lines), so this samples the very
# profile the app extrudes, and no kernel is asked anything.

def _ray(ents, phi):
    ux, uy = math.cos(phi), math.sin(phi)
    best = None
    for e in ents:
        if e["type"] == "line":
            (ax, ay), (bx, by) = e["a"], e["b"]
            dx, dy = bx - ax, by - ay
            den = ux * dy - uy * dx
            if abs(den) < 1e-14:
                continue
            t = (ax * dy - ay * dx) / den
            s = (ax * uy - ay * ux) / den
            if t > 0 and -1e-12 <= s <= 1 + 1e-12:
                best = t if best is None else max(best, t)
            continue
        cx, cy = e["center"]
        r = e["radius"]
        b = ux * cx + uy * cy
        disc = b * b - (cx * cx + cy * cy - r * r)
        if disc < 0:
            continue
        for t in (b - math.sqrt(disc), b + math.sqrt(disc)):
            if t <= 0:
                continue
            a = math.atan2(t * uy - cy, t * ux - cx)
            span = (e["end_angle"] - e["start_angle"]) % (2 * math.pi)
            if (a - e["start_angle"]) % (2 * math.pi) <= span + 1e-12:
                best = t if best is None else max(best, t)
    return best


class Outline:
    def __init__(self, teeth, centre_x, turn_deg):
        ents, radii = gear.involute_profile(MODULE, teeth, 20.0)
        self.z, self.cx = teeth, centre_x
        self.turn = math.radians(turn_deg)
        self.ra, self.rf = radii["ra"], radii["rf"]
        pitch = 2 * math.pi / teeth

        def ends(e):
            if e["type"] == "line":
                return [e["a"], e["b"]]
            cx, cy, r = e["center"][0], e["center"][1], e["radius"]
            return [(cx + r * math.cos(a), cy + r * math.sin(a))
                    for a in (e["start_angle"], e["end_angle"])]
        # Tooth 0 and the roots either side of it: every other tooth is it.
        self.ents = [e for e in ents
                     if all(abs(math.atan2(p[1], p[0])) < 0.8 * pitch
                            for p in ends(e))]

    def inside(self, x, y):
        dx, dy = x - self.cx, y
        r = math.hypot(dx, dy)
        if r > self.ra:
            return False
        if r < self.rf:
            return True
        pitch = 2 * math.pi / self.z
        phi = (math.atan2(dy, dx) - self.turn + pitch / 2) % pitch - pitch / 2
        return r <= _ray(self.ents, phi)


def sampled_overlap(idler_deg, wheel_deg, h=0.02):
    a = Outline(IDLER, 0.0, idler_deg)
    b = Outline(WHEEL, CENTRES, wheel_deg)
    lo, hi = CENTRES - b.ra, a.ra  # where both can be
    area = 0.0
    x = lo + h / 2
    while x < hi:
        y = -15.0 + h / 2
        while y < 15.0:
            if a.inside(x, y) and b.inside(x, y):
                area += h * h
            y += h
        x += h
    return area * THICK


# --- the app ----------------------------------------------------------------

def place(d, occ, x, y, deg):
    d.call("set_occurrence_transform", id=occ, transform={
        "position": [x, y, 0], "rotate": {"axis": [0, 0, 1],
                                          "angle_deg": deg}})


def part(d, name, ents):
    d.call("add_part", name=name)
    d.call("set_active_part", name=name)
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": name, "entities": ents,
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]}})
    d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": 10, "mode": "new_body"})


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_gear_contact_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        for name, z in (("idler", IDLER), ("wheel", WHEEL)):
            d.call("add_part", name=name)
            d.call("set_active_part", name=name)
            gear.build(d, MODULE, z, 20.0, THICK, 6.0, name)
        d.call("add_assembly", name="pair")
        a = d.call("add_occurrence", part="idler")["id"]
        b = d.call("add_occurrence", part="wheel")["id"]

        # The entry's pose and 0.005 rad either side: a tooth of each on the
        # line of centres, tip against tip. A clash, of what the outlines
        # overlap by -- not a spike above touching neighbours.
        eps = math.degrees(0.005)
        for idler_deg in (0.0, -eps, eps):
            wheel_deg = -idler_deg * IDLER / WHEEL
            place(d, a, 0, 0, idler_deg)
            place(d, b, CENTRES, 0, wheel_deg)
            r = d.call("interference", a=a, b=b)
            want = sampled_overlap(idler_deg, wheel_deg)
            expect(r["state"] == "clash",
                   f"tooth on tooth at {idler_deg:.4f} deg: {r}")
            expect(abs(r["volume_mm3"] - want) < 0.01 * want,
                   f"tooth on tooth at {idler_deg:.4f} deg: the boolean "
                   f"says {r['volume_mm3']:.3f} mm3, the outlines overlap "
                   f"by {want:.3f}")
            print(f"tooth on tooth {idler_deg:+.4f} deg: "
                  f"{r['volume_mm3']:.3f} mm3 (sampled {want:.3f})")

        # Meshing, at the exactly symmetric pose: a wheel tooth centred in
        # the idler's gap. Moved apart until its flanks are tangent to the
        # idler's -- the arcs gear.py draws overlap a few microns at the
        # nominal centres -- it reads touching, nothing between.
        place(d, a, 0, 0, 360.0 / IDLER / 2)
        place(d, b, CENTRES, 0, 180.0)
        for dx in (0.002, 0.004):
            place(d, b, CENTRES + dx, 0, 180.0)
            r = d.call("interference", a=a, b=b)
            expect(r["state"] == "touching" and r["volume_mm3"] == 0.0,
                   f"meshing, flanks tangent (+{dx} mm): {r}")
        place(d, b, CENTRES - 0.05, 0, 180.0)
        r = d.call("interference", a=a, b=b)
        expect(r["state"] == "clash" and r["volume_mm3"] > 0.01,
               f"meshing, pushed 0.05 mm deep: {r}")

        # The same two-sided tangency with nothing gear about it: a round
        # bar between two pins, and seated in a 90 degree V.
        d.call("new_project")
        part(d, "pins", [circle((-8, 0), 5), circle((8, 0), 5)])
        part(d, "bar", [circle((0, 0), 5)])
        part(d, "vee", [line((-20, -20), (20, -20)), line((20, -20), (20, 0)),
                        line((20, 0), (10, 0)), line((10, 0), (0, -10)),
                        line((0, -10), (-10, 0)), line((-10, 0), (-20, 0)),
                        line((-20, 0), (-20, -20))])
        d.call("add_assembly", name="seats")
        pins = d.call("add_occurrence", part="pins")["id"]
        bar = d.call("add_occurrence", part="bar")["id"]
        vee = d.call("add_occurrence", part="vee")["id"]
        place(d, vee, 200, 0, 0)
        seated = -10 + 5 * math.sqrt(2)
        for other, x, y in ((pins, 0, 6.0), (vee, 200, seated)):
            place(d, bar, x, y, 0)
            r = d.call("interference", a=other, b=bar)
            expect(r["state"] == "touching" and r["volume_mm3"] == 0.0,
                   f"bar tangent on both sides: {r}")
            place(d, bar, x, y - 0.01, 0)
            r = d.call("interference", a=other, b=bar)
            expect(r["state"] == "clash" and r["volume_mm3"] > 0.01,
                   f"bar pushed in 0.01 mm: {r}")
        print("gear_mesh_contact_smoke: OK")
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    main()
