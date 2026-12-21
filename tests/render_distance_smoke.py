#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A car-sized model from 20 and 40 m: its films stay on it, the ground under
it is dark, and the open ground is clean (docs/rendering/README.md#depth).

A 0.1 mm film on a wall 40 mm off the ground, outdoors. Three things went
wrong with it at these distances:

- Standard depth resolved 5 mm at 20 m, so the wall showed through the film
  in stripes. Every pixel of the film must be the film's colour.
- The crevice AO kernel was half a pixel wide at 6 m, so the ground beside
  the wall was as bright as open ground. The sun stands behind the camera
  here, so only occlusion can darken it.
- The path tracer's shadow and AO rays left the ground 0.001 mm off it, under
  a float step at 20 m, and met the ground itself: the open ground was
  speckled and darker than the sky lights it.
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from lobole.client import Client  # noqa: E402
from render_glass_smoke import read_png  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402

FAILED = []
# The height of the frame over the distance: 2 tan(30 / 2 degrees).
FRAME = 0.536


def expect(ok, what):
    print(("  ok: " if ok else "  FAILED: ") + what, flush=True)
    if not ok:
        FAILED.append(what)


def lumas(rows, x0, x1, y0, y1):
    return [sum(rows[y][x][:3]) / 3.0 for y in range(y0, y1)
            for x in range(x0, x1)]


def mean(v):
    return sum(v) / len(v)


def main():
    binary = sys.argv[1]
    scratch = tempfile.mkdtemp(prefix="designer_distance_")
    env = dict(os.environ)
    env["XDG_STATE_HOME"] = os.path.join(scratch, "state")
    env["XDG_CONFIG_HOME"] = os.path.join(scratch, "config")
    app = launch_app(binary, env=env, renders=True)
    try:
        d = Client(app.port, timeout=600)
        d.request("new_project", {})
        box(d, (0, 0, 40), (2000, 200, 600), "Wall")
        box(d, (900, 80, 0), (200, 40, 40), "Foot",
            mode="new_body")
        box(d, (400, -0.1, 190), (1200, 0.1, 300), "Film", mode="new_body")
        names = [b["name"] for b in d.call("get_state")["bodies"]]
        for i, name in enumerate(names):
            c = [0.02, 0.02, 0.02] if name == "Film" else [0.8, 0.8, 0.8]
            d.request("set_appearance", {"body": i, "color": c,
                                         "metallic": 0.0, "roughness": 1.0})
        # The sun behind the camera: nothing in front of the wall is in shadow.
        common = {"backdrop": "sky", "ground": True, "sun_azimuth_deg": 270,
                  "sun_elevation_deg": 40}

        def still(name, dist, **kw):
            d.request("set_camera", {
                "target": [1000, 0, 340],
                "eye": [1000 + 0.2 * dist, -dist, 340 + 0.12 * dist]})
            out = os.path.join(scratch, name + ".png")
            r = d.request("render_still", dict(common, path=out, **kw))
            return r, read_png(out) if r.get("ok") else None

        for dist in (20000, 40000):
            r, png = still(f"film{dist}", dist, mode="quick", width=1920,
                           height=1080)
            expect(r.get("ok"), f"a quick still from {dist // 1000} m "
                   f"{r.get('error') or ''}")
            _, _, rows = png
            px = FRAME * 1.0269 * dist / 1080
            hx, hy = int(400 / px), int(80 / px)
            v = lumas(rows, 960 - hx, 960 + hx, 540 - hy, 540 + hy)
            expect(max(v) - min(v) < 12,
                   f"from {dist // 1000} m the film covers the wall: "
                   f"{min(v):.0f}..{max(v):.0f} over {len(v)} pixels")

        def ground(rows, w, h):
            """(just in front of the wall, open ground far in front)"""
            px = FRAME * 1.0269 * 6500 / h
            # A point at the wall's foot, 30 mm out, is 342 mm under the
            # target and seen from 6.8 degrees up.
            foot = h // 2 + int((342 * 0.993 + 30 * 0.118) / px)
            hx = int(500 / px)
            near = lumas(rows, w // 2 - hx, w // 2 + hx, foot, foot + 6)
            far = lumas(rows, w // 2 - hx, w // 2 + hx, h - 30, h - 10)
            return near, far

        for mode in ("quick", "path"):
            kw = {"samples": 64} if mode == "path" else {}
            r, png = still(f"ground_{mode}", 6500, mode=mode, width=1280,
                           height=720, **kw)
            if not r.get("ok"):
                print(f"  no ray tracing here ({r.get('error')})")
                continue
            near, far = ground(png[2], png[0], png[1])
            expect(mean(far) - mean(near) >= 3.0,
                   f"{mode}: the ground at the wall's foot is darker than "
                   f"open ground ({mean(near):.1f} against {mean(far):.1f})")

        r, png = still("open", 20000, mode="path", width=640, height=360,
                       samples=16)
        if r.get("ok"):
            v = lumas(png[2], 40, 600, 330, 355)
            m = mean(v)
            spread = mean([(a - m) ** 2 for a in v]) ** 0.5
            expect(spread < 1.0, f"path: open ground 20 m out is clean "
                   f"(spread {spread:.2f} about {m:.1f})")
        if not FAILED:
            print("render_distance: ok")
        return 1 if FAILED else 0
    finally:
        app.terminate()


if __name__ == "__main__":
    sys.exit(main())
