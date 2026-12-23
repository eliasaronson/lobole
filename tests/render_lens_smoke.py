#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""`set_camera {fov_deg}` is the lens of every picture
(docs/rendering/README.md#the-lens).

A red block seen from one eye point through three lenses: in a screenshot, a
quick still and (where there is ray tracing) a traced one, it covers the
pixels its corners project to through the lens the app reports. A sub-frame's
camera takes the same key and gives the same picture as the camera set to it;
fit_view frames the block through each lens; and back at 30 degrees the
viewport is the picture it was, byte for byte.

Usage: render_lens_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from render_quick_smoke import png_size, projector, sha  # noqa: E402
from render_pixel_smoke import png_pixels  # noqa: E402
from smoke_app import launch  # noqa: E402
from smoke_shapes import box  # noqa: E402

EYE, TARGET, UP = [110, -120, 95], [20, 10, 15], [0, 0, 1]
CORNERS = [(x, y, z) for x in (0, 40) for y in (0, 20) for z in (0, 30)]


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def red_box(path):
    """The bounding box of the red pixels: x0, y0, x1, y1."""
    with open(path, "rb") as f:
        w, h, ctype, px = png_pixels(f.read())
    bpp = {2: 3, 6: 4}[ctype]
    xs, ys = [], []
    for y in range(h):
        for x in range(w):
            r, g, b = px[(y * w + x) * bpp:(y * w + x) * bpp + 3]
            if r > 60 and r > 2.5 * max(g, b):
                xs.append(x)
                ys.append(y)
    expect(xs, f"{os.path.basename(path)} shows the block")
    return min(xs), min(ys), max(xs) + 1, max(ys) + 1


def projected(fov, w, h):
    proj = projector(EYE, TARGET, UP, fov, w, h)
    pts = [proj(c) for c in CORNERS]
    return (min(p[0] for p in pts), min(p[1] for p in pts),
            max(p[0] for p in pts), max(p[1] for p in pts))


def main():
    scratch = tempfile.mkdtemp(prefix="lobole_lens_")
    env = dict(os.environ, XDG_STATE_HOME=os.path.join(scratch, "state"),
               XDG_CONFIG_HOME=os.path.join(scratch, "config"))

    def path(name):
        return os.path.join(scratch, name + ".png")

    with launch(sys.argv[1], env=env, renders=True) as app:
        d = app.client
        d.sock.settimeout(120)
        d.call("new_project")
        block = box(d, (0, 0, 0), (40, 20, 30), "Block")
        d.call("set_appearance", feature_id=block["id"],
               color=[0.8, 0.02, 0.02], metallic=0.0, roughness=0.9)
        d.call("set_camera", eye=EYE, target=TARGET, up=UP)
        d.call("screenshot", path=path("before"))
        traced = True
        for fov in (16, 30, 60):
            v = d.call("set_camera", fov_deg=fov)
            expect(v["fov_deg"] == fov
                   and all(abs(a - b) < 1e-3
                           for a, b in zip(v["position"], EYE)),
                   f"{fov} degrees is answered and the eye stays")
            shots = {"screenshot": path(f"shot{fov}")}
            d.call("screenshot", path=shots["screenshot"])
            for mode, more in (("quick", {}), ("path", {"samples": 32})):
                if mode == "path" and not traced:
                    continue
                out = path(f"{mode}{fov}")
                r = d.request("render_still", dict(
                    path=out, mode=mode, width=300, height=220,
                    outlines=False, ground=False, **more))
                if mode == "path" and not r.get("ok"):
                    traced = False
                    print(f"  no ray tracing here ({r.get('error')})")
                    continue
                shots[mode] = out
            for name, out in shots.items():
                w, h = png_size(out)
                got, want = red_box(out), projected(fov, w, h)
                expect(max(abs(a - b) for a, b in zip(got, want)) < 2.5,
                       f"the {name} at {fov} degrees shows the block where "
                       f"it projects ({got})")

        # A sub-frame's camera is set_camera's params, the lens included.
        size = dict(mode="quick", width=300, height=220)
        d.call("render_still", path=path("set"), **size)  # at 60
        d.call("set_camera", fov_deg=30)
        d.call("render_still", path=path("sub"),
               sub_frames=[{"camera": {"fov_deg": 60}}], **size)
        expect(sha(path("set")) == sha(path("sub")),
               "a sub-frame through 60 degrees is the still through 60")
        expect(d.call("get_state")["camera"]["fov_deg"] == 30,
               "and leaves the camera's lens as it was")
        d.call("screenshot", path=path("after"))
        expect(sha(path("after")) == sha(path("before")),
               "back at 30 degrees the viewport is the picture it was")

        # A fitted still fills the frame through any lens.
        for fov in (3, 100):
            d.call("set_camera", eye=EYE, target=TARGET, up=UP, fov_deg=fov)
            d.call("render_still", path=path(f"fit{fov}"), fit=True,
                   outlines=False, **size)
            x0, y0, x1, y1 = red_box(path(f"fit{fov}"))
            expect(x0 > 0 and y0 > 0 and x1 < 300 and y1 < 220
                   and max((x1 - x0) / 300, (y1 - y0) / 220) > 0.6,
                   f"a fit through {fov} degrees frames the block "
                   f"({(x0, y0, x1, y1)})")
    print("render_lens smoke: ok")


if __name__ == "__main__":
    main()
