#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Brushed metal and clear coat, in the viewport and in a traced still
(docs/rendering/materials.md#finishes).

- A ball brushed one way and then the other: the lights' highlights are
  drawn out across the strokes, so their long side turns a quarter turn, in a
  screenshot and in a still.
- A rough dark block under a clear coat shows a highlight several times as
  bright as the bare one's, in both.
- What is not a finish is refused, naming what is; a finish is echoed by
  get_state, undone, and there again after save and open.

The refusals and the round trip need no GPU; the pictures skip (77) without
ray tracing.

Usage: render_finish_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, sphere  # noqa: E402
from still_probe import Picture, lumas  # noqa: E402

SKIP = 77


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(d, needles, **kw):
    try:
        d.call("set_appearance", body=0, **kw)
    except Exception as e:  # noqa: BLE001
        expect(all(n in str(e) for n in needles), f"{kw} is refused: {e}")
    else:
        raise AssertionError(f"{kw} was accepted")


def on_ball(pic):
    """The ball's middle, whatever the picture's shape."""
    half = 0.17
    wide = half * pic.h / pic.w
    return lumas(pic, (0.5 - wide, 0.5 - half, 0.5 + wide, 0.5 + half))


def spread(rows):
    """The highlight's extent across and down the picture: the standard
    deviations of the light above the plate's own, weighed by it."""
    flat = sorted(v for r in rows for v in r)
    base = flat[int(len(flat) * 0.9)]
    top = flat[int(len(flat) * 0.999)]
    cut = base + 0.3 * (top - base)
    sw = sx = sy = sxx = syy = 0.0
    for y, r in enumerate(rows):
        for x, v in enumerate(r):
            w = max(min(v, top) - cut, 0.0)
            sw += w
            sx += w * x
            sy += w * y
            sxx += w * x * x
            syy += w * y * y
    return ((sxx / sw - (sx / sw) ** 2) ** 0.5,
            (syy / sw - (sy / sw) ** 2) ** 0.5)


def main():
    scratch = tempfile.mkdtemp(prefix="lobole_finish_")
    env = dict(os.environ)
    env["XDG_STATE_HOME"] = os.path.join(scratch, "state")
    env["XDG_CONFIG_HOME"] = os.path.join(scratch, "config")
    app = launch_app(sys.argv[1], env=env, renders=True)
    count = [0]
    try:
        d = Client(app.port, timeout=600)

        def picture(kind):
            count[0] += 1
            path = os.path.join(scratch, f"{count[0]}.png")
            if kind == "screenshot":
                d.call("screenshot", path=path)
                return Picture(path)
            r = d.request("render_still", dict(
                path=path, width=320, height=320, samples=128, ground=False,
                outlines=False))
            if not r.get("ok"):
                print(f"render_finish: no ray tracing here "
                      f"({r.get('error')}) — skipping the pictures")
                sys.exit(SKIP)
            return Picture(path)

        d.call("new_project")
        sphere(d, (0, 0, 0), 30.0, "Ball")
        refused(d, ("linear", "circular"), brush="radial")
        refused(d, ("clearcoat", "0..1"), clearcoat=1.5)
        refused(d, ("anisotropy", "0..1"), anisotropy=-0.1)
        refused(d, ("brush_axis",), anisotropy=0.5, brush_axis=[0, 0, 0])

        look = dict(anisotropy=0.8, brush="linear", brush_axis=[0, 2, 0],
                    clearcoat=0.5, clearcoat_roughness=0.1)
        d.call("set_appearance", body=0, **look)
        want = dict(look, brush_axis=[0, 1, 0])

        def held():
            got = d.call("get_state")["bodies"][0].get("appearance", {})
            return set(got) == set(want) and all(
                got[k] == v if isinstance(v, str)
                else all(abs(a - b) < 1e-6 for a, b in zip(got[k], v))
                if isinstance(v, list) else abs(got[k] - v) < 1e-6
                for k, v in want.items())
        expect(held(), "get_state echoes the finish, its axis a direction")
        d.call("undo")
        expect("appearance" not in d.call("get_state")["bodies"][0],
               "undo takes it off")
        d.call("redo")
        path = os.path.join(scratch, "finish.lob")
        d.call("save_project", path=path)
        d.call("new_project")
        d.call("open_project", path=path)
        expect(held(), "it is there again after save and open")

        # A black ball, so what shows on it is the lights' highlights; the
        # largest is the key's, up and to the left. Brushed along the
        # picture's x, and then up it.
        d.call("set_camera", target=[0, 0, 0], eye=[0, -150, 0],
               up=[0, 0, 1])
        ball = dict(color=[0.0, 0.0, 0.0], metallic=0.0, roughness=0.4)
        for kind in ("screenshot", "still"):
            shape = {}
            for name, axis in (("x", [1, 0, 0]), ("y", [0, 0, 1])):
                d.call("set_appearance", body=0, anisotropy=0.8,
                       brush="linear", brush_axis=axis, **ball)
                shape[name] = spread(on_ball(picture(kind)))
            (xw, xh), (yw, yh) = shape["x"], shape["y"]
            expect(xh / xw > 1.3 * (yh / yw),
                   f"in a {kind} the highlight stands across the strokes: "
                   f"{xw:.0f} x {xh:.0f} px brushed along x, {yw:.0f} x "
                   f"{yh:.0f} along y")

        d.call("new_project")
        box(d, (-40, -40, 0), (80, 80, 80), "Block")
        d.call("set_camera", target=[0, 0, 40], eye=[160, -160, 160],
               up=[0, 0, 1])
        dark = dict(color=[0.02, 0.02, 0.02], metallic=0.0, roughness=0.8)
        for kind in ("screenshot", "still"):
            d.call("set_appearance", body=0, **dark)
            bare = picture(kind)
            d.call("set_appearance", body=0, clearcoat=1.0,
                   clearcoat_roughness=0.3, **dark)
            coated = picture(kind)
            area = (0.3, 0.3, 0.7, 0.7)
            a = max(max(r) for r in lumas(bare, area))
            b = max(max(r) for r in lumas(coated, area))
            expect(b > 1.5 * a, f"in a {kind} a clear coat shines: {b:.3f} "
                                f"against {a:.3f} bare")
        return 0
    finally:
        app.terminate()


if __name__ == "__main__":
    sys.exit(main())
