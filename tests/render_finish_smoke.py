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
- A shaded steel cylinder brushed as sheet is has little noise at 64 samples
  (docs/rendering/still-render.md#noise-on-satin-metal).
- A carbon sheet far off is even, where its weave would beat against the
  pixels, and near by shows its tows; painted, it shows none.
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
from smoke_shapes import box, cylinder, sphere  # noqa: E402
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


def noise(few, many, box_):
    """How far a still of few samples is from one of many, as a share of the
    light: the RMS over the box."""
    a, b = lumas(few, box_), lumas(many, box_)
    n = sum(len(r) for r in a)
    off = sum((x - y) ** 2 for r, s in zip(a, b) for x, y in zip(r, s)) / n
    return off ** 0.5 / (sum(map(sum, b)) / n)


def contrast(pic, box_):
    """How uneven a patch is once the slow change across it is taken off:
    each pixel against the mean of the 9x9 round it."""
    rows = lumas(pic, box_)
    h, w, r = len(rows), len(rows[0]), 4
    total = off = 0.0
    n = 0
    for y in range(r, h - r):
        for x in range(r, w - r):
            m = sum(sum(rows[j][x - r:x + r + 1])
                    for j in range(y - r, y + r + 1)) / (2 * r + 1) ** 2
            off += (rows[y][x] - m) ** 2
            total += m
            n += 1
    return (off / n) ** 0.5 / (total / n)


def main():
    scratch = tempfile.mkdtemp(prefix="lobole_finish_")
    env = dict(os.environ)
    env["XDG_STATE_HOME"] = os.path.join(scratch, "state")
    env["XDG_CONFIG_HOME"] = os.path.join(scratch, "config")
    app = launch_app(sys.argv[1], env=env, renders=True)
    count = [0]
    try:
        d = Client(app.port, timeout=600)

        def picture(kind, samples=128):
            count[0] += 1
            path = os.path.join(scratch, f"{count[0]}.png")
            if kind == "screenshot":
                d.call("screenshot", path=path)
                return Picture(path)
            r = d.request("render_still", dict(
                path=path, width=320, height=320, samples=samples, ground=False,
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
        refused(d, ("painted", "color"), painted=True)
        refused(d, ("painted", "true or false"), painted="yes",
                color=[1, 0, 0])

        look = dict(anisotropy=0.8, brush="linear", brush_axis=[0, 2, 0],
                    clearcoat=0.5, clearcoat_roughness=0.1,
                    color=[0.5, 0.25, 0.125], painted=True)
        d.call("set_appearance", body=0, **look)
        want = dict(look, brush_axis=[0, 1, 0])

        def held():
            got = d.call("get_state")["bodies"][0].get("appearance", {})
            return set(got) == set(want) and all(
                got[k] == v if isinstance(v, (str, bool))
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

        # Weave: near by it shows, far off it would be moire, and paint hides
        # it.
        d.call("new_project")
        box(d, (-600, -600, 0), (1200, 1200, 3), "Sheet")
        d.call("set_material", body=0, material="carbon_fibre")
        # No coat: what it mirrors is not the sheet's.
        red = dict(color=[0.3, 0.01, 0.01], roughness=0.5, clearcoat=0.0)
        patch = (0.4, 0.45, 0.6, 0.6)
        for kind in ("screenshot", "still"):
            seen = {}
            for name, eye in (("near", [0, -25, 40]), ("far", [0, -1500, 2000])):
                d.call("set_camera", target=[0, 0, 3], eye=eye, up=[0, 0, 1])
                d.call("set_appearance", body=0, **red)
                seen[name] = contrast(picture(kind), patch)
                d.call("set_appearance", body=0, painted=True, **red)
                seen[name + " painted"] = contrast(picture(kind), patch)
            near, far = seen["near"], seen["far"]
            expect(near > 0.05 and far < 0.2 * near,
                   f"in a {kind} a weave shows near by ({near:.3f}) and is "
                   f"even far off ({far:.3f})")
            expect(seen["near painted"] < 0.3 * near,
                   f"in a {kind} paint hides it: {seen['near painted']:.3f}")

        d.call("new_project")
        cylinder(d, (0, 0, 0), "z", 20.0, 17.0, "Case")
        d.call("set_material", body=0, material="stainless_steel")
        d.call("set_appearance", body=0, color=[0.84, 0.84, 0.85],
               metallic=1.0, roughness=0.38)
        d.call("set_camera", target=[0, 0, 8], eye=[-60, 72, -46],
               up=[0, 0, 1])
        # 0.24 when a surface drew one direction from the studio, 0.08 with
        # eight; the many samples' own noise is an eighth of the few's.
        off = noise(picture("still", 64), picture("still", 4096),
                    (0.5, 0.35, 0.7, 0.5))
        expect(off < 0.13, f"satin steel at 64 samples is {off:.3f} of its "
                           "light off the same at 4096")
        return 0
    finally:
        app.terminate()


if __name__ == "__main__":
    sys.exit(main())
