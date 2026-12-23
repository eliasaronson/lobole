#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A traced still's light as numbers, and the tool that measures its noise
(docs/rendering/still-render.md#measuring-noise).

- `linear_path` is the picture's own light: put through the display transform
  it is the PNG, wherever that is not clipped, and light above white is kept.
- The same seed gives the same file; asking for it changes no byte of the PNG.
- Quick mode, another extension and `path` itself are refused, and nothing is
  written.
- tools/still-noise.py: its self-test, and on its small scene the error falls
  as the samples rise while the reference's own noise stays far below it.

Skips (77) without ray tracing or numpy.

Usage: still_noise_smoke.py <path-to-designer-binary>
"""
import importlib.util
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SKIP = 77
try:
    import numpy as np
except ImportError:
    print("still_noise: no numpy here -- skipping")
    sys.exit(SKIP)

from smoke_app import launch  # noqa: E402
from still_probe import Picture  # noqa: E402

spec = importlib.util.spec_from_file_location(
    "still_noise", os.path.join(HERE, "..", "tools", "still-noise.py"))
noise = importlib.util.module_from_spec(spec)
spec.loader.exec_module(noise)


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def main():
    noise.selftest()
    scratch = tempfile.mkdtemp(prefix="lobole_still_noise_")
    env = dict(os.environ, XDG_STATE_HOME=os.path.join(scratch, "state"),
               XDG_CONFIG_HOME=os.path.join(scratch, "config"))
    with launch(sys.argv[1], env=env, renders=True) as app:
        d = app.client
        d.sock.settimeout(300)
        noise.small_scene(d)
        png = os.path.join(scratch, "a.png")
        pfm = os.path.join(scratch, "a.pfm")
        args = dict(path=png, width=160, height=100, samples=64,
                    outlines=False)
        r = d.request("render_still", dict(args, linear_path=pfm))
        if not r.get("ok"):
            print(f"still_noise: no ray tracing here ({r.get('error')}) -- "
                  "skipping")
            return SKIP
        expect(r["linear_path"] == pfm, "the answer names the file")
        light = noise.read_pfm(pfm)
        expect(light.shape == (100, 160, 3), "the picture's size")
        shown = Picture(png)
        seen = np.array([[shown.rgb(x, y) for x in range(160)]
                         for y in range(100)])
        plain = (seen > 0.01) & (seen < 1.0)
        off = np.abs(light - seen)[plain] / seen[plain]
        expect(plain.mean() > 0.3 and np.quantile(off, 0.99) < 0.06,
               f"it is the PNG before the tone curve ({off.max():.3f} at "
               "worst)")
        first = open(png, "rb").read()
        again = os.path.join(scratch, "b.pfm")
        d.call("render_still", **dict(args, linear_path=again))
        expect(open(again, "rb").read() == open(pfm, "rb").read(),
               "the same seed, the same file")
        d.call("render_still", **args)
        expect(open(png, "rb").read() == first,
               "asking for it changes nothing in the PNG")

        no = os.path.join(scratch, "no.pfm")
        for kw, word in ((dict(linear_path=no, mode="quick"), "linear_path"),
                         (dict(linear_path=no + ".exr"), ".pfm"),
                         (dict(linear_path=no, path=no), "second file"),
                         (dict(linear_path=3), "linear_path")):
            bad = dict(args, **kw)
            if bad.get("mode") == "quick":
                del bad["samples"]
            try:
                d.call("render_still", **bad)
            except RuntimeError as e:
                expect(word in str(e), f"{kw} is refused: {e}")
            else:
                raise AssertionError(f"render_still accepted {kw}")
        expect(not os.path.exists(no) and not os.path.exists(no + ".exr"),
               "a refusal writes nothing")

        still = noise.Stills(d, (160, 100), scratch)
        out, _ = noise.measure(still, [8, 128], 0.2, 4096)
        few, many = out["samples"]
        expect(many["rms"] < 0.5 * few["rms"],
               f"16 times the samples, {few['rms']:.2f} % to "
               f"{many['rms']:.2f} %")
        expect(out["reference"]["rms"] < many["rms"] / 2,
               f"the reference is far cleaner "
               f"({out['reference']['rms']:.2f} %)")
    print("still_noise smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
