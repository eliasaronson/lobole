#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How noisy a path-traced still is, as a number, so that a change to the
tracer is judged by a figure and not by an eye.

    tools/nix-run 'python3 tools/still-noise.py'                  # this build
    tools/nix-run 'python3 tools/still-noise.py --against OTHER'  # two builds
    tools/nix-run 'python3 tools/still-noise.py --project P.lob'  # its camera
    tools/nix-run 'python3 tools/still-noise.py --selftest'       # no app

Renders one view at a few sample counts and measures each against a still of
the SAME build at many samples and other seeds, in linear light before the
tone curve (render_still's `linear_path`): the error at equal samples. Then
it renders as many samples as fit in `--seconds` and measures that: the error
at equal time, which is what a cleverer and slower sampler has to win.

What the figures do and do not say: docs/rendering/still-render.md#measuring-noise
"""
import argparse
import contextlib
import json
import os
import sys
import tempfile
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "tests"))
sys.path.insert(0, os.path.join(ROOT, "python"))

SKIP = 77
LUMA = np.array([0.2126, 0.7152, 0.0722])


def read_pfm(path):
    """A float map as (height, width, 3), the top row first."""
    with open(path, "rb") as f:
        if f.readline() != b"PF\n":
            raise ValueError(f"{path} is not a colour PFM")
        w, h = map(int, f.readline().split())
        if float(f.readline()) >= 0:
            raise ValueError(f"{path} is big-endian")
        px = np.frombuffer(f.read(), dtype="<f4")
    return px.reshape(h, w, 3)[::-1].astype(np.float64)


def errors(image, reference):
    """`image` against `reference`, in percent of the reference's mean light:
    `rms` over the picture, `bright` over its brightest tenth, and `speck`,
    the error one pixel in a thousand exceeds."""
    ref = reference @ LUMA
    off = np.abs(image @ LUMA - ref)
    unit = 100.0 / ref.mean()
    bright = ref >= np.quantile(ref, 0.9)
    return {"rms": unit * float(np.sqrt(np.mean(off ** 2))),
            "bright": unit * float(np.sqrt(np.mean(off[bright] ** 2))),
            "speck": unit * float(np.quantile(off, 0.999))}


def small_scene(d):
    """Shiny, matte and enclosed surfaces close together, filling the frame:
    what each kind of light a path carries looks like at a few samples."""
    from smoke_shapes import box, cylinder, sphere
    d.call("new_project")
    box(d, (0, 0, 0), (120, 90, 4), "Floor")
    box(d, (0, 86, 4), (120, 4, 60), "Back", mode="new_body")
    box(d, (0, 0, 4), (4, 86, 60), "Side", mode="new_body")
    cylinder(d, (40, 50, 4), "z", 14, 40, "Steel", mode="new_body")
    sphere(d, (82, 52, 20), 16, "Ball", mode="new_body")
    looks = [dict(color=[0.8, 0.8, 0.8], metallic=0.0, roughness=0.9),
             dict(color=[0.8, 0.8, 0.8], metallic=0.0, roughness=0.9),
             dict(color=[0.7, 0.15, 0.1], metallic=0.0, roughness=0.8),
             dict(color=[0.75, 0.75, 0.78], metallic=1.0, roughness=0.15),
             dict(color=[0.1, 0.25, 0.6], metallic=0.0, roughness=0.3)]
    n = len(d.call("get_state")["bodies"])
    if n != len(looks):
        raise RuntimeError(f"the scene has {n} bodies, not {len(looks)}")
    for body, look in enumerate(looks):
        d.call("set_appearance", body=body, **look)
    d.call("set_camera", target=[52, 50, 22], eye=[190, -130, 120])


class Stills:
    """Stills of one view of one running app."""

    def __init__(self, client, size, scratch):
        self.d, self.size, self.scratch, self.n = client, size, scratch, 0

    def __call__(self, samples, seed):
        """(linear light, seconds) of one still."""
        self.n += 1
        base = os.path.join(self.scratch, f"{self.n}")
        t0 = time.perf_counter()
        r = self.d.request("render_still", {
            "path": base + ".png", "linear_path": base + ".pfm",
            "width": self.size[0], "height": self.size[1],
            "samples": samples, "seed": seed, "outlines": False})
        seconds = time.perf_counter() - t0
        if not r.get("ok"):
            raise NoTracer(r.get("error") or "no reason given")
        return read_pfm(base + ".pfm"), seconds


class NoTracer(RuntimeError):
    pass


def measure(still, samples, seconds, reference_samples):
    """One build's figures: a dict, and its reference picture."""
    # The first still builds what the tracer needs; it is not timed.
    still(1, 1)
    # The reference in two halves with seeds of their own: their mean is the
    # reference, half their difference its own noise.
    half = max(1, reference_samples // 2)
    a, _ = still(half, 1001)
    b, _ = still(half, 1002)
    ref = 0.5 * (a + b)
    own = errors(ref + 0.5 * (a - b), ref)
    rows, times = [], []
    for i, n in enumerate(samples):
        image, t = still(n, 1 + i)
        times.append((n, t))
        rows.append(dict(samples=n, seconds=t, **errors(image, ref)))
    out = {"reference": dict(samples=2 * half, **own), "samples": rows}
    # Equal time: a still costs so much, and so much a sample. The slope is
    # read off a still long enough to show it.
    n = max(samples)
    t = dict(times)[n]
    probe = 0
    while t < 0.5 * seconds and probe < 6:
        n, probe = n * 4, probe + 1
        t = still(n, 500 + probe)[1]
    few = min(times)
    per = (t - few[1]) / (n - few[0]) if n > few[0] else 0.0
    if per <= 0.0:
        per = t / n
    fits = max(1, int((seconds - (t - per * n)) / per))
    if fits > reference_samples // 4:
        out["time"] = {"skipped": f"{fits} samples fit in {seconds:g} s, too "
                       f"close to the reference's {2 * half}: give fewer "
                       "--seconds, a larger --size or more --reference"}
    else:
        image, t = still(fits, 900)
        out["time"] = dict(samples=fits, seconds=t, **errors(image, ref))
    # A figure near the reference's own noise says nothing of the still.
    lowest = min(r["rms"] for r in rows + [out["time"]] if "rms" in r)
    if own["rms"] > lowest / 3:
        out["warning"] = (
            f"the reference's own noise, {own['rms']:.2f} %, is over a third "
            f"of the least error measured, {lowest:.2f} %: raise --reference")
    return out, ref


@contextlib.contextmanager
def running(binary, args, scratch):
    """Stills of `args`'s view from an app of our own running `binary`."""
    from smoke_app import launch
    env = dict(os.environ,
               XDG_STATE_HOME=os.path.join(scratch, "state"),
               XDG_CONFIG_HOME=os.path.join(scratch, "config"))
    with launch(binary, env=env, renders=True, timeout=120.0) as app:
        app.client.sock.settimeout(600)
        if args.project:
            app.client.call("open_project", path=os.path.abspath(args.project))
            app.client.call("fit_view", width=args.size[0],
                            height=args.size[1])
        else:
            small_scene(app.client)
        yield Stills(app.client, args.size, scratch)


def table(name, out):
    print(f"\n{name}")
    print(f"  {'':12}{'samples':>8}{'seconds':>9}{'rms %':>9}{'bright %':>10}"
          f"{'speck %':>9}")

    def row(label, r):
        t = f"{r['seconds']:9.2f}" if "seconds" in r else " " * 9
        print(f"  {label:12}{r['samples']:8}{t}{r['rms']:9.2f}"
              f"{r['bright']:10.2f}{r['speck']:9.2f}")

    for r in out["samples"]:
        row("samples", r)
    if "rms" in out["time"]:
        row("equal time", out["time"])
    else:
        print("  equal time: " + out["time"]["skipped"])
    row("reference", out["reference"])
    if "warning" in out:
        print("  warning: " + out["warning"])


def selftest():
    rng = np.random.default_rng(1)
    ref = np.full((200, 300, 3), 0.5)
    grey = rng.normal(0.0, 0.05, (200, 300, 1)) * np.ones(3)
    got = errors(ref + grey, ref)
    assert abs(got["rms"] - 10.0) < 0.2, got  # 0.05 of 0.5
    assert errors(ref, ref)["rms"] == 0.0
    # Specks one pixel in 500 wide move `speck` far more than `rms`.
    specks = ref.copy()
    specks[::20, ::25] = 5.0
    assert errors(specks, ref)["speck"] > 800, errors(specks, ref)
    # Noise in the bright tenth only is seen there and diluted in `rms`.
    lit = ref.copy()
    lit[:20] = 2.0
    noisy = lit.copy()
    noisy[:20] += grey[:20]
    got = errors(noisy, lit)
    assert got["bright"] > 3 * got["rms"] > 0, got
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "a.pfm")
        px = np.arange(18, dtype="<f4").reshape(2, 3, 3)
        with open(path, "wb") as f:
            f.write(b"PF\n3 2\n-1.0\n" + px[::-1].tobytes())
        assert (read_pfm(path) == px).all()
    print("still-noise selftest: ok")


def size(text):
    w, _, h = text.partition("x")
    try:
        got = int(w), int(h)
    except ValueError:
        got = (0, 0)
    if min(got) < 16:
        raise argparse.ArgumentTypeError(f"WxH, each at least 16; got {text}")
    return got


def counts(text):
    try:
        got = sorted({int(t) for t in text.split(",")})
    except ValueError:
        got = [0]
    if got[0] < 1:
        raise argparse.ArgumentTypeError(
            f"sample counts, each at least 1, by commas; got {text}")
    return got


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--app", default=os.path.join(ROOT, "build", "lobole"))
    ap.add_argument("--against", help="a second build, measured the same way")
    ap.add_argument("--project", help="a project to frame, not the small scene")
    ap.add_argument("--size", type=size, default=(640, 400))
    ap.add_argument("--samples", type=counts, default=[16, 64, 256])
    ap.add_argument("--seconds", type=float, default=1.0,
                    help="the equal-time still's budget")
    ap.add_argument("--reference", type=int, default=16384,
                    help="the reference's samples, at least 16 times the most "
                    "of --samples")
    ap.add_argument("--json", help="write the figures here too")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if args.reference < 16 * max(args.samples):
        ap.error(f"--reference {args.reference} is under 16 times the most "
                 f"samples measured, {max(args.samples)}")
    if not args.seconds > 0:
        ap.error("--seconds must be positive")
    import host_load
    if host_load.load1() > host_load.busy_limit():
        print("the machine is busy: the times, and so the equal-time row, "
              "are not to be trusted")
    builds = [args.app] + ([args.against] if args.against else [])
    results, refs = {}, []
    with tempfile.TemporaryDirectory(prefix="lobole_noise_") as tmp:
        for i, binary in enumerate(builds):
            scratch = os.path.join(tmp, str(i))
            os.makedirs(scratch)
            name = f"{'AB'[i]}: {binary}"
            try:
                with running(binary, args, scratch) as still:
                    out, ref = measure(still, args.samples, args.seconds,
                                       args.reference)
            except NoTracer as e:
                print(f"no path-traced still here: {e}")
                return SKIP
            table(name, out)
            results[name] = out
            refs.append(ref)
    if len(refs) == 2:
        # Less noise can be bought by losing light: that is a difference
        # between the converged pictures, and no build's own figures show it.
        shift = errors(refs[1], refs[0])
        change = 100.0 * (refs[1].mean() / refs[0].mean() - 1.0)
        results["converged"] = dict(shift, mean_light=change)
        print(f"\nB's converged picture against A's: {shift['rms']:.2f} % rms, "
              f"{shift['bright']:.2f} % in the bright tenth, mean light "
              f"{change:+.2f} %")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(results, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
