#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Light bounces between surfaces in a path-traced still
(docs/rendering/still-render.md#light-between-surfaces).

- An open white box from above: its floor gets brighter with each bounce, by
  less each time, while the rim, which sees no wall, stays as it was.
- The same floor between red walls is redder than between white ones, and
  with no bounces it is not.
- Outlines are the same at any `bounces`; the same seed is the same file.
- A section through a closed white box: no light gets into it that the cut
  does not let in, and the picture is the same with the cut's far side in
  place or not at all.
- `bounces` out of range, not a whole number, or in quick mode is refused.

Skips (77) without ray tracing.

Usage: render_bounce_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402
from still_probe import Picture  # noqa: E402

SKIP = 77


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def main():
    scratch = tempfile.mkdtemp(prefix="lobole_bounce_")
    env = dict(os.environ)
    env["XDG_STATE_HOME"] = os.path.join(scratch, "state")
    env["XDG_CONFIG_HOME"] = os.path.join(scratch, "config")
    app = launch_app(sys.argv[1], env=env, renders=True)
    count = [0]
    try:
        d = Client(app.port, timeout=600)

        def still(**kw):
            count[0] += 1
            path = os.path.join(scratch, f"{count[0]}.png")
            args = dict(path=path, width=160, height=160, samples=256,
                        ground=False, outlines=False)
            args.update(kw)
            r = d.request("render_still", args)
            if not r.get("ok"):
                print(f"render_bounce: no ray tracing here "
                      f"({r.get('error')}) — skipping")
                sys.exit(SKIP)
            expect(r["bounces"] == args.get("bounces", 3),
                   f"the reply says {r['bounces']} bounces")
            return path

        d.call("new_project")
        # Walls of their own body, so they can be another colour.
        box(d, (0, 0, 0), (60, 60, 4), "Floor")
        box(d, (0, 0, 4), (60, 60, 40), "Walls")
        box(d, (6, 6, 4), (48, 48, 40), "Hollow", mode="cut")
        d.call("set_camera", target=[30, 30, 4], eye=[30.5, 30, 180])
        white = {"color": [0.8, 0.8, 0.8], "metallic": 0.0, "roughness": 0.9}
        for b in (0, 1):
            d.call("set_appearance", body=b, **white)
        floor = (0.45, 0.45, 0.55, 0.55)
        lit = {b: Picture(still(bounces=b)) for b in (1, 2, 3, 8)}
        f = {b: p.luma(floor) for b, p in lit.items()}
        expect(f[1] < f[2] < f[3] < f[8]
               and f[2] - f[1] > f[3] - f[2] > 0
               and f[8] - f[3] < f[3] - f[1],
               "the box's floor gains light with each bounce, less each time: "
               + ", ".join(f"{b}: {v:.3f}" for b, v in f.items()))
        w = lit[1].w
        rim = next(x for x in range(w) if lit[1].rgb(x, w // 2)[0] !=
                   lit[1].rgb(0, w // 2)[0]) + 3
        edge = ((rim) / w, 0.4, (rim + 3) / w, 0.6)
        r1, r8 = lit[1].luma(edge), lit[8].luma(edge)
        expect(abs(r8 / r1 - 1) < 0.05,
               f"the rim, which sees no wall, does not ({r1:.3f}, {r8:.3f})")

        d.call("set_appearance", body=1, color=[0.8, 0.05, 0.05],
               metallic=0.0, roughness=0.9)
        for b, tinted in ((0, False), (3, True)):
            r, g, _ = Picture(still(bounces=b)).mean(floor)
            expect((r > 1.15 * g) == tinted,
                   f"at {b} bounces a white floor between red walls is "
                   f"{'' if tinted else 'not '}tinted (r/g {r / g:.2f})")

        # One seed, one file; and the lines are drawn from the first hit.
        a, b = still(), still()
        expect(open(a, "rb").read() == open(b, "rb").read(),
               "the same seed gives the same bytes")
        # (A line over a pixel of its own colour changes nothing, so the
        # two sets are not quite one.)
        lines = []
        for n in (0, 4):
            bare = Picture(still(bounces=n)).px
            drawn = Picture(still(bounces=n, outlines=True)).px
            lines.append([x != y for x, y in zip(bare, drawn)])
        differ = sum(x != y for x, y in zip(*lines))
        expect(sum(lines[0]) > 1000 and differ < 0.05 * sum(lines[0]),
               f"the outlines cover the same pixels at any bounces "
               f"({sum(lines[0])} channels, {differ} apart)")

        # A closed white box cut open: a cavity lit only through the cut.
        d.call("new_project")
        box(d, (0, 0, 0), (60, 60, 60), "Shell")
        box(d, (5, 5, 5), (50, 50, 50), "Cavity", mode="cut")
        d.call("set_appearance", body=0, **white)
        d.call("set_camera", target=[30, 30, 30], eye=[30, -150, 30.5])
        d.call("set_section", base_plane="xz", offset=30.0, reverse=True,
               enabled=True)
        back = (0.45, 0.45, 0.55, 0.55)
        cut = Picture(still(bounces=8)).luma(back)
        d.call("set_section", enabled=False)
        d.call("new_project")
        # The same half, modelled: nothing cut away for a ray to forget.
        box(d, (0, 30, 0), (60, 30, 60), "Shell")
        box(d, (5, 30, 5), (50, 25, 50), "Cavity", mode="cut")
        d.call("set_appearance", body=0, **white)
        real = Picture(still(bounces=8)).luma(back)
        expect(abs(cut / real - 1) < 0.03,
               f"a sectioned cavity is lit as the half box is ({cut:.3f}, "
               f"{real:.3f})")

        for args in ({"bounces": 17}, {"bounces": -1}, {"bounces": 1.5},
                     {"bounces": "3"}, {"mode": "quick", "bounces": 3}):
            try:
                d.call("render_still", path=os.path.join(scratch, "no.png"),
                       width=32, height=32, **args)
            except Exception as e:  # noqa: BLE001
                expect("bounces" in str(e), f"{args} is refused: {e}")
            else:
                raise AssertionError(f"{args} was accepted")
        return 0
    finally:
        app.terminate()


if __name__ == "__main__":
    sys.exit(main())
