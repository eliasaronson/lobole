#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The path tracer neither makes light nor loses it (the white furnace).

In an environment of one radiance from every side, a surface that absorbs
nothing sends back exactly that radiance: it cannot be seen. A sampling
density off by a factor, an environment weighed twice, a lobe that adds
energy at grazing angles -- each shows as a number here, where in a picture
it would only look a little bright (docs/rendering/still-render.md
#light-between-surfaces).

- a white matte sphere, and a white box's inside corner where light bounces
  many times, come back at the environment's value;
- a white rough metal comes back under it by exactly the light a single
  reflection off its microfacets loses;
- a convex block lit by the studio is the same with one bounce as with none,
  since nothing on it sees itself: the environment is drawn from in the frame
  it is seen in.

Skips (77) without ray tracing.

Usage: render_furnace_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, sphere  # noqa: E402
from still_probe import Picture  # noqa: E402

SKIP = 77
LIGHT = 0.5


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


class Furnace:
    def __init__(self, d, scratch):
        self.d, self.scratch, self.n = d, scratch, 0

    def still(self, uniform=True, **kw):
        if uniform:
            self.d.call("debug_still_lighting", environment="uniform",
                        value=LIGHT)
        self.n += 1
        path = os.path.join(self.scratch, f"{self.n}.png")
        args = dict(path=path, width=128, height=128, samples=512,
                    ground=False, outlines=False)
        args.update(kw)
        r = self.d.request("render_still", args)
        if not r.get("ok"):
            print(f"render_furnace: no ray tracing here ({r.get('error')}) "
                  "— skipping")
            sys.exit(SKIP)
        return Picture(path)

    def look(self, **look):
        self.d.call("set_appearance", body=0, **look)


WHITE = {"color": [1.0, 1.0, 1.0], "metallic": 0.0, "roughness": 1.0}
# Inside the sphere's disc, and out to its rim.
MIDDLE = (0.4, 0.4, 0.6, 0.6)
WHOLE = (0.0, 0.0, 1.0, 1.0)


def main():
    scratch = tempfile.mkdtemp(prefix="lobole_furnace_")
    env = dict(os.environ)
    env["XDG_STATE_HOME"] = os.path.join(scratch, "state")
    env["XDG_CONFIG_HOME"] = os.path.join(scratch, "config")
    env["LOBOLE_ALLOW_DEBUG_CRASH"] = "1"
    app = launch_app(sys.argv[1], env=env, renders=True)
    try:
        d = Client(app.port, timeout=600)
        f = Furnace(d, scratch)
        d.call("new_project")
        sphere(d, (0, 0, 0), 20.0)
        d.call("set_camera", target=[0, 0, 0], eye=[90, -60, 40])

        f.look(**WHITE)
        for bounces in (0, 1, 16):
            got = f.still(bounces=bounces).luma(WHOLE) / LIGHT
            expect(abs(got - 1) < 0.01,
                   f"a white matte sphere at {bounces} bounces is the "
                   f"furnace's light: {got:.4f}")
        # What one reflection off the microfacets keeps, looking square on
        # (the lobe integrated by itself, 2e5 samples): the rest would
        # bounce between the facets, which the model leaves out.
        for rough, keeps in ((0.1, 1.000), (0.5, 0.914), (1.0, 0.311)):
            f.look(color=[1.0, 1.0, 1.0], metallic=1.0, roughness=rough)
            got = f.still(bounces=16).luma(MIDDLE) / LIGHT
            expect(abs(got - keeps) < 0.01,
                   f"a white metal of roughness {rough} returns {got:.4f} of "
                   f"it, its lobe's own {keeps}")
        for rough in (0.1, 0.5):
            f.look(color=[1.0, 1.0, 1.0], metallic=0.0, roughness=rough)
            got = f.still(bounces=16).luma(WHOLE) / LIGHT
            expect(abs(got - 1) < 0.01,
                   f"a white glossy sphere of roughness {rough} loses "
                   f"nothing: {got:.4f}")

        # An open box from above: its floor sees the walls and the sky.
        d.call("new_project")
        box(d, (0, 0, 0), (60, 60, 40), "Block")
        box(d, (4, 4, 4), (52, 52, 40), "Hollow", mode="cut")
        d.call("set_camera", target=[30, 30, 4], eye=[30.5, 30, 160])
        f.look(**WHITE)
        FLOOR = (0.45, 0.45, 0.55, 0.55)
        deep = [f.still(bounces=b).luma(FLOOR) / LIGHT for b in (1, 4, 16)]
        expect(deep[0] < deep[1] < deep[2] and deep[2] > 0.97,
               "a white box's floor gathers the light its walls send on, "
               f"to {deep[2]:.4f} of the furnace's at 16 bounces "
               f"({deep[0]:.3f} at 1, {deep[1]:.3f} at 4)")
        expect(deep[2] < 1.01, "and never more than there is")

        # Lit by the studio, not the furnace: the two estimators agree.
        d.call("new_project")
        box(d, (0, 0, 0), (40, 40, 40), "Block")
        d.call("set_camera", target=[20, 20, 20], eye=[110, -90, 80])
        # The metal less closely: without bounces its reflection comes from a
        # map filtered as if every surface were seen square on.
        for name, near, look in (
                ("matte", 0.03, {"metallic": 0.0, "roughness": 1.0}),
                ("metal", 0.15, {"metallic": 1.0, "roughness": 0.6})):
            f.look(color=[0.6, 0.6, 0.6], **look)
            a, b = (f.still(uniform=False, bounces=n).luma(MIDDLE)
                    for n in (0, 1))
            expect(abs(b / a - 1) < near,
                   f"a lone {name} block in the studio is as bright with a "
                   f"bounce ({b:.4f}) as without ({a:.4f})")
        return 0
    finally:
        app.terminate()


if __name__ == "__main__":
    sys.exit(main())
