#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Motion blur: render_still {sub_frames} is one picture of a shutter's worth
of poses, and leaves the document alone
(docs/rendering/still-render.md#motion-blur).

What must hold, for the quick still and (with ray tracing) the traced one:

  - a scene that stands still, blurred, IS the plain still, pixel for pixel;
  - a block moved across the shutter smears along its way and nowhere else:
    every pixel that differs from the scene without it is one some sub-frame
    covers, it shows at every sub-frame's place, and lighter at the ends of
    the smear than where it lingers;
  - the picture is the linear-light mean of the stills taken one by one, for
    a moving part, a moving camera and a turning mate: within a level where
    it is made that way (quick), within noise where it is not (traced);
  - the document, its revision, undo, dirty flag, the display pose shown and
    the camera are the same after a render, after a refusal and after a
    render that could not write its file;
  - each bad `sub_frames` is refused naming what is accepted.

Usage: render_blur_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lobole.sdk as sdk  # noqa: E402
from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from render_glass_smoke import read_png  # noqa: E402
from smoke_app import launch_app  # noqa: E402

W, H, N = 240, 120, 8
QUICK = {"mode": "quick", "width": W, "height": H}
SKY = {**QUICK, "backdrop": "sky", "sun_azimuth_deg": 200.0}
PATH = {"width": W, "height": H, "samples": 64, "bounces": 0, "ground": False}
CAMERA = {"eye": [40, -300, 120], "target": [40, 0, 0], "up": [0, 0, 1]}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def linear(v):
    v /= 255.0
    return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4


LINEAR = [linear(v) for v in range(256)]


def encoded(v):
    return 255.0 * (v * 12.92 if v <= 0.0031308
                    else 1.055 * v ** (1 / 2.4) - 0.055)


def main():
    tmp = tempfile.mkdtemp(prefix="lobole_blur_")
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    proc = launch_app(sys.argv[1], env=env, renders=True)
    try:
        app = sdk.App(Client.wait_for(proc.port))
        app.new()
        post = app.part("post")
        post.box(post.datum_plane("xy", 0), width=12, depth=12, height=60,
                 at=(-6, -6), centered=False)
        block = app.part("block")
        block.box(block.datum_plane("xy", 0), width=16, depth=16, height=16,
                  at=(-8, -8), centered=False)
        arm = app.part("arm")
        arm.box(arm.datum_plane("xy", 0), width=40, depth=6, height=6,
                at=(0, -3), centered=False)
        rig = app.assembly("rig")
        po = rig.place(post, at=(-60, 0, 0), fixed=True, name="post")
        ao = rig.place(arm, name="arm")
        turn = rig.revolute(po, ao, name="turn")
        bo = rig.place(block, at=(0, 0, 0), name="block")
        rig.activate()
        app.call("set_camera", **CAMERA)

        def shot(what, **params):
            path = os.path.join(tmp, "s.png")
            r = app.call("render_still", path=path, **{**what, **params})
            expect_ok(r)
            w, h, rows = read_png(path)
            if (w, h) != (W, H):
                raise AssertionError(f"{w}x{h}, not {W}x{H}")
            return [v for row in rows for px in row for v in px], r

        def expect_ok(r):
            if not r.get("ok"):
                raise AssertionError(f"render_still failed: {r}")

        def at(x):
            return {"occurrences": [{"path": [bo.id], "transform": {
                "position": [x, 0, 0]}}]}

        def held():
            """What a render must leave as it was."""
            c = app.call("set_camera")  # moves nothing, says where it is
            return (app.list_occurrences()["occurrences"],
                    app.call("validation_revision"),
                    app.call("ping").get("dirty"), c, displayed())

        def displayed():
            try:
                return app.call("frame", occurrence=bo.id, displayed=True)
            except Refused:
                return None

        def mean(pictures):
            return [encoded(sum(LINEAR[p[i]] for p in pictures)
                            / len(pictures)) for i in range(len(pictures[0]))]

        def off(a, b):
            d = [abs(x - y) for x, y in zip(a, b)]
            return max(d), sum(d) / len(d)

        def one_by_one(what, frames):
            out = []
            for f in frames:
                if "pose" in f:
                    app.call("set_display_pose", **f["pose"])
                if "camera" in f:
                    app.call("set_camera", **f["camera"])
                out.append(shot(what)[0])
            app.call("set_display_pose", clear=True)
            app.call("set_camera", **CAMERA)
            return out

        traced = app.call("render_still", path=os.path.join(tmp, "t.png"),
                          **{**PATH, "samples": 1})
        kinds = [("quick", QUICK), ("quick under the sky", SKY)]
        if traced.get("ok"):
            kinds.append(("traced", PATH))
        else:
            print("  (no ray tracing here: the traced still is not checked: "
                  f"{traced.get('error')})")

        xs = [10 + 10 * i for i in range(N)]
        for name, what in kinds:
            before = held()
            # ---- Still --------------------------------------------------
            app.call("set_display_pose", **at(30))
            plain, _ = shot(what)
            app.call("set_display_pose", clear=True)
            still, r = shot(what, sub_frames=[{"pose": at(30)}] * N)
            expect(still == plain,
                   f"{name}: a scene that stands still is the plain still, "
                   f"off by at most {off(still, plain)[0]}")
            expect(r["sub_frames"] == N and len(r["poses"]) == N and
                   all(p["shown"] and p["leaves"] == 3 for p in r["poses"]),
                   f"{name}: the answer says {N} sub-frames and their poses")

            # ---- A part moving ------------------------------------------
            frames = [{"pose": at(x)} for x in xs]
            app.call("set_display_pose", **at(5000))
            empty, _ = shot(what)
            each = one_by_one(what, frames)
            smear, _ = shot(what, sub_frames=frames)

            def differs(a, b, i, by):
                return any(abs(a[3 * i + c] - b[3 * i + c]) > by
                           for c in range(3))
            # noise: a traced still's own, where nothing moved
            by = 12 if name == "traced" else 0
            touched = {i for i in range(W * H)
                       if any(differs(p, empty, i, 0) for p in each)}
            stray = [i for i in range(W * H)
                     if i not in touched and differs(smear, empty, i, by)]
            expect(not stray, f"{name}: nothing smears off the block's way "
                              f"({len(stray)} pixels do)")
            solid = [{i for i in range(W * H) if differs(p, empty, i, 24)}
                     for p in each]
            seen = [sum(differs(smear, empty, i, 1) for i in s) / len(s)
                    for s in solid]
            expect(min(seen) > 0.9, f"{name}: it shows at every sub-frame's "
                                    f"place ({min(seen):.2f} of the least)")
            # The way in, covered by the first alone, against the middle.
            tip = solid[0].difference(*solid[1:])
            core = set.intersection(*solid[N // 2 - 1:N // 2 + 1])

            def strength(where):
                return sum(abs(LINEAR[smear[3 * i + 1]]
                               - LINEAR[empty[3 * i + 1]])
                           for i in where) / len(where)
            expect(tip and core and strength(tip) < strength(core),
                   f"{name}: fainter at the ends of the smear than along it")

            # ---- The mean of the stills, three ways to move -------------
            swing = [{"pose": {"mates": [{"mate": turn["id"],
                                          "rotation_deg": -40.0 + 10 * i}]}}
                     for i in range(N)]
            pan = [{"camera": {**CAMERA, "target": [40 + 2 * i, 0, 0]}}
                   for i in range(N)]
            both = [{**f, **c} for f, c in zip(frames, pan)]
            for moved, subs in (("a moved part", frames), ("a mate", swing),
                                ("the camera", pan), ("both", both)):
                # sub-frame i of N takes the samples a still of its own would
                want = mean(one_by_one(what, subs))
                got, _ = shot(what, sub_frames=subs)
                worst, average = off(got, want)
                if name == "traced":
                    # Scene light, not display light, and other samples: near
                    # it on average.
                    expect(average < 3.0, f"{name}: {moved} blurs into about "
                                          f"the stills' mean ({average:.2f})")
                else:
                    expect(worst <= 1.0, f"{name}: {moved} blurs into the "
                                         f"stills' mean ({worst:.2f})")
            expect(held() == before, f"{name}: the document, its undo, the "
                                     "camera and the pose are as they were")

        # ---- A pose shown is put back, however the render ends -----------
        app.call("set_display_pose", **at(70))
        before, picture = held(), shot(QUICK)[0]
        expect(before[-1] is not None, "a display pose is shown")
        subs = [{"pose": at(x), "camera": {"target": [x, 0, 0]}} for x in xs]
        shot(QUICK, sub_frames=subs)
        expect(held() == before and shot(QUICK)[0] == picture,
               "the pose and the camera shown before a blur are shown after")
        for name, what in kinds:
            r = app.call("render_still", sub_frames=subs, **what,
                         path=os.path.join(tmp, "no", "such", "dir.png"))
            expect(not r["ok"] and r["error"] and held() == before,
                   f"{name}: and after one that failed: {r['error']}")

        # ---- Refusals ------------------------------------------------------
        good = {"pose": at(10)}
        for what, params, needles in (
                ("no sub-frames", [], ["1 to 256", "got 0"]),
                ("a pose for a list", at(10), ["sub_frames", "array"]),
                ("too many", [good] * 257, ["1 to 256", "got 257"]),
                ("an empty one", [good, {}], ["sub_frames[1]", "neither"]),
                ("an unknown key", [{"poses": at(10)}],
                 ["sub_frames[0]", "'poses'", "pose and camera"]),
                ("one that gives other things",
                 [good, {"camera": {"target": [0, 0, 0]}}],
                 ["sub_frames[1]", "sub_frames[0]"]),
                ("an unknown occurrence",
                 [good, {"pose": {"occurrences": [
                     {"path": [9999],
                      "transform": {"position": [0, 0, 0]}}]}}],
                 ["sub_frames[1]", "no occurrence 9999", "block"]),
                ("an unknown mate",
                 [good, {"pose": {"mates": [
                     {"mate": 9999, "rotation_deg": 1.0}]}}],
                 ["sub_frames[1]", "no mate 9999", "turn"]),
                ("a pose key that is not one",
                 [{"pose": {**at(10), "clear": True}}],
                 ["sub_frames[0]", "'clear'", "spins"]),
                ("routes still solving",
                 [{"pose": {**at(10), "routes": "solving"}}],
                 ["sub_frames[0]", "carried, solved or kept"]),
                ("a camera key that is not one",
                 [{"camera": {"fov": 3}}],
                 ["sub_frames[0]", "'fov'", "target"]),
                ("a lens out of range",
                 [{"camera": {"fov_deg": 1}}],
                 ["sub_frames[0]", "fov_deg", "2 to 120"]),
                ("a camera on its target",
                 [{"camera": {"eye": [1, 2, 3], "target": [1, 2, 3]}}],
                 ["sub_frames[0]", "eye"])):
            for kind, still in kinds[::2]:
                out = os.path.join(tmp, "refused.png")
                try:
                    app.call("render_still", sub_frames=params, path=out,
                             **still)
                    said = None
                except Refused as e:
                    said = str(e)
                if said is None or not all(n in said for n in needles):
                    raise AssertionError(f"{kind}, {what}: want {needles}, "
                                         f"got {said}")
                if held() != before or os.path.exists(out):
                    raise AssertionError(f"{kind}, {what}: something changed")
            print(f"  ok: {what} is refused: {said[:100]}", flush=True)
        try:
            app.call("render_still", sub_frames=[good], fit=True, **QUICK)
            raise AssertionError("fit beside sub_frames was accepted")
        except Refused as e:
            expect("fit" in str(e), f"fit beside sub_frames is refused: {e}")
        # An undo takes back the last edit, not a render: the block's placing.
        app.call("undo")
        expect([o["id"] for o in app.list_occurrences()["occurrences"]] ==
               [po.id, ao.id], "one undo takes back the edit before the "
                               "renders: they left no step")
        app.call("redo")
        block.activate()
        try:
            app.call("render_still", sub_frames=[good], **QUICK)
            raise AssertionError("a pose on a part tab was accepted")
        except Refused as e:
            expect("not an assembly" in str(e), f"a pose of a part: {e}")
        print("render_blur_smoke: PASS")
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            proc.kill()


if __name__ == "__main__":
    main()
