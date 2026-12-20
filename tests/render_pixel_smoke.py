#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Pixel regression: does a renderer change move any pixel it did not mean to?

The gap this closes. The 2026-08-24 architecture review rewrote shared Vulkan
code and verified it by re-rendering a fixed scene and diffing the PNG by hand
-- "0 of 2,764,800 bytes differ". That was the strongest check in the round and
it existed nowhere in the suite, so the next refactor has to do it by hand
again or not at all. `render_ao_smoke.py` asserts a screen-space INVARIANT,
which is a good and different thing: it catches a mapping error whatever caused
it, but only for ambient occlusion.

Why a committed baseline works here, when the obvious objection is that it
cannot. GPUs are not bit-reproducible across vendors, and this machine alone
has three drivers. Measured before writing any of this (2026-09-01, lavapipe):
the same scene rendered in three separate processes gave byte-identical PNGs,
including the first-render transient, which differs from the steady state and
differs the SAME way every time. So the output is deterministic per driver, and
the baseline is keyed to the driver that produced it -- `ping` reports it, down
to the LLVM version for lavapipe.

One thing that measurement did not answer, because it ran three processes on
ONE machine: whether the baseline survives a different CPU. llvmpipe JITs its
shaders, so it could in principle. Measured 2026-09-17 in the runner's own
image (ubuntu:24.04, mesa 25.2.8, LLVM 20.1.2): the same scene rendered with
AVX2 and FMA DISABLED (GALLIUM_OVERRIDE_CPU_CAPS=avx) is byte-identical to the
native render. Fused multiply-add is the classic way two x86 machines disagree
about a float, and it changes nothing here -- so the key names everything the
output depends on, and a baseline recorded in that image is CI's baseline
whatever core the runner lands on. The vector width is part of the key and is
not a CPU property either: llvmpipe caps itself at 256 bits unless
LP_NATIVE_VECTOR_WIDTH says otherwise.

That key is what makes exact equality usable instead of a tolerance. A
tolerance is a number nobody can justify, and it hides exactly the small real
regression this is for. A driver the baseline does not cover is REFUSED as
"no baseline for this device" rather than compared loosely -- which is the
same rule the document loader follows for an input it does not recognise.

Consequence worth stating: on a Mesa or driver bump the key changes and the
gate stops applying, which must not happen silently. Locally that is a skip.
In CI, where the driver is pinned by the container image, `--require-baseline`
turns it into a failure -- so a bump surfaces as a red build and someone
re-records deliberately.

    tests/render_pixel_smoke.py <designer>                  # compare, skip if unkeyed
    tests/render_pixel_smoke.py <designer> --require-baseline
    tests/render_pixel_smoke.py <designer> --record         # write the baseline
    tests/render_pixel_smoke.py <designer> --rebuild        # and after one

`--rebuild` renders the scene, rebuilds the graphics device in place
(debug_fault device_lost; docs/rendering/README.md#rebuilding-the-device) and
renders it again: the two must be byte-identical, and then the baseline is
compared as usual. A rebuild that left any renderer state behind -- a
viewport size, a shadow-map tier, the outline mode -- changes pixels here.

Equality is of the DECODED pixels, not the file: the PNG encoder may pick
other filters and matches (it did, when stb's was replaced:
docs/rendering/still-render.md#the-png-encoder) without a pixel moving, and a
baseline must not need re-recording on every driver for that. Identical
files are taken as identical pixels without decoding.

CI's baseline belongs to CI's driver, so recording it on a developer GPU
records a different file. `tools/ci-local.sh --pixel` runs this gate in a
container matching the runner, and `--pixel-record` writes that baseline.
"""

import hashlib
import json
import os
import shutil
import struct
import sys
import tempfile
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BASELINE_DIR = os.path.join(HERE, "golden", "render")

def png_pixels(data):
    """(width, height, colour type, the unfiltered pixel bytes) of an 8-bit,
    non-interlaced PNG -- what any reader would decode, whatever filters and
    deflate the writer chose."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG")
    pos, idat, w, h, ctype = 8, bytearray(), 0, 0, None
    while pos < len(data):
        n, kind = struct.unpack(">I4s", data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        if kind == b"IHDR":
            w, h, depth, ctype, _, _, interlace = struct.unpack(">IIBBBBB",
                                                                body)
            if depth != 8 or interlace != 0 or ctype not in (0, 2, 4, 6):
                raise ValueError(f"unsupported PNG ({depth} bit, colour "
                                 f"type {ctype}, interlace {interlace})")
        elif kind == b"IDAT":
            idat += body
        pos += 12 + n
    bpp = {0: 1, 2: 3, 4: 2, 6: 4}[ctype]
    raw = zlib.decompress(bytes(idat))
    stride = w * bpp
    out, prev = bytearray(), bytearray(stride)
    for y in range(h):
        f = raw[y * (stride + 1)]
        line = bytearray(raw[y * (stride + 1) + 1:(y + 1) * (stride + 1)])
        if f == 2:
            line = bytearray((v + b) & 255 for v, b in zip(line, prev))
        elif f in (1, 3, 4):
            for x in range(stride):
                a = line[x - bpp] if x >= bpp else 0
                if f == 1:
                    line[x] = (line[x] + a) & 255
                    continue
                b = prev[x]
                if f == 3:
                    line[x] = (line[x] + ((a + b) >> 1)) & 255
                    continue
                c = prev[x - bpp] if x >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                line[x] = (line[x] + (a if pa <= pb and pa <= pc
                                      else b if pb <= pc else c)) & 255
        elif f != 0:
            raise ValueError(f"row {y}: filter {f}")
        out += line
        prev = line
    return w, h, ctype, bytes(out)


def same_pixels(a, b):
    """None when the two PNGs decode to the same pixels, else why not."""
    if a == b:
        return None
    wa, ha, ca, pa = png_pixels(a)
    wb, hb, cb, pb = png_pixels(b)
    if (wa, ha, ca) != (wb, hb, cb):
        return f"{wa}x{ha} type {ca} vs {wb}x{hb} type {cb}"
    if pa == pb:
        return None
    bpp = len(pa) // (wa * ha)
    differ = sum(1 for i in range(0, len(pa), bpp)
                 if pa[i:i + bpp] != pb[i:i + bpp])
    return f"{differ} of {wa * ha} pixels differ"


# ctest reads 77 as "skipped".
SKIP = 77


def driver_slug(gpu):
    """A filename-safe key for the device that rendered.

    The whole string, not a family name: lavapipe reports its LLVM version and
    a driver update changes the output, so the version belongs in the key. A
    bump then reads as "no baseline for this device", which is the truth, and
    not as a regression in our code.
    """
    keep = [c.lower() if c.isalnum() else "-" for c in gpu]
    slug = "".join(keep)
    while "--" in slug:
        slug = slug.replace("--", "-")
    return slug.strip("-")


# The scene's solids, as STORED primitives at world positions. add_feature
# no longer makes these (a Box is now a sketch and an extrude placed `on`
# something, docs/modeling/README.md#primitives), but a document holding them
# still loads -- and the baseline is the tessellation of THESE shapes. An
# extrude of the same box meshes differently, so rebuilding the scene the new
# way would move pixels for a reason that is not a renderer change.
SCENE_FEATURES = [
    {"type": "Box", "name": "Plate", "position": [0, 0, 0],
     "width": 160, "height": 110, "depth": 12},
    {"type": "Cylinder", "name": "Post", "center": [52, 55, 12],
     "direction": [0, 0, 1], "radius": 16, "height": 54},
    {"type": "Box", "name": "Block", "position": [104, 30, 12],
     "width": 34, "height": 50, "depth": 30},
]


def build_scene(d, scratch):
    """One scene, exercising the paths a renderer refactor puts at risk.

    Deliberately not a single box: shading needs curvature, the outline pass
    needs silhouettes at several depths, and the shadow and AO passes need one
    shape standing on another. Deliberately not the whole app either -- every
    element here is placed by explicit coordinates, because a scene that
    depends on framing or on a default would change when those change and the
    failure would read as a renderer bug.

    The document is written as a file and opened: an empty project saved by
    this build (so the file is at the current format version, and nothing
    is migrated on the way in) with SCENE_FEATURES put in it.
    """
    d.call("new_project")
    path = os.path.join(scratch, "scene.json")
    d.call("save_project", path=path)
    with open(path) as f:
        doc = json.load(f)
    if doc.get("features") != []:
        raise AssertionError(f"an empty project saves with an empty feature "
                             f"list, as one file: {doc}")
    doc["features"] = SCENE_FEATURES
    with open(path, "w") as f:
        json.dump(doc, f, indent=2)
    d.call("open_project", path=path)
    bodies = d.call("get_state")["bodies"]
    if len(bodies) != 3:
        raise AssertionError(f"the scene is three bodies: {bodies}")
    # An explicit camera, never fit_view: fitting is derived from the
    # framebuffer and from the model bounds, so it would silently re-frame the
    # shot whenever either moved and every pixel would differ for a reason
    # that is not a rendering change.
    d.call("set_camera", target=[70, 55, 20], eye=[300, -210, 190])


def mirror_parity(d, scratch):
    """The opposite hand renders as the real thing
    (docs/assemblies/README.md#mirrored-occurrences): a bracket placed
    mirrored, the same bracket baked mirrored into a part of its own (a
    Derived copy and a mirror Pattern), and the bracket inside a sub-assembly
    placed mirrored -- each beside the bracket as modelled, at the same
    world pose, under the same camera -- are byte-identical renders. No
    renderer knows about hands (the mirrored bodies are real solids), so this
    guards a regression: a reflection read as a rotation, an inside-out
    solid, a render cache keyed without the hand. Returns an error or None.
    """
    from smoke_shapes import box
    d.call("new_project")
    d.call("add_part", name="bracket")
    plate = box(d, (0, 10, 0), (40, 30, 8), "Plate")
    box(d, (5, 15, 8), (8, 6, 25), "Post", mode="add")
    # A material, so every body draws in its colour rather than a part's
    # own tint: the baked part is another part.
    d.call("set_material", feature_id=plate["id"], material="steel")
    bodies = d.call("get_state")["bodies"]
    if len(bodies) != 1:
        return f"the bracket is one body: {bodies}"
    parts = {p["name"]: p for p in d.call("list_parts")["parts"]}
    d.call("add_part", name="baked")
    derived = d.call("add_feature", feature={
        "type": "Derived", "name": "bracket", "source_part":
        parts["bracket"]["id"], "reference": False})
    d.call("add_feature", feature={
        "type": "Pattern", "name": "other hand", "kind": "mirror",
        "source_id": derived["id"], "base_plane": "xz", "count": 2})
    baked = d.call("get_state")["bodies"]
    d.call("add_assembly", name="unit")
    d.call("add_occurrence", part="bracket", fixed=True)
    ident = {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}
    scenes = {
        "mirrored occurrence": [("bracket", False), ("bracket", True)],
        "baked copy": [("baked", False)],
        "mirrored sub-assembly": [("bracket", False), ("unit", True)],
    }
    shots = {}
    for name, occs in scenes.items():
        d.call("add_assembly", name=name)
        for part, mirror in occs:
            d.call("add_occurrence", part=part, fixed=True,
                   transform=dict(ident, mirror=mirror))
        d.call("set_camera", target=[20, 0, 10], eye=[160, -140, 120])
        shot = os.path.join(scratch, f"parity-{len(shots)}.png")
        d.call("screenshot", path=shot)
        d.call("screenshot", path=shot)
        shots[name] = open(shot, "rb").read()
    want = shots["mirrored occurrence"]
    for name, got in shots.items():
        if got != want:
            return (f"'{name}' renders differently from the mirrored "
                    f"occurrence ({len(got)} vs {len(want)} bytes; the shots "
                    f"are in {scratch}; the baked part: {baked})")
    print(f"  ok: a mirrored occurrence, a baked copy and a mirrored "
          f"sub-assembly render byte-identically ({len(want)} bytes)")
    return None


def main():
    args = sys.argv[1:]
    record = "--record" in args
    require = "--require-baseline" in args
    rebuild = "--rebuild" in args
    positional = [a for a in args if not a.startswith("--")]
    if not positional:
        print(__doc__)
        return 2
    binary = positional[0]

    scratch = tempfile.mkdtemp(prefix="designer_pixel_")
    # Its own state and config dirs, like every other smoke: a suite must not
    # touch the developer's autosaves, recent projects or preferences.
    env = dict(os.environ, XDG_STATE_HOME=scratch,
               XDG_CONFIG_HOME=os.path.join(scratch, "config"))
    if rebuild:
        env["LOBOLE_ALLOW_DEBUG_CRASH"] = "1"  # debug_fault
    # renders=True: this needs a real renderer, and --headless starts one
    # without a window or a display server.
    #
    # A real renderer still needs a DEVICE, and a stock-Ubuntu container has
    # no Vulkan ICD at all: the app aborts during boot, before it ever reports
    # a port, so the `ping`-reports-no-GPU skip below never gets to run. No ICD
    # is an environment, not a defect -- offscreen_smoke's precedent, same
    # condition, same 77.
    try:
        app = launch_app(binary, env=env, renders=True)
    except RuntimeError as e:
        if "no usable Vulkan device" in str(e) or "VkResult" in str(e):
            msg = f"no usable Vulkan device here ({e})"
            # Same rule as a missing baseline below: a skip on a machine that
            # simply has no ICD, a failure under --require-baseline, where the
            # driver is pinned and a vanished device means the gate stopped
            # applying rather than passing.
            if require:
                print(f"render_pixel_smoke: {msg}")
                return 1
            print(f"render_pixel_smoke: {msg} — skipping")
            return SKIP
        raise
    try:
        d = Client.wait_for(app.port, timeout=120)
        gpu = d.call("ping").get("gpu", "")
        if not gpu:
            print("render_pixel_smoke: instance reports no GPU — skipping")
            return SKIP
        slug = driver_slug(gpu)
        baseline = os.path.join(BASELINE_DIR, f"scene__{slug}.png")
        print(f"  device: {gpu}")
        print(f"  baseline: {os.path.relpath(baseline, HERE)}")

        build_scene(d, scratch)
        # Render twice and keep the SECOND. The first differs from the steady
        # state — reproducibly, but it is a warm-up artifact (the outline
        # settle pass and the AO buffer), and the steady state is both what a
        # person sees and the thing worth pinning.
        shot = os.path.join(scratch, "shot.png")
        d.call("screenshot", path=shot)
        d.call("screenshot", path=shot)
        actual = open(shot, "rb").read()

        if rebuild:
            d.call("debug_fault", kind="device_lost")
            again = os.path.join(scratch, "rebuilt.png")
            d.call("screenshot", path=again)  # the same warm-up, then the
            d.call("screenshot", path=again)  # steady state
            renderer = d.call("ping")["renderer"]
            if renderer["rebuilds"] != 1 or renderer["lost"]:
                print(f"render_pixel_smoke: the device was not rebuilt "
                      f"({renderer})")
                return 1
            rebuilt = open(again, "rb").read()
            if rebuilt != actual:
                kept = os.path.join(BASELINE_DIR,
                                    f"scene__{slug}.rebuilt.png")
                shutil.copyfile(again, kept)
                print(f"render_pixel_smoke: the render CHANGED across a "
                      f"device rebuild ({len(actual)} -> {len(rebuilt)} "
                      f"bytes); wrote {kept}")
                return 1
            print(f"  ok: {len(rebuilt)} bytes identical before and after a "
                  f"device rebuild ({renderer['last_rebuild']['ms']:.0f} ms)")

        # Compared with itself, not a baseline: it holds on any device.
        why = mirror_parity(d, scratch)
        if why:
            print(f"render_pixel_smoke: {why}")
            return 1

        if record:
            os.makedirs(BASELINE_DIR, exist_ok=True)
            with open(baseline, "wb") as f:
                f.write(actual)
            print(f"  recorded {len(actual)} bytes for {gpu}")
            return 0

        if not os.path.exists(baseline):
            msg = (f"no baseline for this device ({gpu}).\n"
                   f"  Record one:  tests/render_pixel_smoke.py "
                   f"<designer> --record\n"
                   f"  For CI's driver, not this machine's: "
                   f"tools/ci-local.sh --pixel-record\n"
                   f"  A driver update changes the key on purpose — the "
                   f"output changes with it, so the old baseline would be "
                   f"comparing against a different renderer.")
            if require:
                print(f"render_pixel_smoke: {msg}")
                return 1
            print(f"render_pixel_smoke: {msg} — skipping")
            return SKIP

        expected = open(baseline, "rb").read()
        why = same_pixels(expected, actual)
        if why is None:
            print(f"  ok: pixels identical to the baseline "
                  f"({len(actual)} vs {len(expected)} bytes of PNG)")
            return 0

        # Keep the evidence next to the baseline; a diff nobody can look at is
        # a failure nobody can act on.
        got = baseline.replace(".png", ".actual.png")
        shutil.copyfile(shot, got)
        print(f"render_pixel_smoke: the render CHANGED for {gpu}: {why}")
        print(f"  baseline {len(expected)} bytes, "
              f"sha {hashlib.sha256(expected).hexdigest()[:16]}")
        print(f"  actual   {len(actual)} bytes, "
              f"sha {hashlib.sha256(actual).hexdigest()[:16]}")
        print(f"  wrote {got}")
        print("  Two things this can mean, and they are not the same:")
        print("   1. a rendering change — intended or not. Look at the two "
              "images before deciding which.")
        print("   2. the driver moved under us. `ping` reports the device; if "
              "it no longer matches the baseline's key the file name would "
              "have changed, so this is NOT that — the key matched.")
        return 1
    finally:
        app.terminate()


if __name__ == "__main__":
    sys.exit(main())
