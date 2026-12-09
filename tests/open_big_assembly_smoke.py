#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Opening a big assembly, and its first projection, stay cheap.

docs/rendering/README.md#buffer-memory and
docs/assemblies/README.md#opening-a-big-assembly: a generated assembly of
the shape that was slow (sub-assemblies, many distinct parts whose faces are
tori, each placed several times) is saved, then opened in a FRESH offscreen
instance and captured once.

- COST: the first capture's device allocations, from the sync's own log
  line. One `vkAllocateMemory` per vertex and index buffer, plus one per
  staging copy, cost the car 8376 of them and 20 s of the main thread's
  system time; pooled, a projection makes a handful. A count is the work
  itself, so it is judged on any machine.
- COST: the same capture's main-thread CPU time (user + system), which
  other work does not inflate.
- COST: a path-traced still's scene, from the ray tracer's own log line:
  its device allocations and the submits its BLAS builds took. A vertex, an
  index, a BLAS and a scratch buffer of its own and one submit per body were
  13 s of the car's 14 s still (docs/rendering/still-render.md#building-the-scene);
  in arenas and batches both counts stay a handful whatever the bodies.
  Skipped, saying so, where the device cannot trace rays.
- RESPONSIVENESS: open_project's wall clock. Its time is the camera fit's
  tight bounding boxes, bounded on every core; judged by host_load, so a
  busy machine skips it rather than fails it.

Usage: open_big_assembly_smoke.py <path-to-designer-binary>
"""
import os
import re
import sys
import tempfile
import time

from lobole.client import Client  # noqa: E402
import host_load  # noqa: E402
from smoke_app import check_cost, launch_app  # noqa: E402

SKIP = 77
PARTS = 240         # distinct parts, each a torus (AddOptimal's slow case)
SUBS = 3            # sub-assemblies
PER_SUB = 100       # placements in each
TOP_COPIES = 2      # each sub-assembly placed this often at the top

HZ = os.sysconf("SC_CLK_TCK")


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def thread_cpu_s(pid):
    """The main thread's CPU, user + system: a driver's kernel half counts."""
    with open(f"/proc/{pid}/task/{pid}/stat") as f:
        fields = f.read().rsplit(")", 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / HZ


def launch(binary, tmp):
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    return launch_app(binary, extra_args=["--autosave", "0"], env=env,
                      headless="offscreen")


def build(d, path):
    d.call("new_project")
    for i in range(PARTS):
        d.call("add_part", name=f"ring{i}")
        major = 10.0 + i * 0.7
        minor = 1.5 + (i % 7) * 0.4
        sk = d.call("add_feature", feature={
            "type": "Sketch", "name": "Section",
            "plane": {"origin": [0, 0, 0], "normal": [0, -1, 0],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "circle", "center": [major, 0],
                          "radius": minor}]})["id"]
        r = d.call("add_feature", feature={
            "type": "Revolve", "name": "Ring", "sketch_id": sk,
            "axis": {"kind": "custom", "origin": [0, 0, 0],
                     "direction": [0, 0, 1]},
            "angle_deg": 360, "mode": "new_body"})
        expect(r["regen"]["ok"], f"ring {i} builds: {r['regen']}")
    for s in range(SUBS):
        d.call("add_assembly", name=f"sub{s}")
        for k in range(PER_SUB):
            part = f"ring{(s * PER_SUB + k) % PARTS}"
            d.call("add_occurrence", part=part, transform={
                "position": [k * 30.0, s * 40.0, 0.0]})
    d.call("add_assembly", name="top")
    for s in range(SUBS):
        for c in range(TOP_COPIES):
            d.call("add_occurrence", part=f"sub{s}", transform={
                "position": [0.0, 0.0, c * 25.0]})
    d.call("save_project", path=path)


def sync_line(log):
    lines = [ln for ln in log.splitlines() if "Assembly synced" in ln]
    expect(lines, "the capture synced the assembly (no 'Assembly synced' "
                  "line in the log)")
    m = re.search(r"(\d+) instances.*?(\d+) device allocations", lines[-1])
    expect(m, f"the sync line names its allocations: {lines[-1]}")
    return int(m.group(1)), int(m.group(2)), lines[-1]


def main():
    binary = sys.argv[1]
    tmp = tempfile.mkdtemp(prefix="lobole_open_big_")
    path = os.path.join(tmp, "big.lob")
    try:
        app = launch(binary, tmp)
    except RuntimeError as e:
        if "no usable Vulkan device" in str(e) or "VkResult" in str(e):
            print(f"SKIP: no usable Vulkan device here ({e})")
            return SKIP
        raise
    try:
        d = Client.wait_for(app.port, timeout=600)
        t = time.monotonic()
        build(d, path)
        print(f"built {PARTS} parts, {SUBS * PER_SUB * TOP_COPIES} placements "
              f"in {time.monotonic() - t:.1f} s")
    finally:
        app.terminate()
        app.wait(30)

    # A fresh instance: nothing meshed, uploaded or bounded yet.
    app = launch(binary, tmp)
    try:
        d = Client.wait_for(app.port, timeout=600)
        with host_load.Timed(app.pid) as took:
            r = d.call("open_project", path=path)
        expect(r.get("rebuilt_parts") == [] or not r.get("rebuilt_parts"),
               f"the open read its baked geometry: {r.get('rebuilt_parts')}")
        print(f"open_project {took.seconds:.2f} s")

        before = thread_cpu_s(app.pid)
        d.call("screenshot", path=os.path.join(tmp, "first.png"))
        capture_cpu = thread_cpu_s(app.pid) - before
        instances, allocations, line = sync_line(app.log())
        print(f"first capture: {capture_cpu:.2f} s of main-thread CPU; {line}")
        expect(instances == SUBS * PER_SUB * TOP_COPIES,
               f"every placement drawn: {instances}")

        # Cost: pooled, the mesh and outline assets live in a few blocks and
        # the staging in a dozen chunks at most. One allocation per buffer
        # was 8 per part here (a vertex and an index buffer for the mesh and
        # the outline, each with its staging copy): 480.
        expect(allocations <= 40,
               f"the first projection made {allocations} device allocations;"
               f" pooled it is a few blocks and staging chunks (one per "
               f"buffer was {8 * PARTS})")
        # Cost: CPU time, not inflated by other work. A backstop, set against
        # the slowest core: measured 0.5-0.8 s pooled on an RTX 4060 (its
        # tessellation lookups, outline adjacency and picking), 2.15 s with
        # an allocation per buffer -- and the car's 8376 allocations were
        # 20 s. The count above is the sharp check.
        check_cost(binary, capture_cpu < 2.0,
                   f"the first capture took {capture_cpu:.2f} s of "
                   f"main-thread CPU (budget 2.0)", expect)
        # Cost: a plain listing does not bound the leaves
        # (docs/assemblies/README.md#listing-occurrences). The same answer
        # less the boxes, for a fraction of the bounded listing's CPU.
        def listing_cpu(**kw):
            r = d.call("list_occurrences", **kw)
            before = thread_cpu_s(app.pid)
            for _ in range(20):
                d.call("list_occurrences", **kw)
            return r, thread_cpu_s(app.pid) - before
        plain, plain_cpu = listing_cpu()
        bounded, bounded_cpu = listing_cpu(bounds=True)
        print(f"list_occurrences x20: {plain_cpu:.2f} s of main-thread CPU, "
              f"{bounded_cpu:.2f} s with bounds")
        expect(len(plain["occurrences"]) == SUBS * TOP_COPIES,
               f"the top level's occurrences: {len(plain['occurrences'])}")
        for o, b in zip(plain["occurrences"], bounded["occurrences"]):
            expect("bbox_min" not in o and o["leaf_count"] == PER_SUB,
                   f"a plain row lists its leaves and no box: {o.keys()}")
            expect(len(b["bbox_min"]) == 3 and b["bbox_max"][0] > b["bbox_min"][0],
                   f"a bounded row has its box: {b.get('bbox_min')}")
            expect({k: v for k, v in b.items()
                    if k not in ("bbox_min", "bbox_max")} == o,
                   "the two listings agree on everything but the boxes")
        check_cost(binary, plain_cpu < 0.5 * bounded_cpu or plain_cpu < 0.05,
                   f"20 plain listings took {plain_cpu:.2f} s of CPU against "
                   f"{bounded_cpu:.2f} s bounded: the plain one bounds "
                   f"nothing", expect)

        # Cost: the still's scene. One BLAS per placement, their storage and
        # the bodies' data in a few blocks, built a batch to a submit.
        still = d.request("render_still", {
            "path": os.path.join(tmp, "still.png"), "width": 320,
            "height": 200, "samples": 2, "fit": True})
        if still.get("ok", True):
            log = app.log()
            built = re.findall(r"built (\d+) BLAS in (\d+) submit", log)
            scene = re.findall(r"scene of (\d+) geometries built with (\d+) "
                               r"device allocations", log)
            expect(built and scene, "the still logged its scene build")
            blas, submits = map(int, built[-1])
            geometries, scene_allocs = map(int, scene[-1])
            print(f"still: {blas} BLAS in {submits} submit(s), "
                  f"{scene_allocs} device allocations")
            expect(blas >= SUBS * PER_SUB * TOP_COPIES and geometries == blas,
                   f"a BLAS per placement (and the ground): {blas}")
            # How many builds a batch holds is the driver's: a batch ends at
            # 64 MB of scratch, and the scratch a build asks for is the
            # device's (these 601 are 1 submit on an RTX 4060, 10 on an
            # Intel Arc). One per body is what the check is against.
            expect(submits * 20 <= blas,
                   f"{blas} BLAS took {submits} submits; batched it is a "
                   f"few (one per body was {blas})")
            # A batch adds its scratch buffer and, at most, an arena block
            # for the structures it builds: 11 at one submit, 25 at ten.
            expect(scene_allocs <= 12 + 2 * submits,
                   f"the still's scene made {scene_allocs} device "
                   f"allocations; in arenas it is a few blocks and a scratch "
                   f"buffer per batch (one per buffer was {4 * blas})")
        else:
            print(f"(no path tracer here, its scene not checked: "
                  f"{still.get('error')})")

        # Responsiveness: the camera fit bounds every ring's torus; on every
        # core that is a fraction of the one-core time (measured 0.5 s
        # against 1.9 s on 22 threads).
        host_load.judge(took, took.seconds < 1.2,
                        f"open_project took {took.seconds:.2f} s (budget "
                        f"1.2)", expect, "open_big_assembly_smoke")
    finally:
        app.terminate()
        app.wait(30)
    print("open_big_assembly_smoke: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
