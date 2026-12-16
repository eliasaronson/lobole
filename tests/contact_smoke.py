#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: V1 contact & connectivity over RPC, driven headless.

Covers: interference's distance/state fields on part and assembly tabs, and
contact_report — components (a floating occurrence is a second component),
near-miss detection, clash listing, and the touch/near tolerances. This is
the RPC-level gate for the class of defect the dock dogfooding round hit:
checks that passed BECAUSE nothing touched.

Usage: contact_smoke.py <path-to-designer-binary>
"""
import os
import subprocess
import sys
import tempfile
import time

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
import host_load  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402




def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        expect(needle in str(e),
               f"{method} refused, but not naming '{needle}': {e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def cancel_interference(d, port):
    """`interference` has no interruption points (one boolean): listed as
    `cancellable: false`, a cancel does not stop it -- the waiting call
    answers with its normal result -- and once it has answered, the job is
    reaped from background_jobs (the worker marks itself done)."""
    import threading
    other = Client.wait_for(port)
    out = {}

    def go():
        try:
            out["answer"] = d.call("interference", a=0, b=1)
        except RuntimeError as e:
            out["error"] = str(e)

    worker = threading.Thread(target=go)
    worker.start()
    job, deadline = None, time.time() + 30
    while job is None:
        job = next((j for j in other.call("background_jobs")["jobs"]
                    if j["kind"] == "interference"), None)
        if job is None:
            expect(worker.is_alive() and time.time() < deadline,
                   f"no interference job while the call waited: {out}")
            time.sleep(0.02)
    expect(job["cancellable"] is False,
           f"an interference job says it cannot be cancelled: {job}")
    asked = other.call("cancel_background_job", kind="interference")
    expect(asked.get("cancellable") is False,
           f"the cancel answer says it is not cancellable: {asked}")
    worker.join(60)
    expect(not worker.is_alive(), "the cancelled interference never answered")
    expect("error" not in out,
           f"a cancel does not stop an interference: {out}")
    expect(out["answer"].get("state") == "touching",
           f"it answers with its normal result: {out}")
    deadline = time.time() + 5
    while any(j["kind"] == "interference"
              for j in other.call("background_jobs")["jobs"]):
        expect(time.time() < deadline,
               "the interference job is still listed 5 s after it answered")
        time.sleep(0.05)
    other.close()


def write_box_stl(path, lo, hi, open_top=False):
    """A box as a binary STL (float32, outward), or without its top face:
    a scan with a hole."""
    import struct
    v = [((hi[0] if k & 1 else lo[0]), (hi[1] if k & 2 else lo[1]),
          (hi[2] if k & 4 else lo[2])) for k in range(8)]
    tris = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4),
            (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)]
    if open_top:
        tris = tris[:2] + tris[4:]
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", 0, 0, 0))
            for i in t:
                f.write(struct.pack("<3f", *v[i]))
            f.write(b"\0\0")


def mesh_bodies(d, tmp):
    """Mesh bodies in the assembly's checks
    (docs/inspect/README.md#mesh-bodies-in-the-contact-checks): a closed scan
    sunk 3 mm into a block is a clash of 108 mm3, 3 mm deep, to the
    tolerance the answer states, in the named pair, the sweep and
    contact_report; an open one pushed in is a clash with no volume, and
    says why."""
    closed = os.path.join(tmp, "scan.stl")
    opened = os.path.join(tmp, "scan-open.stl")
    # Inside the block's outline in plan, so no face is flush with its sides.
    write_box_stl(closed, (2, 2, 0), (8, 8, 10))
    write_box_stl(opened, (3, 3, 0), (7, 7, 10), open_top=True)
    for name, path in (("Scan", closed), ("OpenScan", opened)):
        d.call("add_part", name=name)
        d.call("set_active_part", name=name)
        d.call("import_step", path=path, representation="mesh",
               keep_origin=True)
    d.call("add_assembly", name="ScanRig")
    d.call("set_active_part", name="ScanRig")
    for name, ref, at in (("Base", "Block", (0, 0, 0)),
                          ("Sunk", "Scan", (0, 0, 7)),
                          ("Base2", "Block", (40, 0, 0)),
                          ("Pushed", "OpenScan", (40, 0, 8))):
        d.call("add_occurrence", part=ref, name=name, fixed=True,
               transform={"position": list(at)})

    r = d.call("interference", a="Base", b="Sunk")
    tol = r.get("tolerance_mm")
    expect(r["clash"] and tol is not None and tol >= 0,
           f"a scan sunk into a block clashes, to a stated tolerance: {r}")
    expect(abs(r["volume_mm3"] - 108) <= 144 * tol + 1e-6
           and abs(r["depth_mm"] - 3) <= tol + 1e-6,
           f"6 x 6 x 3, 3 mm deep: {r}")
    r = d.call("interference", a="Base2", b="Pushed")
    expect(r["clash"] and r["state"] == "clash" and r["volume_mm3"] == 0
           and "open mesh" in r.get("volume_refused", "")
           and abs(r["depth_mm"] - 2) <= r["tolerance_mm"] + 1e-6,
           f"an open scan pushed 2 mm in: a clash, no volume, why: {r}")
    r = d.call("interference", a="Base2", b="Pushed", mode="mesh")
    expect(r["clash"], f"the mesh screen sees the crossing: {r}")

    # Many named pairs in one call: each answer what its pair alone answers
    ask = [{"a": "Base", "b": "Sunk"}, {"a": "Base2", "b": "Pushed"},
           {"a": "Base", "b": "Base2"}, {"a": "Sunk", "b": "Base"}]
    for mode in ("exact", "mesh"):
        many = d.call("interference", pairs=ask, mode=mode)
        alone = [d.call("interference", mode=mode, **q) for q in ask]
        expect(many["answers"] == alone and many["clash"] is True,
               f"{mode}: a list answers as its pairs do: {many} vs {alone}")
    one = d.call("interference", pairs=[ask[2]])
    expect(one["clash"] is False, f"no pair of the list clashes: {one}")
    before = d.call("list_occurrences")
    refused(d, "interference", "pairs[1]: occurrence 'Nobody' not found",
            pairs=[ask[0], {"a": "Nobody", "b": "Base"}])
    refused(d, "interference", "pairs[0]: pick two different",
            pairs=[{"a": "Base", "b": "Base"}])
    refused(d, "interference", "pairs[0]: is {a, b}", pairs=[{"a": "Base"}])
    refused(d, "interference", "non-empty list", pairs=[])
    refused(d, "interference", "does not go with a list", pairs=ask,
            leaves=True)
    expect(d.call("list_occurrences") == before,
           "a refused list changes nothing")

    sweep = d.call("interference")
    pairs = {frozenset((c["a"], c["b"])): c for c in sweep["clashes"]}
    expect(set(pairs) == {frozenset(("Base", "Sunk")),
                          frozenset(("Base2", "Pushed"))},
           f"the sweep finds both, and nothing else: {sweep}")
    hit = pairs[frozenset(("Base", "Sunk"))]
    expect(abs(hit["volume_mm3"] - 108) <= 144 * tol + 1e-6
           and "tolerance_mm" in hit,
           f"the sweep's entry says its tolerance: {hit}")
    expect("volume_refused" in pairs[frozenset(("Base2", "Pushed"))],
           f"and the open one's why: {sweep}")
    mesh = d.call("interference", mode="mesh")
    expect({frozenset((c["a"], c["b"])) for c in mesh["clashes"]}
           == set(pairs), f"the mesh sweep finds the same two: {mesh}")

    rep = d.call("contact_report")
    clashes = {frozenset((c["a"], c["b"])): c for c in rep["clashes"]}
    expect(set(clashes) == set(pairs),
           f"contact_report finds the same two: {rep}")
    expect(abs(clashes[frozenset(("Base", "Sunk"))]["volume_mm3"] - 108)
           <= 144 * tol + 1e-6, f"and weighs the closed one: {rep}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_contact_")
    env["XDG_STATE_HOME"] = tmp
    # ...and its own CONFIG dir, or the run edits the developer's real
    # preferences: set_settings persists immediately (headless runs no GUI
    # loop to debounce it), so a suite reset their font size to 120%.
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    # Holds each pair of an ASYNC contact_report, so the smoke sees one
    # running and cancels it before it ends (tests only).
    env["LOBOLE_TEST_CONTACT_PAIR_MS"] = "1500"
    # Holds an exact named interference before it computes (tests only), so
    # the smoke sees it waiting off the frame.
    env["LOBOLE_TEST_INTERFERENCE_MS"] = "1500"
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")

        # --- Part tab: two bodies, touching then apart ---------------------
        box(d, (0, 0, 0), (10, 10, 10), "A")
        box(d, (10, 0, 0), (10, 10, 10), "B")
        r = d.call("interference", a=0, b=1)
        expect(r["state"] == "touching", f"tangent boxes: {r}")
        expect(abs(r["distance"]) < 1e-6, f"tangent distance: {r}")
        expect(not r["clash"], f"tangent clash: {r}")

        # Mesh mode says the same of the same pair: two faces seated on
        # each other are touching, not a clash. Coplanar triangles always
        # meet under the separating-axis test, so it called every seat a
        # clash (docs/inspect/README.md#touching-is-not-a-clash).
        # The exact named pair waits OFF the frame: an `interference` job
        # while the instance answers another client, then the answer.
        import threading
        other = Client(port=app.port)
        answer = {}
        worker = threading.Thread(target=lambda: answer.update(
            d.call("interference", a=0, b=1)))
        worker.start()
        kinds, slowest = set(), 0.0
        with host_load.Window(app.pid) as busy:
            while worker.is_alive():
                t0 = time.monotonic()
                for j in other.call("background_jobs")["jobs"]:
                    kinds.add(j["kind"])
                slowest = max(slowest, time.monotonic() - t0)
                time.sleep(0.05)
        worker.join()
        expect("interference" in kinds,
               f"an exact pair runs as an interference job: {kinds}")
        # Responsiveness: wall time is the point, judged on a quiet machine
        # (docs/ui/testing.md#tests-that-time-things).
        host_load.judge(busy, slowest < 1.0,
                        f"the instance answers while it runs "
                        f"({slowest:.2f} s)", expect, "contact_smoke")
        expect(answer.get("state") == "touching",
               f"the parked call answers as before: {answer}")
        cancel_interference(d, app.port)

        box(d, (25, 0, 0), (10, 10, 10), "C")
        t0 = time.monotonic()
        r = d.call("interference", a=1, b=2)
        took = time.monotonic() - t0
        expect(r["state"] == "clear", f"apart boxes: {r}")
        expect(abs(r["distance"] - 5.0) < 1e-6, f"apart distance: {r}")
        # A pair the meshes prove apart is answered on the frame, with no
        # job (docs/inspect/README.md#a-pair-the-meshes-prove-apart): a job
        # here is held 1.5 s before it computes, so an answer sooner never
        # went through one.
        expect(took < 1.5, f"an apart pair started a job ({took:.2f} s)")

        # Round 7: BODY-level connectivity on a part tab — the class the
        # occurrence sweep cannot see (a bracket floating inside one part).
        rep = d.call("contact_report")
        expect(rep["scope"] == "bodies", f"part scope: {rep}")
        expect(not rep["connected"], "C floats 5 mm off: two components")
        sizes = sorted(len(c) for c in rep["components"])
        expect(sizes == [1, 2], f"components: {rep['components']}")

        # ...and check_geometry warns about it BY DEFAULT (round-8 retro:
        # the floating-plate class must be opt-out, not opt-in).
        cg = d.call("check_geometry")
        expect(cg["ok"], "geometry itself is valid")
        expect(not cg["connected"], f"floating body flagged: {cg}")
        expect(any("touch nothing" in w for w in cg.get("warnings", [])),
               f"warning names the island: {cg.get('warnings')}")

        # Bodies whose BOUNDING BOXES overlap completely — a rod inside a
        # sleeve — are what the bbox prefilter cannot separate, so they are
        # the pairs the connectivity pass actually pays for. It used to pay
        # an exact boolean plus BRepExtrema for each: on a 36-spoke bicycle
        # wheel (rim, spoked hub, tyre — all concentric) check_geometry took
        # 96 s, of which 0.2 was the B-Rep check it is named after. The
        # triangles decide it now, and these two cases are what that must
        # keep getting right.
        d.call("add_part", name="Sleeve")
        d.call("set_active_part", name="Sleeve")
        cylinder(d, (0, 0, 0), "z", 10, 40, "Sleeve")
        cylinder(d, (0, 0, -1), "z", 6, 42, "Bore")
        d.call("add_feature", feature={
            "type": "Boolean", "name": "Tube", "target_id":
            d.call("get_state")["features"][0]["id"], "tool_id":
            d.call("get_state")["features"][1]["id"], "op": "subtract"})
        cylinder(d, (0, 0, 5), "z", 6, 30, "Rod")
        cg = d.call("check_geometry")
        expect(cg["connected"], f"a rod touching its sleeve's bore: {cg}")

        cylinder(d, (0, 0, 8), "z", 3, 10, "Free")
        cg = d.call("check_geometry")
        expect(not cg["connected"],
               f"a 3 mm rod floating inside the same bore: {cg}")

        # --- Assembly: bolted / floating / near-miss / clash ---------------
        part = d.call("list_parts")["parts"][0]["name"]
        d.call("add_assembly", name="Rig")
        d.call("set_active_part", name="Rig")

        def place(name, x):
            return d.call("add_occurrence", part=part, name=name, fixed=True,
                          transform={"position": [x, 0, 0],
                                     "orientation": [0, 0, 0, 1]})
        # The part spans x 0..35 (three boxes). Chain: P1 at 0, P2 at 35
        # (tangent), P3 at 70.5 (0.5 near-miss), P4 at 200 (floating).
        place("P1", 0)
        place("P2", 35)
        place("P3", 70.5)
        p4_id = place("P4", 200)["id"]

        r = d.call("interference", a="P1", b="P2")
        expect(r["state"] == "touching", f"P1/P2: {r}")
        # Mesh mode says the same of the same pair: two faces seated on
        # each other are touching, not a clash. Coplanar triangles always
        # meet under the separating-axis test, so it called every seat a
        # clash (docs/inspect/README.md#touching-is-not-a-clash).
        r = d.call("interference", a="P1", b="P2", mode="mesh")
        expect(r["state"] == "touching" and not r["clash"],
               f"P1/P2, mesh mode: {r}")
        r = d.call("interference", a="P1", b="P4")
        expect(r["state"] == "clear" and r["distance"] > 100, f"P1/P4: {r}")

        rep = d.call("contact_report")
        expect(rep["occurrences"] == 4, f"count: {rep['occurrences']}")
        expect(not rep["connected"], "P3/P4 float, must not be connected")
        comps = sorted(sorted(c) for c in rep["components"])
        expect(["P1", "P2"] in comps, f"components: {comps}")
        expect(["P3"] in comps and ["P4"] in comps, f"components: {comps}")
        near = [(m["a"], m["b"]) for m in rep["near_misses"]]
        expect(("P2", "P3") in near or ("P3", "P2") in near,
               f"near_misses: {rep['near_misses']}")
        expect(rep["clashes"] == [], f"clashes: {rep['clashes']}")
        expect("unmated_contacts" not in rep,
               "mate diff must be absent without mates")

        # Overlap P4 onto P3's tail: one clash, and the graph unites them.
        d.call("set_occurrence_transform", id=p4_id,
               transform={"position": [100, 0, 0],
                          "orientation": [0, 0, 0, 1]})
        rep = d.call("contact_report")
        expect(len(rep["clashes"]) == 1, f"clashes: {rep['clashes']}")
        comps = sorted(sorted(c) for c in rep["components"])
        expect(["P3", "P4"] in comps, f"clash unites: {comps}")

        # WHERE: every clash says where its overlap is, in world mm. P3 spans
        # x 70.5..105.5 and P4 100..135, so the overlap lies in x 100..105.5
        # — in contact_report, the named pair and the standing sweep alike.
        def inside_overlap(c, what):
            lo, hi, mid = c["bbox_min_mm"], c["bbox_max_mm"], c["centroid_mm"]
            expect(lo[0] > 100 - 1e-3 and hi[0] < 105.5 + 1e-3,
                   f"{what}: the overlap's x bounds are P3's tail: {c}")
            expect(all(lo[i] - 1e-6 <= mid[i] <= hi[i] + 1e-6
                       for i in range(3)),
                   f"{what}: the centroid lies in the bounds: {c}")
            # ...and how deep: P4's first block sinks 5.5 mm into P3's
            # last along X (docs/inspect/README.md#how-deep-a-clash-goes).
            expect(abs(c.get("depth_mm", -1) - 5.5) < 1e-6
                   and abs(abs(c["depth_dir"][0]) - 1) < 1e-9,
                   f"{what}: the clash is 5.5 mm deep along X: {c}")
        inside_overlap(rep["clashes"][0], "contact_report")
        inside_overlap(d.call("interference", a="P3", b="P4"), "named pair")
        sweep = d.call("interference")
        expect(len(sweep["pairs"]) == 1, f"one standing clash: {sweep}")
        inside_overlap(sweep["pairs"][0], "sweep")
        # A mesh sweep knows only THAT, and says where it could be — the
        # region both boxes share — rather than a site it does not know.
        mesh = next(p for p in d.call("interference", mode="mesh")["pairs"]
                    if {p["a"], p["b"]} == {"P3", "P4"})
        expect("centroid_mm" not in mesh and "volume_mm3" not in mesh,
               f"a mesh hit invents no site: {mesh}")
        expect(abs(mesh["within_min_mm"][0] - 100) < 1e-3
               and abs(mesh["within_max_mm"][0] - 105.5) < 1e-3,
               f"the shared box is P3's tail: {mesh}")

        # How far it has to move (docs/inspect/README.md
        # #how-far-it-has-to-move): asked for, the 5.5 mm back along X, in
        # the named pair, the sweep and contact_report alike; not asked, absent.
        def frees(c, what):
            s = c.get("separation")
            expect(s is not None and s["state"] == "free"
                   and abs(s["distance_mm"] - 5.5) < 0.02
                   and abs(abs(s["dir"][0]) - 1) < 1e-6 and s["checks"] > 0,
                   f"{what}: a 5.5 mm move along X frees it: {c}")
        frees(d.call("interference", a="P3", b="P4", separate=True),
              "named pair")
        frees(d.call("interference", separate=True)["pairs"][0], "sweep")
        frees(d.call("contact_report", separate=True)["clashes"][0],
              "contact_report")
        expect("separation" not in d.call("interference", a="P3", b="P4"),
               "not asked, not computed")

        # A generous near_tol turns the 0.5 gap into a connection? No —
        # near_tol only widens REPORTING; connectivity stays touch_tol.
        rep = d.call("contact_report", near_tol=50.0)
        expect(not rep["connected"], "near_tol must not fake connectivity")
        # ...but touch_tol does: 1.0 swallows the 0.5 near-miss gap.
        rep = d.call("contact_report", touch_tol=1.0)
        comps = sorted(sorted(c) for c in rep["components"])
        expect(["P1", "P2", "P3", "P4"] in comps,
               f"touch_tol widens contact: {comps}")

        # --- The sweeps are BOUNDED and say what they covered --------------
        # Both used to be O(occurrences^2) exact OpenCASCADE checks with no
        # bound: on a 253-occurrence imported arm neither returned, and the
        # server could not answer `ping` while one ran.
        # Six copies overlapping each other (the part spans x 0..35), six
        # far away: the far ones must cost a box test, not a boolean.
        d.call("add_assembly", name="grid")
        d.call("set_active_part", part="grid")
        for i in range(6):
            d.call("add_occurrence", part="Part 1", fixed=True,
                   transform={"position": [i * 5.0, 0, 0]})
        for i in range(6):
            d.call("add_occurrence", part="Part 1", fixed=True,
                   transform={"position": [1000.0 + i * 500.0, 0, 0]})
        rep = d.call("interference")
        pairs = 12 * 11 // 2
        expect(rep["pairs_box_cleared"] + rep["pairs_checked"] +
               rep.get("pairs_unchecked", 0) == pairs,
               f"every pair accounted for: {rep}")
        expect(rep["pairs_box_cleared"] >= 51,
               f"parts far apart are box-cleared, not booleaned: {rep}")
        expect(rep["clash"], f"the overlapping six clash: {rep}")
        expect(not rep.get("truncated"), f"a 12-part grid completes: {rep}")
        # A budget of one: the answer says so instead of pretending.
        rep = d.call("interference", max_pairs=1)
        expect(rep["pairs_checked"] == 1 and rep.get("truncated"),
               f"max_pairs bounds the sweep: {rep}")
        expect("mm apart" in rep["truncation"],
               f"truncation names what was left: {rep['truncation']}")
        rep = d.call("contact_report", max_pairs=1)
        expect(rep["pairs_checked"] == 1 and rep.get("truncated"),
               f"contact_report honours max_pairs: {rep}")

        # mode: mesh (G3) — the same verdict, from triangles, saying which
        # mode answered and to what deflection. It never reports a
        # volume: one measured off a tessellation is the tessellation's.
        exact = d.call("interference")
        mesh = d.call("interference", mode="mesh")
        expect(mesh["mode"] == "mesh" and exact["mode"] == "exact",
               f"each answer names the mode that decided it: {mesh}, {exact}")
        expect(mesh["clash"] == exact["clash"],
               f"mesh agrees with exact on this grid: {mesh} vs {exact}")
        expect({(p["a"], p["b"]) for p in mesh["pairs"]} ==
               {(p["a"], p["b"]) for p in exact["pairs"]},
               f"pair for pair: {mesh['pairs']} vs {exact['pairs']}")
        expect(all("volume_mm3" not in p for p in mesh["pairs"]),
               f"and reports no volume: {mesh['pairs'][:2]}")
        expect(mesh.get("deflection_mm", 0) > 0,
               f"but says how close 'clear' was decided: {mesh}")
        refused(d, "interference", "must be one of: exact, mesh", mode="wibble")

        # --- contact_report mode: mesh -----------------------------------
        # The triangles choose which pairs need the boolean; the answer is
        # the exact one. Same clashes, same states, same distances.
        exact = d.call("contact_report")
        mesh = d.call("contact_report", mode="mesh")
        expect(mesh["mode"] == "mesh" and exact["mode"] == "exact",
               f"each report names its mode: {mesh['mode']} {exact['mode']}")

        def clash_set(r):
            return {(c["a_id"], c["b_id"]) for c in r["clashes"]}

        def pair_rows(r):
            return sorted((p["a_id"], p["b_id"], p["state"],
                           round(p["distance"], 9)) for p in r["pairs"])

        expect(clash_set(mesh) == clash_set(exact) and exact["clashes"],
               f"mesh names the same clashes: {mesh['clashes']} vs "
               f"{exact['clashes']}")
        expect(pair_rows(mesh) == pair_rows(exact),
               f"and every pair alike: {pair_rows(mesh)} vs "
               f"{pair_rows(exact)}")
        expect(all(p["checked"] in ("distance", "boolean")
                   for p in mesh["pairs"]),
               f"each pair says how it was settled: {mesh['pairs'][:2]}")
        # Its receipt says so: "no pair interferes" FAILS with clashes in
        # the list (it used to read `clash`, which this report never set,
        # and passed).
        expect(exact["clash"] and exact["receipt"]["standing"] != "verified",
               f"a report with clashes is not a clean receipt: "
               f"{exact.get('clash')} {exact['receipt']}")
        refused(d, "contact_report", "is not one of: exact, mesh",
                mode="wibble")
        refused(d, "contact_report", "outlive_client is for an async",
                outlive_client=True)

        # --- contact_report async: a `contact` job -----------------------
        # LOBOLE_TEST_CONTACT_PAIR_MS (set at launch) holds every pair of
        # an ASYNC run, so it is still running when it is looked at.
        # The hold counts against the report's own deadline (20 s), and
        # with one worker (a three-core runner) fifteen pairs held 1.5 s
        # each pass it, the last three left out: this run is given the room.
        started = d.call("contact_report", mode="mesh", deadline_s=120,
                         **{"async": True})
        expect(started["started"] and started["kind"] == "contact"
               and not started["outlives_client"],
               f"an async report is a job: {started}")
        job = started["job"]
        st = d.call("contact_status", job=job)
        expect(st["running"] and st["fraction"] is not None
               and 0.0 <= st["fraction"] <= 1.0 and st["cancellable"],
               f"a running report says how far it is: {st}")
        expect(d.call("ping")["port"] == app.port,
               "the instance answers while the report runs")
        jobs = d.call("background_jobs")["jobs"]
        expect(any(j["id"] == job and j["kind"] == "contact" for j in jobs),
               f"background_jobs lists it: {jobs}")
        refused(d, "contact_report", "already running", **{"async": True})
        deadline = time.time() + 90
        while st["running"] and time.time() < deadline:
            time.sleep(0.2)
            st = d.call("contact_status", job=job)
        expect(not st["running"] and st["outcome"] == "done",
               f"the job ends done: {st}")
        report = st["report"]
        expect(pair_rows(report) == pair_rows(mesh)
               and clash_set(report) == clash_set(mesh),
               f"its report is the synchronous one: {pair_rows(report)}")

        # Cancelled: it ends `cancelled` and keeps no report.
        job = d.call("contact_report", **{"async": True})["job"]
        asked = d.call("cancel_background_job", kind="contact")
        expect(asked["asked"] == 1, f"the cancel reached it: {asked}")
        st = d.call("contact_status", job=job)
        deadline = time.time() + 30
        while st["running"] and time.time() < deadline:
            time.sleep(0.1)
            st = d.call("contact_status", job=job)
        expect(st["outcome"] == "cancelled" and "report" not in st,
               f"a cancelled report ends cancelled, with none: {st}")
        refused(d, "contact_status", "no contact report job", job=999999)

        # --- Leaf pairs of two named sub-assemblies ------------------------
        # (docs/inspect/README.md#leaf-pairs-of-two-named-sides) A tree of
        # 10 mm blocks: Left = Outer (Inner (P at 0, Q at 30), R at 60),
        # Right = Other (S at 37, T at 50). Q and S are sunk 3 mm into each
        # other; T meets R face to face, which is no clash.
        d.call("add_part", name="Block")
        d.call("set_active_part", name="Block")
        box(d, (0, 0, 0), (10, 10, 10), "B")

        def placed(assembly, items):
            d.call("add_assembly", name=assembly)
            d.call("set_active_part", name=assembly)
            for name, ref, x in items:
                d.call("add_occurrence", part=ref, name=name, fixed=True,
                       transform={"position": [x, 0, 0]})
        placed("Inner", [("P", "Block", 0), ("Q", "Block", 30)])
        placed("Outer", [("Inner", "Inner", 0), ("R", "Block", 60)])
        placed("Other", [("S", "Block", 37), ("T", "Block", 50)])
        placed("Tree", [("Left", "Outer", 0), ("Right", "Other", 0)])
        named = d.call("interference", a="Left", b="Right")
        expect(named["clash"] and "leaf_clashes" not in named,
               f"a named pair alone is one verdict: {named}")
        r = d.call("interference", a="Left", b="Right", leaves=True)
        leaves = [(c["a"], c["b"]) for c in r["leaf_clashes"]]
        expect(leaves == [("Left/Inner/Q", "Right/S")],
               f"the one clashing leaf pair, by path: {r}")
        hit = r["leaf_clashes"][0]
        expect(abs(hit["volume_mm3"] - 300) < 1e-6
               and abs(hit["depth_mm"] - 3) < 1e-6,
               f"3 x 10 x 10, 3 mm deep: {hit}")
        sep = d.call("interference", a="Left", b="Right", leaves=True,
                     separate=True)["leaf_clashes"][0]["separation"]
        expect(sep["state"] == "free" and sep["exact"]
               and abs(sep["distance_mm"] - 3) < 0.01,
               f"a leaf pair sunk 3 mm comes free by 3, exactly: {sep}")
        expect(r["pairs_checked"] == 2 and r["pairs_box_cleared"] == 4
               and r["occurrences"] == 5,
               f"the seat was checked too, the rest box-cleared: {r}")
        again = d.call("interference", a=hit["a_ref"], b=hit["b_ref"])
        expect(again["clash"] and abs(again["volume_mm3"] - 300) < 1e-6,
               f"a leaf pair's refs name it again: {again}")
        mesh = d.call("interference", a="Left", b="Right", leaves=True,
                      mode="mesh", confirm="exact")
        expect([(c["a"], c["b"]) for c in mesh["leaf_clashes"]] == leaves
               and mesh["leaf_clashes"][0]["exact"]["state"] == "clash"
               and mesh["confirm"]["states"] == {"clash": 1},
               f"mesh mode finds it, confirm says it exactly: {mesh}")
        refused(d, "interference", "is inside", a="Left", b="Left/Inner",
                leaves=True)
        refused(d, "interference", "takes both a and b", a="Left",
                leaves=True)

        # --- Near: what stands within a distance -------------------------
        # (docs/inspect/README.md#near) S is sunk into Q, 3 mm short of T,
        # 13 of R and 27 of P.
        for mode in ("mesh", "exact"):
            r = d.call("near", of="Right/S", within_mm=10, mode=mode)
            rows = [(n["occurrence"], round(n["distance_mm"], 6))
                    for n in r["parts"]]
            expect(rows == [("Left/Inner/Q", 0.0), ("Right/T", 3.0)]
                   and r["count"] == 2 and r["leaves"] == 4
                   and all(n["from"] == "Right/S" for n in r["parts"])
                   and ("tolerance_mm" in r["parts"][0]) == (mode == "mesh"),
                   f"{mode}: Q touching, T at 3 mm: {r}")
        r = d.call("near", of="Right", within_mm=15, mode="exact", limit=1)
        expect(r["count"] == 2 and len(r["parts"]) == 1
               and r["parts"][0]["distance_mm"] == 0.0,
               f"a sub-assembly's parts, cut to the limit: {r}")
        r = d.call("near", of="Right/S", within_mm=15, against=["Left/R"])
        expect([n["occurrence"] for n in r["parts"]] == ["Left/R"]
               and abs(r["parts"][0]["distance_mm"] - 13) < 1e-6,
               f"only among `against`: {r}")
        refused(d, "near", "0 or more", of="Right/S", within_mm=-1)
        refused(d, "near", "within_mm", of="Right/S")
        refused(d, "near", "same occurrence", of="Right/S", within_mm=5,
                against=["Right/S"])
        refused(d, "near", "must be one of: mesh, exact", of="Right/S",
                within_mm=5, mode="wibble")

        mesh_bodies(d, tmp)

        print("contact_smoke: all checks passed")
        return 0
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    sys.exit(main())
