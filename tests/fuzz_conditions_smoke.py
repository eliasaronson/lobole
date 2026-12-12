#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The conditions `tools/fuzz.py one --minimise` writes into a case header
(docs/modeling/README.md#random-designs): the failing step's picks asked of
query_geometry where the design stood before it.

A random design of a fixed seed is run until it has a blend on picked
edges; that step is taken as the failing one, and extract_conditions must
answer, for each edge it picks, the dihedral and tolerance there and both
faces beside it with what a round meets in them -- the numbers a
known-bugs entry starts from. It runs in the instance directly, so a
query that fails fails here rather than leaving a case without them.

Usage: fuzz_conditions_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.path.insert(0, HERE)
import fuzz  # noqa: E402
import fuzz_design as fd  # noqa: E402
from smoke_app import launch  # noqa: E402

# The clean seeds of tests/fuzz_seeds_smoke.py: the first of them whose
# design blends picked edges is the one used.
SEEDS = range(40)
BLENDS = ("Fillet", "Chamfer")


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def blend_step(design):
    """The first step that rounds or chamfers edges it picks, or None."""
    for step in design:
        if step.get("limit"):
            continue
        picks = []
        fuzz._collect_picks(step.get("calls", []), picks)
        types = {((c.get("params") or {}).get("feature") or {}).get("type")
                 for c in step.get("calls", [])}
        if types & set(BLENDS) and any("$edge" in p for p in picks):
            return step
    return None


def main():
    binary = os.path.abspath(sys.argv[1])
    with launch(binary) as app:
        d = app.client
        found = None
        for seed in SEEDS:
            outcome, design = fd.generate_and_run(d, seed, metamorphic=False)
            expect(outcome["class"] == "clean",
                   f"seed {seed} is one of the clean seeds: {outcome}")
            step = blend_step(design)
            if step is not None:
                found = (seed, design, step)
                break
        expect(found, f"no seed of {list(SEEDS)} blends a picked edge")
        seed, design, step = found

        cond = fuzz.extract_conditions(d, design, {"step": step["k"]})
        expect(cond["step"] == step["k"] and cond["op"] == step.get("op"),
               f"seed {seed}: the step named: {cond}")
        expect(cond["sizes"], f"seed {seed}: the blend's own sizes: {cond}")
        edges = [p for p in cond["picks"] if p["kind"] == "edge"]
        expect(edges, f"seed {seed}: the picked edges: {cond}")
        for e in edges:
            expect(0.0 < e["dihedral_deg"] < 360.0,
                   f"seed {seed}: the dihedral at the edge: {e}")
            expect(e["tolerance_mm"] > 0.0,
                   f"seed {seed}: the tolerance on the edge: {e}")
            faces = e.get("adjacent_faces", [])
            expect(len(faces) == 2,
                   f"seed {seed}: both faces beside the edge: {e}")
            for f in faces:
                expect(isinstance(f["index"], int), f)
                # How far a round on the edge may run in this face before
                # it meets the face's boundary.
                expect(f.get("width_mm", 0.0) > 0.0,
                       f"seed {seed}: what a round meets in the face: {f}")
                # A curved face says which way it turns; a flat one has no
                # radius at all.
                if "min_curvature_radius_mm" in f:
                    expect(abs(f["min_curvature_radius_signed_mm"])
                           == f["min_curvature_radius_mm"], f)
        print(f"fuzz_conditions_smoke: ok (seed {seed}, step {step['k']} "
              f"{step.get('op')}, {len(edges)} edge(s))")
    return 0


if __name__ == "__main__":
    sys.exit(main())
