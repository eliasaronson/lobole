#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Every minimised random-design case, replayed (docs/modeling/README.md#random-designs).

tests/fuzz/cases/<class>-<seed>.jsonl is what `tools/fuzz.py one <seed>
--minimise` wrote for a failure that has since been fixed: a header line
{"fuzz": {seed, class, gist, generator, design}}, then the --record session
of the minimised design. Each case is replayed twice into a headless
instance of its own, `new_project` between them:

  - the design, with every check of tools/fuzz_design.py after each step
    and at the end -- and the metamorphic end checks too when it was found
    by one (fd.METAMORPHIC_CLASSES: a turned copy, a STEP round trip, ...),
    which is the only place that class shows. A case passes when every
    check holds: the bug it was found by no longer happens;
  - the session as recorded, through python/lobole/replay.py (which skips
    the header): the literal calls still run, as a person replaying it by
    hand would see.

A class still open is not here: it is in docs/known-bugs.md with its case.

Usage: fuzz_corpus_smoke.py <path-to-designer-binary>
"""
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.path.insert(0, HERE)
import fuzz_design as fd  # noqa: E402
from lobole.replay import replay  # noqa: E402
from smoke_app import launch  # noqa: E402

CASES = os.path.join(HERE, "fuzz", "cases")


# Cases an older OpenCASCADE takes another way, by the version `ping` reports:
# its answer differs before the step the case was found at, so the design's
# next pick finds nothing. Each must still end so, as fuzz_seeds_smoke's
# KERNEL has it.
KERNEL = {"7.6.": {"crash-153.jsonl": "generator"}}

JOBS = 4  # cases at once, each in an instance of its own; PROCESSORS in ctest


def run_case(binary, path):
    """What is wrong with one case, as lines; none when it replays clean.
    An instance of its own per case: a known bug (docs/known-bugs.md, what
    the kernel builds depends on what the process built before) lets one
    case's run move the next one's result."""
    name = os.path.basename(path)
    with open(path) as f:
        header = json.loads(f.readline()).get("fuzz")
    if not header or "design" not in header:
        return [f"{name}: no {{\"fuzz\": {{..., design}}}} header"]
    bad = []
    with launch(binary) as app:
        d = app.client
        d.scratch_path = os.path.join(app.tmp, "fuzz.lob")
        # The checks first, on the fresh instance; then the literal
        # session, after a new_project.
        meta = header.get("class") in fd.METAMORPHIC_CLASSES
        outcome = fd.run_design(d, header["design"], metamorphic=meta,
                                seed=header.get("seed", 0))
        occ = d.call("ping").get("occ", "")
        expected = next((cases.get(name, "clean")
                         for v, cases in KERNEL.items() if occ.startswith(v)),
                        "clean")
        if expected != "clean":
            if outcome["class"] != expected:
                bad.append(f"{name}: {outcome['class']} on OpenCASCADE {occ}, "
                           f"expected {expected}: if it now replays, drop it "
                           "from KERNEL")
            return bad
        if outcome["class"] != "clean":
            bad.append(f"{name} (found as {header['class']}: "
                       f"{header['gist']}): {outcome['class']} at step "
                       f"{outcome['step']}: {outcome['message']}")
        d.call("new_project")
        if replay(app.port, path) != 0:
            bad.append(f"{name}: the recorded session no longer replays")
    return bad


def main():
    cases = sorted(glob.glob(os.path.join(CASES, "*.jsonl")))
    binary = os.path.abspath(sys.argv[1])
    bad = []
    with ProcessPoolExecutor(JOBS) as pool:
        for lines in pool.map(run_case, [binary] * len(cases), cases):
            bad.extend(lines)
    if bad:
        print("fuzz_corpus_smoke: FAILED")
        for b in bad:
            print("  - " + b)
        return 1
    print(f"fuzz_corpus_smoke: {len(cases)} case(s) replay clean")
    return 0


if __name__ == "__main__":
    sys.exit(main())
